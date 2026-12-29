#include "sht31_driver.h"

Sht31Driver::Sht31Driver(TwoWire& wirePort, uint8_t sdaPin, uint8_t sclPin, uint32_t clockHz)
    : wire_(wirePort),
      sdaPin_(sdaPin),
      sclPin_(sclPin),
      clockHz_(clockHz),
      address_(ADDR_PRIMARY),
      connected_(false) {}

void Sht31Driver::initI2CBus() {
    wire_.begin(sdaPin_, sclPin_, clockHz_);
    wire_.setTimeOut(I2C_TIMEOUT_MS);
}

void Sht31Driver::recoverI2CBus() {
    // Release hardware I2C peripheral before bit-banging recovery pulses
    wire_.end();

    pinMode(sdaPin_, INPUT_PULLUP);
    pinMode(sclPin_, OUTPUT);
    digitalWrite(sclPin_, HIGH);
    delayMicroseconds(5);

    // Clock out up to 9 pulses on SCL in case a slave is holding SDA low
    for (uint8_t i = 0; i < 9; ++i) {
        if (digitalRead(sdaPin_) == HIGH) {
            break;
        }
        digitalWrite(sclPin_, LOW);
        delayMicroseconds(5);
        digitalWrite(sclPin_, HIGH);
        delayMicroseconds(5);
    }

    // Generate a clean STOP condition: SDA low -> SCL high -> SDA high
    pinMode(sdaPin_, OUTPUT);
    digitalWrite(sdaPin_, LOW);
    delayMicroseconds(5);
    digitalWrite(sclPin_, HIGH);
    delayMicroseconds(5);
    digitalWrite(sdaPin_, HIGH);
    delayMicroseconds(5);

    initI2CBus();
}

bool Sht31Driver::detectSensor() {
    const uint8_t candidateAddresses[] = { ADDR_PRIMARY, ADDR_SECONDARY };

    for (uint8_t candidate : candidateAddresses) {
        wire_.beginTransmission(candidate);
        if (wire_.endTransmission() == 0) {
            address_ = candidate;
            return true;
        }
    }
    return false;
}

bool Sht31Driver::sendCommand(uint16_t command) {
    wire_.beginTransmission(address_);
    wire_.write(static_cast<uint8_t>(command >> 8));
    wire_.write(static_cast<uint8_t>(command & 0xFF));
    return (wire_.endTransmission() == 0);
}

bool Sht31Driver::begin() {
    initI2CBus();
    connected_ = false;

    if (!detectSensor()) {
        return false;
    }

    if (!sendCommand(CMD_SOFT_RESET)) {
        return false;
    }

    delay(RESET_DELAY_MS);
    connected_ = true;
    return true;
}

bool Sht31Driver::recover() {
    connected_ = false;
    recoverI2CBus();

    if (!detectSensor()) {
        return false;
    }

    if (!sendCommand(CMD_SOFT_RESET)) {
        return false;
    }

    delay(RESET_DELAY_MS);
    connected_ = true;
    return true;
}

bool Sht31Driver::isConnected() const {
    return connected_;
}

uint8_t Sht31Driver::getAddress() const {
    return address_;
}

Sht31Measurement Sht31Driver::readMeasurement() {
    Sht31Measurement result = { NAN, NAN, Sht31Status::NOT_CONNECTED };

    if (!connected_) {
        return result;
    }

    // Trigger single-shot measurement without clock stretching (safe for hot-unplug)
    if (!sendCommand(CMD_MEASURE_HIGH_NO_CS)) {
        connected_ = false;
        result.status = Sht31Status::I2C_WRITE_ERROR;
        return result;
    }

    delay(MEASURE_DELAY_MS);

    constexpr uint8_t FRAME_LENGTH = 6;
    uint8_t rawData[FRAME_LENGTH] = { 0 };
    const uint8_t bytesReceived = wire_.requestFrom(address_, FRAME_LENGTH);

    if (bytesReceived != FRAME_LENGTH) {
        connected_ = false;
        result.status = Sht31Status::I2C_READ_ERROR;
        return result;
    }

    for (uint8_t i = 0; i < FRAME_LENGTH; ++i) {
        rawData[i] = static_cast<uint8_t>(wire_.read());
    }

    // Verify CRC-8 for temperature and humidity frames
    if (calculateCrc8(&rawData[0], 2) != rawData[2]) {
        connected_ = false;
        result.status = Sht31Status::CRC_TEMP_ERROR;
        return result;
    }

    if (calculateCrc8(&rawData[3], 2) != rawData[5]) {
        connected_ = false;
        result.status = Sht31Status::CRC_HUM_ERROR;
        return result;
    }

    // Convert raw 16-bit values per Sensirion SHT3x-DIS datasheet
    const uint16_t rawTemp = (static_cast<uint16_t>(rawData[0]) << 8) | rawData[1];
    const uint16_t rawHum  = (static_cast<uint16_t>(rawData[3]) << 8) | rawData[4];

    float temperatureC = -45.0f + 175.0f * (static_cast<float>(rawTemp) / 65535.0f);
    float humidityRh   = 100.0f * (static_cast<float>(rawHum) / 65535.0f);

    if (humidityRh < 0.0f) {
        humidityRh = 0.0f;
    } else if (humidityRh > 100.0f) {
        humidityRh = 100.0f;
    }

    result.temperatureC = temperatureC;
    result.humidityRh   = humidityRh;
    result.status       = Sht31Status::OK;
    return result;
}

uint8_t Sht31Driver::calculateCrc8(const uint8_t* data, size_t length) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (crc & 0x80) {
                crc = static_cast<uint8_t>((crc << 1) ^ 0x31);
            } else {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

const char* Sht31Driver::statusToString(Sht31Status status) {
    switch (status) {
        case Sht31Status::OK:              return "OK";
        case Sht31Status::NOT_CONNECTED:   return "SENSOR_NOT_CONNECTED";
        case Sht31Status::I2C_WRITE_ERROR: return "I2C_WRITE_ERROR";
        case Sht31Status::I2C_READ_ERROR:  return "I2C_READ_ERROR";
        case Sht31Status::CRC_TEMP_ERROR:  return "CRC_TEMP_MISMATCH";
        case Sht31Status::CRC_HUM_ERROR:   return "CRC_HUM_MISMATCH";
        default:                           return "UNKNOWN_ERROR";
    }
}
