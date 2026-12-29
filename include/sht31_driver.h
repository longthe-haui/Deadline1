#ifndef SHT31_DRIVER_H
#define SHT31_DRIVER_H

#include <Arduino.h>
#include <Wire.h>

enum class Sht31Status : uint8_t {
    OK = 0,
    NOT_CONNECTED,
    I2C_WRITE_ERROR,
    I2C_READ_ERROR,
    CRC_TEMP_ERROR,
    CRC_HUM_ERROR
};

struct Sht31Measurement {
    float temperatureC;
    float humidityRh;
    Sht31Status status;
};

class Sht31Driver {
public:
    static constexpr uint8_t ADDR_PRIMARY   = 0x44; // ADDR pin -> GND (default)
    static constexpr uint8_t ADDR_SECONDARY = 0x45; // ADDR pin -> VDD

    Sht31Driver(TwoWire& wirePort, uint8_t sdaPin, uint8_t sclPin, uint32_t clockHz = 100000);

    bool begin();
    bool recover();
    bool isConnected() const;
    uint8_t getAddress() const;

    Sht31Measurement readMeasurement();
    static const char* statusToString(Sht31Status status);

private:
    static constexpr uint16_t CMD_MEASURE_HIGH_NO_CS = 0x2400; // High repeatability, no clock stretching
    static constexpr uint16_t CMD_SOFT_RESET         = 0x30A2;
    static constexpr uint16_t I2C_TIMEOUT_MS         = 50;
    static constexpr uint16_t MEASURE_DELAY_MS       = 20;     // Datasheet max: 15.5 ms
    static constexpr uint16_t RESET_DELAY_MS         = 5;      // Datasheet max: 1.5 ms

    TwoWire& wire_;
    uint8_t sdaPin_;
    uint8_t sclPin_;
    uint32_t clockHz_;
    uint8_t address_;
    bool connected_;

    void initI2CBus();
    void recoverI2CBus();
    bool detectSensor();
    bool sendCommand(uint16_t command);
    static uint8_t calculateCrc8(const uint8_t* data, size_t length);
};

#endif // SHT31_DRIVER_H
