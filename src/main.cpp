#include <Arduino.h>
#include <Wire.h>
#include "sht31_driver.h"

namespace {
    // Hardware pin & communication configuration
    constexpr uint32_t UART_BAUD_RATE     = 115200;
    constexpr uint8_t  I2C_SDA_PIN        = 21;
    constexpr uint8_t  I2C_SCL_PIN        = 22;
    constexpr uint32_t I2C_CLOCK_HZ       = 100000; // 100 kHz Standard Mode
    constexpr uint32_t SAMPLE_INTERVAL_MS = 2000;   // Read & log every 2 seconds

    Sht31Driver sht31(Wire, I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
    uint32_t lastSampleTimeMs = 0;

    void printUptimePrefix(uint32_t nowMs) {
        const uint32_t totalSeconds = nowMs / 1000;
        const uint32_t hours        = totalSeconds / 3600;
        const uint32_t minutes      = (totalSeconds % 3600) / 60;
        const uint32_t seconds      = totalSeconds % 60;

        Serial.printf("[%02lu:%02lu:%02lu] ",
                      static_cast<unsigned long>(hours),
                      static_cast<unsigned long>(minutes),
                      static_cast<unsigned long>(seconds));
    }

    void processSensorCycle(uint32_t nowMs) {
        // If sensor was disconnected previously, attempt bus recovery & reconnection
        if (!sht31.isConnected()) {
            if (sht31.recover()) {
                printUptimePrefix(nowMs);
                Serial.printf("[INFO] SHT31 reconnected at 0x%02X\r\n", sht31.getAddress());
            } else {
                printUptimePrefix(nowMs);
                Serial.println("[ERROR] SHT31 not found on I2C bus (waiting for reconnection...)");
                return;
            }
        }

        const Sht31Measurement data = sht31.readMeasurement();
        printUptimePrefix(nowMs);

        if (data.status == Sht31Status::OK) {
            Serial.printf("Temp: %6.2f C | Hum: %6.2f %%RH | Status: OK\r\n",
                          data.temperatureC,
                          data.humidityRh);
        } else {
            Serial.printf("[ERROR] Read failed (%s) -> Recovering I2C bus...\r\n",
                          Sht31Driver::statusToString(data.status));
            if (sht31.recover()) {
                printUptimePrefix(millis());
                Serial.printf("[INFO] SHT31 recovered at 0x%02X\r\n", sht31.getAddress());
            }
        }
    }
} // namespace

void setup() {
    Serial.begin(UART_BAUD_RATE);
    delay(200);

    Serial.println();
    Serial.println("==========================================");
    Serial.println("  ESP32 + SHT31 (I2C) -> UART Logger");
    Serial.println("  Baudrate: 115200 | Interval: 2 seconds");
    Serial.println("==========================================");

    if (sht31.begin()) {
        Serial.printf("[INFO] SHT31 initialized at 0x%02X (SDA=%u, SCL=%u)\r\n",
                      sht31.getAddress(),
                      I2C_SDA_PIN,
                      I2C_SCL_PIN);
    } else {
        Serial.printf("[WARN] SHT31 not detected at startup (SDA=%u, SCL=%u). Auto-retry enabled.\r\n",
                      I2C_SDA_PIN,
                      I2C_SCL_PIN);
    }

    // Trigger first reading immediately after boot
    lastSampleTimeMs = millis() - SAMPLE_INTERVAL_MS;
}

void loop() {
    const uint32_t nowMs = millis();

    if (nowMs - lastSampleTimeMs >= SAMPLE_INTERVAL_MS) {
        lastSampleTimeMs = nowMs;
        processSensorCycle(nowMs);
    }
}
