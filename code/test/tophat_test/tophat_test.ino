#include <Arduino.h>
#include <stdlib.h>
#include <Wire.h>
#include "../../src/robot/src/sensors/tophat/tophat.h"

// Use recitation wiring on the C3 and robot wiring on the S3.
#if defined(CONFIG_IDF_TARGET_ESP32C3)
constexpr uint8_t TEST_SDA_PIN = 5;
constexpr uint8_t TEST_SCL_PIN = 4;
#else
constexpr uint8_t TEST_SDA_PIN = TOPHAT_SDA_PIN;
constexpr uint8_t TEST_SCL_PIN = TOPHAT_SCL_PIN;
#endif

uint8_t packetsToSend = 0;

bool sendTestPackets(uint8_t packets);
StaminaReading readTestStamina();

// Let's read after every write, even if the write failed.
// This lets us see the write and read results separately.
void writeAndReadTophat(const char *source)
{
    const bool sent = sendTestPackets(packetsToSend);
    const StaminaReading reading = readTestStamina();
    Serial.printf("%s: packets=%u, write=%s, read=%s, ", source,
                  packetsToSend, sent ? "OK" : "FAILED",
                  reading.valid ? "OK" : "FAILED");
    if (reading.valid) {
        Serial.printf("stamina=%u\n", reading.points);
    } else {
        Serial.println("stamina=null (no stamina byte received)");
    }
}

// Let's check which addresses acknowledge on the existing Top Hat bus.
// No packet data is sent, and we only scan when asked.
void scanI2C()
{
    Serial.printf("Scanning SDA=%u, SCL=%u at %lu Hz...\n",
                  TEST_SDA_PIN, TEST_SCL_PIN, (unsigned long)TOPHAT_I2C_CLOCK_HZ);
    unsigned int found = 0;
    unsigned int errors = 0;
    bool configuredAddressFound = false;

    // Skip the reserved I2C addresses.
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        Wire.beginTransmission(address);
        const uint8_t result = Wire.endTransmission();
        if (result == 0) {
            ++found;
            Serial.printf("Device acknowledged at 0x%02X%s\n", address,
                          address == TOPHAT_I2C_ADDRESS ? " (configured Top Hat address)" : "");
            if (address == TOPHAT_I2C_ADDRESS) {
                configuredAddressFound = true;
            }
        } else if (result != 2) {
            // Address NACK is expected for an unused address; show other errors.
            ++errors;
            Serial.printf("Address 0x%02X: I2C error %u\n", address, result);
        }
    }

    Serial.printf("Scan complete: %u device(s), %u other error(s).\n", found, errors);
    Serial.printf("Configured address 0x%02X: %s\n", TOPHAT_I2C_ADDRESS,
                  configuredAddressFound ? "ACK" : "no ACK");
    Serial.println("An ACK finds a device, but does not identify it as the Top Hat.");
}

void applySerialCommand(String command)
{
    command.trim();
    if (command.equalsIgnoreCase("scan")) {
        scanI2C();
        return;
    }

    char *end;
    const long packets = strtol(command.c_str(), &end, 10);
    if (end == command.c_str() || *end != '\0' || packets < 0 || packets > 255) {
        Serial.println("Please send a packet count from 0 to 255, or scan.");
        return;
    }

    // Save the count for this one exchange.
    packetsToSend = static_cast<uint8_t>(packets);

    // Send the new count and show its response right away.
    writeAndReadTophat("command");
}

// Read one number at a time without waiting for more serial data.
// Select Newline or Both NL & CR in Serial Monitor.
void readSerialCommand()
{
    static String command;
    static bool tooLong = false;

    while (Serial.available()) {
        const char character = Serial.read();
        if (character == '\r' || character == '\n') {
            if (tooLong) {
                Serial.println("Command too long. Please send a number or scan.");
            } else if (command.length() > 0) {
                applySerialCommand(command);
            }
            command = "";
            tooLong = false;
        } else if (command.length() < 32) {
            command += character;
        } else {
            tooLong = true;
        }
    }
}

void setup()
{
    Serial.begin(115200);
    Wire.begin(TEST_SDA_PIN, TEST_SCL_PIN, TOPHAT_I2C_CLOCK_HZ);
    // Keep a disconnected or stuck bus from holding each scan probe too long.
    Wire.setTimeOut(50);
    Serial.printf("Top Hat test: SDA=%u, SCL=%u, address=0x%02X, clock=%lu Hz\n",
                  TEST_SDA_PIN, TEST_SCL_PIN, TOPHAT_I2C_ADDRESS,
                  (unsigned long)TOPHAT_I2C_CLOCK_HZ);
    Serial.println("Send scan to check I2C addresses. No automatic polling.");
    Serial.println("Send a packet count from 0 to 255. Each command writes once, then reads once.");
}

void loop()
{
    // Only access the device when we receive a serial command.
    readSerialCommand();
}
