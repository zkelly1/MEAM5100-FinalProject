#include <Arduino.h>
#include "../../../robot.h"
#include <Wire.h>
#include <utility>
#include "tophat.h"

uint8_t receivedPackets = 0;

// Send the packet count. A zero I2C result means the send succeeded.
static bool tophat_send(uint8_t data)
{
    // Select the Top Hat's I2C address and start preparing a message.
    Wire.beginTransmission(TOPHAT_I2C_ADDRESS);

    // Put our one-byte packet count into the outgoing buffer.
    // This queues the byte, 
    Wire.write(data);

    // Send the buffered message 
    // Wire returns 0 on success, so this returns true only when sending succeeds.
    return Wire.endTransmission() == 0;
}

// Return {valid, stamina}. A missing response is different from zero stamina.
static std::pair<bool, uint8_t> tophat_receive()
{
    // Ask the Top Hat to send one byte containing our stamina.
    // size_t{1} is the requested byte count. If we get something other 
    // than 1 back, that's a problem
    if (Wire.requestFrom(TOPHAT_I2C_ADDRESS, size_t{1}) != 1) {
        return {false, 0};
    }

    // Read that byte from Wire's receive buffer. The return type is int
    // because Wire uses -1 to indicate that no byte was available.
    const int stamina = Wire.read();
    if (stamina < 0) {
        return {false, 0};
    }
    
    // We now have a valid byte, so convert it to uint8_t and return it.
    // {true, 0} means zero stamina; {false, 0} means communication failed.
    return {true, static_cast<uint8_t>(stamina)};
}

void setupTophat()
{
    // Start I2C with the pins and bus clock from the recitation example.
    Wire.begin(TOPHAT_SDA_PIN, TOPHAT_SCL_PIN, TOPHAT_I2C_CLOCK_HZ);
}

StaminaReading readStamina()
{
    // Let's store the last read time of when we polled the Top Hat.
    static uint32_t lastReadTimeMs = 0;

    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    static StaminaReading reading{};

    // Then, let's get the current time.
    const uint32_t currentTimeMs = millis();


    // Let's get the current reading when the measurement interval has elapsed.
    if (currentTimeMs - lastReadTimeMs >= TOPHAT_MEASUREMENT_INTERVAL_MS) {
        // Only access the hardware when it is connected.
        if (ROBOT_TOPHAT_IS_CONNECTED) {
            const uint8_t packets = receivedPackets;
            const bool sendSucceeded = tophat_send(packets);

            // Start with an invalid reading unless everything works
            reading.valid = false;
            reading.points = 0;
            
            // If we sent our info correctly, let's now get a response
            if (sendSucceeded) {
                // Attempt to get the response
                const std::pair<bool, uint8_t> response = tophat_receive();
                
                const bool receivedValid = response.first;
                const uint8_t stamina = response.second;
                
                // If we got a valid response, update it accordingly
                if (receivedValid) {
                    reading.valid = true;
                    reading.points = stamina;
                }
            }
        }

        // Start a new packet-count interval, including when simulating
        // with the Top Hat disconnected.
        receivedPackets = 0;

        // Advance the interval even when the sensor is disconnected.
        lastReadTimeMs = currentTimeMs;
    }

    return reading;
}
