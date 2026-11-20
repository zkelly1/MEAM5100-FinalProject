#include <Arduino.h>
#include "../../robot.h"
#include <Wire.h>
#include <utility>
#include "tophat.h"

// Send the packet count. A zero I2C result means the send succeeded.
static bool tophat_send(uint8_t data)
{
    Wire.beginTransmission(TOPHAT_I2C_ADDRESS);
    Wire.write(data);
    return Wire.endTransmission() == 0;
}

// Return {valid, stamina}. A missing response is different from zero stamina.
static std::pair<bool, uint8_t> tophat_receive()
{
    if (Wire.requestFrom(TOPHAT_I2C_ADDRESS, size_t{1}) != 1) {
        return {false, 0};
    }

    const int stamina = Wire.read();
    if (stamina < 0) {
        return {false, 0};
    }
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
    static uint32_t lastReadTime = 0;

    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    static StaminaReading reading{};

    // Then, let's get the current time.
    const uint32_t currentTime = millis();

    // If the Top Hat is not connected, just return a dummy value
    if (!ROBOT_TOPHAT_IS_CONNECTED) {
        return reading; 
    }

    // Let's get the current reading when the measurement interval has elapsed.
    if (currentTime - lastReadTime >= TOPHAT_MEASUREMENT_INTERVAL_MS) {
        // For now, report zero received wireless packets, then request stamina.
        // TODO: Replace zero with the actual packet count when WiFi is connected.
        uint8_t packets = 0; 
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

        // Save the last read time as the current read time.
        lastReadTime = currentTime;
    }

    return reading;
}
