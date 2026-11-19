#pragma once

#include <stdint.h>

// Starting configuration from recitation_code/tophat_recitation.ino.
// Change these pins if the robot's I2C wiring uses different GPIOs.
constexpr uint8_t TOPHAT_SDA_PIN = 5;
constexpr uint8_t TOPHAT_SCL_PIN = 4;
constexpr uint8_t TOPHAT_I2C_ADDRESS = 0x28;
constexpr uint32_t TOPHAT_I2C_CLOCK_HZ = 40000;

// 500 ms gives the required 2 Hz Top Hat exchange.
// All measurement intervals are in milliseconds.
constexpr uint32_t TOPHAT_MEASUREMENT_INTERVAL = 500;

struct StaminaReading {
    uint8_t points = 0;
    bool valid = false;
    // Time of the last read attempt, including invalid readings. Check valid too.
    uint32_t last_update_ms = 0;
};

// Function declarations
void setupTophat();
StaminaReading readStamina();
