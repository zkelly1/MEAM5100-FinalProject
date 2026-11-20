#pragma once

#include <stdint.h>

// Starting configuration from recitation_code/tophat_recitation.ino
constexpr uint8_t TOPHAT_SDA_PIN = 5;
constexpr uint8_t TOPHAT_SCL_PIN = 4;
constexpr uint8_t TOPHAT_I2C_ADDRESS = 0x28;
constexpr uint32_t TOPHAT_I2C_CLOCK_HZ = 40000;

// GET and POST state requests received since the last successful Top Hat report.
// Updated and reported from the main loop; holds 0-255 before wrapping.
extern uint8_t received_packets;

// 500 ms gives the required 2 Hz Top Hat reading.
// All measurement intervals are in milliseconds.
constexpr uint32_t TOPHAT_MEASUREMENT_INTERVAL_MS = 500;

struct StaminaReading {
    uint8_t points = 0;
    bool valid = false;
};

// Function declarations
void setupTophat();
StaminaReading readStamina();
