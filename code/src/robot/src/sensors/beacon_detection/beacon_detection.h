#pragma once

#include <stdint.h>

// Input pins copied from Lab 4 Part 2's beacon_config.h.
constexpr uint8_t BEACON_662_PIN = 2;
constexpr uint8_t BEACON_25_PIN = 42;

// Reserved output pins from the Team 12 circuit document.
constexpr uint8_t BEACON_RGB_LED_PIN = 38;
constexpr uint8_t LIFT_SERVO_PIN = 47;


// Count for half a second, as in Lab 4.2, to resolve the 25 Hz signal.
constexpr uint32_t BEACON_MEASUREMENT_INTERVAL_MS = 500;

constexpr float BEACON_25_FREQUENCY_HZ = 25.0f;
constexpr float BEACON_25_ERROR_HZ = 3.0f;
constexpr float BEACON_25_MIN_HZ = BEACON_25_FREQUENCY_HZ - BEACON_25_ERROR_HZ;
constexpr float BEACON_25_MAX_HZ = BEACON_25_FREQUENCY_HZ + BEACON_25_ERROR_HZ;


constexpr float BEACON_662_FREQUENCY_HZ = 662.0f;
constexpr float BEACON_662_ERROR_HZ = 20.0f;
constexpr float BEACON_662_MIN_HZ = BEACON_662_FREQUENCY_HZ - BEACON_662_ERROR_HZ;
constexpr float BEACON_662_MAX_HZ = BEACON_662_FREQUENCY_HZ + BEACON_662_ERROR_HZ;

struct BeaconReading {
    float raw_25hz = 0.0f;

    // Each input is classified independently, -1 means unrecognized.
    float clamped_25hz = -1.0f;
    float raw_662hz = 0.0f;
    float clamped_662hz = -1.0f;

    bool valid = true; // added a valid flag here in case we want to do something with it later, but right now always true
    uint32_t last_update_ms = 0;
};

// Function declarations
void setupBeacon();
BeaconReading readBeaconFrequency();
