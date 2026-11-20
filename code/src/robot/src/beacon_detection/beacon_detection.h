#pragma once

#include <stdint.h>

// Input pins copied from Lab 4 Part 2's beacon_config.h.
constexpr uint8_t BEACON_662_PIN = 2;
constexpr uint8_t BEACON_25_PIN = 42;


// How often we process which frequency we are measuring
constexpr uint32_t BEACON_MEASUREMENT_INTERVAL_MS = 50;

struct BeaconReading {
    float frequency_hz = 0.0f;
    bool valid = false;
    uint32_t last_update_ms = 0;
};

// Function declarations
void setupBeacon();
BeaconReading readBeaconFrequency();
