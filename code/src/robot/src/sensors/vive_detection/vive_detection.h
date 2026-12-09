#pragma once

#include <stdint.h>
#include <math.h>
#include "../../data/mapInfo.h"

// Receiver pins copied from Lab 4 Part 2's vive_config.h.
constexpr uint8_t VIVE_FRONT_PIN = 15;
constexpr uint8_t VIVE_BACK_PIN = 16;

// 10 ms read interval retained from Lab 4 Part 2
constexpr uint32_t VIVE_MEASUREMENT_INTERVAL_MS = 10;
// Maximum age of the last accepted receiver poll, in milliseconds.
constexpr uint32_t VIVE_READING_TIMEOUT = 150;

// Use the same raw coordinate bounds as our saved navigation map.
constexpr uint16_t VIVE_MIN_COORD = MAP_VIVE_MIN_COORD;
constexpr uint16_t VIVE_MAX_COORD = MAP_VIVE_MAX_COORD;

// Struct vive reading per sensor
struct ViveReading {
    uint16_t x = 0;
    uint16_t y = 0;
    bool valid = false;
    // Time of the latest poll that returned valid coordinates for this receiver.
    uint32_t lastUpdateMs = 0;
};

struct PositionReading {
    // Keep a reading from each of the vive sensors on the front
    // and the back
    ViveReading front;
    ViveReading back;
    bool allReadingsValid = false;
    // Both receivers accepted coordinates in the latest measurement cycle.
    // This does not establish hardware measurement timestamps or simultaneity.
    bool readingsSynced = false;
    
    // Heading in degrees (-180 to 180) in the raw Vive frame, measured from +X.
    float heading = NAN;
    
    // Time of the latest combined read attempt, including invalid readings.
    uint32_t lastUpdateMs = 0;
};

// Function declarations
void setupVive();
PositionReading readPosition();
