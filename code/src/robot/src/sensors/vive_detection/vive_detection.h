#pragma once

#include <stdint.h>
#include <math.h>
#include "../../data/mapInfo.h"

// Receiver pins copied from Lab 4 Part 2's vive_config.h.
constexpr uint8_t VIVE_FRONT_PIN = 15;
constexpr uint8_t VIVE_BACK_PIN = 16;

// 10 ms read interval retained from Lab 4 Part 2
constexpr uint32_t VIVE_MEASUREMENT_INTERVAL_MS = 10;
// Maximum age of the actual X/Y sweeps, in milliseconds.
constexpr uint32_t VIVE_READING_TIMEOUT = 150;

// Median filter for each receiver and averaging window for the combined position.
constexpr uint8_t VIVE_FILTER_SIZE = 5;
constexpr unsigned VIVE_POSITION_SAMPLE_COUNT = 10;
constexpr uint32_t VIVE_POSITION_WINDOW_MS = 500;

// Measured spacing between the two receivers on the robot.
constexpr float VIVE_RECEIVER_SPACING_MM = 51.6f;
constexpr float VIVE_SPACING_TOLERANCE_MM = 30.0f;

// Use the same raw coordinate bounds as our saved navigation map.
constexpr uint16_t VIVE_MIN_COORD = MAP_VIVE_MIN_COORD;
constexpr uint16_t VIVE_MAX_COORD = MAP_VIVE_MAX_COORD;

struct ViveHistory {
    uint16_t x[VIVE_FILTER_SIZE] = {};
    uint16_t y[VIVE_FILTER_SIZE] = {};
    uint8_t count = 0;
    uint8_t next = 0;
    uint32_t xSweepUs = 0;
    uint32_t ySweepUs = 0;
};

// Struct vive reading per sensor
struct ViveReading {
    uint16_t x = 0;
    uint16_t y = 0;
    bool valid = false;
    // Time of the older X/Y sweep in the last accepted coordinate pair.
    uint32_t lastUpdateMs = 0;
};

struct PositionReading {
    // Keep a reading from each of the vive sensors on the front
    // and the back
    ViveReading front;
    ViveReading back;
    bool allReadingsValid = false;
    // Both receivers have usable recent coordinates in this measurement cycle.
    // Their independent sweeps are not necessarily simultaneous.
    bool readingsSynced = false;
    
    // Heading in degrees (-180 to 180) in the raw Vive frame, measured from +X.
    float heading = NAN;
    
    // Time of the latest combined read attempt, including invalid readings.
    uint32_t lastUpdateMs = 0;
};

// Function declarations
void setupVive();
PositionReading readPosition();
