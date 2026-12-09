#pragma once

#include <stdint.h>

// Five-sensor VL53L0X harness verified in Joe's Dec 8 ToF test.
constexpr uint8_t DISTANCE_SDA_PIN = 1;
constexpr uint8_t DISTANCE_SCL_PIN = 39;
constexpr uint8_t DISTANCE_SENSOR_COUNT = 5;
// S1, S2, S3, S4, S5; -1 means S4 has no shutdown wire.
// Reading order: frontTop, frontBottom, right, left, cubeBay.
constexpr int8_t DISTANCE_XSHUT_PINS[DISTANCE_SENSOR_COUNT] = {40, 41, 21, -1, 18};
constexpr uint8_t DISTANCE_I2C_ADDRESSES[DISTANCE_SENSOR_COUNT] = {0x30, 0x31, 0x32, 0x33, 0x34};
constexpr uint32_t DISTANCE_I2C_CLOCK_HZ = 100000;

// All measurement intervals are in milliseconds.
constexpr uint32_t DISTANCE_MEASUREMENT_INTERVAL_MS = 50;
// Retain a completed measurement between asynchronous polls, but never indefinitely.
constexpr uint32_t DISTANCE_READING_MAX_AGE_MS = 150;

// Match Joe's test: distances at or above this cutoff are not displayed.
// This is a raw-result filter, not a guaranteed sensor operating range.
constexpr uint16_t DISTANCE_REJECTION_THRESHOLD_MM = 8000;

enum class TimeOfFlightStatus : uint8_t {
    NO_WALL_DETECTED,
    WALL_DETECTED
};

// Struct distance reading per sensor
struct TimeOfFlightReading {
    // Distance is usable only when valid and status is WallDetected.
    uint16_t distanceMm = 0;
    TimeOfFlightStatus status = TimeOfFlightStatus::NO_WALL_DETECTED;
    
    // A completed detection result, including NoWallDetected; false on errors.
    bool valid = false;
    
    // Timestamp of the last completed measurement or error; pending polls do not refresh it.
    uint32_t lastUpdateMs = 0;
};

struct DistanceReading {
    TimeOfFlightReading frontTop;
    TimeOfFlightReading frontBottom;
    TimeOfFlightReading right;
    TimeOfFlightReading left;
    TimeOfFlightReading cubeBay;

    // Individual behaviors may require only a subset of the five sensors.
    bool allReadingsValid = false;

    // Time of the latest combined read attempt, including invalid readings.
    uint32_t lastUpdateMs = 0;
};

// Function declarations
void setupDistance();
DistanceReading readDistance();
