#pragma once

#include <stdint.h>

// Reserved VL53L0X wiring from the Team 12 circuit document.
constexpr uint8_t DISTANCE_SDA_PIN = 1;
constexpr uint8_t DISTANCE_SCL_PIN = 39;
constexpr uint8_t DISTANCE_XSHUT_PINS[] = {40, 41, 21};
// Original circuit-plan notes (the current driver uses two sensors):
// Four sensors are planned, but only three XSHUT lines are documented.
// Confirm the fourth sensor's shutdown/address arrangement before implementation.

// We currently use two sensors, connected to the first two shutdown pins above.
// The remaining shutdown pin is reserved for a future sensor.
constexpr uint8_t DISTANCE_SENSOR_COUNT = 2;
constexpr uint8_t DISTANCE_I2C_ADDRESSES[DISTANCE_SENSOR_COUNT] = {0x30, 0x31};
constexpr uint32_t DISTANCE_I2C_CLOCK_HZ = 100000;

// All measurement intervals are in milliseconds.
constexpr uint32_t DISTANCE_MEASUREMENT_INTERVAL_MS = 50;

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
    uint32_t lastUpdateMs = 0;
};

struct DistanceReading {
    // Webots populates all four. Hardware currently populates frontBottom
    // (XSHUT 40) and frontRight (XSHUT 41); the others remain invalid.
    TimeOfFlightReading frontBottom;
    TimeOfFlightReading frontTop;
    TimeOfFlightReading frontRight;
    TimeOfFlightReading backRight;
    // True only when all four are valid; behaviors check their required pair.
    bool allReadingsValid = false;

    // Time of the latest combined read attempt, including invalid readings.
    uint32_t lastUpdateMs = 0;
};

// Function declarations
void setupDistance();
DistanceReading readDistance();
