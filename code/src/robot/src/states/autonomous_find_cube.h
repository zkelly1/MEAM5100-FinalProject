#pragma once

#include <array>
#include <cstdint>
#include <utility>

// A close return from inside the bay means we already have the cube.
constexpr uint16_t FIND_CUBE_CUBE_DETECTION_THRESHOLD_MM = 60;

// After sweeping in place, search the middle and then the four corners. These are open cell centers
// in normalized map coordinates, so convert each one before calling navigation.
constexpr std::array<std::pair<int, int>, 5> FIND_CUBE_WAYPOINTS{{
    {4500, 4500}, // Middle
    {1900, 2100}, // Lower left
    {7100, 2100}, // Lower right
    {7100, 6900}, // Upper right
    {1900, 6900}  // Upper left
}};

// At each waypoint, alternate between sampling a stationary heading and turning in place.
constexpr uint32_t FIND_CUBE_N_SAMPLES_PER_POINT = 10;
constexpr float FIND_CUBE_SWEEP_WHEEL_TURNS = 1.0f / 6.0f;
constexpr float FIND_CUBE_TURN_RPM = 20.0f;

// For a cube in front of us, the bottom return should be close. If the top sensor
// also sees something, its return must be at least this much farther away.
constexpr uint16_t FIND_CUBE_MAX_FRONT_RANGE_MM = 400;
constexpr uint16_t FIND_CUBE_MIN_HEIGHT_RANGE_DIFFERENCE_MM = 60;

// Bay and cube dimensions used to plan the capture from the bottom sensor reading.
constexpr double FIND_CUBE_BAY_LEFT_MM = 9.0;
constexpr double FIND_CUBE_BAY_FORWARD_MM = 95.0;
constexpr double FIND_CUBE_HALF_SIZE_MM = 25.4;

// Turn slowly to face the cube, then drive forward until it reaches the bay.
constexpr double FIND_CUBE_ALIGNMENT_TOLERANCE_DEGREES = 3.0;
constexpr float FIND_CUBE_ALIGNMENT_RPM = 12.0f;
constexpr float FIND_CUBE_APPROACH_RPM = 25.0f;
constexpr uint32_t FIND_CUBE_APPROACH_TIMEOUT_MS = 10000;

// Allow for range and pose error when checking whether the bottom ray hit a goal sill.
constexpr float FIND_CUBE_LOW_GOAL_MARGIN_MM = 50.0f;

enum class CubeSearchStatus : uint8_t {
    SEARCHING,
    ROTATING,
    FOUND,
    CAPTURED,
    NO_CUBE_FOUND,
    COLLECTING_LOCATION_SAMPLES
};

// Keep these names in the same order as CubeSearchStatus.
constexpr uint8_t CUBE_SEARCH_STATUS_COUNT = 6;
extern const char *const CUBE_SEARCH_STATUS_STRS[CUBE_SEARCH_STATUS_COUNT];

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

bool hasCube(const DistanceReading &distance);
void resetCubeSearch();

CubeSearchStatus autonomous_find_cube(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
