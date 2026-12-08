#pragma once

#include <cstdint>
#include <utility>

// Left/right wheel speeds in RPM for the simulator and hardware profiles.
#ifndef TEAM12_HILL_WALL_CALIBRATION
#define TEAM12_HILL_WALL_CALIBRATION 0
#endif
#if TEAM12_HILL_WALL_CALIBRATION
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{45.0f, 45.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{30.0f, 45.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{45.0f, 30.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-30.0f, 30.0f};

// Front blocked/clear and side tracking distances in millimeters.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 170;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 260;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 120;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 230;
constexpr uint16_t WALL_FOLLOWING_SIDE_ACQUIRE_DISTANCE_MM = 200;
#else
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{35.0f, 35.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{25.0f, 35.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{35.0f, 25.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-25.0f, 25.0f};

// Hardware: 3-inch (76.2 mm) side target, with +/- 1/2 inch band.
// Front clearance retains hysteresis to finish the avoidance turn.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 76;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 152;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 64;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 89;
constexpr uint16_t WALL_FOLLOWING_SIDE_ACQUIRE_DISTANCE_MM = 77;
#endif
constexpr std::pair<float, float> WALL_FOLLOWING_STOP_SPEED{0.0f, 0.0f};

enum class WallFollowStatus : uint8_t {
    FOLLOWING,
    FINDING_WALL,
    PATH_BLOCKED,
    STUCK
};

// Keep these names in the same order as WallFollowStatus.
constexpr uint8_t WALL_FOLLOW_STATUS_COUNT = 4;
extern const char *const WALL_FOLLOW_STATUS_STRS[WALL_FOLLOW_STATUS_COUNT];

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetWallFollow();

WallFollowStatus autonomous_wall_follow(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
