#pragma once

#include <cstdint>
#include <utility>

// Left/right wheel speeds in RPM, increased 25% across both profiles.
#ifndef TEAM12_HILL_WALL_CALIBRATION
#define TEAM12_HILL_WALL_CALIBRATION 0
#endif
#if TEAM12_HILL_WALL_CALIBRATION
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{56.25f, 56.25f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{37.50f, 56.25f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{56.25f, 37.50f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-37.50f, 37.50f};

// Front blocked/clear and side tracking distances in millimeters.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 170;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 260;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 120;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 230;
constexpr uint16_t WALL_FOLLOWING_SIDE_ACQUIRE_DISTANCE_MM = 200;
#else
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{43.75f, 43.75f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{31.25f, 43.75f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{31.25f, 18.75f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-15.00f, 15.00f};

// Allow a wider side gap before deciding we have lost the wall.
// Detect front obstacles earlier and keep turning until we have more clearance.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 300;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 400;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 64;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 150;
constexpr uint16_t WALL_FOLLOWING_SIDE_ACQUIRE_DISTANCE_MM = 120;
#endif
constexpr std::pair<float, float> WALL_FOLLOWING_STOP_SPEED{0.00f, 0.00f};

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
