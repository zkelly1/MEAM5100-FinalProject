#pragma once

#include <cstdint>
#include <utility>

// Left/right wheel speeds in RPM for the simulator and hardware profiles.
#ifndef TEAM12_HILL_WALL_CALIBRATION
#define TEAM12_HILL_WALL_CALIBRATION 0
#endif
#if TEAM12_HILL_WALL_CALIBRATION
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{80.0f, 80.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{44.0f, 80.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{80.0f, 44.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-30.0f, 30.0f};

// Front blocked/clear and side tracking distances in millimeters.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 170;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 260;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 120;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 240;
#else
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{10.0f, 10.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{8.0f, 10.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{10.0f, 8.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-20.0f, 20.0f};

// Hardware thresholds in millimeters.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 100;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 200;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 80;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 150;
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
