#pragma once

#include <cstdint>
#include <utility>

// Motor speeds in RPM: first is left, second is right.
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{30.0f, 30.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{21.0f, 30.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{30.0f, 21.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-30.0f, 30.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_STOP_SPEED{0.0f, 0.0f};

// Starting thresholds in millimeters; tune these on the robot.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 200;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 400;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 100;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 200;

// Minimum time spent turning in PATH_BLOCKED, in milliseconds.
constexpr uint32_t WALL_FOLLOWING_BLOCKED_TURN_TIME_MS = 1200;

// Require sustained front clearance before leaving a blocked turn.
constexpr uint32_t WALL_FOLLOWING_FRONT_CLEAR_TIME_MS = 200;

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
