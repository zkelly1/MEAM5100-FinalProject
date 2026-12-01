#pragma once

#include <cstdint>
#include "../sensors/vive_detection/vive_detection.h"

// Starting thresholds in millimeters; tune these on the robot.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 200;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 300;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 100;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 200;

// Minimum time spent turning in PATH_BLOCKED, in milliseconds.
constexpr uint32_t WALL_FOLLOWING_BLOCKED_TURN_TIME_MS = 800;

// Check movement every two seconds, in raw Vive coordinate units.
constexpr uint32_t WALL_FOLLOWING_POLL_INTERVAL_MS = 2000;
constexpr uint16_t WALL_FOLLOWING_MIN_MOVEMENT = 20;

enum class MovementStatus {
    WAITING,
    MOVING,
    STOPPED
};

enum class WallFollowStatus : uint8_t {
    FOLLOWING,
    FINDING_WALL,
    PATH_BLOCKED,
    STUCK
};

struct WallFollowPoll {
    ViveReading position;
    uint32_t time_MS = 0;
    WallFollowStatus status = WallFollowStatus::FINDING_WALL;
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
                     bool called_as_substate = false);
