#pragma once

#include <cstdint>
#include <utility>

// Simulation hill profile; hardware retains its wired lower-sensor calibration.
// Enable on hardware only after implementing/calibrating the upper front sensor.
// See calibration/wall_following/README.md. Speeds are left/right RPM.
#ifndef TEAM12_HILL_WALL_CALIBRATION
#define TEAM12_HILL_WALL_CALIBRATION 0
#endif
#if TEAM12_HILL_WALL_CALIBRATION
constexpr bool WALL_FOLLOWING_USE_UPPER_FRONT = true;
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{60.0f, 60.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{48.0f, 60.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{60.0f, 48.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-40.0f, 40.0f};
#else
constexpr bool WALL_FOLLOWING_USE_UPPER_FRONT = false;
constexpr std::pair<float, float> WALL_FOLLOWING_FOLLOWING_SPEED{10.0f, 10.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_TOO_CLOSE_SPEED{8.0f, 10.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_FINDING_WALL_SPEED{10.0f, 8.0f};
constexpr std::pair<float, float> WALL_FOLLOWING_PATH_BLOCKED_SPEED{-20.0f, 20.0f};
#endif
constexpr std::pair<float, float> WALL_FOLLOWING_STOP_SPEED{0.0f, 0.0f};

// Starting thresholds in millimeters; tune these on the robot.
constexpr uint16_t WALL_FOLLOWING_FRONT_DISTANCE_MM = 100;
constexpr uint16_t WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM = 200;
constexpr uint16_t WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM = 80;
constexpr uint16_t WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM = 150;

// Check displacement or heading over one second of the same commanded motion.
// Vive positions are raw coordinate units, not millimeters.
constexpr uint32_t WALL_FOLLOWING_BECOME_STUCK_CHECK_INTERVAL_MS = 1000;
constexpr float WALL_FOLLOWING_STUCK_CHECK_MIN_DISPLACEMENT = 30.0f;
constexpr float WALL_FOLLOWING_STUCK_CHECK_MIN_HEADING_CHANGE_DEGREES = 10.0f;
constexpr uint32_t WALL_FOLLOWING_RECOVERY_TIME_MS = 3000;
constexpr std::pair<float, float> WALL_FOLLOWING_RECOVERY_SPEED{-20.0f, -10.0f};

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
