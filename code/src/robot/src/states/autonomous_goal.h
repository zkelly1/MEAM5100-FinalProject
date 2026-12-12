#pragma once

#include <cstdint>
#include <utility>

enum class GoalStatus : uint8_t {
    FINDING_CUBE,
    NAVIGATING_TO_GOAL,
    SCORING,
    SCORED,
    FINDING_BEACON
};

// Keep these names in the same order as GoalStatus.
constexpr uint8_t GOAL_STATUS_COUNT = 5;
extern const char *const GOAL_STATUS_STRS[GOAL_STATUS_COUNT];

constexpr uint32_t AUTONOMOUS_GOAL_N_SAMPLES = 10;
constexpr double AUTONOMOUS_GOAL_EXTEND_TURNS = 1.0;
constexpr float AUTONOMOUS_GOAL_DRIVE_RPM = 50.0f;

// Axle targets in normalized map coordinates, then field heading in degrees.
// The last distance is how far to drive from that point before lifting the scoop.
struct GoalApproach {
    const char *name;
    std::pair<int, int> point;
    double headingDegrees;
    double driveMm;
};

constexpr GoalApproach GOAL_APPROACHES[] = {
    {"red low",   {1591, 4427}, 175.35, 196},
    {"blue low",  {7409, 4573},  -4.65, 196},
    {"red high",  {3759, 6613}, -90, 110},
    {"blue high", {5241, 6613}, -90, 110},
};

struct GoalMotorCommand {
    float leftRpm;
    float rightRpm;
    double leftTurns;
    double rightTurns;
    bool extendScoop = false;
};

constexpr uint8_t AUTONOMOUS_GOAL_NAIVE_MAX_GOAL_COMMANDS = 7;

struct GoalRoute {
    const char *goal;
    GoalMotorCommand commands[AUTONOMOUS_GOAL_NAIVE_MAX_GOAL_COMMANDS]; // Unused entries have a zero travel.
};

// Start at rest with the cube in the bay. Positions below are axle centers in
// meters from field center. +X faces the blue end, +Y faces the ramp-side wall.
// Yaw is counterclockwise from +X.
constexpr GoalRoute GOAL_ROUTES[] = {
    // Red low starts at (+1.670, -0.280), facing 175.35 degrees.
    {"red low", {
        {50, 50, 15.15, 15.15},
        // Keep pushing while the scoop lifts the cube over the sill.
        {50, 50, 1.000000, 1.000000, true},
    }},

    // Blue low starts at (-1.670, -0.240), facing 4.25 degrees.
    {"blue low", {
        {50, 50, 15.15, 15.15},
        // Keep pushing while the scoop lifts the cube over the sill.
        {50, 50, 1.000000, 1.000000, true},
    }},

    // Red high starts at (+1.670, +0.510), facing 192 degrees.
    {"red high", {
        // One straight drive takes us up the ramp and across the platform.
        {50, 50, 12.666667, 12.666667},
        {10, 40, 0.350000, 1.400000},
    }},

    // Blue high starts at (-1.670, +0.650), facing -12 degrees.
    {"blue high", {
        // Enter at an angle, then straighten out as we climb.
        {50, 50, 3.333333, 3.333333},
        {35, 50, 0.379167, 0.541667},
        {50, 50, 3.416667, 3.416667},

        // Correct the turn at the crest before driving across the platform.
        {50, 10, 1.083333, 0.216667},
        {50, 50, 2.633333, 2.633333},

        // Turn toward the opening, then move straight up to it.
        {40, 10, 1.313333, 0.328333},
        {35, 35, 0.145833, 0.145833},
    }},
};

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetGoal();

GoalStatus autonomous_goal(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
