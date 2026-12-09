#pragma once

#include <cstdint>

enum class GoalStatus : uint8_t {
    FINDING_CUBE,
    NAVIGATING_TO_GOAL,
    SCORING,
    SCORED,
    LINED_UP,
    NO_ROUTE_TO_GOAL,
    ENTERING_RAMP,
    CLIMBING_RAMP,
    CROSSING_PLATFORM,
    ALIGNING_WITH_GOAL,
    FINAL_APPROACH
};

// Keep these names in the same order as GoalStatus.
constexpr uint8_t GOAL_STATUS_COUNT = 11;
extern const char *const GOAL_STATUS_STRS[GOAL_STATUS_COUNT];

struct GoalMotorCommand {
    float leftRpm;
    float rightRpm;
    uint32_t durationMs;
    GoalStatus status;
    bool extendScoop = false;
};

constexpr uint8_t AUTONOMOUS_GOAL_NAIVE_MAX_GOAL_COMMANDS = 7;

struct TimedGoalRoute {
    const char *goal;
    GoalMotorCommand commands[AUTONOMOUS_GOAL_NAIVE_MAX_GOAL_COMMANDS]; // Unused entries have a zero duration.
};

// Start at rest with the cube in the bay. Positions below are axle centers in
// meters from field center. +X faces the blue end, +Y faces the ramp-side wall.
// Yaw is counterclockwise from +X.
constexpr TimedGoalRoute TIMED_GOAL_ROUTES[] = {
    // Red low starts at (+1.670, -0.280), facing 175.35 degrees.
    {"red low", {
        {50, 50, 18580, GoalStatus::NAVIGATING_TO_GOAL},
        // Keep pushing while the scoop lifts the cube over the sill.
        {50, 50, 1200, GoalStatus::SCORING, true},
    }},

    // Blue low starts at (-1.670, -0.240), facing 4.25 degrees.
    {"blue low", {
        {50, 50, 18580, GoalStatus::NAVIGATING_TO_GOAL},
        // Keep pushing while the scoop lifts the cube over the sill.
        {50, 50, 1200, GoalStatus::SCORING, true},
    }},

    // Red high starts at (+1.670, +0.510), facing 192 degrees.
    {"red high", {
        // One straight drive takes us up the ramp and across the platform.
        {50, 50, 15200, GoalStatus::NAVIGATING_TO_GOAL},
        {10, 40, 2100,  GoalStatus::ALIGNING_WITH_GOAL},
    }},

    // Blue high starts at (-1.670, +0.650), facing -12 degrees.
    {"blue high", {
        // Enter at an angle, then straighten out as we climb.
        {50, 50, 4000, GoalStatus::ENTERING_RAMP},
        {35, 50, 650,  GoalStatus::CLIMBING_RAMP},
        {50, 50, 4100, GoalStatus::CLIMBING_RAMP},

        // Correct the turn at the crest before driving across the platform.
        {50, 10, 1300, GoalStatus::CROSSING_PLATFORM},
        {50, 50, 3160, GoalStatus::CROSSING_PLATFORM},

        // Turn toward the opening, then move straight up to it.
        {40, 10, 1970, GoalStatus::ALIGNING_WITH_GOAL},
        {35, 35, 250,  GoalStatus::FINAL_APPROACH},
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
