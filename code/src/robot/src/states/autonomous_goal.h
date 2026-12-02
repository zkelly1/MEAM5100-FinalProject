#pragma once

#include <cstdint>

enum class GoalStatus : uint8_t {
    FINDING_CUBE,
    NAVIGATING_TO_GOAL,
    SCORING,
    SCORED
};

// Keep these names in the same order as GoalStatus.
constexpr uint8_t GOAL_STATUS_COUNT = 4;
extern const char *const GOAL_STATUS_STRS[GOAL_STATUS_COUNT];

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
