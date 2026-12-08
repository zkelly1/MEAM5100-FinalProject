#include "robot.h"

const char *const STATE_STRS[STATE_COUNT] = {
    "STATE_MANUAL_CONTROL",
    "STATE_AUTONOMOUS_NAVIGATE",
    "STATE_AUTONOMOUS_WALL_FOLLOW",
    "STATE_AUTONOMOUS_GOAL",
    "STATE_AUTONOMOUS_FIND_BEACON",
    "STATE_AUTONOMOUS_TURN_TO_BEACON",
    "STATE_AUTONOMOUS_FIND_CUBE",
    "STATE_STUCK"
};

RobotState currentState = RobotState::MANUAL_CONTROL;
RobotState previousState = RobotState::MANUAL_CONTROL;
const char *robotStatus = "UNKNOWN";
