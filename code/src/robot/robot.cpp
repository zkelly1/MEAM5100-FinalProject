#include "robot.h"

const char *const STATE_STRS[STATE_COUNT] = {
    "STATE_MANUAL_CONTROL",
    "STATE_AUTONOMOUS_NAVIGATE",
    "STATE_AUTONOMOUS_WALL_FOLLOW",
    "STATE_AUTONOMOUS_GOAL",
    "STATE_AUTONOMOUS_FIND_BEACON"
};

uint8_t CURRENT_STATE_IDX = STATE_MANUAL_CONTROL;
uint8_t PREVIOUS_STATE_IDX = STATE_MANUAL_CONTROL;

// Start immobile until the Top Hat supplies a valid, nonzero stamina reading.
bool ROBOT_IS_MOBILE = false;
