#include "robot.h"

const char *const STATE_STRS[3] = {
    "STATE_MANUAL_CONTROL",
    "STATE_WALL_FOLLOW",
    "STATE_IMMOBILE"
};

uint8_t STATE_IDX = STATE_MANUAL_CONTROL;

