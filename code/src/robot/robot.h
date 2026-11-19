#pragma once

#include <stdint.h>

#include "src/vive_detection/vive_detection.h"
#include "src/tophat/tophat.h"
#include "src/beacon_detection/beacon_detection.h"

#define STATE_MANUAL_CONTROL ((uint8_t)0)
#define STATE_WALL_FOLLOW ((uint8_t)1)
#define STATE_IMMOBILE ((uint8_t)2)

// Declared here for shared use; defined once in robot.cpp.
// Array entries follow the numeric state IDs above.
extern const char *const STATE_STRS[3];
extern uint8_t STATE_IDX;

