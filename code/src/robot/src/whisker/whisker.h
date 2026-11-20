#pragma once

#include <stdint.h>

// S51 servo swings an arm to hit the field whisker switch.
// This is a servo output, not a switch-sensing input.
constexpr uint8_t WHISKER_SERVO_PIN = 48;
