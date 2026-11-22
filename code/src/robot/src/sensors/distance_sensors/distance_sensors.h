#pragma once

#include <stdint.h>

// Reserved VL53L0X wiring from the Team 12 circuit document.
constexpr uint8_t DISTANCE_SDA_PIN = 1;
constexpr uint8_t DISTANCE_SCL_PIN = 39;
constexpr uint8_t DISTANCE_XSHUT_PINS[] = {40, 41, 21};
// Four sensors are planned, but only three XSHUT lines are documented.
// Confirm the fourth sensor's shutdown/address arrangement before implementation.
