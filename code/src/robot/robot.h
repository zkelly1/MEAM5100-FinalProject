#pragma once

#include <stdint.h>
#include "src/sensors/distance_sensors/distance_sensors.h"
#include "src/sensors/whisker/whisker.h"
#include "src/sensors/motor/motor.h"

#include "src/sensors/vive_detection/vive_detection.h"
#include "src/sensors/tophat/tophat.h"
#include "src/sensors/beacon_detection/beacon_detection.h"
#include "src/sensors/web_and_wifi/wifi_info.h"


// Hardware configuration: true enables setup and reads, false skips setup
// and makes the read function return its default invalud / dummy reading.
constexpr bool ROBOT_MOTOR_IS_CONNECTED = true;
constexpr bool ROBOT_VIVE_IS_CONNECTED = false;
constexpr bool ROBOT_TOPHAT_IS_CONNECTED = false;
constexpr bool ROBOT_BEACONSENSOR_IS_CONNECTED = true;

// States: Enums for quick reference 
constexpr uint8_t STATE_COUNT = 6;
#define STATE_MANUAL_CONTROL ((uint8_t)0)
#define STATE_AUTONOMOUS_NAVIGATE ((uint8_t)1)
#define STATE_AUTONOMOUS_WALL_FOLLOW ((uint8_t)2)
#define STATE_AUTONOMOUS_GOAL ((uint8_t)3)
#define STATE_AUTONOMOUS_FIND_BEACON ((uint8_t)4)
#define STATE_AUTONOMOUS_TURN_TO_BEACON ((uint8_t)5)

// States: Also we will make a list of string representations of those 
// states 
extern const char *const STATE_STRS[STATE_COUNT];

// States: Keep track of the current state and previous state 
extern uint8_t CURRENT_STATE_IDX;
extern uint8_t PREVIOUS_STATE_IDX;

// Top Hat: Keep track of if the robot is mobile or not
extern bool ROBOT_IS_MOBILE;

// Reserved wiring from Team 12 circuit document; drivers not implemented yet.
constexpr uint8_t BATTERY_SENSE_PIN = 3;
constexpr uint8_t CORRAL_SENSOR_PIN = 18;
