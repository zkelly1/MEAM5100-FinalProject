#pragma once

#include <stdint.h>
#include "src/sensors/distance_sensors/distance_sensors.h"
#include "src/sensors/arms/arms.h"
#include "src/sensors/motor/motor.h"

#include "src/sensors/vive_detection/vive_detection.h"
#include "src/sensors/tophat/tophat.h"
#include "src/sensors/beacon_detection/beacon_detection.h"
#include "src/sensors/web_and_wifi/wifi_info.h"


// Hardware configuration: true enables setup and reads, false skips setup
// and makes the read function return its default invalud / dummy reading.
constexpr bool ROBOT_MOTOR_IS_CONNECTED = true;
constexpr bool ROBOT_VIVE_IS_CONNECTED = true;
constexpr bool ROBOT_TOPHAT_IS_CONNECTED = true;
constexpr bool ROBOT_BEACONSENSOR_IS_CONNECTED = true;
constexpr bool ROBOT_ARMS_IS_CONNECTED = true;
constexpr bool ROBOT_DISTANCE_IS_CONNECTED = true;

// States: Enums for quick reference 
constexpr uint8_t STATE_COUNT = 11;
enum class RobotState : uint8_t {
    MANUAL_CONTROL = 0,
    AUTONOMOUS_NAVIGATE = 1,
    AUTONOMOUS_WALL_FOLLOW = 2,
    AUTONOMOUS_GOAL = 3,
    AUTONOMOUS_FIND_BEACON = 4,
    AUTONOMOUS_TURN_TO_BEACON = 5,
    AUTONOMOUS_FIND_CUBE = 6,
    STUCK = 7,
    AUTONOMOUS_GO_TO_POINT = 8,
    AUTONOMOUS_GO_TO_POINT_AVOID = 9,
    AUTONOMOUS_CUBE_RUN = 10
};

// States: Also we will make a list of string representations of those 
// states 
extern const char *const STATE_STRS[STATE_COUNT];

// States: Keep track of the current state and previous state 
extern RobotState currentState;
extern RobotState previousState;

// Status text returned by the current state's behavior.
extern const char *robotStatus;

// Reserved wiring from Team 12 circuit document; drivers not implemented yet.
constexpr uint8_t BATTERY_SENSE_PIN = 3;
constexpr uint8_t CORRAL_SENSOR_PIN = 18;
