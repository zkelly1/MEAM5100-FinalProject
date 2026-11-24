/** @file webserver.h
 * JSON API between the robot and the desktop controller.
 * Requires the ArduinoJson 7 library in addition to the ESP32 board package.
 */
#pragma once

#include <utility>

struct NavigatorReading;

#include "wifi_info.h"
#include "../motor/motor.h"
#include "../whisker/whisker.h"
#include "../vive_detection/vive_detection.h"
#include "../tophat/tophat.h"
#include "../beacon_detection/beacon_detection.h"

struct WebReading {
    bool valid = false;
    // An unused goal keeps its default coordinates; navigation goals are validated on receipt.
    std::pair<int, int> goalPosXY{};
    float leftRPM = 0.0f;
    float rightRPM = 0.0f;
    uint8_t requestedStateIdx = 0;
    uint32_t timestamp = 0;
    float whiskerAngleDegrees = WHISKER_START_ANGLE_DEGREES;
};

// Register the API endpoints and begin listening on WEB_PORT.
void setupServer();

// Give the HTTP server time to process a request, then return any new command.
WebReading communicateWithController(const PositionReading &position,
                              const StaminaReading &stamina,
                              const BeaconReading &beacon,
                              const MotorReading &motor,
                              const WhiskerReading &whisker,
                              const NavigatorReading &navigator);
