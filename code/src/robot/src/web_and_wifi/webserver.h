/** @file webserver.h
 * JSON API between the robot and the desktop controller.
 * Requires the ArduinoJson 7 library in addition to the ESP32 board package.
 */
#pragma once

#include "wifi_info.h"
#include "../motor/motor.h"
#include "../vive_detection/vive_detection.h"
#include "../tophat/tophat.h"
#include "../beacon_detection/beacon_detection.h"

struct WebReading {
    bool valid = false;
    float leftRPM = 0.0f;
    float rightRPM = 0.0f;
    uint8_t requestedStateIdx = 0;
    // Controller-provided timestamp in milliseconds; not the ESP32 clock.
    uint32_t timestamp = 0;
};

// Register the API endpoints and begin listening on WEB_PORT.
void setupServer();

// Give the HTTP server time to process a request, then return any new command.
WebReading readFromController(const PositionReading &position,
                              const StaminaReading &stamina,
                              const BeaconReading &beacon,
                              const MotorReading &motor);
