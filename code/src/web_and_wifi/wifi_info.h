/** @file wifi_info.h
 * Robot access point and control-page address.
 */

#pragma once

#include <WiFi.h>

const char *ssid = "Lab4-ZK";
const char *password = "lab4bench";

IPAddress robotIP(192, 168, 1, 131);
IPAddress subnetMask(255, 255, 255, 0);

// I use port 8080 since ports 0-1023 are used for well-known services.
const int WEB_PORT = 8080;

/**
 * @brief Start the robot access point and print the control-page address.
 */
void startWiFi()
{
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(robotIP, robotIP, subnetMask);
    WiFi.softAP(ssid, password);
    Serial.printf("Made WiFi network \"%s\"\n", ssid);
    Serial.printf("Open http://%s:%d\n", WiFi.softAPIP().toString().c_str(), WEB_PORT);
}
