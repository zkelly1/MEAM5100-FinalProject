/** @file wifi_info.h
 * Robot access point and control-page address.
 */
#pragma once

#include <WiFi.h>

// Values are defined once in wifi_info.cpp, using the Lab 4 network settings.
extern const char *ssid;
extern const char *password;
extern IPAddress robotIP;
extern IPAddress subnetMask;

// I use port 8080 since ports 0-1023 are used for well-known services.
constexpr int WEB_PORT = 8080;

void setupWiFi();
