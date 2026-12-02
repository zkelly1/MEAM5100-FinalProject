#include "wifi_info.h"

const char *ssid = "Lab4-ZK";
const char *password = "lab4bench";

IPAddress robotIp(192, 168, 1, 131);
IPAddress subnetMask(255, 255, 255, 0);

/**
 * @brief Start the robot access point and print the control-page address.
 */
void setupWiFi()
{
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(robotIp, robotIp, subnetMask);
    WiFi.softAP(ssid, password);
}
