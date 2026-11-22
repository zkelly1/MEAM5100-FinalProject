/** @file web_and_wifi.ino
 * Standalone access point and JSON API test.
 */
#include "../../src/robot/src/sensors/web_and_wifi/wifi_info.h"
#include "../../src/robot/src/sensors/web_and_wifi/webserver.h"

void setup()
{
    // Begin communicating with the serial device.
    Serial.begin(115200);
    // Start the network and print the address to open in the browser.
    setupWiFi();
    setupServer();
}

void loop()
{
    // Handle JSON requests; sensor telemetry stays at its default invalid values.
    // This sketch receives commands without operating any hardware.
    const PositionReading position{};
    const StaminaReading stamina{};
    const BeaconReading beacon{};
    const MotorReading motor{};
    const WhiskerReading whisker{};
    (void)readFromController(position, stamina, beacon, motor, whisker);
}
