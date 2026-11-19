/** @file web_and_wifi.ino
 * Standalone access point and control-page starter copied from Lab 4.
 */
#include "../../src/web_and_wifi/wifi_info.h"
#include "../../src/web_and_wifi/webpage.h"

void setup()
{
    // Begin communicating with the serial device.
    Serial.begin(115200);
    // Start the network and print the address to open in the browser.
    startWiFi();
    server.begin();
}

void loop()
{
    // Serve the visual demo; no motors or sensors are initialized by this sketch.
    handleWebRequest();
}
