// Compile the shared implementation into this standalone Arduino test sketch.
// The production robot sketch compiles these files directly from its src folder.
#include "../../src/robot/src/web_and_wifi/wifi_info.cpp"
#include "../../src/robot/src/web_and_wifi/webserver.cpp"

// Supply the global state variables used by the telemetry endpoint.
#include "../../src/robot/robot.cpp"
