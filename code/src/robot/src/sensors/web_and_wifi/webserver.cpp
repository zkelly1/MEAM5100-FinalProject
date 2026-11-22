#include "webserver.h"
#include "../../../robot.h"
#include "../tophat/tophat.h"

#include <ArduinoJson.h>
#include <WebServer.h>

static WebServer server(WEB_PORT);
static WebReading pendingCommand;

// Own copies of the latest readings so the HTTP handlers can access them.
struct StateSnapshot {
    PositionReading position;
    StaminaReading stamina;
    BeaconReading beacon;
    MotorReading motor;
};
static StateSnapshot stateSnapshot;

// Function stubs so I can make the structure of this file easier to read 
static void sendState();
static void receiveState();
static void sendJson(int statusCode, const JsonDocument &document);
static void sendError(int statusCode, const char *message);

// Setup: register the GET and POST endpoints, then start the server.
void setupServer()
{
    // Allow the separate desktop webpage to read our JSON responses.
    server.enableCORS(true);

    // The browser checks permission before sending JSON from another origin.
    server.on("/state", HTTP_OPTIONS, []() {
        server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
        server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
        server.send(204);
    });

    // Define the API endpoints with their respective handlers
    server.on("/state", HTTP_GET, sendState);
    server.on("/state", HTTP_POST, receiveState);
    
    // Return an error if the request does not match a registered route.
    server.onNotFound([]() {
        sendError(404, "Unknown API endpoint");
    });


    // Start the HTTP sever
    server.begin();
}

// Main loop: process incoming requests and return any new command.
WebReading readFromController(const PositionReading &position,
                              const StaminaReading &stamina,
                              const BeaconReading &beacon,
                              const MotorReading &motor)
{
    // Const references avoid copying on entry and prevent changing the caller's
    // readings. Assignments below copy them into our persistent snapshot.
    stateSnapshot.position = position;
    stateSnapshot.stamina = stamina;
    stateSnapshot.beacon = beacon;
    stateSnapshot.motor = motor;

    // Update the snapshot before a GET handler can use it.
    
    // Then, handle any GETs or POSTs
    pendingCommand.valid = false;
    server.handleClient();
    return pendingCommand;
}


// GET /state returns the robot state at the time of the request.
static void sendState()
{
    // Per EdStem #194, increment whenever the device RECEIVES data. 
    // count one incoming request per handler call, not TCP ACKs or resends.
    ++received_packets;

    // Copy the global state into local variables for this response.
    const uint8_t currentStateIdx = CURRENT_STATE_IDX;
    const uint8_t lastStateIdx = PREVIOUS_STATE_IDX;
    
    // Milliseconds since the ESP32 started
    const uint32_t timestamp = millis();

    // Initialize the response 
    JsonDocument response;

    // State: current and previous state indices and their names.
    response["state"]["current_state_name"] = "UNKNOWN_STATE";
    if (currentStateIdx < STATE_COUNT) {
        response["state"]["current_state_name"] = STATE_STRS[currentStateIdx];
    }
    response["state"]["current_state_idx"] = currentStateIdx;
    response["state"]["last_state_idx"] = lastStateIdx;
    response["state"]["last_state_name"] = "UNKNOWN_STATE";
    if (lastStateIdx < STATE_COUNT) {
        response["state"]["last_state_name"] = STATE_STRS[lastStateIdx];
    }

    // Beacon readings are always reported; -1 identifies an unrecognized frequency.
    response["beacon"]["raw_25hz"] = stateSnapshot.beacon.raw_25hz;
    response["beacon"]["clamped_25hz"] = stateSnapshot.beacon.clamped_25hz;
    response["beacon"]["raw_662hz"] = stateSnapshot.beacon.raw_662hz;
    response["beacon"]["clamped_662hz"] = stateSnapshot.beacon.clamped_662hz;

    // Motor targets and encoder speed magnitudes from the cached reading.
    response["motor"]["leftRequestedRPM"] = stateSnapshot.motor.leftRequestedRPM;
    response["motor"]["leftEncoderCount"] = stateSnapshot.motor.leftEncoderCount;
    response["motor"]["leftObservedRPM"] = stateSnapshot.motor.leftObservedRPM;
    response["motor"]["rightRequestedRPM"] = stateSnapshot.motor.rightRequestedRPM;
    response["motor"]["rightEncoderCount"] = stateSnapshot.motor.rightEncoderCount;
    response["motor"]["rightObservedRPM"] = stateSnapshot.motor.rightObservedRPM;

    // Top Hat: keep missing readings distinct from an actual zero stamina.
    response["tophat"]["is_mobile"] = ROBOT_IS_MOBILE;
    response["tophat"]["received_packets"] = received_packets;
    response["tophat"]["stamina"] = nullptr;
    if (stateSnapshot.stamina.valid) {
        response["tophat"]["stamina"] = stateSnapshot.stamina.points;
    }

    // Vive: report each receiver's position separately, without a midpoint.
    const PositionReading &position = stateSnapshot.position;
    response["vive"]["vive_front_position_x_y"][0] = nullptr;
    response["vive"]["vive_front_position_x_y"][1] = nullptr;
    if (position.front.valid) {
        response["vive"]["vive_front_position_x_y"][0] = position.front.x;
        response["vive"]["vive_front_position_x_y"][1] = position.front.y;
    }
    response["vive"]["vive_back_position_x_y"][0] = nullptr;
    response["vive"]["vive_back_position_x_y"][1] = nullptr;
    if (position.back.valid) {
        response["vive"]["vive_back_position_x_y"][0] = position.back.x;
        response["vive"]["vive_back_position_x_y"][1] = position.back.y;
    }
    response["vive"]["heading"] = nullptr;
    if (position.both_positions_valid && isfinite(position.heading)) {
        response["vive"]["heading"] = position.heading;
    }

    // Metadata: milliseconds since the ESP32 started.
    response["metadata"]["timestamp"] = timestamp;

    // Sent the JSON to the caller
    sendJson(200, response);
}

// POST /state expects requested_state_idx, timestamp, leftRPM, and rightRPM.
static void receiveState()
{
    // Per EdStem #194, increment whenever the device RECEIVES data:
    // count one incoming request per handler call, not TCP ACKs or resends.
    ++received_packets;

    JsonDocument command;

    // Attempt to deserialize the JSON command we just received 
    const DeserializationError error = deserializeJson(command, server.arg("plain"));
    if (error || !command["requested_state_idx"].is<uint8_t>() ||
        !command["timestamp"].is<uint32_t>()) {
        sendError(400, "Expected requested_state_idx and timestamp integers");
        return;
    }

    // Grab the requested state out of it
    const uint8_t requestedStateIdx = command["requested_state_idx"];
    if (requestedStateIdx >= STATE_COUNT) {
        sendError(400, "Unknown robot state");
        return;
    }

    if (!command["leftRPM"].is<float>() || !command["rightRPM"].is<float>()) {
        sendError(400, "Expected numeric leftRPM and rightRPM");
        return;
    }
    const float leftRPM = command["leftRPM"].as<float>();
    const float rightRPM = command["rightRPM"].as<float>();
    if (!isfinite(leftRPM) || !isfinite(rightRPM)) {
        sendError(400, "Motor RPM values must be finite");
        return;
    }

    // Update the pending command with this information from the controller
    pendingCommand.leftRPM = leftRPM;
    pendingCommand.rightRPM = rightRPM;
    pendingCommand.requestedStateIdx = requestedStateIdx;
    pendingCommand.timestamp = command["timestamp"];
    pendingCommand.valid = true;

    // Send a response back
    JsonDocument response;
    response["ok"] = true;
    sendJson(202, response);
}

static void sendJson(int statusCode, const JsonDocument &document)
{
    String body;
    serializeJson(document, body);
    server.sendHeader("Cache-Control", "no-store");
    server.send(statusCode, "application/json", body);
}

static void sendError(int statusCode, const char *message)
{
    JsonDocument response;
    response["ok"] = false;
    response["error"] = message;
    sendJson(statusCode, response);
}
