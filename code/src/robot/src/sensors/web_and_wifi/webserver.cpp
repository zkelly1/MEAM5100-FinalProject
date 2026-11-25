#include "webserver.h"
#include "../../../robot.h"
#include "../../states/autonomous_navigate.h"
#include "../tophat/tophat.h"
#include "../vive_detection/vive_detection.h"

#include <ArduinoJson.h>
#include <WebServer.h>

static WebServer server(WEB_PORT);
static WebReading nextCommand;

// Own copies of the latest readings so the HTTP handlers can access them.
struct StateSnapshot {
    PositionReading position;
    StaminaReading stamina;
    BeaconReading beacon;
    MotorReading motor;
    WhiskerReading whisker;
    NavigatorReading navigator;
};
static StateSnapshot stateSnapshot;

// Function stubs so I can make the structure of this file easier to read 
static void sendState();
static void receiveState();
static void sendJson(int statusCode, const JsonDocument &document);
static void sendError(int statusCode, const char *message);
static bool readViveEndpoint(JsonVariantConst value, std::pair<int, int> &point);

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

WebReading communicateWithController(const PositionReading &position,
                              const StaminaReading &stamina,
                              const BeaconReading &beacon,
                              const MotorReading &motor,
                              const WhiskerReading &whisker,
                              const NavigatorReading &navigator)
{
    // Copy the current state to the snapshot so we can return it 
    // if the user sends a GET
    stateSnapshot.position = position;
    stateSnapshot.stamina = stamina;
    stateSnapshot.beacon = beacon;
    stateSnapshot.motor = motor;
    stateSnapshot.whisker = whisker;
    stateSnapshot.navigator = navigator;

    // Update the snapshot before a GET handler can use it.
    
    // Then, handle any GETs or POSTs
    nextCommand.valid = false;
    server.handleClient();
    return nextCommand;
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

    // Whisker: only send the last command if the reading is valid.
    response["whisker"]["requestedAngleDegrees"] = nullptr;
    response["whisker"]["pulseWidthUs"] = nullptr;
    response["whisker"]["last_update_ms"] = nullptr;
    if (stateSnapshot.whisker.valid) {
        response["whisker"]["requestedAngleDegrees"] = stateSnapshot.whisker.requestedAngleDegrees;
        response["whisker"]["pulseWidthUs"] = stateSnapshot.whisker.pulseWidthUs;
        response["whisker"]["last_update_ms"] = stateSnapshot.whisker.last_update_ms;
    }

    // Top Hat: keep missing readings distinct from an actual zero stamina.
    response["tophat"]["is_mobile"] = nullptr;
    response["tophat"]["received_packets"] = received_packets;
    response["tophat"]["stamina"] = nullptr;
    if (stateSnapshot.stamina.valid) {
        response["tophat"]["stamina"] = stateSnapshot.stamina.points;
        response["tophat"]["is_mobile"] = stateSnapshot.stamina.points != 0;
    }

    // Vive: report each receiver's position separately, without a midpoint.
    response["vive"]["vive_front_position_x_y"][0] = nullptr;
    response["vive"]["vive_front_position_x_y"][1] = nullptr;
    if (stateSnapshot.position.front.valid) {
        response["vive"]["vive_front_position_x_y"][0] = stateSnapshot.position.front.x;
        response["vive"]["vive_front_position_x_y"][1] = stateSnapshot.position.front.y;
    }
    response["vive"]["vive_back_position_x_y"][0] = nullptr;
    response["vive"]["vive_back_position_x_y"][1] = nullptr;
    if (stateSnapshot.position.back.valid) {
        response["vive"]["vive_back_position_x_y"][0] = stateSnapshot.position.back.x;
        response["vive"]["vive_back_position_x_y"][1] = stateSnapshot.position.back.y;
    }
    response["vive"]["heading"] = nullptr;
    if (stateSnapshot.position.both_positions_valid && isfinite(stateSnapshot.position.heading)) {
        response["vive"]["heading"] = stateSnapshot.position.heading;
    }

    // Navigator: mode, planned cell IDs, and raw/grid coordinates for this search.
    response["navigator"]["mode_idx"] = static_cast<uint8_t>(stateSnapshot.navigator.mode);
    response["navigator"]["mode_name"] = stateSnapshot.navigator.modeName;
    JsonArray navigatorPath = response["navigator"]["path"].to<JsonArray>();
    for (const int id : stateSnapshot.navigator.path) {
        navigatorPath.add(id);
    }
    response["navigator"]["startPosXY"][0] = stateSnapshot.navigator.startPosXY.first;
    response["navigator"]["startPosXY"][1] = stateSnapshot.navigator.startPosXY.second;
    response["navigator"]["startCellXY"][0] = stateSnapshot.navigator.startCellXY.first;
    response["navigator"]["startCellXY"][1] = stateSnapshot.navigator.startCellXY.second;
    response["navigator"]["goalPosXY"][0] = stateSnapshot.navigator.goalPosXY.first;
    response["navigator"]["goalPosXY"][1] = stateSnapshot.navigator.goalPosXY.second;
    response["navigator"]["goalCellXY"][0] = stateSnapshot.navigator.goalCellXY.first;
    response["navigator"]["goalCellXY"][1] = stateSnapshot.navigator.goalCellXY.second;

    // Metadata: milliseconds since the ESP32 started.
    response["metadata"]["timestamp"] = timestamp;

    // Sent the JSON to the caller
    sendJson(200, response);
}

// POST /state groups commands under state, motor, whisker, vive, and metadata.
static void receiveState()
{
    // Per EdStem #194, increment whenever the device RECEIVES data:
    // count one incoming request per handler call, not TCP ACKs or resends.
    ++received_packets;

    // First, let's read the JSON command we just received.
    JsonDocument command;
    const DeserializationError error = deserializeJson(command, server.arg("plain"));

    // If we could not read the JSON, there is nothing to process.
    if (error) {
        sendError(400, "Invalid JSON command");
        return;
    }


    // isUnbound() means a key is missing, which is different from an explicit null.
    // Check the object and required keys before checking their values.

    // State: require a known state index.
    if (command["state"].isUnbound()) {
        sendError(400, "Missing required key: state");
        return;
    }
    if (!command["state"].is<JsonObject>()) {
        sendError(400, "state must be a JSON object");
        return;
    }
    if (command["state"]["requested_state_idx"].isUnbound()) {
        sendError(400, "Missing required key: state.requested_state_idx");
        return;
    }

    if (!command["state"]["requested_state_idx"].is<uint8_t>()) {
        sendError(400, "Expected state.requested_state_idx integer");
        return;
    }

    // Then, check that the requested state is one we actually have.
    const uint8_t requestedStateIdx = command["state"]["requested_state_idx"];
    if (requestedStateIdx >= STATE_COUNT) {
        sendError(400, "Unknown robot state");
        return;
    }


    // Motor: both requested wheel speeds must be finite numbers.
    if (command["motor"].isUnbound()) {
        sendError(400, "Missing required key: motor");
        return;
    }
    if (!command["motor"].is<JsonObject>()) {
        sendError(400, "motor must be a JSON object");
        return;
    }
    if (command["motor"]["leftRPM"].isUnbound()) {
        sendError(400, "Missing required key: motor.leftRPM");
        return;
    }
    if (command["motor"]["rightRPM"].isUnbound()) {
        sendError(400, "Missing required key: motor.rightRPM");
        return;
    }

    if (!command["motor"]["leftRPM"].is<float>() || !command["motor"]["rightRPM"].is<float>()) {
        sendError(400, "Expected numeric motor.leftRPM and motor.rightRPM");
        return;
    }

    // Grab the speeds and check that neither is infinite or NaN.
    const float leftRPM = command["motor"]["leftRPM"].as<float>();
    const float rightRPM = command["motor"]["rightRPM"].as<float>();
    if (!isfinite(leftRPM) || !isfinite(rightRPM)) {
        sendError(400, "Motor RPM values must be finite");
        return;
    }


    // Whisker: require an angle within the servo range.
    if (command["whisker"].isUnbound()) {
        sendError(400, "Missing required key: whisker");
        return;
    }
    if (!command["whisker"].is<JsonObject>()) {
        sendError(400, "whisker must be a JSON object");
        return;
    }
    if (command["whisker"]["angleDegrees"].isUnbound()) {
        sendError(400, "Missing required key: whisker.angleDegrees");
        return;
    }

    // Null and strings are not valid angles.
    if (!command["whisker"]["angleDegrees"].is<float>()) {
        sendError(400, "Expected numeric whisker.angleDegrees");
        return;
    }

    // Let's check that the angle is finite and within our servo's range.
    const float whiskerAngleDegrees = command["whisker"]["angleDegrees"].as<float>();
    if (!isfinite(whiskerAngleDegrees)
        || whiskerAngleDegrees < WHISKER_MIN_ANGLE_DEGREES
        || whiskerAngleDegrees > WHISKER_MAX_ANGLE_DEGREES) {
        sendError(400, "Whisker angle must be finite and within the configured range");
        return;
    }


    // Vive: require the goal key, even when its value is null.
    if (command["vive"].isUnbound()) {
        sendError(400, "Missing required key: vive");
        return;
    }
    if (!command["vive"].is<JsonObject>()) {
        sendError(400, "vive must be a JSON object");
        return;
    }
    if (command["vive"]["goal"].isUnbound()) {
        sendError(400, "Missing required key: vive.goal");
        return;
    }

    // A null goal is allowed in other states, but not during navigation.
    const bool hasGoal = !command["vive"]["goal"].isNull();
    if (requestedStateIdx == STATE_AUTONOMOUS_NAVIGATE && !hasGoal) {
        sendError(400, "vive.goal cannot be null for autonomous navigation");
        return;
    }

    // Read the supplied goal into its coordinate pair.
    std::pair<int, int> goalPosXY{};
    if (hasGoal && !readViveEndpoint(command["vive"]["goal"], goalPosXY)) {
        sendError(400, "vive.goal must be [x, y]: exactly two integers within the configured Vive bounds");
        return;
    }


    // Metadata: timestamp is milliseconds since the controller started.
    if (command["metadata"].isUnbound()) {
        sendError(400, "Missing required key: metadata");
        return;
    }
    if (!command["metadata"].is<JsonObject>()) {
        sendError(400, "metadata must be a JSON object");
        return;
    }
    if (command["metadata"]["timestamp"].isUnbound()) {
        sendError(400, "Missing required key: metadata.timestamp");
        return;
    }

    if (!command["metadata"]["timestamp"].is<uint32_t>()) {
        sendError(400, "Expected metadata.timestamp integer");
        return;
    }

    // If everything checks out, update the next command.
    // We wait until here so a bad request cannot partially change it.
    nextCommand.leftRPM = leftRPM;
    nextCommand.rightRPM = rightRPM;
    nextCommand.requestedStateIdx = requestedStateIdx;
    nextCommand.timestamp = command["metadata"]["timestamp"];
    nextCommand.goalPosXY = goalPosXY;
    nextCommand.whiskerAngleDegrees = whiskerAngleDegrees;
    nextCommand.valid = true;


    // Send a response back so the controller knows we accepted the command.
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

// Read a raw Vive endpoint. Leave the output pair unchanged if validation fails.
static bool readViveEndpoint(JsonVariantConst value, std::pair<int, int> &point)
{
    // The endpoint must be an array with exactly two coordinates.
    if (!value.is<JsonArrayConst>()) {
        return false;
    }
    
    const JsonArrayConst coordinates = value.as<JsonArrayConst>();
    if (coordinates.size() != 2) {
        return false;
    }

    // Reject null, strings, and fractional coordinates before converting to int.
    if (!coordinates[0].is<int>() || !coordinates[1].is<int>()) {
        return false;
    }
    const int x = coordinates[0].as<int>();
    const int y = coordinates[1].as<int>();

    // Both coordinates must be within the same bounds used by the Vive readings.
    if (x < VIVE_MIN_COORD || x > VIVE_MAX_COORD ||
        y < VIVE_MIN_COORD || y > VIVE_MAX_COORD) {
        return false;
    }

    // Only populate the pair once both coordinates have passed every check.
    point = {x, y};
    return true;
}
