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
    ArmsReading arms;
    NavigatorReading navigator;
    DistanceReading distance;
};
static StateSnapshot stateSnapshot;

// Function stubs so I can make the structure of this file easier to read 
static void sendState();
static void receiveState();
static void sendJson(int statusCode, const JsonDocument &document);
static void sendError(int statusCode, const char *message);
static bool validViveEndpoint(JsonVariantConst value);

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
                              const ArmsReading &arms,
                              const NavigatorReading &navigator,
                              const DistanceReading &distance)
{
    // Copy the current state to the snapshot so we can return it 
    // if the user sends a GET
    stateSnapshot.position = position;
    stateSnapshot.stamina = stamina;
    stateSnapshot.beacon = beacon;
    stateSnapshot.motor = motor;
    stateSnapshot.arms = arms;
    stateSnapshot.navigator = navigator;
    stateSnapshot.distance = distance;

    // Update the snapshot before a GET handler can use it.
    
    // Then, handle any GETs or POSTs
    nextCommand.valid = false;
    server.handleClient();
    return std::move(nextCommand);
}


// GET /state returns the robot state at the time of the request.
static void sendState()
{
    // Per EdStem #194, increment whenever the device RECEIVES data. 
    // count one incoming request per handler call, not TCP ACKs or resends.
    ++receivedPackets;

    // Copy the global state into local variables for this response.
    const uint8_t currentStateIdx = static_cast<uint8_t>(currentState);
    const uint8_t previousStateIdx = static_cast<uint8_t>(previousState);
    
    // Milliseconds since the ESP32 started
    const uint32_t timestampMs = millis();

    // Initialize the response 
    JsonDocument response;

    // State: current and previous state indices and their names,
    //        as well as a more detailed substate / status of that state
    response["state"]["current_state_name"] = "UNKNOWN_STATE";
    if (currentStateIdx < STATE_COUNT) {
        response["state"]["current_state_name"] = STATE_STRS[currentStateIdx];
    }
    response["state"]["current_state_idx"] = currentStateIdx;
    response["state"]["previous_state_idx"] = previousStateIdx;
    response["state"]["previous_state_name"] = "UNKNOWN_STATE";
    if (previousStateIdx < STATE_COUNT) {
        response["state"]["previous_state_name"] = STATE_STRS[previousStateIdx];
    }
    response["state"]["status"] = robotStatus;

    // Beacon readings are always reported; -1 identifies an unrecognized frequency.
    response["beacon"]["raw_25hz"] = stateSnapshot.beacon.raw25Hz;
    response["beacon"]["clamped_25hz"] = stateSnapshot.beacon.clamped25Hz;
    response["beacon"]["raw_662hz"] = stateSnapshot.beacon.raw662Hz;
    response["beacon"]["clamped_662hz"] = stateSnapshot.beacon.clamped662Hz;

    // Motor targets and encoder speed magnitudes from the cached reading.
    response["motor"]["leftRequestedRPM"] = stateSnapshot.motor.leftRequestedRpm;
    response["motor"]["leftEncoderCount"] = stateSnapshot.motor.leftEncoderCount;
    response["motor"]["leftObservedRPM"] = stateSnapshot.motor.leftObservedRpm;
    response["motor"]["rightRequestedRPM"] = stateSnapshot.motor.rightRequestedRpm;
    response["motor"]["rightEncoderCount"] = stateSnapshot.motor.rightEncoderCount;
    response["motor"]["rightObservedRPM"] = stateSnapshot.motor.rightObservedRpm;

    // Arms: only send the last command if the reading is valid.
    // The current website controls the swing arm; scoop control can be added separately.
    response["arms"]["swing"]["requestedAngleDegrees"] = nullptr;
    response["arms"]["swing"]["pulseWidthUs"] = nullptr;
    response["arms"]["swing"]["last_update_ms"] = nullptr;
    if (stateSnapshot.arms.swing.valid) {
        response["arms"]["swing"]["requestedAngleDegrees"] = stateSnapshot.arms.swing.requestedAngleDegrees;
        response["arms"]["swing"]["pulseWidthUs"] = stateSnapshot.arms.swing.pulseWidthUs;
        response["arms"]["swing"]["last_update_ms"] = stateSnapshot.arms.swing.lastUpdateMs;
    }
    response["arms"]["scoop"]["requestedAngleDegrees"] = nullptr;
    response["arms"]["scoop"]["pulseWidthUs"] = nullptr;
    response["arms"]["scoop"]["last_update_ms"] = nullptr;
    if (stateSnapshot.arms.scoop.valid) {
        response["arms"]["scoop"]["requestedAngleDegrees"] = stateSnapshot.arms.scoop.requestedAngleDegrees;
        response["arms"]["scoop"]["pulseWidthUs"] = stateSnapshot.arms.scoop.pulseWidthUs;
        response["arms"]["scoop"]["last_update_ms"] = stateSnapshot.arms.scoop.lastUpdateMs;
    }

    // Top Hat: keep missing readings distinct from an actual zero stamina.
    response["tophat"]["is_mobile"] = nullptr;
    response["tophat"]["received_packets"] = receivedPackets;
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
    if (stateSnapshot.position.allReadingsValid && isfinite(stateSnapshot.position.heading)) {
        response["vive"]["heading"] = stateSnapshot.position.heading;
    }

    // Report the distance sensors in millimeters; unavailable returns null.
    response["distance"]["front_bottom"] = nullptr;
    if (stateSnapshot.distance.frontBottom.valid &&
        stateSnapshot.distance.frontBottom.status == TimeOfFlightStatus::WALL_DETECTED) {
        response["distance"]["front_bottom"] = stateSnapshot.distance.frontBottom.distanceMm;
    }
    response["distance"]["front_top"] = nullptr;
    if (stateSnapshot.distance.frontTop.valid &&
        stateSnapshot.distance.frontTop.status == TimeOfFlightStatus::WALL_DETECTED) {
        response["distance"]["front_top"] = stateSnapshot.distance.frontTop.distanceMm;
    }
    response["distance"]["front_right"] = nullptr;
    if (stateSnapshot.distance.right.valid &&
        stateSnapshot.distance.right.status == TimeOfFlightStatus::WALL_DETECTED) {
        response["distance"]["front_right"] = stateSnapshot.distance.right.distanceMm;
    }
    response["distance"]["left"] = nullptr;
    if (stateSnapshot.distance.left.valid &&
        stateSnapshot.distance.left.status == TimeOfFlightStatus::WALL_DETECTED) {
        response["distance"]["left"] = stateSnapshot.distance.left.distanceMm;
    }
    response["distance"]["cube_bay"] = nullptr;
    if (stateSnapshot.distance.cubeBay.valid &&
        stateSnapshot.distance.cubeBay.status == TimeOfFlightStatus::WALL_DETECTED) {
        response["distance"]["cube_bay"] = stateSnapshot.distance.cubeBay.distanceMm;
    }
    response["distance"]["back_right"] = nullptr;
    // Navigator: mode, planned cell IDs, and raw/grid coordinates for this search.
    response["navigator"]["mode_idx"] = static_cast<uint8_t>(stateSnapshot.navigator.mode);
    response["navigator"]["mode_name"] = stateSnapshot.navigator.modeName;
    JsonArray navigatorPath = response["navigator"]["path"].to<JsonArray>();
    for (const int id : stateSnapshot.navigator.path) {
        navigatorPath.add(id);
    }
    response["navigator"]["startPosXY"][0] = stateSnapshot.navigator.startPosXy.first;
    response["navigator"]["startPosXY"][1] = stateSnapshot.navigator.startPosXy.second;
    response["navigator"]["startCellXY"][0] = stateSnapshot.navigator.startCellXy.first;
    response["navigator"]["startCellXY"][1] = stateSnapshot.navigator.startCellXy.second;
    response["navigator"]["goalPosXY"][0] = stateSnapshot.navigator.goalPosXy.first;
    response["navigator"]["goalPosXY"][1] = stateSnapshot.navigator.goalPosXy.second;
    response["navigator"]["goalCellXY"][0] = stateSnapshot.navigator.goalCellXy.first;
    response["navigator"]["goalCellXY"][1] = stateSnapshot.navigator.goalCellXy.second;

    // Expose the angles that actually chose the wheel commands for diagnosis.
    response["navigator"]["chassisHeadingDegrees"] = nullptr;
    response["navigator"]["targetHeadingDegrees"] = nullptr;
    response["navigator"]["headingErrorDegrees"] = nullptr;
    if (isfinite(stateSnapshot.navigator.chassisHeadingDegrees))
        response["navigator"]["chassisHeadingDegrees"] = stateSnapshot.navigator.chassisHeadingDegrees;
    if (isfinite(stateSnapshot.navigator.targetHeadingDegrees))
        response["navigator"]["targetHeadingDegrees"] = stateSnapshot.navigator.targetHeadingDegrees;
    if (isfinite(stateSnapshot.navigator.headingErrorDegrees))
        response["navigator"]["headingErrorDegrees"] = stateSnapshot.navigator.headingErrorDegrees;

    // Metadata: milliseconds since the ESP32 started.
    response["metadata"]["timestamp"] = timestampMs;

    // Sent the JSON to the caller
    sendJson(200, response);
}

// POST /state groups commands under state, motor, arms, and metadata.
static void receiveState()
{
    // Per EdStem #194, increment whenever the device RECEIVES data:
    // count one incoming request per handler call, not TCP ACKs or resends.
    ++receivedPackets;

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


    const JsonVariantConst args = command["state"]["args"];
    if (!args.is<JsonObjectConst>()) {
        sendError(400, "state.args must be a JSON object");
        return;
    }
    if (requestedStateIdx == static_cast<uint8_t>(RobotState::AUTONOMOUS_GOAL) ||
        requestedStateIdx == static_cast<uint8_t>(RobotState::AUTONOMOUS_NAVIGATE)) {
        const JsonVariantConst method = args["method"];
        if (!method.isUnbound() && method != "naive" && method != "a*") {
            sendError(400, "state.args.method must be naive or a*");
            return;
        }
    }
    if (requestedStateIdx == static_cast<uint8_t>(RobotState::AUTONOMOUS_TURN_TO_BEACON)) {
        const JsonVariantConst useViveData = args["useViveData"];
        if (!useViveData.isUnbound() && !useViveData.is<bool>()) {
            sendError(400, "state.args.useViveData must be a boolean");
            return;
        }
    }
    const JsonVariantConst goal = args["goal"];
    const bool navigating = requestedStateIdx == static_cast<uint8_t>(RobotState::AUTONOMOUS_NAVIGATE);
    if (navigating || goal.is<JsonArrayConst>()) {
        if (!validViveEndpoint(goal)) {
            sendError(400, "state.args.goal must be a pair of integers within the Vive bounds");
            return;
        }
    } else if (!goal.isUnbound() && !goal.is<const char *>()) {
        sendError(400, "state.args.goal must be a string or a coordinate pair");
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
    const float leftRpm = command["motor"]["leftRPM"].as<float>();
    const float rightRpm = command["motor"]["rightRPM"].as<float>();
    if (!isfinite(leftRpm) || !isfinite(rightRpm)) {
        sendError(400, "Motor RPM values must be finite");
        return;
    }


    // Arms: require an angle within the servo range.
    if (command["arms"].isUnbound()) {
        sendError(400, "Missing required key: arms");
        return;
    }
    if (!command["arms"].is<JsonObject>()) {
        sendError(400, "arms must be a JSON object");
        return;
    }
    ArmsInput armsInput{};
    for (uint8_t i = 0; i < 2; ++i) {
        const bool swing = i == 0;
        const char *name = swing ? "swing" : "scoop";
        JsonVariantConst arm = command["arms"][name];
        if (!arm.is<JsonObjectConst>()) {
            sendError(400, "arms.swing and arms.scoop must be JSON objects");
            return;
        }

        // An empty arm object means hold its current command.
        // State changes and driving should not move an untouched servo.
        if (arm["angleDegrees"].isUnbound()) continue;

        // Null and strings are not valid angles.
        if (!arm["angleDegrees"].is<float>()) {
            sendError(400, "Expected numeric angleDegrees inside each arm command");
            return;
        }

        // Let's check that the angle is finite and within our servo's range.
        const float angleDegrees = arm["angleDegrees"].as<float>();
        const float minAngle = swing ? SWING_MIN_ANGLE_DEGREES : SCOOP_MIN_ANGLE_DEGREES;
        const float maxAngle = swing ? SWING_MAX_ANGLE_DEGREES : SCOOP_MAX_ANGLE_DEGREES;
        if (!isfinite(angleDegrees) || angleDegrees < minAngle || angleDegrees > maxAngle) {
            sendError(400, "Arms angle must be finite and within the configured range");
            return;
        }
        ArmInput &input = swing ? armsInput.swing : armsInput.scoop;
        input.angleDegrees = angleDegrees;
        input.valid = true;
    }


    // If everything checks out, update the next command.
    // We wait until here so a bad request cannot partially change it.
    JsonDocument stateArgs;
    if (!stateArgs.set(args)) {
        sendError(503, "Insufficient memory for state.args");
        return;
    }
    nextCommand.args = std::move(stateArgs);
    nextCommand.leftRpm = leftRpm;
    nextCommand.rightRpm = rightRpm;
    nextCommand.requestedStateIdx = static_cast<RobotState>(requestedStateIdx);
    nextCommand.timestampMs = command["metadata"]["timestamp"];
    nextCommand.arms = armsInput;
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

// Validate a raw Vive coordinate pair.
static bool validViveEndpoint(JsonVariantConst value)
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
    return x >= VIVE_MIN_COORD && x <= VIVE_MAX_COORD &&
           y >= VIVE_MIN_COORD && y <= VIVE_MAX_COORD;
}
