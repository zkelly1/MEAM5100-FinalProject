#include "webserver.h"
#include "../../robot.h"

#include <ArduinoJson.h>
#include <WebServer.h>

static WebServer server(WEB_PORT);
static WebReading pendingCommand;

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
WebReading readFromController()
{
    
    pendingCommand.valid = false;
    server.handleClient();
    return pendingCommand;
}


// GET /state returns the robot state at the time of the request.
static void sendState()
{
    // Copy the global state into local variables for this response.
    const uint8_t currentStateIdx = CURRENT_STATE_IDX;
    const uint8_t lastStateIdx = PREVIOUS_STATE_IDX;
    
    // Milliseconds since the ESP32 started
    const uint32_t timestamp = millis();

    // Initialize the response and all of the information with it
    JsonDocument response;
    response["current_state_name"] = "UNKNOWN_STATE";
    if (currentStateIdx < STATE_COUNT) {
        response["current_state_name"] = STATE_STRS[currentStateIdx];
    }
    response["current_state_idx"] = currentStateIdx;
    response["last_state_idx"] = lastStateIdx;
    response["last_state_name"] = "UNKNOWN_STATE";
    if (lastStateIdx < STATE_COUNT) {
        response["last_state_name"] = STATE_STRS[lastStateIdx];
    }
    response["timestamp"] = timestamp;
    
    
    // Sent the JSON to the caller
    sendJson(200, response);
}

// POST /state expects {"requested_state_idx": 0, "timestamp": 12345}.
static void receiveState()
{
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

    // Update the pending command with this information from the controller
    pendingCommand.requestedStateIdx = requestedStateIdx;
    pendingCommand.timestamp = command["timestamp"];
    pendingCommand.valid = true;

    // Send a response back (TCP)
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
