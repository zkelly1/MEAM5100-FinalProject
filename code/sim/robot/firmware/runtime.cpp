#include <Arduino.h>
#include <ArduinoJson.h>
#include <WebServer.h>
#include <chrono>
#include <cstdio>
#include "robot.h"
#include "src/sensors/web_and_wifi/webserver.h"
#include "src/states/autonomous_navigate.h"

void setup();
void loop();
static uint32_t now_ms = 0;
static auto step_started = std::chrono::steady_clock::now();
static uint32_t pwm[256]{};
static void (*interrupts[256])(){};
static uint32_t previous_edges[2]{};
static PositionReading position;
static DistanceReading distance;
static StaminaReading stamina;
static BeaconReading beacon;
uint8_t receivedPackets = 0;
SimulatorSerial Serial;
void SimulatorSerial::println(const char* text) { std::fprintf(stderr, "%s\n", text); }
uint32_t millis() { return now_ms; }
uint32_t micros() {
    // Host CPU elapsed time bounds A* work within each simulation tick.
    return now_ms * 1000 + static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - step_started).count());
}
void pinMode(int, int) {}
void digitalWrite(int pin, int value) { pwm[pin] = value; }
void attachInterrupt(int pin, void (*callback)(), int) { interrupts[pin] = callback; }
bool ledcAttachChannel(uint8_t, uint32_t, uint8_t, uint8_t) { return true; }
bool ledcWrite(uint8_t pin, uint32_t duty) { pwm[pin] = duty; return true; }
void setupWiFi() {}
void setupVive() {}
void setupDistance() {}
void setupTophat() {}
void setupBeacon() {}
PositionReading readPosition() { return position; }
DistanceReading readDistance() { return distance; }
StaminaReading readStamina() { return stamina; }
BeaconReading readBeaconFrequency() { return beacon; }

extern "C" void firmware_setup() { setup(); }
extern "C" const char* firmware_step(const char* input, const char* method, const char* body) {
    static std::string result;
    JsonDocument data;
    if (deserializeJson(data, input)) return "{\"error\":\"Invalid simulator input\"}";
    now_ms = data["time_ms"].as<uint32_t>();
    step_started = std::chrono::steady_clock::now();
    auto fill_vive = [&](ViveReading& reading, const char* name) {
        auto point = data["vive"][name];
        const bool accepted = point.is<JsonArray>() && point.size() == 2 &&
            point[0].is<int>() && point[1].is<int>() &&
            point[0].as<int>() >= VIVE_MIN_COORD && point[0].as<int>() <= VIVE_MAX_COORD &&
            point[1].as<int>() >= VIVE_MIN_COORD && point[1].as<int>() <= VIVE_MAX_COORD;
        if (accepted) {
            reading.valid = true;
            reading.x = point[0];
            reading.y = point[1];
            reading.lastUpdateMs = now_ms;
        }
        if (now_ms - reading.lastUpdateMs >= VIVE_READING_TIMEOUT) {
            reading.valid = false;
            reading.x = 0;
            reading.y = 0;
        }
        return accepted;
    };
    const bool frontAccepted = fill_vive(position.front, "front");
    const bool backAccepted = fill_vive(position.back, "back");
    position.allReadingsValid = position.front.valid && position.back.valid;
    // Simulator receivers arrive together; allow tests to model a rejected poll.
    position.readingsSynced = frontAccepted && backAccepted && position.allReadingsValid &&
        (data["vive"]["readings_synced"] | true);
    position.heading = position.allReadingsValid && data["vive"]["heading"].is<float>()
        ? data["vive"]["heading"].as<float>() : NAN;
    position.lastUpdateMs = now_ms;
    auto fill_distance = [&](TimeOfFlightReading& reading, const char* name) {
        const auto sample = data["distance"][name];
        const bool detected = sample.is<uint16_t>();
        const bool noWall = sample.is<JsonObject>() &&
                            sample["status"].is<const char*>() &&
                            std::string(sample["status"].as<const char*>()) == "NoWallDetected";
        reading.valid = detected || noWall;
        reading.distanceMm = detected ? sample.as<uint16_t>() : 0;
        reading.status = detected ? TimeOfFlightStatus::WALL_DETECTED
                                 : TimeOfFlightStatus::NO_WALL_DETECTED;
        reading.lastUpdateMs = now_ms;
    };
    fill_distance(distance.frontBottom, "front_bottom");
    fill_distance(distance.frontTop, "front_top");
    fill_distance(distance.right, "front_right");
    fill_distance(distance.left, "left");
    fill_distance(distance.cubeBay, "cube_bay");
    distance.allReadingsValid = distance.frontBottom.valid && distance.frontTop.valid &&
                                distance.right.valid && distance.left.valid && distance.cubeBay.valid;
    distance.lastUpdateMs = now_ms;
    stamina.valid = data["stamina"].is<uint8_t>();
    stamina.points = data["stamina"] | 0;
    beacon.valid = data["beacon"].is<JsonObject>();
    beacon.raw25Hz = data["beacon"]["raw_25hz"] | 0.f;
    beacon.clamped25Hz = data["beacon"]["clamped_25hz"] | -1.f;
    beacon.raw662Hz = data["beacon"]["raw_662hz"] | 0.f;
    beacon.clamped662Hz = data["beacon"]["clamped_662hz"] | -1.f;
    beacon.lastUpdateMs = now_ms;
    const int pins[] = {LEFT_ENCODER_PIN, RIGHT_ENCODER_PIN};
    for (int i = 0; i < 2; ++i) {
        const uint32_t edges = data["encoder_counts"][i] | previous_edges[i];
        // Encoder callbacks are exactly those registered by motor.cpp.
        for (uint32_t n = previous_edges[i]; n < edges; ++n) interrupts[pins[i]]();
        previous_edges[i] = edges;
    }
    sim_http::status = 0;
    sim_http::response.clear();
    sim_http::pending = method && *method;
    sim_http::method = method && String(method) == "POST" ? HTTP_POST : HTTP_GET;
    sim_http::request = body ? body : "";
    loop();
    JsonDocument out;
    out["http_status"] = sim_http::status;
    out["http_body"] = sim_http::response;
    out["left_duty"] = (static_cast<double>(pwm[LEFT_MOTOR_A]) - pwm[LEFT_MOTOR_B]) / LEDC_RESOLUTION;
    out["right_duty"] = (static_cast<double>(pwm[RIGHT_MOTOR_A]) - pwm[RIGHT_MOTOR_B]) / LEDC_RESOLUTION;
    out["left_brake"] = pwm[LEFT_MOTOR_A] == MOTOR_BRAKE && pwm[LEFT_MOTOR_B] == MOTOR_BRAKE;
    out["right_brake"] = pwm[RIGHT_MOTOR_A] == MOTOR_BRAKE && pwm[RIGHT_MOTOR_B] == MOTOR_BRAKE;
    const auto arms = readArms();
    if (arms.swing.valid) out["servo_degrees"]["swing"] = arms.swing.requestedAngleDegrees;
    if (arms.scoop.valid) out["servo_degrees"]["scoop"] = arms.scoop.requestedAngleDegrees;
    out["current_state"] = static_cast<int>(currentState);
    const auto navigation = readNavigator();
    auto route = out["navigation"]["points"].to<JsonArray>();
    if (currentState == RobotState::AUTONOMOUS_NAVIGATE) {
        for (int id : navigation.path) {
            if (id < 0 || id >= MAP_CELL_COUNT) continue;
            auto point = route.add<JsonArray>();
            point.add(std::min(int(VIVE_MAX_COORD), MAP_VIVE_ORIGIN_X +
                (id % MAP_GRID_WIDTH) * MAP_VIVE_UNITS_PER_CELL + MAP_VIVE_UNITS_PER_CELL / 2));
            point.add(std::min(int(VIVE_MAX_COORD), MAP_VIVE_ORIGIN_Y +
                (id / MAP_GRID_WIDTH) * MAP_VIVE_UNITS_PER_CELL + MAP_VIVE_UNITS_PER_CELL / 2));
        }
    }
    out["status"] = robotStatus;
    out["encoder_edges_per_turn"][0] = LEFT_ENCODER_EDGES_PER_WHEEL_TURN;
    out["encoder_edges_per_turn"][1] = RIGHT_ENCODER_EDGES_PER_WHEEL_TURN;
    result.clear(); serializeJson(out, result);
    return result.c_str();
}
