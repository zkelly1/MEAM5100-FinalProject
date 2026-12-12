#pragma once

#include <Arduino.h>

#define MOTOR_STOP 0
#define MOTOR_FULL_DUTY 100

// Motor pins for the DRV8833 driver. Apply PWM to the direction inputs.
const int LEFT_MOTOR_A = 9;    // AIN1
const int LEFT_MOTOR_B = 10;   // AIN2
const int RIGHT_MOTOR_A = 13;  // BIN1
const int RIGHT_MOTOR_B = 12;  // BIN2

// Keep the existing name for the driver sleep pin: LOW disables, HIGH enables.
const int MOTOR_PWMA_PIN = 11; // DRV8833 SLP
// GPIO14 is the unused fault output from the driver; leave it as an input.

// Encoder pins. Only rising edges on channel A are counted.
const int LEFT_ENCODER_PIN = 4;
const int LEFT_ENCODER_B_PIN = 5;
const int RIGHT_ENCODER_PIN = 6;
const int RIGHT_ENCODER_B_PIN = 7;

// PWM settings. Each motor uses two channels, one for each direction.
// With 10-bit resolution, full duty is 1023.
const int LEDC_FREQ_HZ = 2000;
const int LEFT_LEDC_CHANNEL = 0;
const int RIGHT_LEDC_CHANNEL = 2;
const int LEDC_RESOLUTION_BITS = 10;
const int LEDC_RESOLUTION = (1 << LEDC_RESOLUTION_BITS) - 1;

// Apply to BOTH driver inputs for dynamic braking.
#define MOTOR_BRAKE LEDC_RESOLUTION

// Speed and duty limits for normal PI control.
const int MAX_WHEEL_SPEED_RPM = 75;
const int MAX_MOTOR_DUTY_PERCENT = 100;

// Shared limit for stale motor commands and autonomous sensor-dropout holds.
extern const unsigned long MOTOR_COMMAND_TIMEOUT_MS;

// PI supplies the full drive duty without feed-forward.
constexpr float MOTOR_INTEGRAL_LIMIT_PERCENT = 100.0f;
constexpr int MOTOR_DUTY_STEP_PERCENT = 4; // Per control update; stops bypass this.
constexpr float MOTOR_SPEED_FILTER_ALPHA = 0.6f;

// Apply a brief startup pulse before returning to the normal PI duty.
constexpr uint32_t MOTOR_STARTUP_BOOST_MS = 80;
constexpr int MOTOR_STARTUP_BOOST_DUTY_PERCENT = 18;

// Time between encoder measurements and PI updates, in milliseconds.
constexpr uint32_t MOTOR_UPDATE_INTERVAL_MS = 50;

// Stop both wheels if a commanded wheel stops producing encoder edges.
constexpr uint32_t MOTOR_ENCODER_STALL_TIMEOUT_MS = 2000;

// Encoder calibration: 3 rising edges per motor turn × 150.58 gear ratio.
const float LEFT_ENCODER_EDGES_PER_WHEEL_TURN = 451.74;
const float RIGHT_ENCODER_EDGES_PER_WHEEL_TURN = 451.74;

// Direction polarity checked with the current DRV8833 wiring.
const int LEFT_MOTOR_POLARITY = 1;
const int RIGHT_MOTOR_POLARITY = 1;

// PI gains. Kp responds to the current speed error (% duty per RPM).
const float MOTOR_KP = 0.25;

// Ki corrects accumulated speed error (% duty per RPM-second).
const float MOTOR_KI = 2.5;

// A state supplies motor targets independently of the web request.
struct MotorInput {
    float leftRpm = 0.0f;
    float rightRpm = 0.0f;
    bool valid = false;
};

// Readings returned to the controller.
struct MotorReading {
    float leftRequestedRpm = 0.0f;
    float rightRequestedRpm = 0.0f;

    // Cumulative rising edges since boot, sampled with the RPM measurement.
    uint32_t leftEncoderCount = 0;
    uint32_t rightEncoderCount = 0;

    // Single-channel encoders measure speed magnitude, not direction.
    float leftObservedRpm = 0.0f;
    float rightObservedRpm = 0.0f;
};

// Wheel travel for one turn or drive in an autonomous state.
struct EncoderMove {
    uint32_t startLeftCount = 0;
    uint32_t startRightCount = 0;
    uint32_t lastLeftCount = 0;
    uint32_t lastRightCount = 0;
    uint32_t lastLeftProgressMs = 0;
    uint32_t lastRightProgressMs = 0;
    bool started = false;
    bool checkingProgress = false;
    bool stalled = false;

    // Keep the starting counts while the state waits for stamina or sensor readings.
    void pause();

    // Call once per control loop with the same wheel targets for the whole move.
    // The RPM signs set direction. leftTurns and rightTurns are travel magnitudes.
    // Return true when both wheels finish. A pending or stalled move returns false.
    bool moveWheels(const MotorReading &motor, MotorInput &motorInput, float leftRpm, float rightRpm,
                    double leftTurns, double rightTurns);
};

// Function declarations

// Initialize the driver and encoder interrupts when the motors are connected.
void setupMotor();

// Accept a fresh motor command; invalid inputs leave the targets unchanged.
void updateMotorRPM(const MotorInput &motorInput);

// Run every loop, even without a new command, to service feedback and timeouts.
void updateMotorControl();

// Return cached telemetry without changing motor state or accessing hardware.
MotorReading readMotor();
