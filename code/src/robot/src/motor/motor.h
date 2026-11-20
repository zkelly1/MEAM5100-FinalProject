/* motor.h
 *
 * Pin assignments, PWM settings, encoder counts, and PI gains.
 */

#pragma once

#include <Arduino.h>

#define MOTOR_STOP 0
#define MOTOR_FULL_DUTY 100

// Team 12 circuit document, section 3 / Figure 11: TB6612 adapter.
// PWM is applied to the direction inputs; PWMB is wired high.
const int LEFT_MOTOR_A = 11;   // BIN1
const int LEFT_MOTOR_B = 10;   // BIN2
const int RIGHT_MOTOR_A = 14;  // AIN1
const int RIGHT_MOTOR_B = 13;  // AIN2
const int MOTOR_PWMA_PIN = 12;
const int LEFT_ENCODER_PIN = 4;
const int LEFT_ENCODER_B_PIN = 5;
const int RIGHT_ENCODER_PIN = 6;
const int RIGHT_ENCODER_B_PIN = 7;

// I use 10-bit PWM, so full duty is 1023.
const int LEDC_FREQ_HZ = 2000;
const int LEFT_LEDC_CHANNEL = 0;
const int RIGHT_LEDC_CHANNEL = 2;
const int LEDC_RESOLUTION_BITS = 10;
const int LEDC_RESOLUTION = (1 << LEDC_RESOLUTION_BITS) - 1;

// Temporary open-loop test: command sign sets direction; magnitude is ignored.
// Feedback and startup boost paths are commented out in motor.cpp for now.
constexpr bool MOTOR_FULL_DUTY_TEST_MODE = true;

// Limits used by normal RPM control (not the full-duty test output).
const int MAX_WHEEL_SPEED_RPM = 20;
const int MAX_MOTOR_DUTY_PERCENT = 60;
// Brief breakaway pulse, then resume the normal PI duty (limited to 60%).
constexpr uint32_t MOTOR_STARTUP_BOOST_MS = 100;
constexpr int MOTOR_STARTUP_BOOST_DUTY_PERCENT = 100;
// A-edge counting: 3 edges per motor turn × 150.58 gear ratio.
// Verify polarity and PI gains on hardware.
constexpr uint32_t MOTOR_UPDATE_INTERVAL_MS = 50;


// Count rising edges for one full wheel turn on each side.
const float LEFT_ENCODER_EDGES_PER_WHEEL_TURN = 451.74;
const float RIGHT_ENCODER_EDGES_PER_WHEEL_TURN = 451.74;

// The motors face opposite ways, have to check this
const int LEFT_MOTOR_POLARITY = 1;
const int RIGHT_MOTOR_POLARITY = -1;

/* Retained PI tuning parameters; unused during raw-duty testing.
// Kp controls how strongly the duty responds to the speed error at each update
// A larger Kp gives a stronger immediate correction, but too much can cause oscillation
const float Kp = 1.0;

// Ki helps with steady state error
const float Ki = 1.0;

*/

// Initialize outputs and encoder interrupts only when MOTOR_IS_CONNECTED is true.
void setupMotor();

struct WebReading;

struct MotorReading {
    float leftRequestedRPM = 0.0f;
    float rightRequestedRPM = 0.0f;
    // Cumulative rising edges since boot, sampled with the RPM measurement.
    uint32_t leftEncoderCount = 0;
    uint32_t rightEncoderCount = 0;
    // Single-channel encoders measure speed magnitude, not direction.
    float leftObservedRPM = 0.0f;
    float rightObservedRPM = 0.0f;
};

// Accept a fresh command; invalid web readings immediately return.
void updateMotor(const WebReading &webInput);

// Run every loop, even without a new command, to service feedback and timeouts.
void updateMotorControl();

// Return cached telemetry without changing motor state or accessing hardware.
MotorReading readMotor();
