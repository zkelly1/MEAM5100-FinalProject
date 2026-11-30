#pragma once

#include <stdint.h>

// S51 servo swings an arm to hit the field switch.
// This is a servo output, not a switch-sensing input.
constexpr uint8_t SWING_SERVO_PIN = 48;
// Scoop servo pin from the Team 12 circuit document.
constexpr uint8_t SCOOP_SERVO_PIN = 47;

// Channel 4 leaves channels 0 through 3 available for the motors.
constexpr uint8_t SWING_LEDC_CHANNEL = 4;
constexpr uint8_t SCOOP_LEDC_CHANNEL = 5;
constexpr uint32_t ARMS_PWM_FREQUENCY_HZ = 50;
constexpr uint8_t ARMS_PWM_RESOLUTION_BITS = 14;

// All measurement intervals are in milliseconds.
constexpr uint32_t ARMS_MEASUREMENT_INTERVAL_MS = 20;


// These are starting pulse limits for the servo.
// We should adjust them for our servo and arm before enabling it.
constexpr uint16_t ARMS_MIN_PULSE_US = 1000;
constexpr uint16_t ARMS_MAX_PULSE_US = 2000;
constexpr float ARMS_MIN_ANGLE_DEGREES = 0.0f;
constexpr float ARMS_MAX_ANGLE_DEGREES = 180.0f;
constexpr float ARMS_START_ANGLE_DEGREES = 90.0f;


// The angle we want to send to the servo.
struct ArmInput {
    float angleDegrees = ARMS_START_ANGLE_DEGREES;
    bool valid = false;
};

struct ArmsInput {
    // Each valid input commands only that arm, leaving the other arm unchanged.
    ArmInput swing;
    ArmInput scoop;
};

// There is no position feedback wire, so this is
// the last command we sent 
struct ArmReading {
    float requestedAngleDegrees = ARMS_START_ANGLE_DEGREES;
    uint16_t pulseWidthUs = 0;
    bool valid = false;
    uint32_t last_update_ms = 0;
};

struct ArmsReading {
    // Keep a reading for each of our arms.
    ArmReading swing;
    ArmReading scoop;
    bool all_readings_valid = false;

    // Time of the latest combined read attempt, including invalid readings.
    uint32_t last_update_ms = 0;
};

// Function declarations
void setupArms();
ArmsReading readArms();
void updateArms(const ArmsInput &armsInput);
