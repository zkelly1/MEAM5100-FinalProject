#pragma once

#include <stdint.h>

// S51 servo swings an arm to hit the field whisker switch.
// This is a servo output, not a switch-sensing input.
constexpr uint8_t WHISKER_SERVO_PIN = 48;

// Channel 4 leaves channels 0 through 3 available for the motors.
constexpr uint8_t WHISKER_LEDC_CHANNEL = 4;
constexpr uint32_t WHISKER_PWM_FREQUENCY_HZ = 50;
constexpr uint8_t WHISKER_PWM_RESOLUTION_BITS = 14;

// All measurement intervals are in milliseconds.
constexpr uint32_t WHISKER_MEASUREMENT_INTERVAL_MS = 20;


// These are starting pulse limits for the servo.
// We should adjust them for our servo and arm before enabling it.
constexpr uint16_t WHISKER_MIN_PULSE_US = 1000;
constexpr uint16_t WHISKER_MAX_PULSE_US = 2000;
constexpr float WHISKER_MIN_ANGLE_DEGREES = 0.0f;
constexpr float WHISKER_MAX_ANGLE_DEGREES = 180.0f;
constexpr float WHISKER_START_ANGLE_DEGREES = 90.0f;


// The angle we want to send to the servo.
struct WhiskerInput {
    float angleDegrees = WHISKER_START_ANGLE_DEGREES;
    bool valid = false;
};

// There is no position feedback wire, so this is
// the last command we sent 
struct WhiskerReading {
    float requestedAngleDegrees = WHISKER_START_ANGLE_DEGREES;
    uint16_t pulseWidthUs = 0;
    bool valid = false;
    uint32_t last_update_ms = 0;
};

// Function declarations
void setupWhisker();
WhiskerReading readWhisker();
void updateWhisker(const WhiskerInput &whiskerInput);
