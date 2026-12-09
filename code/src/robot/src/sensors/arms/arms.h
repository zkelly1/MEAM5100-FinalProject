#pragma once

#include <stdint.h>

// MG996R servo swings the kicker arm to hit the field switch.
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


// Starting limits for each servo; tune them independently for each mechanism.
// Swing calibration: 0 degrees = 400 us, 90 = 1450 us, 180 = 2500 us.
constexpr uint16_t SWING_MIN_PULSE_US = 400;
constexpr uint16_t SWING_MAX_PULSE_US = 2500;

// Swing angle commands retain their calibrated 0-180 degree range.
constexpr bool SWING_REVERSE_DIRECTION = false;
constexpr float SWING_MIN_ANGLE_DEGREES = 0.0f;
constexpr float SWING_MAX_ANGLE_DEGREES = 180.0f;
constexpr float SWING_TUCKED = 43.0f;
// Startup matches a 43-degree command from the website.
constexpr float SWING_START_ANGLE_DEGREES = SWING_TUCKED;

constexpr uint16_t SCOOP_MIN_PULSE_US = 400;
constexpr uint16_t SCOOP_MAX_PULSE_US = 2600;
// Tucked is the high-pulse endpoint; full extension uses the 400 us minimum.
// Keep command 0 as tucked on both the website and the device.
constexpr bool SCOOP_REVERSE_DIRECTION = true;
constexpr float SCOOP_MIN_ANGLE_DEGREES = 0.0f;
constexpr float SCOOP_MAX_ANGLE_DEGREES = 165.0f;
constexpr float SCOOP_TUCKED = SCOOP_MIN_ANGLE_DEGREES;
constexpr float SCOOP_START_ANGLE_DEGREES = SCOOP_TUCKED;

// Startup and autonomous states share the tucked commands above.
// Scoop 0 degrees sends 2600 us; swing 43 degrees sends approximately 902 us.


// The angle we want to send to the servo.
struct ArmInput {
    float angleDegrees = 0.0f;
    bool valid = false;
};

struct ArmsInput {
    // Each valid input commands only that arm, leaving the other arm unchanged.
    ArmInput swing{SWING_START_ANGLE_DEGREES};
    ArmInput scoop{SCOOP_START_ANGLE_DEGREES};
};

// There is no position feedback wire, so this is
// the last command we sent 
struct ArmReading {
    float requestedAngleDegrees = 0.0f;
    uint16_t pulseWidthUs = 0;
    bool valid = false;
    uint32_t lastUpdateMs = 0;
};

struct ArmsReading {
    // Keep a reading for each of our arms.
    ArmReading swing{SWING_START_ANGLE_DEGREES};
    ArmReading scoop{SCOOP_START_ANGLE_DEGREES};
    bool allReadingsValid = false;

    // Time of the latest combined read attempt, including invalid readings.
    uint32_t lastUpdateMs = 0;
};

// Function declarations
void setupArms();
ArmsReading readArms();
void updateArms(const ArmsInput &armsInput);
