#include <Arduino.h>
#include <cmath>
#include <utility>
#include "../../../robot.h"
#include "arms.h"

// Each range stores {min, max}.
static const std::pair<uint16_t, uint16_t> SWING_PULSE_WIDTH_RANGE{
    SWING_MIN_PULSE_US, SWING_MAX_PULSE_US};
static const std::pair<uint16_t, uint16_t> SCOOP_PULSE_WIDTH_RANGE{
    SCOOP_MIN_PULSE_US, SCOOP_MAX_PULSE_US};
static const std::pair<float, float> SWING_ANGLE_RANGE{
    SWING_MIN_ANGLE_DEGREES, SWING_MAX_ANGLE_DEGREES};
static const std::pair<float, float> SCOOP_ANGLE_RANGE{
    SCOOP_MIN_ANGLE_DEGREES, SCOOP_MAX_ANGLE_DEGREES};

// Let's keep track of the last command we sent to the servo.
static ArmsReading lastCommand{};


void setupArms()
{
    // Only setup the servo if it is connected.
    if (!ROBOT_ARMS_IS_CONNECTED) {
        return;
    }

    // Start PWM on the servo pin.
    // If we could not attach the pin, leave the reading invalid.
    ArmsInput armsInput{};
    armsInput.swing.valid = ledcAttachChannel(SWING_SERVO_PIN, ARMS_PWM_FREQUENCY_HZ,
                                              ARMS_PWM_RESOLUTION_BITS, SWING_LEDC_CHANNEL);
    armsInput.scoop.valid = ledcAttachChannel(SCOOP_SERVO_PIN, ARMS_PWM_FREQUENCY_HZ,
                                              ARMS_PWM_RESOLUTION_BITS, SCOOP_LEDC_CHANNEL);

    // Then, let's send the servo to its starting position.
    updateArms(armsInput);
}


ArmsReading readArms()
{
    // Let's store the last read time of when we checked the arms.
    static uint32_t lastReadTimeMs = 0;

    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    static ArmsReading reading{};

    // Then, let's get the current time.
    const uint32_t currentTimeMs = millis();


    // Let's get the current reading when the measurement interval has elapsed.
    if (currentTimeMs - lastReadTimeMs >= ARMS_MEASUREMENT_INTERVAL_MS) {
        // There is no position feedback from the servo, so
        // we use the last command we sent if it is connected.
        if (ROBOT_ARMS_IS_CONNECTED) {
            reading.swing = lastCommand.swing;
            reading.scoop = lastCommand.scoop;
        }

        // The combined reading is valid only if both arm readings are valid.
        reading.allReadingsValid = reading.swing.valid && reading.scoop.valid;
        reading.lastUpdateMs = millis();

        // Advance the interval even when the arms are disconnected.
        lastReadTimeMs = currentTimeMs;
    }

    return reading;
}


static void updateArm(const ArmInput &armInput, uint8_t pin, ArmReading &armReading,
                      const std::pair<uint16_t, uint16_t> &armPulseRange,
                      const std::pair<float, float> &armsAngleRange,
                      bool reverseDirection = false)
{
    // Only send a command if the arms are connected
    // and we have a valid input with a finite angle.
    if (!ROBOT_ARMS_IS_CONNECTED || !armInput.valid
        || !std::isfinite(armInput.angleDegrees)) {
        return;
    }

    // Let's limit the requested angle to the range of our servo.
    float angleDegrees = armInput.angleDegrees;

    if (angleDegrees < armsAngleRange.first) {
        angleDegrees = armsAngleRange.first;
    }
    if (angleDegrees > armsAngleRange.second) {
        angleDegrees = armsAngleRange.second;
    }

    // First, find where the requested angle falls within that range.
    float fraction = (angleDegrees - armsAngleRange.first)
                         / (armsAngleRange.second - armsAngleRange.first);
    if (reverseDirection) {
        fraction = 1.0f - fraction;
    }

    // Use that fraction to get the pulse width in microseconds.
    // Adding 0.5 rounds it to the nearest whole microsecond.
    const uint16_t pulseWidthUs = static_cast<uint16_t>(armPulseRange.first
        + fraction * (armPulseRange.second - armPulseRange.first) + 0.5f);

    // Then, convert the pulse width to the duty cycle for LEDC.
    constexpr uint32_t MAX_DUTY = (1UL << ARMS_PWM_RESOLUTION_BITS) - 1;
    const uint32_t duty = static_cast<uint32_t>(
        (static_cast<uint64_t>(pulseWidthUs) * ARMS_PWM_FREQUENCY_HZ * MAX_DUTY
         + 500000) / 1000000);

    // Send the command to the servo.
    // If the write fails, mark the reading as invalid.
    if (!ledcWrite(pin, duty)) {
        armReading.valid = false;
        return;
    }

    // If we sent the command correctly, update our reading accordingly.
    armReading.requestedAngleDegrees = angleDegrees;
    armReading.pulseWidthUs = pulseWidthUs;
    armReading.valid = true;
    armReading.lastUpdateMs = millis();
}

void updateArms(const ArmsInput &armsInput)
{
    // Send each arm its own command and keep its validity independent.
    updateArm(armsInput.swing, SWING_SERVO_PIN, lastCommand.swing,
              SWING_PULSE_WIDTH_RANGE, SWING_ANGLE_RANGE, SWING_REVERSE_DIRECTION);
    updateArm(armsInput.scoop, SCOOP_SERVO_PIN, lastCommand.scoop,
              SCOOP_PULSE_WIDTH_RANGE, SCOOP_ANGLE_RANGE, SCOOP_REVERSE_DIRECTION);
}
