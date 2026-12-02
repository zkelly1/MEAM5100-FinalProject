#include <Arduino.h>
#include <cmath>
#include "../../../robot.h"
#include "arms.h"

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


static void updateArm(const ArmInput &armInput, uint8_t pin, ArmReading &armReading)
{
    // Only send a command if the arms are connected
    // and we have a valid input with a finite angle.
    if (!ROBOT_ARMS_IS_CONNECTED || !armInput.valid
        || !std::isfinite(armInput.angleDegrees)) {
        return;
    }

    // Let's limit the requested angle to the range of our servo.
    float angleDegrees = armInput.angleDegrees;

    if (angleDegrees < ARMS_MIN_ANGLE_DEGREES) {
        angleDegrees = ARMS_MIN_ANGLE_DEGREES;
    }
    if (angleDegrees > ARMS_MAX_ANGLE_DEGREES) {
        angleDegrees = ARMS_MAX_ANGLE_DEGREES;
    }

    // First, find where the requested angle falls within that range.
    const float fraction = (angleDegrees - ARMS_MIN_ANGLE_DEGREES)
                         / (ARMS_MAX_ANGLE_DEGREES - ARMS_MIN_ANGLE_DEGREES);

    // Use that fraction to get the pulse width in microseconds.
    // Adding 0.5 rounds it to the nearest whole microsecond.
    const uint16_t pulseWidthUs = static_cast<uint16_t>(ARMS_MIN_PULSE_US
        + fraction * (ARMS_MAX_PULSE_US - ARMS_MIN_PULSE_US) + 0.5f);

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
    updateArm(armsInput.swing, SWING_SERVO_PIN, lastCommand.swing);
    updateArm(armsInput.scoop, SCOOP_SERVO_PIN, lastCommand.scoop);
}
