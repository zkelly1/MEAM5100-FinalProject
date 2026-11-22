#include <Arduino.h>
#include <cmath>
#include "../../../robot.h"
#include "whisker.h"

// Let's keep track of the last command we sent to the servo.
static WhiskerReading lastCommand{};


void setupWhisker()
{
    // Only setup the servo if it is connected.
    if (!ROBOT_WHISKER_IS_CONNECTED) {
        return;
    }

    // Start PWM on the servo pin.
    // If we could not attach the pin, leave the reading invalid.
    if (!ledcAttachChannel(WHISKER_SERVO_PIN, WHISKER_PWM_FREQUENCY_HZ,
                           WHISKER_PWM_RESOLUTION_BITS, WHISKER_LEDC_CHANNEL)) {
        lastCommand.valid = false;
        return;
    }

    // Then, let's send the servo to its starting position.
    WhiskerInput whiskerInput{};
    whiskerInput.valid = true;
    updateWhisker(whiskerInput);
}


WhiskerReading readWhisker()
{
    // Let's store the last read time of when we checked the whisker.
    static uint32_t lastReadTime = 0;

    // This is updated in measurement intervals.
    // Outside of an interval, the most recent reading is returned.
    static WhiskerReading reading{};

    // Then, let's get the current time.
    const uint32_t currentTime = millis();


    // Let's get the current reading when the measurement interval has elapsed.
    if (currentTime - lastReadTime >= WHISKER_MEASUREMENT_INTERVAL_MS) {
        // There is no position feedback from the servo, so
        // we use the last command we sent if it is connected.
        if (ROBOT_WHISKER_IS_CONNECTED) {
            reading = lastCommand;
        }

        // Advance the interval even when the whisker is disconnected.
        lastReadTime = currentTime;
    }

    return reading;
}


void updateWhisker(const WhiskerInput &whiskerInput)
{
    // Only send a command if the whisker is connected
    // and we have a valid input with a finite angle.
    if (!ROBOT_WHISKER_IS_CONNECTED || !whiskerInput.valid
        || !std::isfinite(whiskerInput.angleDegrees)) {
        return;
    }

    // Let's limit the requested angle to the range of our servo.
    float angleDegrees = whiskerInput.angleDegrees;

    if (angleDegrees < WHISKER_MIN_ANGLE_DEGREES) {
        angleDegrees = WHISKER_MIN_ANGLE_DEGREES;
    }
    if (angleDegrees > WHISKER_MAX_ANGLE_DEGREES) {
        angleDegrees = WHISKER_MAX_ANGLE_DEGREES;
    }

    // First, find where the requested angle falls within that range.
    const float fraction = (angleDegrees - WHISKER_MIN_ANGLE_DEGREES)
                         / (WHISKER_MAX_ANGLE_DEGREES - WHISKER_MIN_ANGLE_DEGREES);

    // Use that fraction to get the pulse width in microseconds.
    // Adding 0.5 rounds it to the nearest whole microsecond.
    const uint16_t pulseWidthUs = static_cast<uint16_t>(WHISKER_MIN_PULSE_US
        + fraction * (WHISKER_MAX_PULSE_US - WHISKER_MIN_PULSE_US) + 0.5f);

    // Then, convert the pulse width to the duty cycle for LEDC.
    constexpr uint32_t maxDuty = (1UL << WHISKER_PWM_RESOLUTION_BITS) - 1;
    const uint32_t duty = static_cast<uint32_t>(
        (static_cast<uint64_t>(pulseWidthUs) * WHISKER_PWM_FREQUENCY_HZ * maxDuty
         + 500000) / 1000000);

    // Send the command to the servo.
    // If the write fails, mark the reading as invalid.
    if (!ledcWrite(WHISKER_SERVO_PIN, duty)) {
        lastCommand.valid = false;
        return;
    }

    // If we sent the command correctly, update our reading accordingly.
    lastCommand.requestedAngleDegrees = angleDegrees;
    lastCommand.pulseWidthUs = pulseWidthUs;
    lastCommand.valid = true;
    lastCommand.last_update_ms = millis();
}
