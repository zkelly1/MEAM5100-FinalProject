#include <Arduino.h>
#include <stdlib.h>
#include <math.h>
#include "../../src/robot/src/sensors/arms/arms.h"


void applySerialCommand(String command)
{
    command.trim();
    char *end;
    const float angle = strtof(command.c_str(), &end);
    if (end == command.c_str() || *end != '\0' || !isfinite(angle)
        || angle < SWING_MIN_ANGLE_DEGREES || angle > SWING_MAX_ANGLE_DEGREES) {
        Serial.printf("Please send an angle from %.1f to %.1f.\n",
                      SWING_MIN_ANGLE_DEGREES, SWING_MAX_ANGLE_DEGREES);
        return;
    }

    // Let's send the new angle to the servo.
    ArmsInput input{};
    input.swing.valid = true;
    input.swing.angleDegrees = angle;
    updateArms(input);

    // Let the driver's reading interval pass, then print this command once.
    delay(ARMS_MEASUREMENT_INTERVAL_MS);
    const ArmsReading reading = readArms();
    Serial.printf("valid=%s, commanded angle=%.1f, pulse=%u us\n",
                  reading.swing.valid ? "true" : "false",
                  reading.swing.requestedAngleDegrees, reading.swing.pulseWidthUs);
}

// Read one number at a time without waiting for more serial data.
// Select Newline or Both NL & CR in Serial Monitor.
void readSerialCommand()
{
    static String command;
    static bool tooLong = false;

    while (Serial.available()) {
        const char character = Serial.read();
        if (character == '\r' || character == '\n') {
            if (tooLong) {
                Serial.println("Command too long. Please send one number.");
            } else if (command.length() > 0) {
                applySerialCommand(command);
            }
            command = "";
            tooLong = false;
        } else if (command.length() < 32) {
            command += character;
        } else {
            tooLong = true;
        }
    }
}

void setup()
{
    Serial.begin(115200);
    setupArms();
    Serial.printf("Servo test: GPIO %u, %lu Hz. Send an angle from %.1f to %.1f.\n",
                  SWING_SERVO_PIN, (unsigned long)ARMS_PWM_FREQUENCY_HZ,
                  SWING_MIN_ANGLE_DEGREES, SWING_MAX_ANGLE_DEGREES);
    Serial.println("Readings are commands, not measured servo positions.");
}

void loop()
{
    // Only access the device when we receive a serial command.
    readSerialCommand();
}
