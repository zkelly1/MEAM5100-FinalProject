#include <Arduino.h>
#include "../../src/robot/src/sensors/arms/arms.h"

// Send an integer pulse width followed by CR or LF at 115200 baud.
constexpr unsigned MIN_US = 250;
constexpr unsigned MAX_US = 3000;
bool pwmReady;

bool writeScoopPulse(unsigned pulseUs) {
    constexpr uint32_t maxDuty = (1UL << ARMS_PWM_RESOLUTION_BITS) - 1;
    const uint32_t duty = (static_cast<uint64_t>(pulseUs) * ARMS_PWM_FREQUENCY_HZ
                           * maxDuty + 500000) / 1000000;
    return pwmReady && ledcWrite(SCOOP_SERVO_PIN, duty);
}

void setup() {
    Serial.begin(115200);
    pwmReady = ledcAttachChannel(SCOOP_SERVO_PIN, ARMS_PWM_FREQUENCY_HZ,
                                 ARMS_PWM_RESOLUTION_BITS, SCOOP_LEDC_CHANNEL);
    Serial.println(writeScoopPulse(1500) ? "Scoop centered. Enter 250-3000 us."
                                         : "Scoop PWM setup failed.");
}

void loop() {
    static unsigned pulse = 0;
    static bool hasInput = false;
    static bool invalid = false;

    while (Serial.available()) {
        const int c = Serial.read();
        if (c == '\r' || c == '\n') {
            if (!hasInput) continue;
            if (invalid || pulse < MIN_US) {
                Serial.println("Enter a whole number from 250 to 3000.");
            } else {
                if (writeScoopPulse(pulse))
                    Serial.printf("Scoop commanded: %u us\n", pulse);
                else
                    Serial.println("Scoop PWM write failed.");
            }
            hasInput = false;
            invalid = false;
            pulse = 0;
        } else {
            hasInput = true;
            if (c < '0' || c > '9') invalid = true;
            if (!invalid) {
                pulse = pulse * 10 + (c - '0');
                invalid = pulse > MAX_US;
            }
        }
    }
}
