#include <Arduino.h>
#include <stdlib.h>
#include "../../src/robot/src/sensors/arms/arms.h"

// Send pulse widths directly, without the robot's angle mapping or reversal.
constexpr uint16_t TEST_MIN_PULSE_US = SWING_MIN_PULSE_US;
constexpr uint16_t TEST_MAX_PULSE_US = SWING_MAX_PULSE_US;
constexpr uint8_t MOTOR_SLEEP_PIN = 11;

static bool pwmReady = false;
static uint16_t commandedPulseUs = 0;

void printHelp(Stream &port)
{
    port.printf("Swing servo: GPIO %u, %lu Hz.\n", SWING_SERVO_PIN,
                (unsigned long)ARMS_PWM_FREQUENCY_HZ);
    port.println("Send an integer from 400 to 2500 in microseconds, followed by Enter.");
    port.println("Example: 1500. Commands: off, status, help. No automatic sweep.");
    port.println("Output stays off until a pulse width is sent. Status is commanded, not measured position.");
}

void applyCommand(String command, Stream &port)
{
    command.trim();
    if (command.length() == 0) return;

    if (command == "help" || command == "?") {
        printHelp(port);
        return;
    }
    if (command == "status") {
        port.printf("PWM ready: %s; commanded pulse: %u us (0 = off).\n",
                    pwmReady ? "yes" : "no", commandedPulseUs);
        return;
    }
    if (!pwmReady) {
        port.println("Could not attach PWM to the swing servo pin. Reset to retry.");
        return;
    }
    if (command == "off") {
        if (ledcWrite(SWING_SERVO_PIN, 0)) {
            commandedPulseUs = 0;
            port.println("Swing servo pulses off.");
        } else {
            port.println("PWM write failed.");
        }
        return;
    }

    // Reject malformed or out-of-range input instead of silently clamping it.
    char *end;
    const long pulseUs = strtol(command.c_str(), &end, 10);
    if (end == command.c_str() || *end != '\0'
        || pulseUs < TEST_MIN_PULSE_US || pulseUs > TEST_MAX_PULSE_US) {
        port.println("Send a whole number from 400 to 2500, or off/status/help.");
        return;
    }

    // Use the same PWM frequency and resolution as the robot firmware.
    constexpr uint32_t MAX_DUTY = (1UL << ARMS_PWM_RESOLUTION_BITS) - 1;
    const uint32_t duty = (static_cast<uint64_t>(pulseUs)
        * ARMS_PWM_FREQUENCY_HZ * MAX_DUTY + 500000) / 1000000;
    if (!ledcWrite(SWING_SERVO_PIN, duty)) {
        port.println("PWM write failed.");
        return;
    }
    commandedPulseUs = static_cast<uint16_t>(pulseUs);
    port.printf("Swing commanded to %u us.\n", commandedPulseUs);
}

// Keep USB and UART lines separate. Either Newline or Both NL & CR works.
void readCommands(Stream &port, String &line, bool &tooLong)
{
    while (port.available()) {
        const char character = port.read();
        if (character == '\r' || character == '\n') {
            if (tooLong) port.println("Command too long. Send one pulse width.");
            else applyCommand(line, port);
            line = "";
            tooLong = false;
        } else if (line.length() < 32) {
            line += character;
        } else {
            tooLong = true;
        }
    }
}

void setup()
{
    // This standalone sketch never drives the wheels or commands the scoop.
    pinMode(MOTOR_SLEEP_PIN, OUTPUT);
    digitalWrite(MOTOR_SLEEP_PIN, LOW);
    pinMode(SCOOP_SERVO_PIN, OUTPUT);
    digitalWrite(SCOOP_SERVO_PIN, LOW);
    pinMode(SWING_SERVO_PIN, OUTPUT);
    digitalWrite(SWING_SERVO_PIN, LOW);

    Serial.begin(115200);
    Serial0.begin(115200);
    pwmReady = ledcAttachChannel(SWING_SERVO_PIN, ARMS_PWM_FREQUENCY_HZ,
                                ARMS_PWM_RESOLUTION_BITS, SWING_LEDC_CHANNEL);
    if (pwmReady) ledcWrite(SWING_SERVO_PIN, 0);
    printHelp(Serial);
    printHelp(Serial0);
}

void loop()
{
    static String usbLine, uartLine;
    static bool usbTooLong = false, uartTooLong = false;
    readCommands(Serial, usbLine, usbTooLong);
    readCommands(Serial0, uartLine, uartTooLong);
    delay(1);
}
