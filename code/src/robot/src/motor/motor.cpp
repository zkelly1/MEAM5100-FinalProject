#include "motor.h"
#include "../web_and_wifi/webserver.h"
#include "../../robot.h"
#include <math.h>

// Adapted from Lab 4.2 motors.h and feedback.h.
static portMUX_TYPE motorMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t lastControlTime = 0;
static bool motorReady = false;
static MotorReading motorReading{};
constexpr float SECONDS_PER_MINUTE = 60.0f;

// Wheel directions #defines
#define FORWARD 1
#define BACKWARDS (-1)

// Maximum time in milliseconds we allow between accepted browser commands
// If no new command arrives within 750 ms, set both target speeds to zero
// so the robot stops instead of continuing with an old movement command
const unsigned long COMMAND_TIMEOUT_MS = 750;

// Time in milliseconds to let a wheel coast after turning its PWM off
// before switching its direction.
const unsigned long MOTOR_REVERSE_DELAY_MS = 250;

// Save the millis() timestamp when we last accepted a wheel-speed command
static unsigned long lastCommandReceivedTime = 0;

// Struct for each motor to have its data in, so we can access these easily
struct MotorInfo {
    int motorPinA;
    int motorPinB;
    int motorPolarity;
    int motorChannel;
    int encoderPin;
    float encoderEdgesPerWheelTurn;

    float motorTargetRPM = 0.0f;       // Signed requested speed from the browser
    int motorDuty = 0;            // Duty percentage calculated by feedback.h
    int motorPreviousDuty = 0;     // Duty percentage last written to the hardware
    int motorDirection = FORWARD;
    bool motorRunStarted = false;
    uint32_t motorStartTime = 0;
    unsigned long motorStopTime = 0;
    float motorMeasuredRPM = 0;           // Measured speed magnitude from encoder pulses
    float motorIntegral = 0;      // Saved error for the PI controller
    volatile unsigned long motorEdges = 0; // Updated by the encoder interrupt
    unsigned long previousMotorEdges = 0;
};

static MotorInfo leftMotorInfo = {
    LEFT_MOTOR_A, LEFT_MOTOR_B, LEFT_MOTOR_POLARITY,
    LEFT_LEDC_CHANNEL, LEFT_ENCODER_PIN, LEFT_ENCODER_EDGES_PER_WHEEL_TURN
};

static MotorInfo rightMotorInfo = {
    RIGHT_MOTOR_A, RIGHT_MOTOR_B, RIGHT_MOTOR_POLARITY,
    RIGHT_LEDC_CHANNEL, RIGHT_ENCODER_PIN, RIGHT_ENCODER_EDGES_PER_WHEEL_TURN
};

// Start a motor with both direction pins low and PWM off.
static void setupWheel(const MotorInfo &motor)
{
    // Make both direction pins OUTPUT so that we can control the motor direction
    pinMode(motor.motorPinA, OUTPUT);
    pinMode(motor.motorPinB, OUTPUT);

    // Start both direction pins LOW so that we are not driving the motor
    // in any direction at the start
    digitalWrite(motor.motorPinA, LOW);
    digitalWrite(motor.motorPinB, LOW);

    // Separate LEDC channels let either direction input carry PWM.
    ledcAttachChannel(motor.motorPinA, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS, motor.motorChannel);
    ledcAttachChannel(motor.motorPinB, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS, motor.motorChannel + 1);
    ledcWrite(motor.motorPinA, 0);
    ledcWrite(motor.motorPinB, 0);
}

static void applyMotorOutput(MotorInfo &motor)
{
    // A zero target means stop and return without applying motor power.
    if (motor.motorTargetRPM == 0) {
        motor.motorRunStarted = false;
        // Only record a new stop time when the duty changes from nonzero to zero.
        if (motor.motorPreviousDuty != 0) {
            ledcWrite(motor.motorPinA, MOTOR_STOP);
            ledcWrite(motor.motorPinB, MOTOR_STOP);
            motor.motorPreviousDuty = 0;
            motor.motorStopTime = millis();
        }

        motor.motorDuty = 0;

        // Clear the accumulated error while the motor is stopped.
        motor.motorIntegral = 0;
        return;
    }

    // Positive RPM requests forward motion, negative RPM requests reverse.
    int requestedDirection = FORWARD;
    if (motor.motorTargetRPM < 0) {
        requestedDirection = BACKWARDS;
    }

    // A direction change needs a pause with PWM off before reversing.
    if (requestedDirection != motor.motorDirection) {
        motor.motorRunStarted = false;
        // Turn PWM off and record when we started coasting.
        // Skip this on later calls so the waiting period does not restart
        if (motor.motorPreviousDuty != 0) {
            ledcWrite(motor.motorPinA, MOTOR_STOP);
            ledcWrite(motor.motorPinB, MOTOR_STOP);
            motor.motorPreviousDuty = 0;
            motor.motorStopTime = millis();
        }

        motor.motorDuty = 0;

        // Do not carry accumulated error into the new direction
        motor.motorIntegral = 0;

        // Let the main loop continue while we wait for the reversal delay
        if (millis() - motor.motorStopTime < MOTOR_REVERSE_DELAY_MS) {
            return;
        }

        // The waiting period is over, so we can use the new direction.
        motor.motorDirection = requestedDirection;
    }

    // Keep startup boost / feedback selection for later; currently use raw duty.
    /*
    // Start once per stopped-to-running transition, after any reversal delay.
    // Repeated commands and PI duty dropping to zero do not restart the boost.
    if (!motor.motorRunStarted) {
        motor.motorRunStarted = true;
        motor.motorStartTime = millis();
    }
    const bool boosting = millis() - motor.motorStartTime < MOTOR_STARTUP_BOOST_MS;
    // Stop and reversal checks above still take priority in test mode.
    const int outputDuty = MOTOR_FULL_DUTY_TEST_MODE ? MOTOR_FULL_DUTY
        : (boosting ? MOTOR_STARTUP_BOOST_DUTY_PERCENT : motor.motorDuty);

    */
    const int outputDuty = MOTOR_FULL_DUTY;

    // Keep the inactive input low, then PWM the input for the desired direction.
    const int electricalDirection = motor.motorDirection * motor.motorPolarity;
    const int pwmDutyValue = LEDC_RESOLUTION * outputDuty / MOTOR_FULL_DUTY;
    const int activePin = electricalDirection > 0 ? motor.motorPinA : motor.motorPinB;
    const int inactivePin = electricalDirection > 0 ? motor.motorPinB : motor.motorPinA;
    ledcWrite(inactivePin, 0);
    ledcWrite(activePin, pwmDutyValue);
    motor.motorPreviousDuty = outputDuty;
}

// Retained for later tuning; disabled during raw-duty testing.
/*
// PI output is a percentage. Limit the accumulated error and the PWM.
static float calculateMotorDuty(MotorInfo &motor, float elapsedSeconds)
{
    // A zero target means stop, so clear any error accumulated from earlier motion.
    if (motor.motorTargetRPM == 0) {
        motor.motorIntegral = 0;
        return 0;
    }

    // Compare speed magnitudes here. The motor functions handle direction.
    float error = fabsf(motor.motorTargetRPM) - motor.motorMeasuredRPM;

    // Add this measurement's error to the wheel's saved accumulated error
    motor.motorIntegral += error * elapsedSeconds;

    // Keep the accumulated error between zero and the amount that gives maximum duty.
    float maxIntegral = MAX_MOTOR_DUTY_PERCENT / Ki;
    if (motor.motorIntegral < 0) {
        motor.motorIntegral = 0;
    }
    if (motor.motorIntegral > maxIntegral) {
        motor.motorIntegral = maxIntegral;
    }

    // PI control: duty = Kp * current error + Ki * accumulated error over time.
    float requestedDuty = Kp * error + Ki * motor.motorIntegral;

    // Clamp the request duty to the appropriate range
    if (requestedDuty < 0) {
        return 0;
    }
    if (requestedDuty > MAX_MOTOR_DUTY_PERCENT) {
        return MAX_MOTOR_DUTY_PERCENT;
    }

    return requestedDuty;
}

*/

// Measure one wheel for telemetry only; this does not adjust the motor duty.
// Passing by reference means changes are saved directly in leftMotorInfo or rightMotorInfo.
static void updateWheelFeedback(MotorInfo &motor, float elapsedSeconds)
{
    portENTER_CRITICAL(&motorMux);
    const unsigned long currentEdges = motor.motorEdges;
    portEXIT_CRITICAL(&motorMux);
    motor.motorMeasuredRPM = (currentEdges - motor.previousMotorEdges) * SECONDS_PER_MINUTE
                    / (motor.encoderEdgesPerWheelTurn * elapsedSeconds);
    motor.previousMotorEdges = currentEdges;

    // Encoder readings are telemetry only. Keep the feedback path for later.
    /*
    if (motor.motorTargetRPM == 0) {
        motor.motorDuty = 0;
        motor.motorIntegral = 0;
        return;
    }

    int requestedDirection = FORWARD;
    if (motor.motorTargetRPM < 0) {
        requestedDirection = BACKWARDS;
    }

    // motors.h changes direction after its coasting delay. Do not add power while waiting.
    if (motor.motorDirection != requestedDirection) {
        return;
    }

    // Keep measuring encoder RPM during testing, but bypass PI control.
    if (MOTOR_FULL_DUTY_TEST_MODE) {
        motor.motorIntegral = 0;
        motor.motorDuty = MOTOR_FULL_DUTY;
    } else {
        motor.motorDuty = calculateMotorDuty(motor, elapsedSeconds);
    }
    */
}


static void IRAM_ATTR countLeftEncoderPulse()
{
    portENTER_CRITICAL_ISR(&motorMux);
    ++leftMotorInfo.motorEdges;
    portEXIT_CRITICAL_ISR(&motorMux);
}

static void IRAM_ATTR countRightEncoderPulse()
{
    portENTER_CRITICAL_ISR(&motorMux);
    ++rightMotorInfo.motorEdges;
    portEXIT_CRITICAL_ISR(&motorMux);
}

void setupMotor()
{
    if (!ROBOT_MOTOR_IS_CONNECTED || motorReady) {
        return;
    }
    pinMode(MOTOR_PWMA_PIN, OUTPUT);
    digitalWrite(MOTOR_PWMA_PIN, LOW);
    setupWheel(leftMotorInfo);
    setupWheel(rightMotorInfo);
    digitalWrite(MOTOR_PWMA_PIN, HIGH);
    pinMode(LEFT_ENCODER_B_PIN, INPUT);
    pinMode(RIGHT_ENCODER_B_PIN, INPUT);
    pinMode(LEFT_ENCODER_PIN, INPUT);
    pinMode(RIGHT_ENCODER_PIN, INPUT);
    lastControlTime = millis();
    attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_PIN), countLeftEncoderPulse, RISING);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_PIN), countRightEncoderPulse, RISING);
    motorReady = true;
}

static float limitRPM(float rpm)
{
    if (!isfinite(rpm)) {
        return 0.0f;
    }
    return fmaxf(-MAX_WHEEL_SPEED_RPM, fminf(MAX_WHEEL_SPEED_RPM, rpm));
}

void updateMotor(const WebReading &webInput)
{
    if (!webInput.valid) {
        return;
    }
    leftMotorInfo.motorTargetRPM = limitRPM(webInput.leftRPM);
    rightMotorInfo.motorTargetRPM = limitRPM(webInput.rightRPM);

    // Report accepted requests even when the motor hardware is disconnected.
    motorReading.leftRequestedRPM = leftMotorInfo.motorTargetRPM;
    motorReading.rightRequestedRPM = rightMotorInfo.motorTargetRPM;
    if (!ROBOT_MOTOR_IS_CONNECTED || !motorReady) {
        return;
    }
    lastCommandReceivedTime = millis();
}

MotorReading readMotor()
{
    return motorReading;
}

void updateMotorControl()
{
    if (!ROBOT_MOTOR_IS_CONNECTED || !motorReady) {
        return;
    }
    const uint32_t now = millis();
    const uint32_t elapsedMs = now - lastControlTime;
    if (elapsedMs < MOTOR_UPDATE_INTERVAL_MS) {
        return;
    }
    lastControlTime = now;
    if (!ROBOT_IS_MOBILE || now - lastCommandReceivedTime >= COMMAND_TIMEOUT_MS) {
        leftMotorInfo.motorTargetRPM = 0;
        rightMotorInfo.motorTargetRPM = 0;
    }

    // Read encoders for telemetry, then apply raw duty independently of measured RPM.
    // applyMotorOutput handles stopping and the 250 ms reversal pause.
    const float elapsedSeconds = elapsedMs / 1000.0f;
    updateWheelFeedback(leftMotorInfo, elapsedSeconds);
    updateWheelFeedback(rightMotorInfo, elapsedSeconds);
    applyMotorOutput(leftMotorInfo);
    applyMotorOutput(rightMotorInfo);

    // Cache the effective targets (including timeout stops) and measured speeds.
    motorReading.leftRequestedRPM = leftMotorInfo.motorTargetRPM;
    motorReading.rightRequestedRPM = rightMotorInfo.motorTargetRPM;
    // Reuse the interrupt-safe snapshots taken by updateWheelFeedback.
    motorReading.leftEncoderCount = leftMotorInfo.previousMotorEdges;
    motorReading.rightEncoderCount = rightMotorInfo.previousMotorEdges;
    motorReading.leftObservedRPM = leftMotorInfo.motorMeasuredRPM;
    motorReading.rightObservedRPM = rightMotorInfo.motorMeasuredRPM;
}
