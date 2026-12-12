#include "motor.h"
#include <cmath>
#include "../../../robot.h"
#include <math.h>

// Shared control state. Adapted from the Lab 4.2 motor and feedback code.
static portMUX_TYPE motorMux = portMUX_INITIALIZER_UNLOCKED;

constexpr float SECONDS_PER_MINUTE = 60.0f;

// Wheel directions.
#define FORWARD 1
#define BACKWARDS (-1)

// Stop if no valid wheel-speed command arrives within this interval.
const unsigned long MOTOR_COMMAND_TIMEOUT_MS = 750;

// Let a wheel coast with PWM off before reversing direction.
const unsigned long MOTOR_REVERSE_DELAY_MS = 250;

// Time of the last accepted wheel-speed command, in milliseconds.
static unsigned long lastCommandReceivedTimeMs = 0;

// Save the most recent motor readings so readMotor() can return them.
static MotorReading motorReading{};

// Time of the last control update, used to measure the next interval.
static uint32_t lastControlTimeMs = 0;

// Keep each wheel's wiring, command, and feedback together.
struct MotorInfo {
    int motorPinA;
    int motorPinB;
    int motorPolarity;
    int motorChannel;
    int encoderPin;
    float encoderEdgesPerWheelTurn;

    // Requested speed and applied output.
    float motorTargetRpm = 0.0f; // Signed RPM; the sign selects direction.
    int motorDuty = 0;          // Duty percentage calculated by the PI controller.
    int motorPreviousDuty = 0;  // Duty percentage last written to the hardware.
    int motorDirection = FORWARD;

    // Startup boost and reversal timing.
    bool motorRunStarted = false;
    uint32_t motorStartTimeMs = 0;
    unsigned long motorStopTimeMs = 0;

    // Encoder measurements and accumulated PI error.
    float motorMeasuredRpm = 0; // Speed magnitude from encoder pulses.
    float motorIntegral = 0;    // Accumulated error in RPM-seconds.
    volatile unsigned long motorEdges = 0; // Updated by the encoder interrupt.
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
    // Configure both direction pins as outputs.
    pinMode(motor.motorPinA, OUTPUT);
    pinMode(motor.motorPinB, OUTPUT);

    // Keep both inputs low until setup is complete.
    digitalWrite(motor.motorPinA, LOW);
    digitalWrite(motor.motorPinB, LOW);

    // Separate LEDC channels let either direction input carry PWM.
    ledcAttachChannel(motor.motorPinA, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS, motor.motorChannel);
    ledcAttachChannel(motor.motorPinB, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS, motor.motorChannel + 1);

    // Set the duty cycles to 0 initially so there is no power
    ledcWrite(motor.motorPinA, 0);
    ledcWrite(motor.motorPinB, 0);
}

// Each rising encoder edge calls one of these handlers.
// Protect the count so the main loop cannot read it partway through an update.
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

// Set up the driver and encoder inputs during setup().
void setupMotor()
{
    if (!ROBOT_MOTOR_IS_CONNECTED) {
        return;
    }

    // Hold the driver asleep while its direction outputs are initialized.
    pinMode(MOTOR_PWMA_PIN, OUTPUT);
    digitalWrite(MOTOR_PWMA_PIN, LOW);
    setupWheel(leftMotorInfo);
    setupWheel(rightMotorInfo);
    digitalWrite(MOTOR_PWMA_PIN, HIGH);

    // Configure both encoder channels, then count rising edges on channel A.
    pinMode(LEFT_ENCODER_B_PIN, INPUT);
    pinMode(RIGHT_ENCODER_B_PIN, INPUT);
    pinMode(LEFT_ENCODER_PIN, INPUT);
    pinMode(RIGHT_ENCODER_PIN, INPUT);

    // Attach the interrupt handlers for the encoders
    attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_PIN), countLeftEncoderPulse, RISING);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_PIN), countRightEncoderPulse, RISING);

    // Start the first control interval from the time setup finishes.
    lastControlTimeMs = millis();
}

// Return the cached readings without accessing hardware.
MotorReading readMotor()
{
    return motorReading;
}

// Reject non-finite commands and keep requested speeds within the RPM limit.
static float limitRPM(float rpm)
{
    // If the requested RPM is infinite or NaN, treat it as a stop command.
    if (!isfinite(rpm)) {
        return 0.0f;
    }

    // Limit forward speed to the maximum allowed RPM.
    if (rpm > MAX_WHEEL_SPEED_RPM) {
        return MAX_WHEEL_SPEED_RPM;
    }

    // Reverse RPM is negative, so also limit its magnitude.
    if (rpm < -MAX_WHEEL_SPEED_RPM) {
        return -MAX_WHEEL_SPEED_RPM;
    }

    return rpm;
}

// Accept a fresh command and refresh the command timeout.
void updateMotorRPM(const MotorInput &motorInput)
{
    // If there is no fresh command, keep the existing targets.
    // updateMotorControl() will stop them if the last command expires.
    if (!motorInput.valid) {
        return;
    }

    // Otherwise, clamp and update motor targets
    leftMotorInfo.motorTargetRpm = limitRPM(motorInput.leftRpm);
    rightMotorInfo.motorTargetRpm = limitRPM(motorInput.rightRpm);

    // Save the accepted targets for the webpage. The control update later
    // replaces these with zero if the command timeout stops the motors.
    motorReading.leftRequestedRpm = leftMotorInfo.motorTargetRpm;
    motorReading.rightRequestedRpm = rightMotorInfo.motorTargetRpm;

    // Start a new timeout interval for this accepted command.
    lastCommandReceivedTimeMs = millis();
}

// PI output is a percentage. Limit the accumulated error and the PWM.
static float calculateMotorDuty(MotorInfo &motor, float elapsedSeconds)
{
    // A zero target means stop, so clear any error accumulated from earlier motion.
    if (motor.motorTargetRpm == 0) {
        motor.motorIntegral = 0;
        return 0;
    }

    // The encoder measures speed magnitude, so compare it with the absolute
    // target RPM. A positive error means the wheel needs to speed up.
    float error = fabsf(motor.motorTargetRpm) - motor.motorMeasuredRpm;

    // Add error over time so a persistent speed shortfall increases the duty.
    // Multiplying by seconds makes this account for the actual update interval.
    motor.motorIntegral += error * elapsedSeconds;

    // Limit the accumulated PI correction to the available duty range.
    const float MAX_INTEGRAL = MOTOR_INTEGRAL_LIMIT_PERCENT / MOTOR_KI;
    motor.motorIntegral = constrain(motor.motorIntegral, -MAX_INTEGRAL, MAX_INTEGRAL);
    float requestedDuty = MOTOR_KP * error + MOTOR_KI * motor.motorIntegral;
    requestedDuty = constrain(requestedDuty,
        0.0f, float(MAX_MOTOR_DUTY_PERCENT));

    return requestedDuty;
}

// Measure one wheel, then update its PI duty for applyMotorOutput().
// The reference updates the saved state for the selected wheel.
static void updateWheelFeedback(MotorInfo &motor, float elapsedSeconds)
{
    // Copy the pulse count while the encoder interrupt is excluded.
    portENTER_CRITICAL(&motorMux);
    const unsigned long currentEdges = motor.motorEdges;
    portEXIT_CRITICAL(&motorMux);

    // Subtract the previous count to get pulses since the last measurement.
    // Divide by edges per wheel turn and elapsed seconds, then convert to RPM.
    const float measuredRpm = (currentEdges - motor.previousMotorEdges) * SECONDS_PER_MINUTE
        / (motor.encoderEdgesPerWheelTurn * elapsedSeconds);
    motor.motorMeasuredRpm += MOTOR_SPEED_FILTER_ALPHA
        * (measuredRpm - motor.motorMeasuredRpm);
    motor.previousMotorEdges = currentEdges;

    // If the target is zero, clear the PI output and saved error.
    if (motor.motorTargetRpm == 0) {
        motor.motorDuty = 0;
        motor.motorIntegral = 0;
        return;
    }

    int requestedDirection = FORWARD;
    if (motor.motorTargetRpm < 0) {
        requestedDirection = BACKWARDS;
    }

    // Wait for applyMotorOutput() to complete the reversal before updating duty.
    if (motor.motorDirection != requestedDirection) {
        return;
    }

    // Use the measured speed to calculate the next duty percentage.
    // motorDuty is an integer, so this keeps the existing whole-percent output.
    // Do not integrate the intentional startup overspeed into the PI correction.
    if (!motor.motorRunStarted
        || millis() - motor.motorStartTimeMs < MOTOR_STARTUP_BOOST_MS) {
        motor.motorIntegral = 0;
        motor.motorDuty = MOTOR_STARTUP_BOOST_DUTY_PERCENT;
        return;
    }
    const int requestedDuty = lroundf(calculateMotorDuty(motor, elapsedSeconds));
    motor.motorDuty = constrain(requestedDuty,
        motor.motorPreviousDuty - MOTOR_DUTY_STEP_PERCENT,
        motor.motorPreviousDuty + MOTOR_DUTY_STEP_PERCENT);
    motor.motorDuty = constrain(motor.motorDuty,
        0, MAX_MOTOR_DUTY_PERCENT);
}

// Apply the wheel output, including stop, reversal delay, and startup boost.
static void applyMotorOutput(MotorInfo &motor)
{
    // Brake at zero RPM so a stopped wheel does not roll through a turn.
    if (motor.motorTargetRpm == 0) {
        motor.motorRunStarted = false;

        // Only record a new stop time when the duty changes from nonzero to zero.
        if (motor.motorPreviousDuty != 0) {
            motor.motorPreviousDuty = 0;
            motor.motorStopTimeMs = millis();
        }

        // The driver uses both inputs to decide what to do:
        // A LOW,  B LOW  -> coast
        // A HIGH, B LOW  -> drive in one direction
        // A LOW,  B HIGH -> drive in the other direction
        // A HIGH, B HIGH -> brake
        // So, let's set both inputs HIGH. This connects both motor terminals
        // to LOW inside the driver. The spinning motor generates a current
        // that resists its rotation, giving us dynamic braking.
        ledcWrite(motor.motorPinA, MOTOR_BRAKE);
        ledcWrite(motor.motorPinB, MOTOR_BRAKE);

        motor.motorDuty = 0;

        // Clear the accumulated error while the motor is stopped.
        motor.motorIntegral = 0;
        return;
    }

    // Positive RPM requests forward motion, negative RPM requests reverse.
    int requestedDirection = FORWARD;
    if (motor.motorTargetRpm < 0) {
        requestedDirection = BACKWARDS;
    }

    // A direction change needs a pause with PWM off before reversing.
    if (requestedDirection != motor.motorDirection) {
        motor.motorRunStarted = false;

        // Turn PWM off and record when we started coasting.
        // Skip this on later calls so the waiting period does not restart.
        if (motor.motorPreviousDuty != 0) {
            ledcWrite(motor.motorPinA, MOTOR_STOP);
            ledcWrite(motor.motorPinB, MOTOR_STOP);
            motor.motorPreviousDuty = 0;
            motor.motorStopTimeMs = millis();
        }

        motor.motorDuty = 0;

        // Clear accumulated error before driving in the new direction.
        motor.motorIntegral = 0;

        // Release any previous stop brake during the reversal delay.
        ledcWrite(motor.motorPinA, MOTOR_STOP);
        ledcWrite(motor.motorPinB, MOTOR_STOP);

        // Let the main loop continue while we wait for the reversal delay.
        if (millis() - motor.motorStopTimeMs < MOTOR_REVERSE_DELAY_MS) {
            return;
        }

        // The waiting period is over, so we can use the new direction.
        motor.motorDirection = requestedDirection;
    }

    // If this wheel is starting a new run, record when it begins moving.
    // We reach this only after any reversal delay has finished.
    if (!motor.motorRunStarted) {
        motor.motorRunStarted = true;
        motor.motorStartTimeMs = millis();
    }

    // Give the wheel extra duty briefly to help it start turning.
    // After that interval, use the duty calculated by the PI controller.
    // Fresh commands do not restart the boost while the wheel is already running.
    int outputDuty;
    if (millis() - motor.motorStartTimeMs < MOTOR_STARTUP_BOOST_MS) {
        outputDuty = MOTOR_STARTUP_BOOST_DUTY_PERCENT;
    } else {
        outputDuty = motor.motorDuty;
    }

    // If PI asks for no power, brake instead of letting the faster wheel pull us along.
    if (outputDuty == 0) {
        ledcWrite(motor.motorPinA, MOTOR_BRAKE);
        ledcWrite(motor.motorPinB, MOTOR_BRAKE);
        if (motor.motorPreviousDuty != 0) {
            motor.motorStopTimeMs = millis();
        }
        motor.motorPreviousDuty = 0;
        return;
    }

    // Account for the wiring polarity to decide which driver input to power.
    // A negative polarity swaps the electrical direction for the same command.
    const int electricalDirection = motor.motorDirection * motor.motorPolarity;
    int activePin;
    int inactivePin;
    if (electricalDirection > 0) {
        activePin = motor.motorPinA;
        inactivePin = motor.motorPinB;
    } else {
        activePin = motor.motorPinB;
        inactivePin = motor.motorPinA;
    }

    // Convert the duty percentage (0-100) to the PWM range (0-1023 at 10 bits).
    const int pwmDutyValue = LEDC_RESOLUTION * outputDuty / MOTOR_FULL_DUTY;

    // Turn the opposite input off before applying PWM to the selected input.
    ledcWrite(inactivePin, 0);
    ledcWrite(activePin, pwmDutyValue);

    // Remember the applied duty so a later stop or reversal can tell whether
    // power was on and record the start of the coasting interval only once.
    motor.motorPreviousDuty = outputDuty;
}

// Service feedback, motor output, and timeouts on every pass through loop().
void updateMotorControl()
{
    // If the motor is not connected, we just do nothing
    if (!ROBOT_MOTOR_IS_CONNECTED) {
        return;
    }

    const uint32_t nowMs = millis();
    const uint32_t elapsedMs = nowMs - lastControlTimeMs;

    // If not enough time has passed, leave the current PWM output in place.
    // The main loop can keep handling sensors and web requests while we wait.
    if (elapsedMs < MOTOR_UPDATE_INTERVAL_MS) {
        return;
    }

    // Stop when the latest command has expired.
    if (nowMs - lastCommandReceivedTimeMs >= MOTOR_COMMAND_TIMEOUT_MS) {
        leftMotorInfo.motorTargetRpm = 0;
        rightMotorInfo.motorTargetRpm = 0;
    }

    // First measure each wheel and calculate its new PI duty.
    // Then apply the output, including stops, startup boosts, and reversal delays.
    const float elapsedSeconds = elapsedMs / 1000.0f;
    updateWheelFeedback(leftMotorInfo, elapsedSeconds);
    updateWheelFeedback(rightMotorInfo, elapsedSeconds);
    applyMotorOutput(leftMotorInfo);
    applyMotorOutput(rightMotorInfo);

    // Cache the effective targets (including timeout stops) and measured speeds.
    motorReading.leftRequestedRpm = leftMotorInfo.motorTargetRpm;
    motorReading.rightRequestedRpm = rightMotorInfo.motorTargetRpm;

    // Reuse the interrupt-safe snapshots taken by updateWheelFeedback.
    motorReading.leftEncoderCount = leftMotorInfo.previousMotorEdges;
    motorReading.rightEncoderCount = rightMotorInfo.previousMotorEdges;
    motorReading.leftObservedRpm = leftMotorInfo.motorMeasuredRpm;
    motorReading.rightObservedRpm = rightMotorInfo.motorMeasuredRpm;

    // Record the last time we updated the motor control
    lastControlTimeMs = nowMs;
}

void EncoderMove::pause()
{
    // On the next command, give each wheel a fresh interval to start moving.
    checkingProgress = false;
}

bool EncoderMove::moveWheels(const MotorReading &motor, MotorInput &motorInput, float leftRpm, float rightRpm,
                             double leftTurns, double rightTurns)
{
    const uint32_t nowMs = millis();

    // The encoder totals keep growing between moves. Save where this move starts.
    if (!started) {
        startLeftCount = motor.leftEncoderCount;
        startRightCount = motor.rightEncoderCount;
        started = true;
    }

    // The state supplies wheel revolutions. Convert each target to the nearest
    // whole encoder edge using that wheel's calibration. The counts increase
    // in either direction, so turns are nonnegative and the RPM sign sets direction.
    const uint32_t leftTargetEdges = static_cast<uint32_t>(std::lround(leftTurns * LEFT_ENCODER_EDGES_PER_WHEEL_TURN));
    const uint32_t rightTargetEdges = static_cast<uint32_t>(std::lround(rightTurns * RIGHT_ENCODER_EDGES_PER_WHEEL_TURN));

    // Subtract the counts we saved on the first call to get this move's travel.
    // Unsigned subtraction still gives the elapsed edges if the counter wraps.
    const bool leftFinished = motor.leftEncoderCount - startLeftCount >= leftTargetEdges;
    const bool rightFinished = motor.rightEncoderCount - startRightCount >= rightTargetEdges;

    // Start a fresh stall interval on the first call and after a pause.
    // While moving, each new edge refreshes only that wheel's progress time.
    if (!checkingProgress || motor.leftEncoderCount != lastLeftCount) {
        lastLeftProgressMs = nowMs;
    }
    if (!checkingProgress || motor.rightEncoderCount != lastRightCount) {
        lastRightProgressMs = nowMs;
    }
    lastLeftCount = motor.leftEncoderCount;
    lastRightCount = motor.rightEncoderCount;
    checkingProgress = true;

    // A wheel that has reached its target is supposed to stop producing edges.
    // Check only wheels that still have travel left. If either stalls, remember
    // it so later encoder pulses cannot accidentally restart this move.
    if ((!leftFinished && nowMs - lastLeftProgressMs >= MOTOR_ENCODER_STALL_TIMEOUT_MS) ||
        (!rightFinished && nowMs - lastRightProgressMs >= MOTOR_ENCODER_STALL_TIMEOUT_MS)) {
        stalled = true;
    }

    // After a stall, hold both wheels stopped until the calling state resets the move.
    if (stalled) {
        motorInput.leftRpm = 0;
        motorInput.rightRpm = 0;
        return false;
    }

    // On a curved move the wheels can finish at different times. Stop each
    // wheel at its own target and let the other finish at its requested RPM.
    motorInput.leftRpm = leftFinished ? 0 : leftRpm;
    motorInput.rightRpm = rightFinished ? 0 : rightRpm;
    if (!leftFinished || !rightFinished) {
        return false;
    }

    // Both wheels have finished. Clear this move's saved counts and flags so
    // the state can start its next segment from a fresh reading.
    *this = {};
    return true;
}
