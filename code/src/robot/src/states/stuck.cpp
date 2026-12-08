#include "stuck.h"
#include "../../robot.h"
#include <cmath>

const char *const STUCK_STATUS_STRS[3] = {
    "RECOVERING",
    "FREED",
    "NOT_RECOVERABLE"
};

// Remember how we are backing out and how long we have asked the wheels to move.
static StuckStatus stuckStatus = StuckStatus::RECOVERING;
static MotorInput recoveryMotorInput{};
static uint32_t recoveryElapsedMs = 0;
static uint32_t lastUpdateMs = 0;
static bool recoveryMoving = false;

// Check forward travel and turns separately. A new movement starts a new check.
enum class CurrentMovementType {
    NONE,
    FORWARD,
    TURN_LEFT,
    TURN_RIGHT
};

static CurrentMovementType movementBeingChecked = CurrentMovementType::NONE;
static uint32_t stuckCheckStartMs = 0;
static std::pair<float, float> stuckCheckStartPosition{};
static float stuckCheckStartHeading = 0.0f;

void resetStuck() {
    // Start the next recovery with a fresh timer and a fresh movement check.
    movementBeingChecked = CurrentMovementType::NONE;
    recoveryElapsedMs = 0;
    recoveryMoving = false;
    stuckStatus = StuckStatus::RECOVERING;

    // Direct entry uses this reverse arc. Stall detection can select a different maneuver.
    recoveryMotorInput = {STUCK_RECOVERY_SPEED.first, STUCK_RECOVERY_SPEED.second, true};
}

StuckStatus stuck(const WebReading &webInput,
                  const PositionReading &position,
                  const StaminaReading &stamina,
                  const BeaconReading &beacon,
                  const MotorReading &motor,
                  const ArmsReading &arms,
                  const DistanceReading &distance,
                  const bool calledAsSubstate)
{
    // With the Top Hat connected, pause recovery until stamina is known.
    // Otherwise we need the position sensor 
    const bool requiredSensorsValid = position.front.valid &&
        (!ROBOT_TOPHAT_IS_CONNECTED || stamina.valid);

    // Keep the wheels stopped until we have the readings we need.
    MotorInput motorInput{};
    motorInput.valid = true;

    // Count only the interval for which the previous command drove the motors
    // (we ACTUALLY were trying to move, could be nullified from 0 stamina)
    const uint32_t nowMs = millis();
    if (recoveryMoving) {
        recoveryElapsedMs += nowMs - lastUpdateMs;
    }
    lastUpdateMs = nowMs;

    if (requiredSensorsValid) {
        switch (stuckStatus) {

            // Keep backing out or turning until the recovery timer runs out.
            case StuckStatus::RECOVERING: {
                if (recoveryElapsedMs >= STUCK_RECOVERY_TIME_MS) {
                    // Leave the wheels stopped and tell the caller we are done.
                    stuckStatus = StuckStatus::FREED;
                } else {
                    motorInput = recoveryMotorInput;
                }
                break;
            }

            // Finish recovery with the wheels stopped.
            case StuckStatus::FREED: {
                break;
            }

            case StuckStatus::NOT_RECOVERABLE: {
                break;
            }
        }
    }

    // Stop here if the Top Hat says we are out of stamina.
    if (ROBOT_TOPHAT_IS_CONNECTED && stamina.valid && stamina.points == 0) {
        motorInput.leftRpm = 0.0f;
        motorInput.rightRpm = 0.0f;
    }

    // Use the final wheel command to decide whether to count the next interval.
    updateMotorRPM(motorInput);
    recoveryMoving = motorInput.leftRpm != 0.0f || motorInput.rightRpm != 0.0f;

    // A parent state handles FREED itself. A standalone recovery returns control to the driver.
    if (stuckStatus == StuckStatus::FREED && !calledAsSubstate) {
        previousState = currentState;
        currentState = RobotState::MANUAL_CONTROL;
    }

    return stuckStatus;
}

static CurrentMovementType classifyMovement(const MotorInput &sent) {
    if (sent.leftRpm > 0 && sent.rightRpm > 0) {
        return CurrentMovementType::FORWARD;
    }
    if (sent.leftRpm < 0 && sent.rightRpm > 0) {
        return CurrentMovementType::TURN_LEFT;
    }
    if (sent.leftRpm > 0 && sent.rightRpm < 0) {
        return CurrentMovementType::TURN_RIGHT;
    }
    // Stops, reverse driving, and one-wheel pivots have no stall check.
    return CurrentMovementType::NONE;
}

bool checkBecameStuck(const MotorInput &sent,
                      const PositionReading &position,
                      const StaminaReading &stamina,
                      uint32_t nowMs)
{
    const CurrentMovementType movement = classifyMovement(sent);
    const bool turning = movement == CurrentMovementType::TURN_LEFT ||
                         movement == CurrentMovementType::TURN_RIGHT;
    const bool staminaAllowsMotion = !ROBOT_TOPHAT_IS_CONNECTED ||
                                     (stamina.valid && stamina.points > 0);
    const bool headingAvailable = position.allReadingsValid && std::isfinite(position.heading);

    // Discard the whole interval after a gap. A turn needs a usable heading,
    // while forward travel needs only the front Vive receiver.
    if (movement == CurrentMovementType::NONE || !staminaAllowsMotion ||
        !position.front.valid || (turning && !headingAvailable)) {
        movementBeingChecked = CurrentMovementType::NONE;
        return false;
    }

    // Take a fresh baseline on the first sample or when the motion changes.
    // Switching from a left turn to a right turn starts a new interval too.
    if (movement != movementBeingChecked) {
        movementBeingChecked = movement;
        stuckCheckStartMs = nowMs;
        stuckCheckStartPosition = {position.front.x, position.front.y};
        stuckCheckStartHeading = position.heading;
        return false;
    }
    if (nowMs - stuckCheckStartMs < STUCK_CHECK_INTERVAL_MS) {
        return false;
    }

    // Score this interval once. The next sample will establish a new baseline.
    movementBeingChecked = CurrentMovementType::NONE;
    if (turning) {
        // Reverse the turn if it stalled. Use the shortest angular difference
        // so crossing from 179 to -179 degrees counts as two degrees.
        recoveryMotorInput = {-sent.leftRpm, -sent.rightRpm, true};
        const float headingChange = std::remainder(position.heading - stuckCheckStartHeading, 360.0f);
        return std::fabs(headingChange) < STUCK_CHECK_MIN_HEADING_CHANGE_DEGREES;
    }

    // Back out to the right after a left curve, or to the left otherwise.
    if (sent.leftRpm < sent.rightRpm) {
        recoveryMotorInput = {STUCK_RECOVERY_SPEED.second, STUCK_RECOVERY_SPEED.first, true};
    } else {
        recoveryMotorInput = {STUCK_RECOVERY_SPEED.first, STUCK_RECOVERY_SPEED.second, true};
    }

    // Compare squared distances in raw Vive units to avoid a square root.
    const float dx = position.front.x - stuckCheckStartPosition.first;
    const float dy = position.front.y - stuckCheckStartPosition.second;
    return dx * dx + dy * dy < STUCK_CHECK_MIN_DISPLACEMENT * STUCK_CHECK_MIN_DISPLACEMENT;
}
