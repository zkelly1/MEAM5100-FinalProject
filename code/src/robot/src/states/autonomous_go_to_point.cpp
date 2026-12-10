#include "autonomous_go_to_point.h"
#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <utility>
#include "../../robot.h"
#include "../data/vive_calibration.h"
#include "../sensors/web_and_wifi/webserver.h"
#include "../sensors/motor/motor.h"

const char *const GO_TO_POINT_STATUS_STRS[GO_TO_POINT_STATUS_COUNT] = {
    "WAITING_FOR_GOAL",
    "MEASURING",
    "TURNING",
    "DRIVING",
    "ARRIVED",
    "LOST_VIVE",
    "GAVE_UP",
    "DRY_RUN"
};

namespace {

constexpr float PI_F = 3.14159265358979f;
constexpr float DEG_TO_RAD_F = PI_F / 180.0f;
constexpr float RAD_TO_DEG_F = 180.0f / PI_F;

// Distance the wheel rolls per counted encoder edge (about 0.49 mm with 70 mm wheels).
const float MM_PER_EDGE = PI_F * GOTO_WHEEL_DIAMETER_MM /
    (0.5f * (LEFT_ENCODER_EDGES_PER_WHEEL_TURN + RIGHT_ENCODER_EDGES_PER_WHEEL_TURN));

// Wheel surface speed at a given RPM, in mm per second.
float wheelSpeedMmPerS(float rpm)
{
    return rpm / 60.0f * PI_F * GOTO_WHEEL_DIAMETER_MM;
}

// Wrap an angle to -180..180 degrees.
float wrapDegrees(float degrees)
{
    return std::remainder(degrees, 360.0f);
}

// Format one line and print it with println, which both the ESP32 Serial and
// the Webots firmware build provide.
void logLine(const char *format, ...)
{
    char line[240];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    Serial.println(line);
}

// What the state is doing internally. The status shown on the page is separate,
// so a retry after a Vive dropout can keep showing LOST_VIVE while it measures.
enum class Phase : uint8_t { IDLE, MEASURE, TURN, DRIVE, DONE };
enum class LastMove : uint8_t { NONE, TURN, DRIVE };

Phase phase = Phase::IDLE;
GoToPointStatus status = GoToPointStatus::WAITING_FOR_GOAL;
LastMove lastMove = LastMove::NONE;
uint8_t corrections = 0;
uint8_t turnsInARow = 0;

// Goal, in raw Vive units (as sent) and in field millimeters.
bool haveGoal = false;
std::pair<int, int> goalVive{0, 0};
std::pair<double, double> goalMm{0.0, 0.0};

// Measurement window. Sums are raw Vive units, averaged before converting.
uint32_t phaseStartMs = 0;
bool haveSampleTimes = false;
uint32_t lastFrontSampleMs = 0;
uint32_t lastBackSampleMs = 0;
uint16_t samplesUsed = 0;
uint16_t samplesRejected = 0;
double sumFrontX = 0.0, sumFrontY = 0.0, sumBackX = 0.0, sumBackY = 0.0;
double sumSpacingMm = 0.0; // every sample, kept or not, for the Serial log

// Current move.
uint32_t startLeftEdges = 0;
uint32_t startRightEdges = 0;
uint32_t moveTimeoutMs = 0;
float turnDirection = 1.0f;   // +1 = left (counterclockwise), -1 = right
float turnTargetEdges = 0.0f; // average edges per wheel to finish the turn
float legMm = 0.0f;           // distance to drive on this leg
float distanceBeforeDriveMm = 0.0f; // goal distance measured just before the last drive leg

void beginMeasuring(uint32_t nowMs, GoToPointStatus shownStatus)
{
    phase = Phase::MEASURE;
    status = shownStatus;
    phaseStartMs = nowMs;
    haveSampleTimes = false;
    samplesUsed = 0;
    samplesRejected = 0;
    sumFrontX = sumFrontY = sumBackX = sumBackY = 0.0;
    sumSpacingMm = 0.0;
}

// Average receiver spacing seen in this window, for the Serial log.
float measuredSpacingMm()
{
    const uint32_t samples = static_cast<uint32_t>(samplesUsed) + samplesRejected;
    return samples ? static_cast<float>(sumSpacingMm / samples) : 0.0f;
}

// Read a raw Vive {x, y} goal from state.args.goal, if this command has one.
bool readGoal(const WebReading &webInput, std::pair<int, int> &goal)
{
    if (!webInput.valid) {
        return false;
    }
    JsonVariantConst value = webInput.args["goal"];
    if (!value.is<JsonArrayConst>()) {
        return false;
    }
    JsonArrayConst coordinates = value.as<JsonArrayConst>();
    if (coordinates.size() != 2 || !coordinates[0].is<int>() || !coordinates[1].is<int>()) {
        return false;
    }
    goal = {coordinates[0].as<int>(), coordinates[1].as<int>()};
    return true;
}

void startTurn(float errorDegrees, const MotorReading &motor, uint32_t nowMs)
{
    turnDirection = errorDegrees > 0.0f ? 1.0f : -1.0f;

    // In a pivot each wheel rolls an arc of (angle x half the track width).
    const float turnDegrees = std::max(0.0f, std::fabs(errorDegrees) - GOTO_TURN_COAST_DEGREES);
    const float arcMm = turnDegrees * DEG_TO_RAD_F * 0.5f * GOTO_TRACK_WIDTH_MM;
    turnTargetEdges = arcMm / MM_PER_EDGE;

    startLeftEdges = motor.leftEncoderCount;
    startRightEdges = motor.rightEncoderCount;

    // Give up on the move (and re-measure) if it takes twice as long as it should.
    const float expectedMs = 1000.0f * arcMm / wheelSpeedMmPerS(GOTO_TURN_RPM);
    moveTimeoutMs = static_cast<uint32_t>(2.0f * expectedMs) + 2000;

    phase = Phase::TURN;
    status = GoToPointStatus::TURNING;
    lastMove = LastMove::TURN;
    if (turnsInARow < UINT8_MAX) {
        ++turnsInARow;
    }
    phaseStartMs = nowMs;
}

void startDrive(float distanceMm, float goalDistanceMm, const MotorReading &motor, uint32_t nowMs)
{
    legMm = distanceMm;
    distanceBeforeDriveMm = goalDistanceMm;
    startLeftEdges = motor.leftEncoderCount;
    startRightEdges = motor.rightEncoderCount;

    const float expectedMs = 1000.0f * distanceMm / wheelSpeedMmPerS(GOTO_SLOW_RPM);
    moveTimeoutMs = static_cast<uint32_t>(2.0f * expectedMs) + 2000;

    phase = Phase::DRIVE;
    status = GoToPointStatus::DRIVING;
    lastMove = LastMove::DRIVE;
    turnsInARow = 0;
    phaseStartMs = nowMs;
}

// Use the averaged Vive readings to choose the next move.
void decideNextMove(const MotorReading &motor, uint32_t nowMs)
{
    const double n = samplesUsed;
    const double frontX = sumFrontX / n, frontY = sumFrontY / n;
    const double backX = sumBackX / n, backY = sumBackY / n;

    // Chassis heading in the field, from the same function Navigate and the
    // minimap use. It already removes the receivers' mounting angle.
    const float headingDegrees = static_cast<float>(
        viveRobotFieldHeading(backX, backY, frontX, frontY));
    const auto frontMm = viveToFieldMm(frontX, frontY);
    const auto backMm = viveToFieldMm(backX, backY);
    if (!std::isfinite(headingDegrees) || !std::isfinite(frontMm.first) ||
        !std::isfinite(frontMm.second) || !std::isfinite(backMm.first) ||
        !std::isfinite(backMm.second)) {
        logLine("GOTO could not get a pose from the Vive averages; retrying");
        beginMeasuring(nowMs, GoToPointStatus::LOST_VIVE);
        return;
    }
    const float h = headingDegrees * DEG_TO_RAD_F;

    // Track the axle midpoint, the point the robot pivots about, so turning in
    // place does not move it. Start at the receivers' midpoint and step back
    // to the axle using the measured offsets.
    const double midX = 0.5 * (frontMm.first + backMm.first);
    const double midY = 0.5 * (frontMm.second + backMm.second);
    const double axleX = midX - GOTO_RECEIVER_MID_AHEAD_OF_AXLE_MM * std::cos(h)
                              + GOTO_RECEIVER_MID_LEFT_OF_CENTER_MM * std::sin(h);
    const double axleY = midY - GOTO_RECEIVER_MID_AHEAD_OF_AXLE_MM * std::sin(h)
                              - GOTO_RECEIVER_MID_LEFT_OF_CENTER_MM * std::cos(h);

    const double dx = goalMm.first - axleX;
    const double dy = goalMm.second - axleY;
    const float distanceMm = static_cast<float>(std::hypot(dx, dy));
    const float bearingDegrees = std::atan2(dy, dx) * RAD_TO_DEG_F;
    const float errorDegrees = wrapDegrees(bearingDegrees - headingDegrees);

    logLine("GOTO pose x=%.0f y=%.0f mm heading=%.1f | goal x=%.0f y=%.0f | "
            "dist=%.0f mm bearing=%.1f error=%.1f deg | samples %u used, %u rejected, "
            "receivers %.0f mm apart",
            axleX, axleY, headingDegrees, goalMm.first, goalMm.second,
            distanceMm, bearingDegrees, errorDegrees,
            static_cast<unsigned>(samplesUsed), static_cast<unsigned>(samplesRejected),
            measuredSpacingMm());

    // Dry run: keep measuring and printing, never move.
    if (GOTO_DRY_RUN) {
        beginMeasuring(nowMs, GoToPointStatus::DRY_RUN);
        return;
    }

    if (distanceMm <= GOTO_ARRIVE_TOLERANCE_MM) {
        phase = Phase::DONE;
        status = GoToPointStatus::ARRIVED;
        logLine("GOTO arrived, %.0f mm from the goal", distanceMm);
        return;
    }

    // A drive leg that leaves us farther away means the heading is wrong,
    // most likely the receiver mounting angle. Stop instead of driving off.
    if (lastMove == LastMove::DRIVE && distanceMm > distanceBeforeDriveMm + GOTO_WRONG_WAY_MM) {
        phase = Phase::DONE;
        status = GoToPointStatus::GAVE_UP;
        logLine("GOTO stopped: the last leg moved away from the goal (%.0f -> %.0f mm). "
                "Check the receiver positions in vive_calibration.h.",
                distanceBeforeDriveMm, distanceMm);
        return;
    }

    if (++corrections > GOTO_MAX_CORRECTIONS) {
        phase = Phase::DONE;
        status = GoToPointStatus::GAVE_UP;
        logLine("GOTO gave up after %u corrections, %.0f mm from the goal",
                static_cast<unsigned>(GOTO_MAX_CORRECTIONS), distanceMm);
        return;
    }

    // Tighter tolerance right after a turn; looser after a drive leg, and much
    // looser near the goal, where a little Vive noise swings the bearing a lot.
    float alignTolerance = (lastMove == LastMove::DRIVE) ? GOTO_REALIGN_DEGREES
                                                         : GOTO_TURN_TOLERANCE_DEGREES;
    if (distanceMm < GOTO_NEAR_GOAL_MM) {
        alignTolerance = std::max(alignTolerance, GOTO_NEAR_GOAL_ALIGN_DEGREES);
    }

    // The receivers are close together, so the measured heading is noisy and a
    // very small pivot can overshoot. After a few turns in a row, drive a leg
    // if we are roughly lined up; the next check corrects what is left.
    if (turnsInARow >= GOTO_MAX_TRIM_TURNS) {
        alignTolerance = std::max(alignTolerance, GOTO_GOOD_ENOUGH_DEGREES);
    }

    if (std::fabs(errorDegrees) > alignTolerance) {
        logLine("GOTO turn %.1f deg", errorDegrees);
        startTurn(errorDegrees, motor, nowMs);
    } else {
        // Drive to the closest point along our current heading, at most one check distance.
        const float alongMm = distanceMm * std::cos(errorDegrees * DEG_TO_RAD_F);
        const float driveMm = std::min(alongMm, GOTO_CHECK_DISTANCE_MM);
        logLine("GOTO drive %.0f mm", driveMm);
        startDrive(driveMm, distanceMm, motor, nowMs);
    }
}

} // namespace

void resetGoToPoint()
{
    phase = Phase::IDLE;
    status = GoToPointStatus::WAITING_FOR_GOAL;
    lastMove = LastMove::NONE;
    corrections = 0;
    turnsInARow = 0;
    haveGoal = false;
    goalVive = {0, 0};
}

GoToPointStatus autonomous_go_to_point(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    const uint32_t nowMs = millis();

    // Stopped unless a move below sets the wheels. Sending this every loop
    // also keeps the motor watchdog from timing out.
    MotorInput motorInput{};
    motorInput.valid = true;

    // A new goal starts over with a fresh measurement.
    std::pair<int, int> requestedGoal;
    if (readGoal(webInput, requestedGoal) && (!haveGoal || requestedGoal != goalVive)) {
        const auto mm = viveToFieldMm(requestedGoal.first, requestedGoal.second);
        if (std::isfinite(mm.first) && std::isfinite(mm.second)) {
            goalVive = requestedGoal;
            goalMm = mm;
            haveGoal = true;
            corrections = 0;
            turnsInARow = 0;
            lastMove = LastMove::NONE;
            logLine("GOTO new goal raw (%d, %d) = field (%.0f, %.0f) mm",
                    goalVive.first, goalVive.second, goalMm.first, goalMm.second);
            beginMeasuring(nowMs, GOTO_DRY_RUN ? GoToPointStatus::DRY_RUN
                                               : GoToPointStatus::MEASURING);
        }
    }

    // With no stamina (or no Top Hat reading) the wheels must stay stopped.
    // Hold the trip here and take a fresh measurement once we can move again,
    // so the wait does not use up move timeouts or correction cycles.
    if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0)) {
        if (phase == Phase::MEASURE || phase == Phase::TURN || phase == Phase::DRIVE) {
            beginMeasuring(nowMs, GOTO_DRY_RUN ? GoToPointStatus::DRY_RUN
                                               : GoToPointStatus::MEASURING);
        }
        updateMotorRPM(motorInput);
        return status;
    }

    switch (phase) {
        case Phase::IDLE:
        case Phase::DONE:
            break;

        case Phase::MEASURE: {
            // Let the robot stop rocking, and let the Vive driver's median
            // filter fill with readings taken at rest, before trusting it.
            const uint32_t elapsedMs = nowMs - phaseStartMs;
            if (elapsedMs < GOTO_SETTLE_MS) {
                break;
            }

            // Add a sample each time either receiver reports a new reading.
            // position.lastUpdateMs changes every poll, even with no new data.
            const bool newReading = !haveSampleTimes ||
                position.front.lastUpdateMs != lastFrontSampleMs ||
                position.back.lastUpdateMs != lastBackSampleMs;
            if (position.allReadingsValid && newReading) {
                haveSampleTimes = true;
                lastFrontSampleMs = position.front.lastUpdateMs;
                lastBackSampleMs = position.back.lastUpdateMs;
                const auto front = viveToFieldMm(position.front.x, position.front.y);
                const auto back = viveToFieldMm(position.back.x, position.back.y);
                const double spacingMm = std::hypot(front.first - back.first,
                                                    front.second - back.second);

                if (std::isfinite(spacingMm)) {
                    sumSpacingMm += spacingMm;
                }

                // A sample whose receivers look the wrong distance apart is a bad reading.
                const bool spacingOk = GOTO_SPACING_TOLERANCE_MM <= 0.0f ||
                    std::fabs(spacingMm - GOTO_RECEIVER_SPACING_MM) <= GOTO_SPACING_TOLERANCE_MM;

                if (std::isfinite(spacingMm) && spacingOk) {
                    sumFrontX += position.front.x;
                    sumFrontY += position.front.y;
                    sumBackX += position.back.x;
                    sumBackY += position.back.y;
                    ++samplesUsed;
                } else {
                    ++samplesRejected;
                }
            }

            const uint32_t samplingMs = elapsedMs - GOTO_SETTLE_MS;
            if (samplingMs >= GOTO_MEASURE_MS && samplesUsed >= GOTO_MIN_SAMPLES) {
                decideNextMove(motor, nowMs);
            } else if (samplingMs >= GOTO_MEASURE_TIMEOUT_MS) {
                logLine("GOTO lost Vive: %u used, %u rejected samples; receivers looked %.0f mm "
                        "apart, expected %.0f; retrying",
                        static_cast<unsigned>(samplesUsed), static_cast<unsigned>(samplesRejected),
                        measuredSpacingMm(), GOTO_RECEIVER_SPACING_MM);
                beginMeasuring(nowMs, GoToPointStatus::LOST_VIVE);
            }
            break;
        }

        case Phase::TURN: {
            // Single-channel encoders count both directions, so each wheel's
            // count just grows while it turns.
            const uint32_t leftEdges = motor.leftEncoderCount - startLeftEdges;
            const uint32_t rightEdges = motor.rightEncoderCount - startRightEdges;
            const float turnedEdges = 0.5f * (static_cast<float>(leftEdges) + static_cast<float>(rightEdges));

            if (turnedEdges >= turnTargetEdges || nowMs - phaseStartMs >= moveTimeoutMs) {
                beginMeasuring(nowMs, GoToPointStatus::MEASURING);
                break;
            }

            // Positive turnDirection turns left: left wheel back, right wheel forward.
            motorInput.leftRpm = -turnDirection * GOTO_TURN_RPM;
            motorInput.rightRpm = turnDirection * GOTO_TURN_RPM;
            break;
        }

        case Phase::DRIVE: {
            const uint32_t leftEdges = motor.leftEncoderCount - startLeftEdges;
            const uint32_t rightEdges = motor.rightEncoderCount - startRightEdges;
            const float traveledMm = 0.5f * (static_cast<float>(leftEdges) + static_cast<float>(rightEdges)) * MM_PER_EDGE;
            const float remainingMm = legMm - traveledMm;

            if (remainingMm <= 0.0f || nowMs - phaseStartMs >= moveTimeoutMs) {
                beginMeasuring(nowMs, GoToPointStatus::MEASURING);
                break;
            }

            // Slow down for the end of the leg so the stop is short.
            const float baseRpm = remainingMm < GOTO_SLOW_DOWN_MM ? GOTO_SLOW_RPM : GOTO_DRIVE_RPM;

            // Keep straight: if the left wheel has rolled further, slow it and speed up the right.
            const float countDifference = static_cast<float>(leftEdges) - static_cast<float>(rightEdges);
            const float correctionRpm = std::max(-GOTO_STRAIGHT_MAX_CORRECTION_RPM,
                std::min(GOTO_STRAIGHT_MAX_CORRECTION_RPM, GOTO_STRAIGHT_KP_RPM_PER_EDGE * countDifference));

            motorInput.leftRpm = baseRpm - correctionRpm;
            motorInput.rightRpm = baseRpm + correctionRpm;
            break;
        }
    }

    updateMotorRPM(motorInput);
    return status;
}
