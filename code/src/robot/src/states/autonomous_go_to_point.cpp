#include "autonomous_go_to_point.h"
#include "autonomous_go_to_point_avoid.h"
#include "go_to_point_core.h"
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
#include "../sensors/distance_sensors/distance_sensors.h"

// This file runs two states that share one measure / turn / drive cycle:
// AUTONOMOUS_GO_TO_POINT, and AUTONOMOUS_GO_TO_POINT_AVOID, which adds the
// obstacle sidestep described in autonomous_go_to_point_avoid.h. Other states
// can run the same cycle through the functions in go_to_point_core.h.

// The settings states 8 and 9 drive with.
const GoToPointProfile GO_TO_POINT_STANDARD_PROFILE = {
    GOTO_TURN_RPM, GOTO_DRIVE_RPM, GOTO_SLOW_RPM, GOTO_SLOW_DOWN_MM,
    GOTO_CHECK_DISTANCE_MM, 0.0f, GOTO_ARRIVE_TOLERANCE_MM, GOTO_TURN_COAST_DEGREES,
    GOTO_SETTLE_MS, GOTO_MEASURE_MS, GOTO_MAX_CORRECTIONS, true
};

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

const char *const GO_TO_POINT_AVOID_STATUS_STRS[GO_TO_POINT_AVOID_STATUS_COUNT] = {
    "WAITING_FOR_GOAL",
    "MEASURING",
    "TURNING",
    "DRIVING",
    "ARRIVED",
    "LOST_VIVE",
    "GAVE_UP",
    "DRY_RUN",
    "OBSTACLE_AHEAD",
    "SIDESTEPPING",
    "BOXED_IN"
};

// The plain state reports the first eight statuses under the same numbers.
static_assert(static_cast<uint8_t>(GoToPointAvoidStatus::DRY_RUN) ==
              static_cast<uint8_t>(GoToPointStatus::DRY_RUN) &&
              static_cast<uint8_t>(GoToPointAvoidStatus::ARRIVED) ==
              static_cast<uint8_t>(GoToPointStatus::ARRIVED),
              "GoToPointAvoidStatus must start with the GoToPointStatus values");

namespace {

using Status = GoToPointAvoidStatus;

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
// CHECK_SIDE is the pause after turning aside, before a sidestep.
enum class Phase : uint8_t { IDLE, MEASURE, TURN, DRIVE, CHECK_SIDE, DONE };
enum class LastMove : uint8_t { NONE, TURN, DRIVE, SIDESTEP };

// What the current move is for. TRIP is the full cycle to a goal point; the
// others are the single moves offered in go_to_point_core.h.
enum class Mode : uint8_t { TRIP, MEASURE, FACE, TURN_BY, DRIVE_BY };

Phase phase = Phase::IDLE;
Mode mode = Mode::TRIP;
GoToPointProfile profile = GO_TO_POINT_STANDARD_PROFILE;
Status status = Status::WAITING_FOR_GOAL;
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
bool goalLeg = false;         // the current drive leg heads for a trip's goal
float legTraveledMm = 0.0f;   // encoder travel on the current drive leg
float pendingGoalDistanceMm = 0.0f; // goal distance when the current turn toward the goal began
float faceHeadingDegrees = 0.0f;    // target of a FACE move
float faceToleranceDegrees = GOTO_TURN_TOLERANCE_DEGREES; // how close a FACE move must get
float driveByRpm = 0.0f;      // speed of a DRIVE_BY move
bool driveByReverse = false;  // a DRIVE_BY move backward
uint32_t lastStepMs = 0;      // time of the previous loop, to pause a move's timeout

// Pose kept between Vive readings: the last measured pose, turned and moved
// along by what the encoders say has happened since.
GoToPointPose lastPose;
GoToPointPose reckonedPose;

// Obstacle avoidance (AUTONOMOUS_GO_TO_POINT_AVOID only).
bool avoidObstacles = false;
bool turningAside = false;     // the current turn faces a sidestep, not the goal
bool sidestepLeg = false;      // the current drive leg is a sidestep
int8_t dodgeSide = 0;          // +1 = stepping left, -1 = right, 0 = not dodging
bool triedOtherSide = false;   // the first side picked was blocked
bool extraStepTaken = false;   // dodging right: the extra step after the front cleared
uint8_t sidesteps = 0;         // sidesteps used for this goal

// Front-sensor tracking during drive legs toward the goal. Up close the
// sensor's cone only covers the robot's right third, so an object ahead of the
// middle or left drops out of view as we close in. While an object is in view
// we keep the closest reading of it. If it then leaves the cone, or the reading
// grows although we are driving toward it, its near edge is hidden: that point
// is remembered and counted down with the encoders. Distances along the path
// are kept on an odometer that adds up the drive legs toward the goal.
constexpr float NOTHING_MM = 1.0e9f;
float odometerBaseMm = 0.0f;      // travel toward the goal before the current leg
bool tracking = false;            // following an object in the front-top sensor
float closestSeenMm = 0.0f;       // closest reading of it
float closestSeenAtMm = 0.0f;     // odometer when that reading was taken
float lastSeenMm = 0.0f;          // latest reading of it
float lastSeenAtMm = 0.0f;        // odometer when that reading was taken
uint8_t objectSamples = 0;        // readings of it in a row
uint32_t lastFrontTofMs = 0;      // timestamp of the last front-top sample used
float rememberedAtMm = NOTHING_MM; // odometer at which the sensor would reach a remembered object
bool turnedSinceLeg = false;      // a turn toward the goal has happened since the last drive leg
bool blockedByMemory = false;     // the current dodge started from a remembered object

void beginMeasuring(uint32_t nowMs, Status shownStatus)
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

// A time-of-flight reading that shows something closer than limitMm.
// A failed reading is unknown, so it does not count as an obstacle.
bool closerThan(const TimeOfFlightReading &reading, float limitMm)
{
    return reading.valid && reading.status == TimeOfFlightStatus::WALL_DETECTED &&
           reading.distanceMm < limitMm;
}

// A working reading that shows nothing closer than limitMm.
bool clearBeyond(const TimeOfFlightReading &reading, float limitMm)
{
    return reading.valid && !closerThan(reading, limitMm);
}

// Reading for the Serial log: millimeters, 9999 for nothing seen, -1 for a failed sensor.
int loggedMm(const TimeOfFlightReading &reading)
{
    if (!reading.valid) {
        return -1;
    }
    return reading.status == TimeOfFlightStatus::WALL_DETECTED ? reading.distanceMm : 9999;
}

// Distance from a field point to the nearest field wall.
float roomToWallsMm(double x, double y)
{
    return static_cast<float>(std::min(std::min(x, static_cast<double>(MAP_FIELD_LENGTH_MM) - x),
                                       std::min(y, static_cast<double>(MAP_FIELD_WIDTH_MM) - y)));
}

void startTurn(float errorDegrees, const MotorReading &motor, uint32_t nowMs)
{
    turnDirection = errorDegrees > 0.0f ? 1.0f : -1.0f;

    // In a pivot each wheel rolls an arc of (angle x half the track width).
    const float turnDegrees = std::max(0.0f, std::fabs(errorDegrees) - profile.turnCoastDegrees);
    const float arcMm = turnDegrees * DEG_TO_RAD_F * 0.5f * GOTO_TRACK_WIDTH_MM;
    turnTargetEdges = arcMm / MM_PER_EDGE;

    startLeftEdges = motor.leftEncoderCount;
    startRightEdges = motor.rightEncoderCount;

    // Give up on the move (and re-measure) if it takes twice as long as it should.
    const float expectedMs = 1000.0f * arcMm / wheelSpeedMmPerS(profile.turnRpm);
    moveTimeoutMs = static_cast<uint32_t>(2.0f * expectedMs) + 2000;

    phase = Phase::TURN;
    status = Status::TURNING;
    lastMove = LastMove::TURN;
    turningAside = false;
    turnedSinceLeg = true;
    reckonedPose.headingDegrees = wrapDegrees(reckonedPose.headingDegrees + errorDegrees);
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

    const float expectedMs = 1000.0f * distanceMm / wheelSpeedMmPerS(profile.slowRpm);
    moveTimeoutMs = static_cast<uint32_t>(2.0f * expectedMs) + 2000;

    phase = Phase::DRIVE;
    status = Status::DRIVING;
    lastMove = LastMove::DRIVE;
    sidestepLeg = false;
    goalLeg = false;
    legTraveledMm = 0.0f;
    turnsInARow = 0;
    phaseStartMs = nowMs;

    turnedSinceLeg = false;
}

// Forget everything the front sensor has been following, and restart the odometer.
void clearFrontTracking()
{
    tracking = false;
    objectSamples = 0;
    rememberedAtMm = NOTHING_MM;
    odometerBaseMm = 0.0f;
}

// Distance still to go to a remembered object, or NOTHING_MM.
float rememberedDistanceMm(float odometerMm)
{
    return rememberedAtMm < NOTHING_MM ? rememberedAtMm - odometerMm : NOTHING_MM;
}

// Remember the closest reading of the object being followed.
void rememberFollowedObject(float odometerMm, const char *why)
{
    const float reachedAtMm = closestSeenAtMm + closestSeenMm;
    if (objectSamples >= GOTO_AVOID_MEMORY_MIN_SAMPLES && reachedAtMm < rememberedAtMm) {
        rememberedAtMm = reachedAtMm;
        logLine("GOTO remembering something %.0f mm ahead (%s)", reachedAtMm - odometerMm, why);
    }
}

// The front-top reading if it shows something worth following, else NOTHING_MM.
float followableReadingMm(const DistanceReading &distance)
{
    const TimeOfFlightReading &front = distance.frontTop;
    if (!front.valid || front.status != TimeOfFlightStatus::WALL_DETECTED ||
        front.distanceMm >= GOTO_AVOID_MEMORY_RANGE_MM) {
        return NOTHING_MM;
    }

    // Driving along a wall on the right, the edge of the cone sees that wall
    // at a steady distance. Work out that distance from the right side sensor
    // and only follow things clearly nearer than it.
    if (distance.right.valid && distance.right.status == TimeOfFlightStatus::WALL_DETECTED) {
        const float sideWallMm = (distance.right.distanceMm + GOTO_AVOID_SIDE_SENSOR_INSET_MM) /
            std::sin(GOTO_AVOID_CONE_HALF_ANGLE_DEGREES * DEG_TO_RAD_F);
        if (front.distanceMm >= sideWallMm - GOTO_AVOID_SIDE_WALL_MARGIN_MM) {
            return NOTHING_MM;
        }
    }
    return static_cast<float>(front.distanceMm);
}

// Follow the front-top sensor during a drive leg toward the goal. Returns the
// distance to the nearest thing ahead: what the sensor reads now, or an object
// whose near edge has left its cone.
float frontDistanceWhileDriving(const DistanceReading &distance, float odometerMm)
{
    const TimeOfFlightReading &front = distance.frontTop;
    const float seenMm = front.valid && front.status == TimeOfFlightStatus::WALL_DETECTED
        ? static_cast<float>(front.distanceMm) : NOTHING_MM;
    if (!GOTO_AVOID_REMEMBER_LOST_OBJECTS) {
        return seenMm;
    }

    if (front.valid && front.lastUpdateMs != lastFrontTofMs) {
        lastFrontTofMs = front.lastUpdateMs;
        const float followMm = followableReadingMm(distance);
        const bool near = followMm < NOTHING_MM;

        if (tracking) {
            // Where the last reading puts the object now.
            const float expectedMm = lastSeenMm - (odometerMm - lastSeenAtMm);
            if (!near || followMm > expectedMm + GOTO_AVOID_VANISH_JUMP_MM) {
                // The sensor sees nothing near, or well past it: it left the cone.
                rememberFollowedObject(odometerMm, "it left the sensor's view");
                tracking = false;
                objectSamples = 0;
            } else if (followMm > closestSeenMm + GOTO_AVOID_HIDDEN_MARGIN_MM) {
                // The reading grew although we drove toward it: we are seeing
                // farther along the object, and its near edge is out of view.
                rememberFollowedObject(odometerMm, "its near edge left the sensor's view");
            }
        }

        if (near) {
            if (!tracking || followMm < closestSeenMm) {
                closestSeenMm = followMm;
                closestSeenAtMm = odometerMm;
            }
            lastSeenMm = followMm;
            lastSeenAtMm = odometerMm;
            tracking = true;
            if (objectSamples < UINT8_MAX) {
                ++objectSamples;
            }
        }
    }

    return std::min(seenMm, rememberedDistanceMm(odometerMm));
}

// Stopped between moves: check on the object the sensor was following.
void checkFollowedObjectAtRest(const DistanceReading &distance)
{
    if (!GOTO_AVOID_REMEMBER_LOST_OBJECTS || !tracking || !distance.frontTop.valid) {
        return;
    }
    const float followMm = followableReadingMm(distance);
    if (followMm <= lastSeenMm + GOTO_AVOID_VANISH_JUMP_MM) {
        return; // Still in view.
    }
    if (turnedSinceLeg) {
        // The turn swung the cone off it. It is still there.
        rememberFollowedObject(odometerBaseMm, "it left the sensor's view in the turn");
    }
    // Otherwise it disappeared while we stood still, so it moved away.
    tracking = false;
    objectSamples = 0;
}

// Pick the side to step toward: +1 = left, -1 = right.
int8_t chooseDodgeSide(double axleX, double axleY, float headingRadians,
                       const DistanceReading &distance)
{
    // First the side sensors: if only one side shows room, take it.
    const bool leftOpen = clearBeyond(distance.left, GOTO_AVOID_SIDE_CLEAR_MM);
    const bool rightOpen = clearBeyond(distance.right, GOTO_AVOID_SIDE_CLEAR_MM);
    if (leftOpen != rightOpen) {
        logLine("GOTO dodge %s: side sensors read left %d, right %d mm",
                leftOpen ? "left" : "right", loggedMm(distance.left), loggedMm(distance.right));
        return leftOpen ? 1 : -1;
    }
    if (GOTO_AVOID_PREFER_LEFT) {
        logLine("GOTO dodge left: side sensors agree (left %d, right %d mm), and passing "
                "on the left keeps the object on the front sensor's side",
                loggedMm(distance.left), loggedMm(distance.right));
        return 1;
    }

    // Otherwise the side whose sidestep spot is farther from the field walls.
    // Left of the heading is (-sin, cos).
    const double stepX = -std::sin(headingRadians) * GOTO_AVOID_SIDESTEP_MM;
    const double stepY = std::cos(headingRadians) * GOTO_AVOID_SIDESTEP_MM;
    const float leftRoomMm = roomToWallsMm(axleX + stepX, axleY + stepY);
    const float rightRoomMm = roomToWallsMm(axleX - stepX, axleY - stepY);
    const bool goLeft = leftRoomMm >= rightRoomMm;
    logLine("GOTO dodge %s: side sensors agree (left %d, right %d mm); room to the walls "
            "is %.0f mm on the left, %.0f on the right",
            goLeft ? "left" : "right", loggedMm(distance.left), loggedMm(distance.right),
            leftRoomMm, rightRoomMm);
    return goLeft ? 1 : -1;
}

// Turn 90 degrees toward the dodge side; the sidestep follows once the turn is done.
void startSidestep(double axleX, double axleY, float headingRadians,
                   const DistanceReading &distance, const MotorReading &motor, uint32_t nowMs)
{
    if (sidesteps >= GOTO_AVOID_MAX_SIDESTEPS) {
        phase = Phase::DONE;
        status = Status::GAVE_UP;
        logLine("GOTO gave up: still blocked after %u sidesteps",
                static_cast<unsigned>(GOTO_AVOID_MAX_SIDESTEPS));
        return;
    }
    if (dodgeSide == 0) {
        if (blockedByMemory) {
            // The object left the sensor's cone, on one side or the other.
            // Stepping left is safe in both cases; stepping right is not.
            logLine("GOTO dodge left: the object is out of the sensor's view");
            dodgeSide = 1;
        } else {
            dodgeSide = chooseDodgeSide(axleX, axleY, headingRadians, distance);
        }
        triedOtherSide = false;
    }
    // The sidestep moves us off the line the object was followed on.
    clearFrontTracking();
    blockedByMemory = false;
    ++sidesteps;
    logLine("GOTO sidestep %u to the %s", static_cast<unsigned>(sidesteps),
            dodgeSide > 0 ? "left" : "right");
    startTurn(90.0f * dodgeSide, motor, nowMs);
    turningAside = true;
    status = Status::SIDESTEPPING;
}

// How far to drive on a leg toward a goal that is toGoalMm away: one check
// distance at most, unless a little more finishes the trip.
float legLengthMm(float toGoalMm)
{
    return toGoalMm <= profile.checkDistanceMm + profile.finalStretchMm
        ? toGoalMm : profile.checkDistanceMm;
}

// Work out the axle midpoint and chassis heading from a pair of raw Vive
// readings (front receiver, back receiver).
GoToPointPose poseFromVive(double frontX, double frontY, double backX, double backY)
{
    GoToPointPose pose;

    // Chassis heading in the field, from the same function Navigate and the
    // minimap use. It already removes the receivers' mounting angle.
    const float headingDegrees = static_cast<float>(
        viveRobotFieldHeading(backX, backY, frontX, frontY));
    const auto frontMm = viveToFieldMm(frontX, frontY);
    const auto backMm = viveToFieldMm(backX, backY);
    if (!std::isfinite(headingDegrees) || !std::isfinite(frontMm.first) ||
        !std::isfinite(frontMm.second) || !std::isfinite(backMm.first) ||
        !std::isfinite(backMm.second)) {
        return pose;
    }
    const float h = headingDegrees * DEG_TO_RAD_F;

    // Track the axle midpoint, the point the robot pivots about, so turning in
    // place does not move it. Start at the receivers' midpoint and step back
    // to the axle using the measured offsets.
    const double midX = 0.5 * (frontMm.first + backMm.first);
    const double midY = 0.5 * (frontMm.second + backMm.second);
    pose.xMm = midX - GOTO_RECEIVER_MID_AHEAD_OF_AXLE_MM * std::cos(h)
                    + GOTO_RECEIVER_MID_LEFT_OF_CENTER_MM * std::sin(h);
    pose.yMm = midY - GOTO_RECEIVER_MID_AHEAD_OF_AXLE_MM * std::sin(h)
                    - GOTO_RECEIVER_MID_LEFT_OF_CENTER_MM * std::cos(h);
    pose.headingDegrees = headingDegrees;
    pose.valid = true;
    return pose;
}

// Use the averaged Vive readings to choose the next move.
void decideNextMove(const MotorReading &motor, const DistanceReading &distance, uint32_t nowMs)
{
    const double n = samplesUsed;
    const double frontX = sumFrontX / n, frontY = sumFrontY / n;
    const double backX = sumBackX / n, backY = sumBackY / n;

    const GoToPointPose pose = poseFromVive(frontX, frontY, backX, backY);
    if (!pose.valid) {
        logLine("GOTO could not get a pose from the Vive averages; retrying");
        beginMeasuring(nowMs, Status::LOST_VIVE);
        return;
    }
    lastPose = pose;
    reckonedPose = pose;
    const double axleX = pose.xMm, axleY = pose.yMm;
    const float headingDegrees = pose.headingDegrees;
    const float h = headingDegrees * DEG_TO_RAD_F;

    // Single moves that only need the pose.
    if (mode == Mode::MEASURE || mode == Mode::FACE) {
        const float faceErrorDegrees = wrapDegrees(faceHeadingDegrees - headingDegrees);
        logLine("GOTO pose x=%.0f y=%.0f mm heading=%.1f | samples %u used, %u rejected, "
                "receivers %.0f mm apart",
                axleX, axleY, headingDegrees, static_cast<unsigned>(samplesUsed),
                static_cast<unsigned>(samplesRejected), measuredSpacingMm());
        if (GOTO_DRY_RUN) {
            beginMeasuring(nowMs, Status::DRY_RUN);
            return;
        }
        const bool faced = std::fabs(faceErrorDegrees) <= faceToleranceDegrees;
        if (mode == Mode::MEASURE || faced) {
            phase = Phase::DONE;
            status = Status::ARRIVED;
        } else if (++corrections > profile.maxCorrections) {
            phase = Phase::DONE;
            status = Status::GAVE_UP;
            logLine("GOTO gave up turning to heading %.1f", faceHeadingDegrees);
        } else {
            logLine("GOTO turn %.1f deg to face %.1f", faceErrorDegrees, faceHeadingDegrees);
            startTurn(faceErrorDegrees, motor, nowMs);
        }
        return;
    }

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
    if (avoidObstacles) {
        logLine("GOTO tof front-top=%d left=%d right=%d mm (9999 = nothing seen, -1 = no reading)",
                loggedMm(distance.frontTop), loggedMm(distance.left), loggedMm(distance.right));
    }

    // Dry run: keep measuring and printing, never move.
    if (GOTO_DRY_RUN) {
        beginMeasuring(nowMs, Status::DRY_RUN);
        return;
    }

    if (distanceMm <= profile.arriveToleranceMm) {
        phase = Phase::DONE;
        status = Status::ARRIVED;
        logLine("GOTO arrived, %.0f mm from the goal", distanceMm);
        return;
    }

    // A drive leg that leaves us farther away means the heading is wrong,
    // most likely the receiver mounting angle. Stop instead of driving off.
    // Sidesteps are meant to leave the line, so they are not checked.
    if (lastMove == LastMove::DRIVE && distanceMm > distanceBeforeDriveMm + GOTO_WRONG_WAY_MM) {
        phase = Phase::DONE;
        status = Status::GAVE_UP;
        logLine("GOTO stopped: the last leg moved away from the goal (%.0f -> %.0f mm). "
                "Check the receiver positions in vive_calibration.h.",
                distanceBeforeDriveMm, distanceMm);
        return;
    }

    const uint8_t maxCorrections = avoidObstacles
        ? std::max(GOTO_AVOID_MAX_CORRECTIONS, profile.maxCorrections) : profile.maxCorrections;
    if (++corrections > maxCorrections) {
        phase = Phase::DONE;
        status = Status::GAVE_UP;
        logLine("GOTO gave up after %u corrections, %.0f mm from the goal",
                static_cast<unsigned>(maxCorrections), distanceMm);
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
        // What the front sensor followed is only good along the line we were driving.
        if (std::fabs(errorDegrees) > GOTO_AVOID_MEMORY_TURN_DEGREES) {
            clearFrontTracking();
        }
        logLine("GOTO turn %.1f deg", errorDegrees);
        pendingGoalDistanceMm = distanceMm;
        startTurn(errorDegrees, motor, nowMs);
        return;
    }

    // We are facing the goal. Before driving, check what is in the way.
    if (avoidObstacles) {
        // Blocked only if the object is nearer than the goal: when the axle
        // reaches the goal, the sensor will have closed in by distanceMm.
        const bool blocked = closerThan(distance.frontTop, GOTO_AVOID_CLEAR_MM) &&
            distance.frontTop.distanceMm - distanceMm < GOTO_AVOID_GOAL_CLEARANCE_MM;
        // An object that left the sensor's cone still counts until we step around it.
        checkFollowedObjectAtRest(distance);
        const float rememberedMm = rememberedDistanceMm(odometerBaseMm);
        const bool rememberedBlock = !blocked && rememberedMm < GOTO_AVOID_CLEAR_MM &&
            rememberedMm - distanceMm < GOTO_AVOID_GOAL_CLEARANCE_MM;
        if (blocked || rememberedBlock) {
            if (blocked) {
                logLine("GOTO blocked: front-top reads %d mm", loggedMm(distance.frontTop));
            } else {
                logLine("GOTO blocked: something out of the sensor's view is about %.0f mm ahead",
                        rememberedMm);
            }
            blockedByMemory = rememberedBlock;
            extraStepTaken = false;
            startSidestep(axleX, axleY, h, distance, motor, nowMs);
            return;
        }

        // Dodging right, the sensor on the right corner clears the object
        // before the robot's left half does. Step over once more.
        if (GOTO_AVOID_EXTRA_STEP_WHEN_RIGHT && dodgeSide < 0 && !extraStepTaken) {
            logLine("GOTO front is clear; one more step right so the left side clears too");
            extraStepTaken = true;
            startSidestep(axleX, axleY, h, distance, motor, nowMs);
            return;
        }
    }

    // Drive to the closest point along our current heading, at most one check distance.
    const float alongMm = distanceMm * std::cos(errorDegrees * DEG_TO_RAD_F);
    const float driveMm = legLengthMm(alongMm);
    logLine("GOTO drive %.0f mm", driveMm);
    startDrive(driveMm, distanceMm, motor, nowMs);
    goalLeg = true;
}

// The side we turned toward has no room. Try the other side once, then stop.
void otherSideOrBoxedIn(const MotorReading &motor, const DistanceReading &distance, uint32_t nowMs)
{
    if (triedOtherSide) {
        phase = Phase::DONE;
        status = Status::BOXED_IN;
        logLine("GOTO boxed in: no room to sidestep on either side (front-top reads %d mm)",
                loggedMm(distance.frontTop));
        return;
    }
    triedOtherSide = true;
    logLine("GOTO no room to the %s (front-top reads %d mm); trying the other side",
            dodgeSide > 0 ? "left" : "right", loggedMm(distance.frontTop));

    // Keep turning the same way, so the front swings around the back, away
    // from the obstacle, and ends up facing the opposite side.
    const float sameWay = 180.0f * dodgeSide;
    dodgeSide = static_cast<int8_t>(-dodgeSide);
    startTurn(sameWay, motor, nowMs);
    turningAside = true;
    status = Status::SIDESTEPPING;
}

void resetAll()
{
    phase = Phase::IDLE;
    status = Status::WAITING_FOR_GOAL;
    lastMove = LastMove::NONE;
    corrections = 0;
    turnsInARow = 0;
    haveGoal = false;
    goalVive = {0, 0};
    turningAside = false;
    sidestepLeg = false;
    dodgeSide = 0;
    triedOtherSide = false;
    extraStepTaken = false;
    sidesteps = 0;
    blockedByMemory = false;
    turnedSinceLeg = false;
    mode = Mode::TRIP;
    profile = GO_TO_POINT_STANDARD_PROFILE;
    goalLeg = false;
    legTraveledMm = 0.0f;
    clearFrontTracking();
}

// Add the travel of a drive leg that is ending to the reckoned pose.
void reckonLeg()
{
    const float h = reckonedPose.headingDegrees * DEG_TO_RAD_F;
    const float signedMm = (mode == Mode::DRIVE_BY && driveByReverse) ? -legTraveledMm : legTraveledMm;
    reckonedPose.xMm += signedMm * std::cos(h);
    reckonedPose.yMm += signedMm * std::sin(h);
    legTraveledMm = 0.0f;
}

Status stepCore(const PositionReading &position,
                const StaminaReading &stamina,
                const MotorReading &motor,
                const DistanceReading &distance);

Status runGoToPoint(const WebReading &webInput,
                    const PositionReading &position,
                    const StaminaReading &stamina,
                    const MotorReading &motor,
                    const DistanceReading &distance,
                    const bool avoid)
{
    const uint32_t nowMs = millis();
    avoidObstacles = avoid;

    // A new goal starts over with a fresh measurement.
    std::pair<int, int> requestedGoal;
    if (readGoal(webInput, requestedGoal) && (!haveGoal || requestedGoal != goalVive)) {
        const auto mm = viveToFieldMm(requestedGoal.first, requestedGoal.second);
        if (std::isfinite(mm.first) && std::isfinite(mm.second)) {
            resetAll();
            goalVive = requestedGoal;
            goalMm = mm;
            haveGoal = true;
            logLine("GOTO new goal raw (%d, %d) = field (%.0f, %.0f) mm",
                    goalVive.first, goalVive.second, goalMm.first, goalMm.second);
            beginMeasuring(nowMs, GOTO_DRY_RUN ? Status::DRY_RUN : Status::MEASURING);
        }
    }

    return stepCore(position, stamina, motor, distance);
}

// One loop of the current move. Sends the motor command.
Status stepCore(const PositionReading &position,
                const StaminaReading &stamina,
                const MotorReading &motor,
                const DistanceReading &distance)
{
    const uint32_t nowMs = millis();
    const uint32_t sinceLastStepMs = nowMs - lastStepMs;
    lastStepMs = nowMs;

    // Stopped unless a move below sets the wheels. Sending this every loop
    // also keeps the motor watchdog from timing out.
    MotorInput motorInput{};
    motorInput.valid = true;

    // At zero stamina the wheels must stay stopped. A missing Top Hat reading
    // only stops them if GOTO_STOP_WITHOUT_TOPHAT_READING says so.
    // Hold the trip here and take a fresh measurement once we can move again,
    // so the wait does not use up move timeouts or correction cycles.
    const bool outOfStamina = stamina.valid && stamina.points == 0;
    const bool noReading = GOTO_STOP_WITHOUT_TOPHAT_READING && !stamina.valid;
    if (ROBOT_TOPHAT_IS_CONNECTED && (outOfStamina || noReading)) {
        if (mode == Mode::TURN_BY || mode == Mode::DRIVE_BY) {
            // Encoder-only moves pick up where they stopped; pause their timeout.
            phaseStartMs += sinceLastStepMs;
        } else if (phase != Phase::IDLE && phase != Phase::DONE) {
            beginMeasuring(nowMs, GOTO_DRY_RUN ? Status::DRY_RUN : Status::MEASURING);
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
            if (elapsedMs < profile.settleMs) {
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

            const uint32_t samplingMs = elapsedMs - profile.settleMs;
            if (samplingMs >= profile.measureMs && samplesUsed >= GOTO_MIN_SAMPLES) {
                decideNextMove(motor, distance, nowMs);
            } else if (samplingMs >= GOTO_MEASURE_TIMEOUT_MS) {
                logLine("GOTO lost Vive: %u used, %u rejected samples; receivers looked %.0f mm "
                        "apart, expected %.0f; retrying",
                        static_cast<unsigned>(samplesUsed), static_cast<unsigned>(samplesRejected),
                        measuredSpacingMm(), GOTO_RECEIVER_SPACING_MM);
                beginMeasuring(nowMs, Status::LOST_VIVE);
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
                if (turningAside) {
                    // Facing the sidestep direction: pause, then look ahead.
                    turningAside = false;
                    phase = Phase::CHECK_SIDE;
                    phaseStartMs = nowMs;
                } else if (mode == Mode::TURN_BY) {
                    phase = Phase::DONE;
                    status = Status::ARRIVED;
                } else if (mode == Mode::TRIP && !profile.measureAfterTurn && !avoidObstacles) {
                    // Trust the encoder turn and drive; the Vive check after
                    // the leg corrects what the turn got wrong.
                    const float driveMm = legLengthMm(pendingGoalDistanceMm);
                    logLine("GOTO drive %.0f mm", driveMm);
                    startDrive(driveMm, pendingGoalDistanceMm, motor, nowMs);
                    goalLeg = true;
                } else {
                    beginMeasuring(nowMs, Status::MEASURING);
                }
                break;
            }

            // Positive turnDirection turns left: left wheel back, right wheel forward.
            motorInput.leftRpm = -turnDirection * profile.turnRpm;
            motorInput.rightRpm = turnDirection * profile.turnRpm;
            break;
        }

        case Phase::CHECK_SIDE: {
            // Stopped, facing the sidestep direction. Wait for the robot to
            // settle and for a front reading taken at rest.
            const uint32_t elapsedMs = nowMs - phaseStartMs;
            if (elapsedMs < profile.settleMs) {
                break;
            }
            const float neededMm = GOTO_AVOID_SIDESTEP_MM + GOTO_AVOID_SIDESTEP_MARGIN_MM;
            if (clearBeyond(distance.frontTop, neededMm)) {
                logLine("GOTO sidestep %.0f mm (front-top reads %d mm)",
                        GOTO_AVOID_SIDESTEP_MM, loggedMm(distance.frontTop));
                startDrive(GOTO_AVOID_SIDESTEP_MM, 0.0f, motor, nowMs);
                sidestepLeg = true;
                lastMove = LastMove::SIDESTEP;
                status = Status::SIDESTEPPING;
            } else if (distance.frontTop.valid ||
                       elapsedMs >= profile.settleMs + GOTO_AVOID_SENSOR_WAIT_MS) {
                // Something is in the way, or the sensor never answered.
                otherSideOrBoxedIn(motor, distance, nowMs);
            }
            break;
        }

        case Phase::DRIVE: {
            const uint32_t leftEdges = motor.leftEncoderCount - startLeftEdges;
            const uint32_t rightEdges = motor.rightEncoderCount - startRightEdges;
            const float traveledMm = 0.5f * (static_cast<float>(leftEdges) + static_cast<float>(rightEdges)) * MM_PER_EDGE;
            const float remainingMm = legMm - traveledMm;
            legTraveledMm = traveledMm;

            if (mode == Mode::DRIVE_BY) {
                // A plain encoder move, forward or backward, with no Vive check after it.
                if (remainingMm <= 0.0f || nowMs - phaseStartMs >= moveTimeoutMs) {
                    reckonLeg();
                    phase = Phase::DONE;
                    status = Status::ARRIVED;
                    break;
                }
                const float rpm = remainingMm < profile.slowDownMm
                    ? std::min(driveByRpm, profile.slowRpm) : driveByRpm;
                const float difference = static_cast<float>(leftEdges) - static_cast<float>(rightEdges);
                const float correction = std::max(-GOTO_STRAIGHT_MAX_CORRECTION_RPM,
                    std::min(GOTO_STRAIGHT_MAX_CORRECTION_RPM, GOTO_STRAIGHT_KP_RPM_PER_EDGE * difference));
                const float direction = driveByReverse ? -1.0f : 1.0f;
                motorInput.leftRpm = direction * (rpm - correction);
                motorInput.rightRpm = direction * (rpm + correction);
                break;
            }

            if (avoidObstacles && sidestepLeg) {
                // Cut the sidestep short rather than run into something.
                if (closerThan(distance.frontTop, GOTO_AVOID_SIDESTEP_MARGIN_MM)) {
                    logLine("GOTO sidestep cut short: front-top reads %d mm",
                            loggedMm(distance.frontTop));
                    beginMeasuring(nowMs, Status::MEASURING);
                    break;
                }
            } else if (avoidObstacles) {
                // Stop for an object that is nearer than the goal. The sensor
                // closes in on it by the distance still to drive to the goal.
                const float goalRemainingMm = distanceBeforeDriveMm - traveledMm;
                const float aheadMm = frontDistanceWhileDriving(distance, odometerBaseMm + traveledMm);
                if (aheadMm < GOTO_AVOID_STOP_MM &&
                    aheadMm - goalRemainingMm < GOTO_AVOID_GOAL_CLEARANCE_MM) {
                    logLine("GOTO obstacle ahead: %.0f mm (front-top reads %d mm); stopping to look",
                            aheadMm, loggedMm(distance.frontTop));
                    odometerBaseMm += traveledMm;
                    beginMeasuring(nowMs, Status::OBSTACLE_AHEAD);
                    break;
                }
            }

            if (remainingMm <= 0.0f || nowMs - phaseStartMs >= moveTimeoutMs) {
                // A leg toward the goal that finishes unblocked ends the dodge.
                if (!sidestepLeg) {
                    dodgeSide = 0;
                    triedOtherSide = false;
                    extraStepTaken = false;
                    odometerBaseMm += traveledMm;
                }
                beginMeasuring(nowMs, Status::MEASURING);
                break;
            }

            // Slow down for the end of the leg so the stop is short.
            const float baseRpm = remainingMm < profile.slowDownMm ? profile.slowRpm : profile.driveRpm;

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

// Start a move for another state: clear the last one and take its settings.
void beginMove(Mode newMode, const GoToPointProfile &newProfile)
{
    const GoToPointPose keptPose = lastPose;
    const GoToPointPose keptReckoned = reckonedPose;
    resetAll();
    lastPose = keptPose;
    reckonedPose = keptReckoned;
    mode = newMode;
    profile = newProfile;
    haveGoal = true;
    goalVive = {-1, -1};
    lastStepMs = millis();
}

} // namespace

void goToPointBeginMeasure(const GoToPointProfile &newProfile)
{
    beginMove(Mode::MEASURE, newProfile);
    beginMeasuring(millis(), GOTO_DRY_RUN ? Status::DRY_RUN : Status::MEASURING);
}

void goToPointBeginTrip(double xMm, double yMm, const GoToPointProfile &newProfile,
                        bool avoid)
{
    beginMove(Mode::TRIP, newProfile);
    avoidObstacles = avoid;
    goalMm = {xMm, yMm};
    logLine("GOTO trip to field (%.0f, %.0f) mm", xMm, yMm);
    beginMeasuring(millis(), GOTO_DRY_RUN ? Status::DRY_RUN : Status::MEASURING);
}

void goToPointBeginFacing(float headingDegrees, const GoToPointProfile &newProfile,
                          float toleranceDegrees)
{
    beginMove(Mode::FACE, newProfile);
    avoidObstacles = false;
    faceHeadingDegrees = headingDegrees;
    faceToleranceDegrees = toleranceDegrees;
    beginMeasuring(millis(), GOTO_DRY_RUN ? Status::DRY_RUN : Status::MEASURING);
}

void goToPointBeginTurnBy(float degrees, const GoToPointProfile &newProfile)
{
    beginMove(Mode::TURN_BY, newProfile);
    avoidObstacles = false;
    if (GOTO_DRY_RUN || std::fabs(degrees) < 0.5f) {
        phase = Phase::DONE;
        status = Status::ARRIVED;
        return;
    }
    startTurn(degrees, readMotor(), millis());
}

void goToPointBeginDriveBy(float distanceMm, float rpm, const GoToPointProfile &newProfile)
{
    beginMove(Mode::DRIVE_BY, newProfile);
    avoidObstacles = false;
    if (GOTO_DRY_RUN || std::fabs(distanceMm) < 1.0f) {
        phase = Phase::DONE;
        status = Status::ARRIVED;
        return;
    }
    driveByRpm = std::fabs(rpm);
    driveByReverse = distanceMm < 0.0f;
    startDrive(std::fabs(distanceMm), 0.0f, readMotor(), millis());
    // Allow for the speed this move actually uses.
    const float expectedMs = 1000.0f * std::fabs(distanceMm) /
        wheelSpeedMmPerS(std::max(1.0f, std::min(driveByRpm, profile.slowRpm)));
    moveTimeoutMs = static_cast<uint32_t>(2.0f * expectedMs) + 2000;
}

void goToPointStop()
{
    if (phase == Phase::DRIVE) {
        reckonLeg();
    }
    phase = Phase::IDLE;
    status = Status::WAITING_FOR_GOAL;
    MotorInput stopped{};
    stopped.valid = true;
    updateMotorRPM(stopped);
}

GoToPointAvoidStatus goToPointStep(const PositionReading &position,
                                   const StaminaReading &stamina,
                                   const MotorReading &motor,
                                   const DistanceReading &distance)
{
    return stepCore(position, stamina, motor, distance);
}

GoToPointPose goToPointLastPose()
{
    return lastPose;
}

GoToPointPose goToPointEstimatedPose()
{
    GoToPointPose pose = reckonedPose;
    if (phase == Phase::DRIVE) {
        const float h = pose.headingDegrees * DEG_TO_RAD_F;
        const float signedMm = (mode == Mode::DRIVE_BY && driveByReverse) ? -legTraveledMm : legTraveledMm;
        pose.xMm += signedMm * std::cos(h);
        pose.yMm += signedMm * std::sin(h);
    }
    return pose;
}

float goToPointLegRemainingMm()
{
    return (phase == Phase::DRIVE && goalLeg) ? distanceBeforeDriveMm - legTraveledMm : -1.0f;
}

GoToPointPose goToPointPoseFromVive(double frontX, double frontY, double backX, double backY)
{
    return poseFromVive(frontX, frontY, backX, backY);
}

void resetGoToPoint()
{
    resetAll();
}

void resetGoToPointAvoid()
{
    resetAll();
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
    // Without avoidance only the first eight statuses are ever reported.
    return static_cast<GoToPointStatus>(
        runGoToPoint(webInput, position, stamina, motor, distance, false));
}

GoToPointAvoidStatus autonomous_go_to_point_avoid(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    return runGoToPoint(webInput, position, stamina, motor, distance, true);
}
