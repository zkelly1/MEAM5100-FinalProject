#include "autonomous_cube_run.h"
#include "go_to_point_core.h"
#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "../../robot.h"
#include "../data/mapInfo.h"
#include "../sensors/motor/motor.h"
#include "../sensors/arms/arms.h"
#include "../sensors/distance_sensors/distance_sensors.h"

const char *const CUBE_RUN_STATUS_STRS[CUBE_RUN_STATUS_COUNT] = {
    "LOCATING",
    "SEARCHING",
    "GRABBING",
    "CARRYING",
    "LINING_UP",
    "APPROACHING_GOAL",
    "KICKING",
    "BACKING_OUT",
    "DONE",
    "GAVE_UP",
    "LOST_VIVE",
    "DRY_RUN"
};

namespace {

constexpr float MM_PER_INCH = 25.4f;
constexpr float DEG_TO_RAD_F = 3.14159265358979f / 180.0f;
constexpr float RAD_TO_DEG_F = 180.0f / 3.14159265358979f;

// Carrying a cube and returning: fast, with long legs between Vive checks.
const GoToPointProfile TRANSIT_PROFILE = {
    CUBE_RUN_TURN_RPM, CUBE_RUN_DRIVE_RPM, CUBE_RUN_SLOW_RPM, CUBE_RUN_SLOW_DOWN_MM,
    CUBE_RUN_CHECK_DISTANCE_MM, CUBE_RUN_FINAL_STRETCH_MM, CUBE_RUN_WAYPOINT_TOLERANCE_MM, CUBE_RUN_TURN_COAST_DEGREES,
    CUBE_RUN_SETTLE_MS, CUBE_RUN_MEASURE_MS, 40, false
};

// Searching: a little slower, and a whole lane in one leg.
const GoToPointProfile MOW_PROFILE = {
    CUBE_RUN_TURN_RPM, CUBE_RUN_MOW_RPM, CUBE_RUN_SLOW_RPM, CUBE_RUN_SLOW_DOWN_MM,
    CUBE_RUN_MOW_CHECK_DISTANCE_MM, CUBE_RUN_FINAL_STRETCH_MM, CUBE_RUN_WAYPOINT_TOLERANCE_MM, CUBE_RUN_TURN_COAST_DEGREES,
    CUBE_RUN_SETTLE_MS, CUBE_RUN_MEASURE_MS, 40, false
};

// Getting to the spot in front of the goal: same speed, tighter finish.
const GoToPointProfile CARRY_PROFILE = {
    CUBE_RUN_TURN_RPM, CUBE_RUN_DRIVE_RPM, CUBE_RUN_SLOW_RPM, CUBE_RUN_SLOW_DOWN_MM,
    CUBE_RUN_CHECK_DISTANCE_MM, CUBE_RUN_FINAL_STRETCH_MM, CUBE_RUN_APPROACH_TOLERANCE_MM, CUBE_RUN_TURN_COAST_DEGREES,
    CUBE_RUN_SETTLE_MS, CUBE_RUN_MEASURE_MS, 40, false
};

// Pointing at the goal: slow pivots, each one checked with the Vive.
const GoToPointProfile LINE_UP_PROFILE = {
    CUBE_RUN_AIM_TURN_RPM, CUBE_RUN_SLOW_RPM, CUBE_RUN_SLOW_RPM, CUBE_RUN_SLOW_DOWN_MM,
    CUBE_RUN_CHECK_DISTANCE_MM, 0.0f, CUBE_RUN_APPROACH_TOLERANCE_MM, GOTO_TURN_COAST_DEGREES,
    CUBE_RUN_SETTLE_MS, GOTO_MEASURE_MS, 5, true
};

enum class Step : uint8_t {
    LOCATE, SEARCH, GRAB_LOOK, GRAB_TURN, GRAB_DRIVE, CARRY, LINE_UP, DRIVE_IN, AIM,
    KICK_OUT, KICK_TUCK, BACK_OUT, DONE, GAVE_UP
};

Step step = Step::LOCATE;
bool started = false;
CubeRunStatus status = CubeRunStatus::LOCATING;
char statusText[40] = "LOCATING 0/3";

// Where we are scoring.
bool awayIsBlue = true;
GoToPointPose lineUpPose;       // axle position and heading to line up at
double openingXMm = 0.0, openingYMm = 0.0; // where the goal's centerline meets the wall
uint8_t scored = 0;
uint8_t kicksThisVisit = 0;
uint8_t visitsThisCube = 0;
uint8_t tripRetries = 0;

// Search pattern.
int laneCount = 1;
int waypoint = 0;               // two per lane: its start end, then its far end
bool firstLaneStartsHigh = false;
uint8_t passes = 0;
uint8_t skipsInARow = 0;
bool resumePending = false;     // go back to where the last cube was picked up first
double resumeXMm = 0.0, resumeYMm = 0.0;

// Cube in the pocket (cube-bay sensor).
bool hasCube = false;
uint8_t pocketYes = 0, pocketNo = 0;
uint32_t lastPocketMs = 0;

// Cube spotted ahead (front-bottom sees it, front-top does not).
uint8_t spotCount = 0;
uint32_t lastSpotMs = 0;
uint32_t spotCooldownUntilMs = 0;
float spotDistanceMm = 0.0f;

uint32_t stepStartMs = 0;
bool aimChecked = false;        // the aim before kicking has been redone from a Vive reading
float scoopDegrees = SCOOP_TUCKED;

void logLine(const char *format, ...)
{
    char line[200];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    Serial.println(line);
}

bool sees(const TimeOfFlightReading &reading)
{
    return reading.valid && reading.status == TimeOfFlightStatus::WALL_DETECTED;
}

bool closerThan(const TimeOfFlightReading &reading, float limitMm)
{
    return sees(reading) && reading.distanceMm < limitMm;
}

// Follow the cube-bay sensor. Needs a few readings in a row either way.
void updatePocket(const DistanceReading &distance)
{
    const TimeOfFlightReading &bay = distance.cubeBay;
    if (!bay.valid || bay.lastUpdateMs == lastPocketMs) {
        return;
    }
    lastPocketMs = bay.lastUpdateMs;
    if (closerThan(bay, CUBE_RUN_POCKET_CUBE_MM)) {
        pocketNo = 0;
        if (pocketYes < UINT8_MAX) ++pocketYes;
    } else {
        pocketYes = 0;
        if (pocketNo < UINT8_MAX) ++pocketNo;
    }
    if (pocketYes >= CUBE_RUN_POCKET_SAMPLES) {
        hasCube = true;
    } else if (pocketNo >= CUBE_RUN_POCKET_SAMPLES) {
        hasCube = false;
    }
}

// Lane 0 is the first one mowed: the one nearest the far goal, or nearest
// the start end, as CUBE_RUN_START_NEAR_GOAL says. The blue end is at high X.
double laneXMm(int lane)
{
    const bool fromHighX = awayIsBlue == CUBE_RUN_START_NEAR_GOAL;
    const float xIn = fromHighX ? CUBE_RUN_MOW_X_MAX_IN - lane * CUBE_RUN_LANE_SPACING_IN
                                : CUBE_RUN_MOW_X_MIN_IN + lane * CUBE_RUN_LANE_SPACING_IN;
    return xIn * MM_PER_INCH;
}

// Waypoints alternate: the near end of a lane, then its far end. Each lane
// starts at the end the last one finished at.
void waypointMm(int index, double &xMm, double &yMm)
{
    const int lane = index / 2;
    const bool laneStartsHigh = (lane % 2 == 0) ? firstLaneStartsHigh : !firstLaneStartsHigh;
    const bool atLaneStart = index % 2 == 0;
    const bool high = atLaneStart ? laneStartsHigh : !laneStartsHigh;
    xMm = laneXMm(lane);
    yMm = (high ? CUBE_RUN_MOW_Y_MAX_IN : CUBE_RUN_MOW_Y_MIN_IN) * MM_PER_INCH;
}

// After scoring, go back to where a lane run was interrupted.
void rememberResumeSpot(const GoToPointPose &here)
{
    const bool laneRun = !resumePending && waypoint % 2 == 1;
    if (laneRun) {
        resumeXMm = here.xMm;
        resumeYMm = here.yMm;
        resumePending = true;
    }
}

void beginSearchTrip()
{
    double xMm, yMm;
    if (resumePending) {
        xMm = resumeXMm;
        yMm = resumeYMm;
    } else {
        waypointMm(waypoint, xMm, yMm);
    }
    // Lane runs use the mowing speed; getting to a lane uses the transit speed.
    const bool laneRun = !resumePending && waypoint % 2 == 1;
    goToPointBeginTrip(xMm, yMm, laneRun ? MOW_PROFILE : TRANSIT_PROFILE,
                       laneRun ? false : CUBE_RUN_AVOID_IN_TRANSIT);
    spotCount = 0;
    step = Step::SEARCH;
}

// Move on to the next waypoint. Returns false when the search is used up.
bool nextWaypoint()
{
    if (resumePending) {
        resumePending = false;
        return true;
    }
    if (++waypoint >= 2 * laneCount) {
        waypoint = 0;
        if (++passes >= CUBE_RUN_SEARCH_PASSES) {
            logLine("CUBE gave up: no cube found in %u sweeps", static_cast<unsigned>(passes));
            return false;
        }
        logLine("CUBE finished a sweep with no cube; starting over");
    }
    return true;
}

void beginCarry()
{
    tripRetries = 0;
    goToPointBeginTrip(lineUpPose.xMm, lineUpPose.yMm, CARRY_PROFILE, CUBE_RUN_AVOID_IN_TRANSIT);
    step = Step::CARRY;
}

void giveUp(const char *why)
{
    logLine("CUBE gave up: %s", why);
    goToPointStop();
    step = Step::GAVE_UP;
}

// Work out which goal is the far one and where to line up for it.
bool chooseLineUp(const GoToPointPose &startPose)
{
    awayIsBlue = startPose.xMm < 0.5f * MAP_FIELD_LENGTH_MM;

    const int *front = awayIsBlue ? CUBE_RUN_BLUE_LINEUP_FRONT_VIVE : CUBE_RUN_RED_LINEUP_FRONT_VIVE;
    const int *back = awayIsBlue ? CUBE_RUN_BLUE_LINEUP_BACK_VIVE : CUBE_RUN_RED_LINEUP_BACK_VIVE;
    if (front[0] != 0 && front[1] != 0 && back[0] != 0 && back[1] != 0) {
        lineUpPose = goToPointPoseFromVive(front[0], front[1], back[0], back[1]);
        if (lineUpPose.valid) {
            logLine("CUBE %s low goal, taught line-up spot x=%.0f y=%.0f mm heading=%.1f",
                    awayIsBlue ? "blue" : "red", lineUpPose.xMm, lineUpPose.yMm,
                    lineUpPose.headingDegrees);
            return true;
        }
    }

    // Default: on the goal's centerline from mapInfo.h, square to the end wall.
    const char *name = awayIsBlue ? "blue low" : "red low";
    double centerYMm = 0.5 * MAP_FIELD_WIDTH_MM;
    for (const MapGoals &goal : MAP_GOALS) {
        if (std::strcmp(goal.name, name) == 0) {
            centerYMm = (goal.coordinates.second - MAP_VIVE_MIN_COORD) /
                static_cast<double>(MAP_VIVE_MAX_COORD - MAP_VIVE_MIN_COORD) * MAP_FIELD_WIDTH_MM;
        }
    }
    const double fromWallMm = CUBE_RUN_APPROACH_FRONT_FROM_WALL_IN * MM_PER_INCH +
                              CUBE_RUN_FRONT_AHEAD_OF_AXLE_MM;
    lineUpPose.xMm = awayIsBlue ? MAP_FIELD_LENGTH_MM - fromWallMm : fromWallMm;
    lineUpPose.yMm = centerYMm;
    lineUpPose.headingDegrees = awayIsBlue ? 0.0f : 180.0f;
    lineUpPose.valid = true;
    logLine("CUBE %s low goal, line-up spot x=%.0f y=%.0f mm heading=%.0f",
            name, lineUpPose.xMm, lineUpPose.yMm, lineUpPose.headingDegrees);
    return true;
}

// The goal opening is straight ahead of the line-up pose, at the wall.
void chooseGoal(const GoToPointPose &startPose)
{
    chooseLineUp(startPose);
    const float h = lineUpPose.headingDegrees * DEG_TO_RAD_F;
    const double toWallMm = CUBE_RUN_APPROACH_FRONT_FROM_WALL_IN * MM_PER_INCH +
                            CUBE_RUN_FRONT_AHEAD_OF_AXLE_MM;
    openingXMm = lineUpPose.xMm + toWallMm * std::cos(h);
    openingYMm = lineUpPose.yMm + toWallMm * std::sin(h);
}

// Direction from a pose to the goal opening.
float bearingToOpening(const GoToPointPose &pose)
{
    return std::atan2(openingYMm - pose.yMm, openingXMm - pose.xMm) * RAD_TO_DEG_F;
}

// Front-bottom sees something close that front-top does not: a cube.
bool cubeSpotted(const DistanceReading &distance, uint32_t nowMs)
{
    const TimeOfFlightReading &low = distance.frontBottom;
    const TimeOfFlightReading &high = distance.frontTop;
    if (nowMs < spotCooldownUntilMs || !low.valid || !high.valid) {
        spotCount = 0;
        return false;
    }
    if (low.lastUpdateMs == lastSpotMs) {
        return false;
    }
    lastSpotMs = low.lastUpdateMs;

    const bool lowSees = sees(low) && low.distanceMm >= CUBE_RUN_SPOT_MIN_MM &&
                         low.distanceMm <= CUBE_RUN_SPOT_MAX_MM;
    // A wall or a robot shows in both sensors at about the same distance.
    const bool highClear = !closerThan(high, low.distanceMm + CUBE_RUN_SPOT_TOP_MARGIN_MM);
    if (lowSees && highClear) {
        spotDistanceMm = low.distanceMm;
        if (++spotCount >= CUBE_RUN_SPOT_SAMPLES) {
            spotCount = 0;
            return true;
        }
    } else {
        spotCount = 0;
    }
    return false;
}

} // namespace

void resetCubeRun()
{
    goToPointStop();
    step = Step::LOCATE;
    started = false;
    status = CubeRunStatus::LOCATING;
    scored = 0;
    kicksThisVisit = 0;
    visitsThisCube = 0;
    tripRetries = 0;
    waypoint = 0;
    passes = 0;
    skipsInARow = 0;
    resumePending = false;
    hasCube = false;
    pocketYes = pocketNo = 0;
    spotCount = 0;
    spotCooldownUntilMs = 0;
    scoopDegrees = SCOOP_TUCKED;
    laneCount = 1 + static_cast<int>((CUBE_RUN_MOW_X_MAX_IN - CUBE_RUN_MOW_X_MIN_IN) /
                                     CUBE_RUN_LANE_SPACING_IN + 0.001f);
}

const char *cubeRunStatusText()
{
    snprintf(statusText, sizeof(statusText), "%s %u/%u",
             CUBE_RUN_STATUS_STRS[static_cast<uint8_t>(status)],
             static_cast<unsigned>(scored), static_cast<unsigned>(CUBE_RUN_CUBES_TO_SCORE));
    return statusText;
}

CubeRunStatus autonomous_cube_run(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    const uint32_t nowMs = millis();

    // The scoop covers the pocket while it swings, so only trust the cube-bay
    // sensor with the scoop tucked.
    if (step != Step::KICK_OUT) {
        updatePocket(distance);
    }

    if (!started) {
        started = true;
        goToPointBeginMeasure(TRANSIT_PROFILE);
        step = Step::LOCATE;
    }

    // Run the current move. This also sends the motor command.
    const GoToPointAvoidStatus move = goToPointStep(position, stamina, motor, distance);
    const bool moveDone = move == GoToPointAvoidStatus::ARRIVED;
    const bool moveFailed = move == GoToPointAvoidStatus::GAVE_UP ||
                            move == GoToPointAvoidStatus::BOXED_IN;

    switch (step) {
        case Step::LOCATE: {
            if (!moveDone) {
                break;
            }
            const GoToPointPose pose = goToPointLastPose();
            chooseGoal(pose);
            firstLaneStartsHigh = pose.yMm > 0.5f * (CUBE_RUN_MOW_Y_MIN_IN + CUBE_RUN_MOW_Y_MAX_IN) * MM_PER_INCH;
            if (hasCube) {
                logLine("CUBE already in the pocket; taking it to the goal");
                beginCarry();
            } else {
                beginSearchTrip();
            }
            break;
        }

        case Step::SEARCH: {
            if (hasCube) {
                // If this was a lane run, come back to this spot after scoring
                // and finish the lane. A cube picked up on the way to a lane
                // just sends us on to that lane afterward.
                const GoToPointPose here = goToPointEstimatedPose();
                goToPointStop();
                rememberResumeSpot(here);
                logLine("CUBE in the pocket at x=%.0f y=%.0f mm; taking it to the goal",
                        here.xMm, here.yMm);
                beginCarry();
                break;
            }
            if (moveDone) {
                skipsInARow = 0;
                if (!nextWaypoint()) {
                    goToPointStop();
                    step = Step::GAVE_UP;
                    break;
                }
                beginSearchTrip();
                break;
            }
            if (moveFailed) {
                if (++skipsInARow > 4 || !nextWaypoint()) {
                    giveUp("could not reach the search lanes");
                    break;
                }
                beginSearchTrip();
                break;
            }

            // The checks below only make sense while rolling forward on a leg.
            const float remainingMm = goToPointLegRemainingMm();
            if (move != GoToPointAvoidStatus::DRIVING || remainingMm < 0.0f) {
                spotCount = 0;
                break;
            }

            // Something tall ahead, short of the end of this leg: skip the rest of it.
            if (closerThan(distance.frontTop, CUBE_RUN_LANE_BLOCKED_MM) &&
                distance.frontTop.distanceMm + 20.0f < remainingMm) {
                logLine("CUBE lane blocked %u mm ahead; moving on",
                        static_cast<unsigned>(distance.frontTop.distanceMm));
                goToPointStop();
                if (++skipsInARow > 4 || !nextWaypoint()) {
                    giveUp("blocked on every side while searching");
                    break;
                }
                beginSearchTrip();
                break;
            }

            if (cubeSpotted(distance, nowMs)) {
                // Stop and take the distance again at rest before turning.
                goToPointStop();
                stepStartMs = nowMs;
                step = Step::GRAB_LOOK;
            }
            break;
        }

        case Step::GRAB_LOOK: {
            if (nowMs - stepStartMs < CUBE_RUN_SPOT_LOOK_MS) {
                break;
            }
            const TimeOfFlightReading &low = distance.frontBottom;
            const bool stillThere = sees(low) && low.distanceMm <= CUBE_RUN_SPOT_MAX_MM &&
                !closerThan(distance.frontTop, low.distanceMm + CUBE_RUN_SPOT_TOP_MARGIN_MM);
            if (!stillThere) {
                // It was at the edge of the sensor's view. Carry on along the lane.
                spotCooldownUntilMs = nowMs + 1000;
                beginSearchTrip();
                break;
            }
            // The sensors sit right of the pocket. Turn right by the angle
            // that puts the pocket's centerline on the cube.
            spotDistanceMm = low.distanceMm;
            const float aheadMm = CUBE_RUN_FRONT_SENSOR_AHEAD_MM + spotDistanceMm +
                                  0.5f * CUBE_RUN_CUBE_SIZE_MM;
            const float turnDegrees = -std::atan2(CUBE_RUN_FRONT_SENSOR_RIGHT_MM, aheadMm) * RAD_TO_DEG_F;
            logLine("CUBE spotted %.0f mm ahead; turning %.1f deg to line the pocket up",
                    spotDistanceMm, turnDegrees);
            goToPointBeginTurnBy(turnDegrees, MOW_PROFILE);
            step = Step::GRAB_TURN;
            break;
        }

        case Step::GRAB_TURN: {
            if (!moveDone) {
                break;
            }
            // Drive until the cube is under the cube-bay sensor, and a bit more.
            const float aheadMm = std::hypot(
                CUBE_RUN_FRONT_SENSOR_AHEAD_MM + spotDistanceMm + 0.5f * CUBE_RUN_CUBE_SIZE_MM,
                CUBE_RUN_FRONT_SENSOR_RIGHT_MM);
            const float driveMm = std::min(500.0f,
                aheadMm - CUBE_RUN_POCKET_SENSOR_AHEAD_MM + CUBE_RUN_GRAB_EXTRA_MM);
            goToPointBeginDriveBy(driveMm, CUBE_RUN_GRAB_RPM, MOW_PROFILE);
            step = Step::GRAB_DRIVE;
            break;
        }

        case Step::GRAB_DRIVE: {
            if (hasCube) {
                const GoToPointPose here = goToPointEstimatedPose();
                goToPointStop();
                rememberResumeSpot(here);
                logLine("CUBE grabbed; taking it to the goal");
                beginCarry();
                break;
            }
            // Never push into something tall while reaching for a cube.
            const bool wallClose = closerThan(distance.frontTop, 60.0f);
            if (moveDone || wallClose) {
                logLine("CUBE not in the pocket after the grab; back to the lane");
                goToPointStop();
                spotCooldownUntilMs = nowMs + CUBE_RUN_SPOT_COOLDOWN_MS;

                // If the grab carried us to the end of this leg, do not turn
                // around for the last few inches of it.
                if (!resumePending) {
                    double xMm, yMm;
                    waypointMm(waypoint, xMm, yMm);
                    const GoToPointPose here = goToPointEstimatedPose();
                    if (std::hypot(xMm - here.xMm, yMm - here.yMm) < CUBE_RUN_SKIP_WAYPOINT_MM &&
                        !nextWaypoint()) {
                        step = Step::GAVE_UP;
                        break;
                    }
                }
                beginSearchTrip();
            }
            break;
        }

        case Step::CARRY: {
            // The cube fell out on the way: look for another.
            if (!hasCube && pocketNo >= 15) {
                logLine("CUBE lost on the way to the goal; searching again");
                goToPointStop();
                beginSearchTrip();
                break;
            }
            if (moveDone) {
                // Point at the opening from wherever the trip actually ended.
                goToPointBeginFacing(bearingToOpening(goToPointLastPose()), LINE_UP_PROFILE,
                                     CUBE_RUN_LINE_UP_TOLERANCE_DEGREES);
                step = Step::LINE_UP;
            } else if (moveFailed) {
                if (++tripRetries > 2) {
                    giveUp("could not reach the goal");
                } else {
                    goToPointBeginTrip(lineUpPose.xMm, lineUpPose.yMm, CARRY_PROFILE,
                                       CUBE_RUN_AVOID_IN_TRANSIT);
                }
            }
            break;
        }

        case Step::LINE_UP: {
            // A line-up that will not settle still gets its drive in and a second aim.
            if (!moveDone && !moveFailed) {
                break;
            }
            // Drive toward the opening until the front of the robot is the
            // stopping distance from the wall.
            const GoToPointPose pose = goToPointLastPose();
            const float toOpeningMm = static_cast<float>(std::hypot(openingXMm - pose.xMm,
                                                                    openingYMm - pose.yMm));
            const float stopShortMm = CUBE_RUN_STOP_FRONT_FROM_WALL_IN * MM_PER_INCH +
                                      CUBE_RUN_FRONT_AHEAD_OF_AXLE_MM;
            const float driveMm = std::max(0.0f, std::min(toOpeningMm - stopShortMm,
                CUBE_RUN_DRIVE_IN_IN * MM_PER_INCH + 150.0f));
            logLine("CUBE lined up at x=%.0f y=%.0f mm heading=%.1f; driving in %.0f mm",
                    pose.xMm, pose.yMm, pose.headingDegrees, driveMm);
            goToPointBeginDriveBy(driveMm, CUBE_RUN_DRIVE_IN_RPM, LINE_UP_PROFILE);
            step = Step::DRIVE_IN;
            break;
        }

        case Step::DRIVE_IN: {
            // Only the front-top sensor: the front-bottom one also sees loose
            // cubes that the robot is pushing along in front of it.
            const bool tooClose = closerThan(distance.frontTop, CUBE_RUN_DRIVE_IN_SAFETY_MM);
            if (moveDone || tooClose) {
                // Close in, a small heading error moves the cube much less.
                // Read the Vive here and point at the opening once more.
                const GoToPointPose here = goToPointEstimatedPose();
                goToPointStop();
                goToPointBeginFacing(bearingToOpening(here), LINE_UP_PROFILE,
                                     CUBE_RUN_AIM_TOLERANCE_DEGREES);
                aimChecked = false;
                step = Step::AIM;
            }
            break;
        }

        case Step::AIM: {
            if (!moveDone && !moveFailed) {
                break;
            }
            // The first aim used a reckoned position. Now that the Vive has
            // been read here, aim again if the true bearing is different.
            const GoToPointPose pose = goToPointLastPose();
            const float errorDegrees = std::remainder(bearingToOpening(pose) - pose.headingDegrees, 360.0f);
            if (!aimChecked && !moveFailed && std::fabs(errorDegrees) > CUBE_RUN_AIM_TOLERANCE_DEGREES) {
                aimChecked = true;
                goToPointBeginFacing(bearingToOpening(pose), LINE_UP_PROFILE,
                                     CUBE_RUN_AIM_TOLERANCE_DEGREES);
                break;
            }
            goToPointStop();
            kicksThisVisit = 0;
            scoopDegrees = CUBE_RUN_KICK_DEGREES;
            stepStartMs = nowMs;
            step = Step::KICK_OUT;
            logLine("CUBE kicking from x=%.0f y=%.0f mm heading=%.1f (%.1f deg off the opening)",
                    pose.xMm, pose.yMm, pose.headingDegrees, errorDegrees);
            break;
        }

        case Step::KICK_OUT: {
            if (nowMs - stepStartMs >= CUBE_RUN_KICK_HOLD_MS) {
                scoopDegrees = SCOOP_TUCKED;
                stepStartMs = nowMs;
                pocketYes = pocketNo = 0;
                step = Step::KICK_TUCK;
            }
            break;
        }

        case Step::KICK_TUCK: {
            const uint32_t elapsedMs = nowMs - stepStartMs;
            if (elapsedMs < CUBE_RUN_TUCK_MS) {
                // Readings taken while the scoop is still moving do not count.
                pocketYes = pocketNo = 0;
                break;
            }
            const bool stillThere = pocketYes >= CUBE_RUN_POCKET_SAMPLES;
            const bool gone = pocketNo >= CUBE_RUN_POCKET_SAMPLES;
            if (!stillThere && !gone && elapsedMs < CUBE_RUN_TUCK_MS + 1500) {
                break; // Wait for the cube-bay sensor to settle.
            }
            if (!stillThere) {
                // Gone, or the sensor never answered: count it.
                ++scored;
                hasCube = false;
                visitsThisCube = 0;
                logLine("CUBE scored: %u of %u", static_cast<unsigned>(scored),
                        static_cast<unsigned>(CUBE_RUN_CUBES_TO_SCORE));
            } else if (++kicksThisVisit < CUBE_RUN_KICKS_PER_VISIT) {
                logLine("CUBE still in the pocket; kicking again");
                scoopDegrees = CUBE_RUN_KICK_DEGREES;
                stepStartMs = nowMs;
                step = Step::KICK_OUT;
                break;
            } else if (++visitsThisCube >= CUBE_RUN_VISITS_PER_CUBE) {
                giveUp("the cube would not leave the pocket");
                break;
            } else {
                logLine("CUBE still in the pocket; backing out to line up again");
            }
            goToPointBeginDriveBy(-CUBE_RUN_BACK_OUT_MM, CUBE_RUN_SLOW_RPM + 10.0f, TRANSIT_PROFILE);
            step = Step::BACK_OUT;
            break;
        }

        case Step::BACK_OUT: {
            if (!moveDone) {
                break;
            }
            if (scored >= CUBE_RUN_CUBES_TO_SCORE) {
                logLine("CUBE done: %u scored", static_cast<unsigned>(scored));
                goToPointStop();
                step = Step::DONE;
            } else if (hasCube) {
                beginCarry();
            } else {
                beginSearchTrip();
            }
            break;
        }

        case Step::DONE:
        case Step::GAVE_UP:
            break;
    }

    // Hold the scoop where this step wants it. The swing arm is left alone.
    ArmsInput armsInput{};
    armsInput.scoop = {scoopDegrees, true};
    updateArms(armsInput);

    // What the page shows.
    if (move == GoToPointAvoidStatus::DRY_RUN) {
        status = CubeRunStatus::DRY_RUN;
    } else if (move == GoToPointAvoidStatus::LOST_VIVE) {
        status = CubeRunStatus::LOST_VIVE;
    } else {
        switch (step) {
            case Step::LOCATE:     status = CubeRunStatus::LOCATING; break;
            case Step::SEARCH:     status = CubeRunStatus::SEARCHING; break;
            case Step::GRAB_LOOK:
            case Step::GRAB_TURN:
            case Step::GRAB_DRIVE: status = CubeRunStatus::GRABBING; break;
            case Step::CARRY:      status = CubeRunStatus::CARRYING; break;
            case Step::LINE_UP:    status = CubeRunStatus::LINING_UP; break;
            case Step::DRIVE_IN:
            case Step::AIM:        status = CubeRunStatus::APPROACHING_GOAL; break;
            case Step::KICK_OUT:
            case Step::KICK_TUCK:  status = CubeRunStatus::KICKING; break;
            case Step::BACK_OUT:   status = CubeRunStatus::BACKING_OUT; break;
            case Step::DONE:       status = CubeRunStatus::DONE; break;
            case Step::GAVE_UP:    status = CubeRunStatus::GAVE_UP; break;
        }
    }
    return status;
}
