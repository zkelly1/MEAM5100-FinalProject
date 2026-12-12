#include "autonomous_find_cube.h"
#include "../sensors/motor/motor.h"
#include "autonomous_navigate.h"
#include "../data/vive_calibration.h"
#include "../../robot.h"
#include "../sensors/web_and_wifi/webserver.h"
#include <algorithm>
#include <cmath>

// Bottom ToF mount and low-goal opening dimensions from the simulator field model.
static constexpr double BOTTOM_TOF_FORWARD_MM = 117.5;
static constexpr double BOTTOM_TOF_RIGHT_MM = 64.37;
static constexpr double LOW_GOAL_HALF_WIDTH_MM = 63.5;
static constexpr double PI_VALUE = 3.14159265358979323846;
static constexpr double DEGREES_TO_RADIANS = PI_VALUE / 180.0;

const char *const CUBE_SEARCH_STATUS_STRS[CUBE_SEARCH_STATUS_COUNT] = {
    "SEARCHING",
    "ROTATING",
    "FOUND",
    "CAPTURED",
    "NO_CUBE_FOUND",
    "COLLECTING_LOCATION_SAMPLES"
};

// Sweep where we started before driving to the first saved waypoint (index 0).
static CubeSearchStatus cubeSearchStatus = CubeSearchStatus::COLLECTING_LOCATION_SAMPLES;
static int waypointIndex = -1;

// The first averaged heading starts the sweep. Each stop after that tells us how far we turned.
static VivePoseSamples headingSamples{};
static double previousHeading = NAN;
static double sweptDegrees = 0;
static EncoderMove sweepMove{};

// Save the averaged pose and planned turn and drive for this capture.
static VivePoseSamples captureSamples{};
static bool captureMoveReady = false;
static uint32_t captureStartMs = 0;
static EncoderMove captureMove{};
static bool captureTurnDone = false;
static double captureTurnRevs = 0, captureDriveRevs = 0;
static float captureTurnRpm = 0;

void resetCubeSearch()
{
    captureMove = {};
    captureSamples = {};
    captureMoveReady = false;
    captureTurnDone = false;
    waypointIndex = -1;
    headingSamples = {};
    previousHeading = NAN;
    sweptDegrees = 0;
    cubeSearchStatus = CubeSearchStatus::COLLECTING_LOCATION_SAMPLES;
    resetNav();
}

bool hasCube(const DistanceReading &distance)
{
    // The bay sensor sees the cube close to its lens when the cube is inside the robot.
    return distance.cubeBay.valid && distance.cubeBay.status == TimeOfFlightStatus::WALL_DETECTED &&
           distance.cubeBay.distanceMm <= FIND_CUBE_CUBE_DETECTION_THRESHOLD_MM;
}

static bool seesCube(const PositionReading &position, const DistanceReading &distance)
{
    // A cube should be visible to the bottom sensor. The top sensor should either
    // see clear space or see something farther back. An invalid poll tells us neither.
    const auto &bottom = distance.frontBottom;
    const auto &top = distance.frontTop;

    if (!bottom.valid || !top.valid || bottom.status != TimeOfFlightStatus::WALL_DETECTED ||
        bottom.distanceMm > FIND_CUBE_MAX_FRONT_RANGE_MM) {
        return false;
    }

    // If both sensors see something at about the same distance, we may be facing a wall.
    if (top.status == TimeOfFlightStatus::WALL_DETECTED &&
        top.distanceMm < bottom.distanceMm + FIND_CUBE_MIN_HEIGHT_RANGE_DIFFERENCE_MM) {
        return false;
    }

    // A low goal sill can give the same pair of readings. Use the robot's pose
    // to check where the bottom sensor actually saw the object.
    if (!position.readingsSynced || !position.allReadingsValid) {
        return false;
    }

    // (0, 0) means the Vive pose could not place the axle on the field.
    const auto axle = poseToAxlePosition(position);
    if (axle == std::pair<int, int>{0, 0}) {
        return false;
    }

    // Measure from the ToF lens, which sits forward and right of the axle.
    const auto axleMm = viveToFieldMm(axle.first, axle.second);
    const double headingDegrees = viveRobotFieldHeading(position.back.x, position.back.y,
                                                       position.front.x, position.front.y);
    const double heading = headingDegrees * DEGREES_TO_RADIANS;

    // Add the measured range to the lens offset, then rotate that point into field coordinates.
    const double forwardMm = BOTTOM_TOF_FORWARD_MM + bottom.distanceMm;
    const double hitX = axleMm.first + forwardMm * std::cos(heading) + BOTTOM_TOF_RIGHT_MM * std::sin(heading);
    const double hitY = axleMm.second + forwardMm * std::sin(heading) - BOTTOM_TOF_RIGHT_MM * std::cos(heading);

    // Both low openings are 127 mm wide and centered on their end wall.
    const bool nearEndWall = std::min(std::fabs(hitX), std::fabs(hitX - MAP_FIELD_LENGTH_MM))
                             <= FIND_CUBE_LOW_GOAL_MARGIN_MM;
    const bool insideOpening = std::fabs(hitY - MAP_FIELD_WIDTH_MM / 2)
                               <= LOW_GOAL_HALF_WIDTH_MM + FIND_CUBE_LOW_GOAL_MARGIN_MM;

    return !(nearEndWall && insideOpening);
}

CubeSearchStatus autonomous_find_cube(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     const bool calledAsSubstate)
{
    // Start stopped so a detection during a drive or turn stops the wheels on this loop.
    MotorInput motorInput{};
    motorInput.valid = true;

    // Check the bay before driving anywhere. A cube loaded at startup is already captured.
    if (hasCube(distance)) {
        cubeSearchStatus = CubeSearchStatus::CAPTURED;
    }

    switch (cubeSearchStatus) {
        case CubeSearchStatus::COLLECTING_LOCATION_SAMPLES: {
            // Check in front of us before taking another stationary sample.
            if (seesCube(position, distance)) {
                cubeSearchStatus = CubeSearchStatus::FOUND;
                break;
            }

            // Remain stationary until we have 10 vive samples at this position
            const PositionReading average = collectAveragePoseSample(
                position, headingSamples, FIND_CUBE_N_SAMPLES_PER_POINT);

            // allReadingsValid becomes true once the batch has enough samples for a pose.
            if (!average.allReadingsValid) {
                break;
            }

            // Get the current heading of the robot
            const double heading = viveRobotFieldHeading(average.back.x, average.back.y,
                                                        average.front.x, average.front.y);
            if (!std::isfinite(heading)) {
                break;
            }

            // The first stop gives us a starting heading. On later stops, wrap the
            // difference so crossing from 179 to -179 counts as a two-degree turn.
            if (std::isfinite(previousHeading)) {
                sweptDegrees += std::remainder(heading - previousHeading, 360.0);
            }
            previousHeading = heading;

            // Move on once we have measured a full circle at this waypoint.
            if (std::fabs(sweptDegrees) >= 360.0) {
                // The first sweep is at our starting position (-1), so advancing takes us
                // to waypoint 0. Later sweeps take us to the next saved waypoint.
                ++waypointIndex;
                resetNav();

                // Once we've swept the last waypoint, the search is complete.
                if (waypointIndex >= static_cast<int>(FIND_CUBE_WAYPOINTS.size())) {
                    cubeSearchStatus = CubeSearchStatus::NO_CUBE_FOUND;
                } else {
                    cubeSearchStatus = CubeSearchStatus::SEARCHING;
                }

            // Otherwise, start rotating in place
            } else {
                sweepMove = {};
                cubeSearchStatus = CubeSearchStatus::ROTATING;
            }
            break;
        }

        case CubeSearchStatus::SEARCHING: {
            // Check for a cube along the way before navigation sends a wheel command.
            if (seesCube(position, distance)) {
                cubeSearchStatus = CubeSearchStatus::FOUND;
                break;
            }

            // Our waypoints are saved in map coordinates. Navigate expects a raw Vive goal.
            const auto &waypoint = FIND_CUBE_WAYPOINTS[waypointIndex];
            const auto goal = mapToVive(waypoint.first, waypoint.second);

            // Navigate to the waypoint
            WebReading navigationInput;
            navigationInput.args["method"] = "a*";
            navigationInput.args["goal"][0] = goal.first;
            navigationInput.args["goal"][1] = goal.second;
            navigationInput.valid = !navigationInput.args.overflowed();

            const NavigationStatus status = autonomous_navigate(
                navigationInput, position, stamina, beacon, motor, arms, distance, true);

            if (status == NavigationStatus::ARRIVED_AT_DESTINATION) {
                // Start a fresh sweep here. Turns made on the way don't count.
                headingSamples = {};
                previousHeading = NAN;
                sweptDegrees = 0;
                cubeSearchStatus = CubeSearchStatus::COLLECTING_LOCATION_SAMPLES;

            } else if (status == NavigationStatus::NO_PATH_FOUND) {
                // A* couldn't reach this waypoint. Clear the failed route before trying the next one.
                ++waypointIndex;
                resetNav();

                // If that was the last waypoint, there are no more locations to check.
                if (waypointIndex >= static_cast<int>(FIND_CUBE_WAYPOINTS.size())) {
                    cubeSearchStatus = CubeSearchStatus::NO_CUBE_FOUND;
                } else {
                    cubeSearchStatus = CubeSearchStatus::SEARCHING;
                }

            } else {
                // Navigation already sent the wheel speeds for this loop.
                motorInput.valid = false;
            }
            break;
        }

        case CubeSearchStatus::ROTATING: {
            // If a cube comes into view mid-turn, stop facing it.
            if (seesCube(position, distance)) {
                cubeSearchStatus = CubeSearchStatus::FOUND;
                break;
            }

            // If we are finished rotating, let's collect the samples at the current position
            if (sweepMove.moveWheels(motor, motorInput, -FIND_CUBE_TURN_RPM, FIND_CUBE_TURN_RPM,
                              FIND_CUBE_SWEEP_WHEEL_TURNS, FIND_CUBE_SWEEP_WHEEL_TURNS)) {
                // This last reading was taken during the turn. Start sampling with the next pair.
                headingSamples.lastFrontUpdateMs = position.front.lastUpdateMs;
                headingSamples.lastBackUpdateMs = position.back.lastUpdateMs;
                headingSamples.haveTimestamps = true;
                cubeSearchStatus = CubeSearchStatus::COLLECTING_LOCATION_SAMPLES;

            } else {
                // Keep turning between measurements, even if Vive briefly drops out.
                motorInput.leftRpm = -FIND_CUBE_TURN_RPM;
                motorInput.rightRpm = FIND_CUBE_TURN_RPM;
            }
            break;
        }

        case CubeSearchStatus::FOUND: {
            // Once we've stopped, average our pose and plan the turn and drive.
            if (!captureMoveReady) {
                // Stay here until we have enough distinct Vive samples for an averaged pose.
                const PositionReading average = collectAveragePoseSample(
                    position, captureSamples, FIND_CUBE_N_SAMPLES_PER_POINT);
                if (!average.allReadingsValid) {
                    break;
                }

                // If we no longer see the cube, start searching again.
                if (!seesCube(average, distance)) {
                    resetCubeSearch();
                    break;
                }

                const double heading = viveRobotFieldHeading(average.back.x, average.back.y,
                                                             average.front.x, average.front.y);
                if (!std::isfinite(heading)) {
                    break;
                }

                // Estimate the cube's center from the front sensor reading.
                const double forwardMm =
                    BOTTOM_TOF_FORWARD_MM + distance.frontBottom.distanceMm + FIND_CUBE_HALF_SIZE_MM;
                const double radiusMm = std::hypot(forwardMm, BOTTOM_TOF_RIGHT_MM);

                // Account for the sensor and bay offsets when aiming at the cube.
                const double sensorAngle = std::atan2(BOTTOM_TOF_RIGHT_MM, forwardMm);
                const double bayAngle = std::asin(FIND_CUBE_BAY_LEFT_MM / radiusMm);
                const double captureHeading = heading - (sensorAngle + bayAngle) / DEGREES_TO_RADIANS;
                const double headingError = std::remainder(captureHeading - heading, 360.0);

                // Once we're aligned, drive far enough to bring the cube into the bay.
                const double alignedForwardMm = std::sqrt(
                    radiusMm * radiusMm - FIND_CUBE_BAY_LEFT_MM * FIND_CUBE_BAY_LEFT_MM);
                const double driveMm = std::max(0.0, alignedForwardMm - FIND_CUBE_BAY_FORWARD_MM);

                // Calculate both moves in wheel revolutions, as in goal scoring.
                const double turnRevs =
                    std::fabs(headingError) / 360.0 * NAV_TRACK_WIDTH_MM / NAV_WHEEL_DIAMETER_MM;

                captureTurnRpm = headingError > 0 ? FIND_CUBE_ALIGNMENT_RPM : -FIND_CUBE_ALIGNMENT_RPM;
                captureTurnRevs = turnRevs;
                captureDriveRevs = driveMm / (PI_VALUE * NAV_WHEEL_DIAMETER_MM);
                captureTurnDone = std::fabs(headingError) <= FIND_CUBE_ALIGNMENT_TOLERANCE_DEGREES;
                captureMove = {};
                captureStartMs = millis();
                captureMoveReady = true;
            }

            // If we haven't captured the cube in time, stop and search again.
            if (millis() - captureStartMs >= FIND_CUBE_APPROACH_TIMEOUT_MS) {
                resetCubeSearch();
                break;
            }

            // Stay stopped until the bay, Vive, and stamina readings are usable.
            if (!distance.cubeBay.valid || !position.readingsSynced ||
                !position.allReadingsValid ||
                (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0))) {
                captureMove.pause();
                break;
            }

            if (!captureTurnDone) {
                captureTurnDone = captureMove.moveWheels(motor, motorInput, -captureTurnRpm, captureTurnRpm,
                                                   captureTurnRevs, captureTurnRevs);
            }
            if (captureTurnDone && captureMove.moveWheels(motor, motorInput, FIND_CUBE_APPROACH_RPM,
                    FIND_CUBE_APPROACH_RPM, captureDriveRevs, captureDriveRevs)) {
                // We've finished the drive and the bay is still empty.
                // Stop here and start searching again.
                resetCubeSearch();
            }
            break;
        }

        case CubeSearchStatus::CAPTURED:
            // Only restart when a valid reading says the cube has left the bay.
            // Start with a sweep here before revisiting the waypoints.
            if (distance.cubeBay.valid && !hasCube(distance)) {
                resetCubeSearch();
            }
            break;

        case CubeSearchStatus::NO_CUBE_FOUND:
            break;
    }

    // Stop both wheels if the connected Top Hat reports zero stamina or loses its reading.
    if (ROBOT_TOPHAT_IS_CONNECTED && (!stamina.valid || stamina.points == 0)) {
        // Override the navigation command too if A* was driving on this loop.
        sweepMove.pause();
        motorInput = {0, 0, true};
    }
    updateMotorRPM(motorInput);

    // Save the result before resetting the waypoint and sweep for the next search.
    const CubeSearchStatus status = cubeSearchStatus;
    if (status == CubeSearchStatus::NO_CUBE_FOUND) {
        resetCubeSearch();

        // A parent handles the result itself. A standalone search returns control to the driver.
        if (!calledAsSubstate) {
            previousState = currentState;
            currentState = RobotState::MANUAL_CONTROL;
        }
    }

    return status;
}
