#pragma once

#include <cstdint>

/*
 * AUTONOMOUS_GO_TO_POINT: turn in place, then drive straight to a Vive goal.
 *
 * 1. MEASURING: stop, let the robot settle, then average about half a second of
 *    Vive readings from both receivers to get the robot's position and heading.
 * 2. TURNING: pivot in place at GOTO_TURN_RPM until the encoders say we have
 *    turned to face the goal. Then measure again and trim the turn if needed.
 * 3. DRIVING: drive straight using the encoders, keeping the two wheel counts
 *    equal, for at most GOTO_CHECK_DISTANCE_MM. Then measure again.
 * 4. Repeat until the robot is within GOTO_ARRIVE_TOLERANCE_MM of the goal.
 *
 * The Vive is only read while the robot is stopped, so its noise is averaged
 * out. Driving and turning use the wheel encoders. This goes in a straight
 * line to the goal: it does not use the A* obstacle map.
 *
 * The goal comes from state.args.goal, the same raw Vive {x, y} pair that
 * AUTONOMOUS_NAVIGATE takes from the controller page.
 *
 * Heading comes from viveRobotFieldHeading() in data/vive_calibration.h, the
 * same function Navigate and the page's minimap use. If the receiver mounting
 * angle is re-measured there, this state follows it automatically.
 */

// ======================================================================
// ROBOT GEOMETRY
// ======================================================================

// Center-to-center distance between the drive tires. 145.5 mm is the CAD
// value (code/sim/robot/readme.md). Sets how many encoder counts a turn takes.
// A wrong value only makes the first turn miss; the Vive check trims the error.
constexpr float GOTO_TRACK_WIDTH_MM = 145.5f;

// Drive wheel diameter (35 mm radius in the CAD).
constexpr float GOTO_WHEEL_DIAMETER_MM = 70.0f;

#if defined(TEAM12_SIMULATION) && TEAM12_SIMULATION
// Webots: virtual receivers sit 40 mm ahead of and behind the axle midpoint.
constexpr float GOTO_RECEIVER_MID_AHEAD_OF_AXLE_MM = 0.0f;
constexpr float GOTO_RECEIVER_MID_LEFT_OF_CENTER_MM = 0.0f;
constexpr float GOTO_RECEIVER_SPACING_MM = 80.0f;
#else
// Receiver positions from data/vive_calibration.h and
// desktop_controller/map-config.js: front (38, 20) and back (11, 64) mm, with
// +X forward and +Y left, measured from the back-right corner of the body.
// The CAD puts that corner 119.6 mm behind and 65 mm right of the drive-axle
// midpoint, the point the robot pivots about. So the midpoint between the
// receivers, (24.5, 42) from the corner, sits 95.1 mm behind the axle and
// 23 mm right of the centerline (positive = ahead of the axle / left).
// [CONFIRM] If the corner used was on a deck that ends short of the chassis,
// add the difference to the first value.
constexpr float GOTO_RECEIVER_MID_AHEAD_OF_AXLE_MM = -95.1f;
constexpr float GOTO_RECEIVER_MID_LEFT_OF_CENTER_MM = -23.0f;

// Distance between the two receivers, used to throw out bad Vive samples
// (see GOTO_SPACING_TOLERANCE_MM). The Serial log prints the measured value.
constexpr float GOTO_RECEIVER_SPACING_MM = 51.6f;
#endif

// ======================================================================
// TUNING
// ======================================================================

constexpr float GOTO_TURN_RPM = 10.0f;               // pivot speed, each wheel
constexpr float GOTO_DRIVE_RPM = 30.0f;              // straight-line cruise
constexpr float GOTO_SLOW_RPM = 15.0f;               // last part of each leg
constexpr float GOTO_SLOW_DOWN_MM = 60.0f;           // switch to GOTO_SLOW_RPM this far from the leg's end
constexpr float GOTO_STRAIGHT_KP_RPM_PER_EDGE = 0.3f;    // wheel-count difference -> RPM correction
constexpr float GOTO_STRAIGHT_MAX_CORRECTION_RPM = 8.0f; // cap on that correction
constexpr float GOTO_TURN_COAST_DEGREES = 1.0f;      // stop the pivot this much early; it coasts the rest

constexpr float GOTO_TURN_TOLERANCE_DEGREES = 3.0f;  // after a turn, re-turn if still off by more
constexpr float GOTO_REALIGN_DEGREES = 5.0f;         // after a drive leg, re-turn if off by more
constexpr float GOTO_NEAR_GOAL_MM = 150.0f;          // inside this, the bearing gets noisy, so...
constexpr float GOTO_NEAR_GOAL_ALIGN_DEGREES = 20.0f;    // ...only re-turn if off by more than this
constexpr uint8_t GOTO_MAX_TRIM_TURNS = 2;           // after this many turns in a row, stop chasing heading noise...
constexpr float GOTO_GOOD_ENOUGH_DEGREES = 12.0f;    // ...and drive if within this; the next check corrects the rest
constexpr float GOTO_CHECK_DISTANCE_MM = 300.0f;     // longest drive between Vive checks
constexpr float GOTO_ARRIVE_TOLERANCE_MM = 50.0f;    // done when the axle midpoint is this close
constexpr uint8_t GOTO_MAX_CORRECTIONS = 30;         // measure/turn/drive cycles before giving up
constexpr float GOTO_WRONG_WAY_MM = 75.0f;           // stop if a drive leg leaves us this much farther from the goal

constexpr uint32_t GOTO_SETTLE_MS = 400;             // wait after stopping so the Vive median filter refills
constexpr uint32_t GOTO_MEASURE_MS = 500;            // how long to average Vive readings
constexpr uint16_t GOTO_MIN_SAMPLES = 10;            // good samples needed in that window
constexpr uint32_t GOTO_MEASURE_TIMEOUT_MS = 3000;   // then report LOST_VIVE and keep trying
constexpr float GOTO_SPACING_TOLERANCE_MM = 30.0f;   // reject samples whose receiver spacing is off by more; 0 = off

// true: measure and print the plan over Serial, but never move the wheels.
// Use it to check the heading and position before letting the robot drive.
constexpr bool GOTO_DRY_RUN = false;

// ======================================================================

enum class GoToPointStatus : uint8_t {
    WAITING_FOR_GOAL,
    MEASURING,
    TURNING,
    DRIVING,
    ARRIVED,
    LOST_VIVE,
    GAVE_UP,
    DRY_RUN
};

// Keep these names in the same order as GoToPointStatus.
constexpr uint8_t GO_TO_POINT_STATUS_COUNT = 8;
extern const char *const GO_TO_POINT_STATUS_STRS[GO_TO_POINT_STATUS_COUNT];

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetGoToPoint();

GoToPointStatus autonomous_go_to_point(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
