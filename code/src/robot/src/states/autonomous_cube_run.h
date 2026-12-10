#pragma once

#include <cstdint>

/*
 * AUTONOMOUS_CUBE_RUN: find a cube, score it in the far low goal, three times.
 *
 * 1. LOCATING: read the Vive. The goal to score in is the low goal at the end
 *    of the field farther from where the robot starts.
 * 2. SEARCHING: "mow" the middle of the field. Lanes run across the field,
 *    CUBE_RUN_LANE_SPACING_IN apart, starting at the lane nearest the far
 *    goal and stepping back toward the start end. It stops searching as soon
 *    as the cube-bay sensor shows a cube in the pocket.
 *    - If the front-bottom sensor sees something close and the front-top
 *      sensor does not, that is a cube (GRABBING). Both sensors sit to the
 *      right of the pocket, so the robot stops, reads the distance again,
 *      turns a little right to put the pocket on the cube, and drives onto it.
 *    - If the front-top sensor sees something tall in the lane, the rest of
 *      that lane is skipped.
 * 3. CARRYING: go to a spot in front of the goal, on its centerline.
 * 4. LINING_UP: turn to point at the goal opening.
 * 5. APPROACHING_GOAL: drive straight in on the encoders and stop with the
 *    front of the robot about 2 in from the wall. Then read the Vive once
 *    more and turn the last few degrees to point at the opening again.
 * 6. KICKING: swing the scoop all the way out, then tuck it again.
 * 7. BACKING_OUT: reverse clear of the wall, then go back to searching where
 *    it left off. After CUBE_RUN_CUBES_TO_SCORE cubes it stops as DONE.
 *
 * If the pocket already holds a cube at the start, it goes straight to step 3.
 *
 * Driving uses the Go To Point cycle from autonomous_go_to_point.cpp with the
 * faster settings below. Robot geometry and the Vive settings are shared with
 * Go To Point, in autonomous_go_to_point.h.
 */

// ======================================================================
// SPEED (faster than Go To Point, for the 90 second limit)
// ======================================================================

constexpr float CUBE_RUN_DRIVE_RPM = 50.0f;           // carrying a cube and returning
constexpr float CUBE_RUN_MOW_RPM = 40.0f;             // searching lanes
constexpr float CUBE_RUN_TURN_RPM = 20.0f;            // pivot speed, each wheel
constexpr float CUBE_RUN_SLOW_RPM = 20.0f;            // end of each leg, and the drive in to the goal
constexpr float CUBE_RUN_SLOW_DOWN_MM = 100.0f;       // switch to the slow speed this far from a leg's end
constexpr float CUBE_RUN_CHECK_DISTANCE_MM = 610.0f;  // longest drive between Vive checks (24 in)
constexpr float CUBE_RUN_MOW_CHECK_DISTANCE_MM = 700.0f; // one whole lane between Vive checks
constexpr float CUBE_RUN_FINAL_STRETCH_MM = 150.0f;   // a leg may run this much longer to finish a trip in one go
constexpr float CUBE_RUN_TURN_COAST_DEGREES = 3.0f;   // stop a pivot this much early at the faster turn speed
constexpr uint32_t CUBE_RUN_SETTLE_MS = 300;          // wait after stopping before reading the Vive
constexpr uint32_t CUBE_RUN_MEASURE_MS = 400;         // how long to average Vive readings
constexpr float CUBE_RUN_WAYPOINT_TOLERANCE_MM = 50.0f;  // close enough to a lane end
constexpr float CUBE_RUN_APPROACH_TOLERANCE_MM = 30.0f;  // close enough to the spot in front of the goal
constexpr bool CUBE_RUN_AVOID_IN_TRANSIT = false;     // true: use the state 9 sidestep while carrying and returning

// ======================================================================
// WHERE TO SEARCH (inches; X from the red end wall, Y from the long wall
// opposite the ramp)
// ======================================================================

constexpr float CUBE_RUN_MOW_X_MIN_IN = 56.0f;        // first and last lane: the middle 36 in of the field
constexpr float CUBE_RUN_MOW_X_MAX_IN = 88.0f;
constexpr float CUBE_RUN_MOW_Y_MIN_IN = 9.0f;         // lane ends, as axle positions: room to pivot clear of the wall...
constexpr float CUBE_RUN_MOW_Y_MAX_IN = 31.5f;        // ...and of the platform, which starts at 40.5 in
constexpr float CUBE_RUN_LANE_SPACING_IN = 4.0f;
// true: mow the lane nearest the far goal first and work back toward the start
// end, which keeps every trip to the goal short. false: start with the lane
// nearest the start end and work toward the goal.
constexpr bool CUBE_RUN_START_NEAR_GOAL = true;
constexpr uint8_t CUBE_RUN_SEARCH_PASSES = 2;         // sweeps of the whole area with no cube before giving up

// ======================================================================
// WHERE TO SCORE
// ======================================================================

// Without taught poses, the goal centerline is the "red low" / "blue low"
// spot in data/mapInfo.h (22.5 in from the long wall opposite the ramp), and
// the robot lines up square to the end wall.
constexpr float CUBE_RUN_APPROACH_FRONT_FROM_WALL_IN = 12.0f; // front of the robot when it lines up
constexpr float CUBE_RUN_STOP_FRONT_FROM_WALL_IN = 2.0f;      // front of the robot when it kicks
constexpr float CUBE_RUN_FRONT_AHEAD_OF_AXLE_MM = 109.0f;     // front edge of the chassis (CAD)

// [TEACH] To set the line-up spot from the real field instead: put the robot
// where it should line up, about 12 in out and facing the goal squarely, and
// copy the Front Vive and Back Vive numbers from the controller page. Leave
// all four numbers of a goal at 0 to use the default above.
// "RED" is the low goal at the red end, "BLUE" the one at the blue end.
constexpr int CUBE_RUN_RED_LINEUP_FRONT_VIVE[2] = {0, 0};
constexpr int CUBE_RUN_RED_LINEUP_BACK_VIVE[2] = {0, 0};
constexpr int CUBE_RUN_BLUE_LINEUP_FRONT_VIVE[2] = {0, 0};
constexpr int CUBE_RUN_BLUE_LINEUP_BACK_VIVE[2] = {0, 0};

// How far to drive in from the line-up spot. 10 in takes the front of the
// robot from 12 in to 2 in from the wall.
constexpr float CUBE_RUN_DRIVE_IN_IN =
    CUBE_RUN_APPROACH_FRONT_FROM_WALL_IN - CUBE_RUN_STOP_FRONT_FROM_WALL_IN;
constexpr float CUBE_RUN_DRIVE_IN_RPM = 35.0f;        // it slows to CUBE_RUN_SLOW_RPM for the last part
constexpr float CUBE_RUN_AIM_TURN_RPM = 10.0f;        // slow pivots when pointing at the goal
constexpr float CUBE_RUN_LINE_UP_TOLERANCE_DEGREES = 5.0f; // pointing at the opening before driving in
constexpr float CUBE_RUN_AIM_TOLERANCE_DEGREES = 4.0f;     // pointing at it again before kicking
constexpr float CUBE_RUN_DRIVE_IN_SAFETY_MM = 25.0f;  // stop the drive in early if the front-top sensor reads closer
constexpr float CUBE_RUN_BACK_OUT_MM = 150.0f;        // reverse this far after kicking

// ======================================================================
// CUBES AND THE SCOOP
// ======================================================================

constexpr uint8_t CUBE_RUN_CUBES_TO_SCORE = 3;
constexpr uint16_t CUBE_RUN_POCKET_CUBE_MM = 60;      // cube-bay sensor below this = cube in the pocket
constexpr uint8_t CUBE_RUN_POCKET_SAMPLES = 3;        // readings in a row to believe it
constexpr float CUBE_RUN_KICK_DEGREES = 165.0f;       // scoop all the way out (SCOOP_MAX_ANGLE_DEGREES)
constexpr uint32_t CUBE_RUN_KICK_HOLD_MS = 900;       // time for the scoop to swing out
constexpr uint32_t CUBE_RUN_TUCK_MS = 600;            // time for it to tuck again before checking the pocket
constexpr uint8_t CUBE_RUN_KICKS_PER_VISIT = 2;       // kick again if the cube is still in the pocket
constexpr uint8_t CUBE_RUN_VISITS_PER_CUBE = 2;       // back out and line up again this many times

// Spotting a cube ahead with the front sensors. The sensor's cone is about
// 25 degrees wide, so a far reading does not say where across the cone the
// cube is. Within about 120 mm it has to be nearly straight ahead of the
// sensor, and then the turn below is the right one. A cube left of that line
// is in front of the pocket and gets picked up by driving on.
constexpr float CUBE_RUN_SPOT_MIN_MM = 40.0f;         // front-bottom reading range that counts as a cube ahead
constexpr float CUBE_RUN_SPOT_MAX_MM = 120.0f;
constexpr float CUBE_RUN_SPOT_TOP_MARGIN_MM = 80.0f;  // front-top must read this much farther, or nothing
constexpr uint8_t CUBE_RUN_SPOT_SAMPLES = 2;          // readings in a row to believe it
constexpr uint32_t CUBE_RUN_SPOT_LOOK_MS = 250;       // once stopped, wait this long and read the distance again
constexpr float CUBE_RUN_FRONT_SENSOR_AHEAD_MM = 117.5f;  // front sensors ahead of the axle (CAD)
constexpr float CUBE_RUN_FRONT_SENSOR_RIGHT_MM = 64.4f;   // and right of the pocket's centerline (CAD)
constexpr float CUBE_RUN_POCKET_SENSOR_AHEAD_MM = 55.0f;  // cube-bay sensor ahead of the axle (CAD)
constexpr float CUBE_RUN_CUBE_SIZE_MM = 51.0f;
constexpr float CUBE_RUN_GRAB_EXTRA_MM = 60.0f;       // drive this much past where the cube should be
constexpr float CUBE_RUN_GRAB_RPM = 25.0f;
constexpr uint32_t CUBE_RUN_SPOT_COOLDOWN_MS = 3000;  // after a miss, ignore the front sensors this long
constexpr float CUBE_RUN_SKIP_WAYPOINT_MM = 200.0f;   // after a grab, a lane end this close counts as reached

// Something tall in a lane.
constexpr float CUBE_RUN_LANE_BLOCKED_MM = 100.0f;    // front-top closer than this, short of the lane's end: skip the lane

// ======================================================================

enum class CubeRunStatus : uint8_t {
    LOCATING,
    SEARCHING,
    GRABBING,
    CARRYING,
    LINING_UP,
    APPROACHING_GOAL,
    KICKING,
    BACKING_OUT,
    DONE,
    GAVE_UP,
    LOST_VIVE,
    DRY_RUN
};

// Keep these names in the same order as CubeRunStatus.
constexpr uint8_t CUBE_RUN_STATUS_COUNT = 12;
extern const char *const CUBE_RUN_STATUS_STRS[CUBE_RUN_STATUS_COUNT];

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetCubeRun();

CubeRunStatus autonomous_cube_run(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);

// The status with the score so far, such as "SEARCHING 1/3", for the page.
const char *cubeRunStatusText();
