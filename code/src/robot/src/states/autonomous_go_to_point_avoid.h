#pragma once

#include <cstdint>

/*
 * AUTONOMOUS_GO_TO_POINT_AVOID: Go To Point that steps around what it meets.
 *
 * It runs the same measure / turn / drive cycle as AUTONOMOUS_GO_TO_POINT (see
 * autonomous_go_to_point.h, which also holds the shared speeds and tolerances)
 * and adds the front-top time-of-flight sensor:
 *
 * 1. While driving toward the goal, if the front-top sensor reads closer than
 *    GOTO_AVOID_STOP_MM, stop (status OBSTACLE_AHEAD) and read the Vive.
 *    Something that is farther away than the goal itself is ignored.
 * 2. If the way is still blocked after that reading (a robot may have moved
 *    off), pick a side: the side whose side sensor shows more room, or, if
 *    they agree, the side with more open field around it.
 * 3. Turn 90 degrees to that side, check that the front sensor shows room, and
 *    drive GOTO_AVOID_SIDESTEP_MM (status SIDESTEPPING). If that side is
 *    blocked, try the other side once; if both are blocked, stop as BOXED_IN.
 * 4. Stop, read the Vive, and turn back toward the goal. If the front is still
 *    blocked, sidestep again the same way.
 *
 * Both front sensors sit on the robot's front-right corner, and each sees a
 * cone about 25 degrees wide. Two rules cover what that leaves out:
 *
 * - Up close the cone only covers the right third of the robot. Something in
 *   front of the middle or left is seen from farther back, then drops out of
 *   the cone as the robot closes in. So the state follows what the sensor
 *   sees during a drive leg. If the object leaves the cone, or the reading
 *   grows although the robot is driving toward it, the closest reading is
 *   remembered, counted down with the encoders, and treated as still there.
 *   It cannot tell which side of the cone the object left by, so it dodges
 *   left: that is safe either way.
 * - Dodging right, the sensor clears the object before the robot's left half
 *   does, so it takes one more sidestep after the front first reads clear.
 *
 * The front-top sensor is 76 mm above the floor: it sees walls, goal bins and
 * other robots, and looks over loose cubes. Something that only ever overlaps
 * the robot's left edge, and is first seen closer than about 300 mm, can still
 * be missed.
 */

// ======================================================================
// TUNING
// ======================================================================

constexpr float GOTO_AVOID_STOP_MM = 100.0f;            // stop a drive leg when the front-top sensor reads closer (about 4 in)
constexpr float GOTO_AVOID_CLEAR_MM = 130.0f;           // once stopped, the front must read farther than this to drive on
constexpr float GOTO_AVOID_GOAL_CLEARANCE_MM = 20.0f;   // ignore an object the sensor would still be this far from at the goal
constexpr float GOTO_AVOID_SIDESTEP_MM = 150.0f;        // length of each sidestep (about 6 in)
constexpr float GOTO_AVOID_SIDESTEP_MARGIN_MM = 50.0f;  // room needed beyond the sidestep; a sidestep also stops if the front reads closer
constexpr float GOTO_AVOID_SIDE_CLEAR_MM = 250.0f;      // a side sensor reading farther than this (or nothing) means that side looks open
constexpr uint8_t GOTO_AVOID_MAX_SIDESTEPS = 8;         // sidesteps per goal before giving up
constexpr uint8_t GOTO_AVOID_MAX_CORRECTIONS = 60;      // measure/turn/drive cycles per goal (sidesteps use several each)
constexpr uint32_t GOTO_AVOID_SENSOR_WAIT_MS = 1000;    // after turning aside, wait this long for a front reading before treating it as blocked
constexpr bool GOTO_AVOID_EXTRA_STEP_WHEN_RIGHT = true; // one more sidestep after the front clears when dodging right
// true: dodge left unless the left side sensor shows that side closed and the
// right side open. The front sensor is on the right corner, so passing with
// the object on the robot's right keeps it in view. false: when the side
// sensors agree, pick the side with more open field instead.
constexpr bool GOTO_AVOID_PREFER_LEFT = true;

// Remembering an object that drops out of the sensor's cone during a drive leg.
constexpr bool GOTO_AVOID_REMEMBER_LOST_OBJECTS = true; // false = react only to what the sensor sees right now
constexpr float GOTO_AVOID_MEMORY_RANGE_MM = 650.0f;    // only follow objects seen closer than this; farther ones are beside the robot
constexpr float GOTO_AVOID_VANISH_JUMP_MM = 100.0f;     // the reading jumping out by more than this means the object left the cone
constexpr uint8_t GOTO_AVOID_MEMORY_MIN_SAMPLES = 2;    // readings in a row before an object can be remembered
constexpr float GOTO_AVOID_HIDDEN_MARGIN_MM = 30.0f;    // a reading this much above the closest one, while driving toward it, means the near edge is hidden
// A wall close on the right shows up at the edge of the front cone, at about
// (right side reading + inset) / sin(half the cone angle). Readings near that
// distance are the wall beside us, not something ahead, and are not followed.
constexpr float GOTO_AVOID_CONE_HALF_ANGLE_DEGREES = 12.5f; // VL53L0X field of view is about 25 degrees
constexpr float GOTO_AVOID_SIDE_SENSOR_INSET_MM = 16.0f;    // the right side sensor sits this much farther right than the front one
constexpr float GOTO_AVOID_SIDE_WALL_MARGIN_MM = 80.0f;     // a reading within this of that distance counts as the wall
constexpr float GOTO_AVOID_MEMORY_TURN_DEGREES = 15.0f; // a turn toward the goal larger than this forgets a remembered object

// ======================================================================

// The first eight values match GoToPointStatus in autonomous_go_to_point.h.
enum class GoToPointAvoidStatus : uint8_t {
    WAITING_FOR_GOAL,
    MEASURING,
    TURNING,
    DRIVING,
    ARRIVED,
    LOST_VIVE,
    GAVE_UP,
    DRY_RUN,
    OBSTACLE_AHEAD,
    SIDESTEPPING,
    BOXED_IN
};

// Keep these names in the same order as GoToPointAvoidStatus.
constexpr uint8_t GO_TO_POINT_AVOID_STATUS_COUNT = 11;
extern const char *const GO_TO_POINT_AVOID_STATUS_STRS[GO_TO_POINT_AVOID_STATUS_COUNT];

struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetGoToPointAvoid();

GoToPointAvoidStatus autonomous_go_to_point_avoid(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
