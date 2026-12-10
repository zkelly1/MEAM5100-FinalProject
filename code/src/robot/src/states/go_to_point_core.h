#pragma once

#include <cstdint>
#include "autonomous_go_to_point.h"
#include "autonomous_go_to_point_avoid.h"

/*
 * The measure / turn / drive cycle behind AUTONOMOUS_GO_TO_POINT, for other
 * states to build on. A state starts one move with a goToPointBegin... call,
 * then calls goToPointStep() every loop until it returns ARRIVED (done) or a
 * status that ends the move (GAVE_UP, BOXED_IN). goToPointStep() sends the
 * motor command itself, including the stop at zero stamina.
 */

struct PositionReading;
struct StaminaReading;
struct MotorReading;
struct DistanceReading;

// Top Hat rule for states 8, 9 and 10. They always stop while the Top Hat
// reports zero stamina. This setting covers the case where there is no valid
// Top Hat reading at all (not plugged in, or not answering):
//   false: keep driving, as Manual does, so the states can be tested without it.
//   true:  hold still until a valid reading arrives.
constexpr bool GOTO_STOP_WITHOUT_TOPHAT_READING = false;

// Speeds and tolerances for one move. States 8 and 9 use
// GO_TO_POINT_STANDARD_PROFILE, which is the GOTO_ constants.
struct GoToPointProfile {
    float turnRpm;            // pivot speed, each wheel
    float driveRpm;           // straight-line cruise
    float slowRpm;            // last part of each leg
    float slowDownMm;         // switch to slowRpm this far from the leg's end
    float checkDistanceMm;    // longest drive between Vive checks
    float finalStretchMm;     // a leg may run this much longer to reach the goal in one go
    float arriveToleranceMm;  // done when the axle midpoint is this close
    float turnCoastDegrees;   // stop a pivot this much early; it coasts the rest
    uint32_t settleMs;        // wait after stopping before reading the Vive
    uint32_t measureMs;       // how long to average Vive readings
    uint8_t maxCorrections;   // measure/turn/drive cycles before giving up
    bool measureAfterTurn;    // false: trust the encoder turn and drive straight away
};
extern const GoToPointProfile GO_TO_POINT_STANDARD_PROFILE;

// Axle midpoint in field millimeters and chassis heading in degrees.
struct GoToPointPose {
    bool valid = false;
    double xMm = 0.0;
    double yMm = 0.0;
    float headingDegrees = 0.0f;
};

// Read the Vive once (stopped), then report ARRIVED. goToPointLastPose() has the result.
void goToPointBeginMeasure(const GoToPointProfile &profile);

// Go to a field point: measure, turn, drive, repeat. avoidObstacles adds the
// state 9 sidestep.
void goToPointBeginTrip(double xMm, double yMm, const GoToPointProfile &profile, bool avoidObstacles);

// Turn in place to a field heading, checking with the Vive, until it reads
// within toleranceDegrees. It reports GAVE_UP if profile.maxCorrections turns
// do not get there.
void goToPointBeginFacing(float headingDegrees, const GoToPointProfile &profile,
                          float toleranceDegrees);

// Encoder-only moves, with no Vive reading. Positive degrees turn left.
// A negative distance drives backward.
void goToPointBeginTurnBy(float degrees, const GoToPointProfile &profile);
void goToPointBeginDriveBy(float distanceMm, float rpm, const GoToPointProfile &profile);

// Stop the wheels and drop the current move.
void goToPointStop();

// Run the current move for one loop.
GoToPointAvoidStatus goToPointStep(const PositionReading &position,
                                   const StaminaReading &stamina,
                                   const MotorReading &motor,
                                   const DistanceReading &distance);

// The last pose measured with the Vive.
GoToPointPose goToPointLastPose();

// That pose moved along by what the current leg has driven on the encoders.
GoToPointPose goToPointEstimatedPose();

// Distance still to drive on the current leg toward a trip's goal, or a
// negative number when not driving such a leg.
float goToPointLegRemainingMm();

// The pose for a pair of raw Vive readings, front receiver then back.
GoToPointPose goToPointPoseFromVive(double frontX, double frontY, double backX, double backY);
