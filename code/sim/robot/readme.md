# Team12 CAD robot

Open `../world/worlds/full_game_map.wbt` in Webots R2025a and press **Play** in
real-time mode. The controller prints a local dashboard URL:

**http://127.0.0.1:8080/?sim=1**

Open that URL in your browser. The existing dashboard is served directly by the
simulator controller; no separate web server is needed. Keep **Demo Only off**,
select the desired robot state, and use the same on-screen joystick, dashboard
keyboard controls (W/A/S/D), or gamepad as with the real robot in Manual Control. Enable **Auto Refresh** to
watch telemetry. The Webots 3D view no longer captures drive keys.

Python 3.9+ must be configured as Webots' Python command. A C++17 compiler and
ArduinoJson 7 are required. The build automatically finds ArduinoJson in
`~/Documents/Arduino/libraries/ArduinoJson/src` or
`~/Arduino/libraries/ArduinoJson/src`; alternatively set `ARDUINOJSON_INCLUDE` to
its `src` directory. A local ignored fallback can also live at
`firmware/build/deps/ArduinoJson/src` (this machine has ArduinoJson 7.4.2 there).
Set `CXX` to select another compiler. macOS, Linux, and
64-bit Windows native builds are supported. Windows uses MinGW-w64 (included
with Webots); the build searches PATH, `WEBOTS_HOME`, the standard per-user and
Program Files Webots locations, then Qt's `C:/Qt/Tools/mingw*/bin` directories.
For a custom installation, set `CXX` to the full path to `g++.exe`.
Windows builds produce a DLL with statically linked compiler runtimes, so
Python does not need the compiler's DLL directory on its own PATH.

The controller builds the firmware automatically on startup. Source/header changes
invalidate the build cache; restart the Webots controller or reload the world to
use edits. You can check compilation separately:

```sh
python3 code/sim/robot/firmware/build.py
```

Build artifacts stay under the gitignored `firmware/build/`. If port 8080 is occupied,
set `TEAM12_SIM_PORT` in the environment used to launch Webots (for example 8081)
and use the URL printed by the controller. Only one simulation can bind a given
port. The bridge listens on loopback, so it is accessed from this computer.

The page explicitly labels the simulator connection. The usual dashboard opened
elsewhere, without `?sim=1` on localhost, still targets the physical robot.

The visible robot is converted from `WholeCar1202.STEP`, exported by SolidWorks
2026 as STEP AP214. All 39 leaf component instances and their assembly placements
are retained. The original source and provenance are in
`../../../admin/project_documents/robot_building/`. Dynamics and some collision
shapes remain approximations; CAD appearance does not imply calibrated physics.

## Layout

- `config/robot.json`: dimensions, their provenance categories, and provisional physics.
- `generate_robot.py`: standard-library PROTO generator; run from any working directory.
- `import_cad.py`, `requirements-cad.txt`: offline STEP-to-mesh converter and dependencies.
- `style_cad.py`: repeatable component colors, preserving CAD triangle geometry.
- `supplemental_hardware.py`: fitted upper servo/arm and standoffs missing from STEP.
- `meshes/cad/`: generated binary STL meshes and assembly/source/checksum manifest.
- `meshes/collision/`: complete parts rejoined by the robot generator for collision and mass calculations; independent of visual material boundaries.
- `protos/Team12Robot.proto`: reusable differential-drive robot with collision geometry.
- `controllers/robot_io/robot_io.py`: Webots device/control loop and telemetry.
- `controllers/robot_io/dashboard_bridge.py`: dashboard hosting and HTTP command exchange.
- `firmware/`: desktop Arduino/WebServer adapters, native build and loader.
- `tests/test_dashboard_bridge.py`: tests against the compiled firmware and HTTP transport.

Regenerate after editing configuration or updating the field:

```sh
python3 code/sim/world/generate_world.py
```

The world generator regenerates the robot PROTO, adds its contact properties,
and spawns it in `../world/worlds/full_game_map.wbt`. A separate `wall_following_medium.wbt` provides a perimeter circuit with the same ramps, raised platform, and railings.
`generate_robot.py` can also run independently to regenerate just the PROTO.
Edit configuration or generators rather than generated assets.

Webots starts `../world/controllers/robot_io/robot_io.py`, a small launcher that
runs the controller implementation here in `controllers/robot_io/robot_io.py`.
Robot code and configuration remain together in this directory.

## Coordinates and devices

Robot-local axes: +x forward, +y left, +z up. The origin is the axle midpoint's
projection onto the floor. Spawn z = 1 mm provides initial settling clearance.
Wheel hinge axes are +y on both sides; positive velocity drives forward.
Webots motor velocities and encoder positions use rad/s and radians.
To convert RPM to rad/s, multiply by pi/30. Convert radians to the firmware's
nominal encoder edges with `angle / (2*pi) * 451.74` (these simulated encoders
remain ideal continuous measurements, not electrical interrupt signals).

| Device | Meaning |
| --- | --- |
| `left_motor`, `right_motor` | Torque-driven plant receiving PWM from the original motor PI controller |
| `left_encoder`, `right_encoder` | Wheel angle in radians |
| All five VL53L0X distance channels | Nine rays across a 25-degree full field of view, millimeters |
| `ground_truth_position` | GPS at robot origin, meters; enable in a future controller |
| `ground_truth_attitude` | Ideal attitude; enable in a future controller |
| `scoop_servo`, `scoop_position` | CAD kicker joint and actual joint angle |
| `swing_servo`, `swing_position` | Upper horizontal-sweep joint and fitted supplemental arm |
| `beacon_ir_receiver` | Forward-facing Webots infrared receiver for the field beacon |

The distance controller samples at 50 ms. Finite readings below the assumed
2 m maximum become valid `WallDetected` readings. Readings at or above the
maximum become valid `NoWallDetected` readings; their distance is unused.
Missing, negative, or non-finite samples remain invalid and stop wall following.
The native input format uses a number for a detected distance, an object
`{"status": "NoWallDetected"}` for no return, and null for a sensor failure.
The dashboard still displays null when there is no measured distance.
Webots averages nine rays on each of the five distance channels. The cone angle comes from the VL53L0X specification. Ray weighting is a simulator approximation. The cube-bay reading can include surrounding geometry. Check capture against the simulated cube position. The model omits noise, reflectivity, I2C failures, and initialization timing. [ST datasheet, p. 21](https://www.st.com/resource/en/datasheet/vl53l0x.pdf#page=21)

## CAD conversion and dimensions

The checked-in meshes are sufficient to run Webots; CAD tooling is only needed
when importing a changed STEP. To reproduce the conversion on Windows:

```powershell
py -3.11 -m venv code/sim/robot/firmware/build/cad-venv
& code/sim/robot/firmware/build/cad-venv/Scripts/python.exe -m pip install -r code/sim/robot/requirements-cad.txt
& code/sim/robot/firmware/build/cad-venv/Scripts/python.exe code/sim/robot/import_cad.py
python code/sim/world/generate_world.py
```

On other platforms use the equivalent Python 3.11 venv `bin/python` path.
Open CASCADE imports the solid surfaces, nested instance transformations and
available colors. The source uses a generic blue-gray appearance; `style_cad.py`
assigns simulator materials without changing the triangle coordinates. Plywood/MDF
plates have tan faces and dark laser-cut edges. Tires are black, hubs blue,
gearboxes brass, motor cans and fasteners silver, sensor boards blue, cases black,
and the LiPo silver. These material choices are visual styling, not CAD material
properties used for mass. Tessellation uses a 0.15 mm linear deflection setting and
0.22 rad angular deflection. These are meshing settings, not a certification of
physical manufacturing accuracy. The 687,204 triangles are split into 79 material-separated meshes
of at most 20,000 triangles so Webots can cast shadows without its per-shape
triangle-limit warnings. Splitting does not simplify or discard geometry.

CAD uses millimeters and +Y up. The conversion maps robot coordinates to
(-CAD X, CAD Z, CAD Y), with the axle midpoint projected onto the ground as origin.
The translation removed from CAD is recorded in `meshes/cad/assembly.json`.
The CAD chassis is 228.6 mm long and 139.144 mm across at its widest extension;
its main plates are 130 mm wide. The tire contact centers are 145.5 mm apart,
with 35 mm wheel radius. Wheel contact cylinders use the approximately 6.13 mm
outer-radius band of the rounded tire; complete 11 mm hub/tire geometry remains
visible. The earlier 10 x 8 inch footprint in `documented` is retained only as
historical planning data and no longer sizes the rendered robot.

The kicker, servo output shaft, horn and retaining screw move together about the
CAD shaft/bearing axis: x=89.2875 mm, z=66.1 mm, parallel to +y. December 2 CAD
exports the scoop tucked inside. Command 0 matches this pose; increasing the
command rotates outward through the low point and upward, ending at joint
-pi for command 180. Startup command 90 is joint -pi/2. The complete CAD mesh
stays above the floor across this sweep. This checks ground clearance, not
all self-collisions or a calibrated physical servo limit. The 180-degree travel
and physical horn indexing remain provisional.

The December 2 assembly includes the T-shaped upper whisker (Part4), replacing
the earlier 75 mm placeholder. Its central 4 mm hole defines the pivot at
(-59.3407, -44, 168.2425 mm). Command 0 matches its forward-facing CAD pose,
90 points right, and 180 points rearward. The +z hinge uses negative rotation.
The upper servo body and twelve mounting standoffs remain supplemental fitted
geometry; the arm itself and its collision surface use the original CAD profile.
Its full sweep reaches approximately 269 mm from the front Vive point. The
existing 190 mm navigation-radius assumption does not cover every extended
whisker pose; autonomous clearance planning still needs calibration for this arm.

The four external ToF sensors start just beyond their CAD sensor packages. A fifth
ray, `cube bay`, looks across the bay from the robot's right side. Its mount is
an approximation. The full-game world starts with one physical cube in the bay.
The firmware uses a 60 mm bay-sensor threshold. The Find Cube performance test also checks that a cube center is inside the moving robot’s bay.

## Collision geometry and dynamics assumptions

Structural collisions now use the complete rejoined CAD surfaces: chassis and
mount plates, motor/caster brackets, sensor packages/holder, bearing, battery
holders, scoop and whisker. The front mouth and all CAD cutouts remain open;
there is no enclosing box across the cube bay. Each moving mesh stays in its
servo's joint frame. Batteries and the servo case retain close-fitting boxes.
Wheels use cylindrical contacts and the rear caster uses a low-friction sphere.
Fasteners and internal motor details remain visual only; body self-collision is
still disabled. Mesh contacts cost more than the old boxes and are still a
rigid-body approximation (no foam deformation or flexible printed parts).

Chassis center of mass and inertia remain explicit provisional values in
`assumed.body_center_of_mass` and `assumed.body_inertia`, independent of the
collision surface. Total provisional mass is 1.206 kg: 0.941 kg body, 0.13 kg
scoop assembly, 0.015 kg whisker, two 0.05 kg wheels, and 0.02 kg rear support.
Moving arm inertias are estimated from their CAD collision geometry.

Both servos are MG996R, confirmed by the user, modeled at 4.8 V. The
[TowerPro specification](https://towerpro.com.tw/product/mg996r/) paragraph gives
0.19 s/60 degrees and 9.4 kg-cm stall torque: `maxVelocity` = 5.511566 rad/s,
`maxTorque` = 0.921825 N m. The product page's summary table differs (0.17 s/60);
we use the voltage-specific paragraph. Ideal unloaded 180-degree travel is
0.57 s. Actual Webots motion includes inertia, damping, and contact loads;
wall-clock time also depends on simulation speed. These limits do not reproduce
the complete real torque-speed curve, supply sag, backlash, deadband or control
electronics. Measure the installed servos to calibrate further. Endpoint buttons
send the target angle directly; LB/RB intentionally sweep the requested whisker
angle at 60 degrees/s for manual control.

An opt-in Webots integration check sweeps a 50.8 mm cube into the front mouth
with the scoop raised and checks that solid chassis surfaces still collide:

```sh
python code/sim/robot/tests/run_webots_collision_check.py --webots /path/to/webots
```

It builds an isolated fixture under `firmware/build/collision-check`, using the
same generated collision geometry and a fixed chassis to isolate clearance.
It does not alter the open full map or use its dashboard port.

Wheel torque is capped at 0.196 N m. The original firmware PI loop produces PWM;
the provisional DC motor plant applies `stall_torque * (duty - velocity/free_speed)`
with 220 RPM free speed, clamped to stall torque. The adapter distinguishes
coasting (both driver inputs low) from dynamic braking (both high). Zero-RPM
commands and zero-duty PI corrections now brake; the brake torque opposes wheel velocity. Tire/field
friction is 0.8 and rear support friction is 0.01. Traction, lifting capacity and
ramp performance require hardware measurements before drawing conclusions.

The current firmware remains the source of truth for software behavior, sensor
channels, 75 RPM command limit, 50 ms range interval and 451.74 encoder edges/turn.

## Shared firmware and hardware boundary

The native build compiles the existing files directly from `code/src/robot/`:

- `robot.ino` and `robot.cpp`: setup, main loop, state dispatch, previous-state handling.
- Every `src/states/*.cpp`: all six state behaviors and their statuses.
- `src/sensors/motor/motor.cpp`: speed limiting, encoder filtering, PI control,
  startup boost, reversal delay and 750 ms watchdog.
- `src/sensors/arms/arms.cpp`: servo command validation/conversion and readback.
- `src/sensors/web_and_wifi/webserver.cpp`: original JSON validation, command
  acceptance and telemetry serialization using ArduinoJson 7.

There is no separate Python state machine or command validator. These robot
source files are unchanged. The desktop compiler uses simulator-only `Arduino.h`,
`WiFi.h` and `WebServer.h` adapters. HTTP requests are passed one at a time into
`server.handleClient()` in the original `loop()`. Its GET snapshot timing is
preserved: some status/output changes appear on the next loop's snapshot.

Python supplies Webots-derived position, range readings and encoder pulses.
Encoder callbacks registered by the real driver are invoked for each accumulated
edge. Firmware PWM writes become wheel torque through the plant model above.
The real arm driver executes and reports its last commanded angle, just as on
hardware. The simulator forwards valid `readArms()` commands to Webots position
motors with finite speed and torque. The exported CAD pose corresponds to the
firmware's startup command of 90 degrees (zero simulation joint angle).
`scoop_servo` uses a direct-drive mapping `-(command - 90)` degrees around +y.
Its provisional mechanical travel is clamped to [-1.2, 0.55] radians; this keeps
the lowered kicker clear of the field. `swing_servo` uses `(command - 90)` degrees
around +z, limited to +/-pi/2. Calibration of real servo zero, direction, travel,
speed and torque is still required. These mappings do not change robot firmware.

The website deliberately has no scoop control yet and continues to send
`scoop: {}`, preserving its last command. Direct local simulator HTTP requests
can exercise the existing firmware scoop input for integration checks.
The existing website arm control commands the upper swing joint and visible
supplemental arm. GET `/state` includes
`simulation.servo_joint_radians` as separate actual Webots joint feedback;
`arms` continues to mean firmware last-command telemetry, not measured position.

The GPIO/I2C/WiFi electronics and raw sensor decoding are adapters, not emulated
ESP32 peripherals. `millis()` follows simulation time; `micros()` also accounts
for host processing time within each tick so the firmware's A* work budget ends.
Use real-time simulation for browser timing. Pausing freezes firmware time and
physics; requests that time out while queued are discarded. A previously accepted
motor command follows the original simulation-time watchdog on resume.

All state selections are enabled. Wall following runs the latest shared C++
state code, including side-distance correction and stopping on invalid sensors.
Autonomous find-cube checks the bay first. If it is empty, the robot sweeps in place before
driving to the middle and four corners. When it finds a cube, it stops to average ten Vive poses, then turns slowly to align
the bay using that averaged heading and the bottom sensor's mounting offset. The angle error, wheel diameter, track width, and commanded RPM determine one
timed alignment turn, as in goal scoring. Paused time does not count toward either move. Once aligned, it
converts the pickup distance into a drive time using wheel diameter and RPM, stopping early if the
bay sensor confirms capture. An empty bay at the end of the drive time restarts the search. Standalone find-cube stays active after capture and restarts
its local sweep on a valid empty-bay reading. Invalid bay or pose readings stop the
approach; an approach that takes 10 seconds without capture restarts the search.
With A* selected, autonomous goal waits for capture and navigates
to the selected approach, averages ten Vive poses, turns to face the opening,
and drives forward while extending the arms. Run
`python3 code/sim/robot/tests/run_goal_trials.py --method "a*"` from the repository
root to check all four goals in Webots. These trials start one navigation leg from
the approach, with the high-goal starts on the platform. Restart the controller after source edits to rebuild
the firmware.

Position is ideal GPS/attitude mapped into the dashboard's 1000â€“8000 coordinate
range, with the same receiver mounts as the real robot. Relative to the axle, the front
receiver is 81.6 mm behind and 45 mm right, and the back receiver is 108.6 mm behind
and 1 mm right. Heading is calculated
from those raw receiver coordinates, matching the hardware Vive driver. The team circuit report identifies the two upward-facing Vive detectors as Everlight PD70-01C photodiodes. This pose-based model omits lighthouse illumination, angular sensitivity, and optical dropout. Range readings are
five simulated ToF sensors. `simulation_inputs` in `config/robot.json` supplies stamina
(default 100, or null for an invalid reading).

The fixed beacon is a Webots `Robot` with an omnidirectional `infra-red`
Emitter at the ring's 3.75-inch height. Its `beacon_emitter` controller broadcasts
25 Hz during simulation seconds [0, 30), 662 Hz during [30, 60), then repeats.
Pausing freezes this schedule; resetting the world restarts it at 25 Hz.
The emitter sends the decoded frequency in a packet every 50 ms. Transport
channel 12 is an identifier, not the modulation frequency.

The robot's forward-facing infrared Receiver accepts packets within a provisional
40-degree full cone. The team's Lab 2 detector uses the LTR-4206E. Webots uses its +/-20-degree half-sensitivity points as a binary detection boundary. The physical detector has a gradual response. [Lite-On datasheet](https://optoelectronics.liteon.com/upload/download/DS-50-92-0073/LTR-4206E%20Data%20Sheet%20%20Rev.D.PDF) Webots checks the emitter's 4 m range and collision geometry
blocking the sightline; the beacon stays fixed in place. Receiver
position `[0.118, 0, 0.09525]` m and aperture are in `config/robot.json`; range is
in `../world/config/field.json`. These are assumptions to calibrate against hardware.
Webots does not use either participating robot's own body to block its IR link.
These visibility rules use Webots' native
[Emitter](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/emitter.md)
and [Receiver](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/receiver.md).

The adapter clears the inactive frequency and expires a received signal after
150 ms without a fresh packet. No signal reports raw 0 and clamped -1 on both
channels. This models visibility and decoded frequency, not individual pulse
edges, the hardware's 500 ms counting window, photodiode response, or noise.
At a frequency switch, telemetry follows the next packet (within about 50 ms).

For a fixed test input, explicitly add `simulation_inputs.beacon` as an object
such as `{"raw_25hz": 25, "clamped_25hz": 25}`, or null for invalid readings,
then restart the controller. Omit the key to use the live infrared receiver.
The native runtime also accepts changing these inputs per step in automated tests.

## Verification

```sh
python3 -m unittest discover -s code/sim/robot/tests -v
```

Tests compile/load fresh firmware instances and exercise all six state selections,
real A* path output, beacon transitions, zero-stamina stopping, PWM/PI output,
encoder callbacks, arm commands, watchdog expiration, original JSON rejection,
and HTTP requests into the firmware. No firmware source edits were required.
JavaScript/Python syntax and generator references were checked.

Checked in Webots R2025a on Windows on November 30, 2026, using Python 3.14
and Webots' bundled MinGW-w64 compiler. The live dashboard loaded with Demo
Only off and Auto Refresh on. Forward/reverse travel, left/right turns, release
commands, watchdog expiration, navigation planning, and manual arm command
telemetry were exercised. An Xbox controller was not tested.

The alternating IR update was verified over a complete live 60-second cycle:
25 Hz, 662 Hz at 30 seconds, then 25 Hz at 60 seconds. Turning away cleared both
channels; the existing turn-to-beacon state reacquired the signal and stopped.
Automated tests cover the switch boundaries, stale/malformed packets, signal
expiry/reacquisition, and firmware detection of either frequency.

The live run exposed torque-feedback instability at the original 16 ms physics
step. The world now uses 2 ms; an unloaded-wheel regression test checks the
plant's numerical stability. Zero idle-velocity thresholds keep the torque-driven
chassis responsive after resting; otherwise wheels could turn with almost no
chassis travel. Dynamic braking slows a zero-RPM wheel but does not lock it instantaneously. These checks establish software operation,
not a calibrated physical model. Clearance, stopping distance, traction and gain
tuning still depend on measured wheel track, sensor poses, mass, friction and
motor parameters.

Webots node semantics were checked against the upstream R2025a
[Cylinder](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/cylinder.md),
[HingeJointParameters](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/hingejointparameters.md), and
[DistanceSensor](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/distancesensor.md)
references.

The motor model has no calibrated gearbox friction. PI now calculates duty without either the fixed baseline or speed-based
feed-forward. The integral correction limit is 100 percentage points so it can
supply the full output range. Startup boost and reversal delay remain.
An unloaded closed-loop regression exercises 7, 10, 21, 30 and 75 RPM with mean
absolute steady-state error below 2 RPM. Loaded contact and traction still need
physical calibration.

## Wall-following circuit test

For the calibration history, measured comparisons, current settings, and fresh
flat/hill GIFs, see [wall-following calibration](../../../calibration/wall_following/README.md).
The 30 RPM settings and lap timings below describe earlier revisions; the
calibration report separates those from the current 60 RPM hill calibration and recovery logic.

Run `python3 code/sim/world/generate_wall_following_map.py` after regenerating the
main world, then open `code/sim/world/worlds/wall_following_medium.wbt`. It uses the same
robot, native firmware and contact parameters, with four uninterrupted walls and
the full course's two ramps, 8.5-inch-high platform, and railings. Goals, obstacles,
beacon, and loose cubes are omitted. This is an isolated controller test, not a substitute
for the competition world.

The following describes the historical wall-following trial firmware. The current
firmware uses three wall-following statuses: `FINDING_WALL`, `FOLLOWING`, and
`PATH_BLOCKED`.

In the trial, the robot drives at 30/30 RPM and steers at 21/30 or
30/21 RPM. Blocked-path recovery counter-rotates at -30/30 RPM, with a minimum
800 ms turn and a 300 mm clear-path threshold. Any front obstacle within 200 mm
enters `PATH_BLOCKED`, regardless of how close it is. Only insufficient Vive
movement (fewer than 20 raw coordinate units over two seconds in the same
movement-expecting status) enters `STUCK`. That status backs up at -21/-21 RPM until a fresh two-second
poll confirms movement, then enters `FINDING_WALL` to reassess the front and right walls. Polling resets
on status changes or invalid Vive data and does not track stamina. Zero stamina
still stops the motors; the robot can remain `STUCK` until movement resumes.
The entire behavior waits for valid front-bottom/front-right distances, front Vive position,
and stamina. Missing readings send a stop and reset the movement poll.
There is no rear sensor or backup timeout: rear clearance and a blockage behind
the robot remain limitations of this simple recovery behavior.

The zero-command brake uses the DRV8833 both-inputs-high mode documented in
[TI's datasheet](https://www.ti.com/lit/ds/symlink/drv8833.pdf).

The lap results below describe the earlier flat enclosure, before the hill was
added; they do not validate a lap on the current map.

December 1 validation: the flat test completed ordered east/north/west/south
checkpoints and returned past the starting position in 77.1 simulated seconds,
with no physics warnings. The cluttered competition trial continued for more
than nine simulated minutes with recovery, but did not establish a full
perimeter lap. The 25-test suite passed. Local traces are stored under the
ignored `firmware/build/reports/` directory.

PI-only follow-up: all 25 tests passed, including 7â€“100 RPM tracking. The flat
perimeter lap completed in 78.5 simulated seconds. Dynamic braking uses
`MOTOR_BRAKE` on both inputs; the existing startup boost is retained.

The lap timings above predate the position-based `STUCK` status refactor.

Mode entry now calls `resetWallFollow()` to clear status, movement history, and
turn timing. The blocked-turn timer accumulates only intervals with a turn
command, valid required readings, and positive stamina. Regression coverage
includes Manual-mode re-entry and sensor/stamina pauses (31 tests passed).

Latest map validation (December 1): renamed the original complete course to
`full_game_map.wbt` without changing its contents; the isolated enclosure is
`wall_following_medium.wbt`. The current firmware completed an enclosure lap in
83.3 simulated seconds after adding braking when PI output reaches zero during
a nonzero RPM command. Previously that wheel coasted, and observed 30/30 RPM
could defeat a requested 30/21 correction. This changes the shared motor driver,
not only the simulator.

The subsequent full-game trial ran 600 simulated seconds with no physics
warnings, but failed to escape a small region near an obstacle. It alternated
FOLLOWING/PATH_BLOCKED with small position changes and never entered STUCK.
Status changes reset the movement window, and local rocking can exceed the
20-unit threshold without useful overall progress. A full-game circuit and
natural recovery are therefore NOT validated by the enclosure pass. All 33
regression tests pass; detailed traces/logs are in `firmware/build/reports/`.

## December 1 assembly update

The new STEP adds `Part3` (a horizontal plate above the middle deck) and a mirrored
Top Hat support. The drivetrain and scoop placements are unchanged. The upper
servo plate changes outline and moves its mounting holes 7.9566 mm forward and
10 mm left. The existing supplemental small servo, 75 mm whisker arm and four
upper supports follow those holes; the other eight standoffs remain in place.
These supplemental pieces are still absent from STEP and remain approximations.
Motor parameters, servo zero/direction/travel, masses, inertia and controller
behavior are preserved. Both worlds reference the same updated robot PROTO.

## December 2 controller layout

RT sets forward speed; LT sets reverse speed. Left-stick horizontal input steers
while a trigger is held. D-pad left/right turns in place at 15 RPM. Hold LB/RB
to sweep the whisker toward 0/180 degrees at 60 degrees per second; releasing
holds the angle. X/Y still select whisker endpoints. Right stick and A/B still
control the scoop. Focus loss stops driving and requires neutral controls again.

## Simulated observed dashboard feedback

The simulator GET `/state` adds `simulation.servo_angle_degrees` (scoop/swing),
`simulation.motor_rpm` (left/right), raw `servo_joint_radians`, and
`observed_at_ms`. Servo readings invert each joint calibration; wheel RPM uses
signed encoder-angle differences each physics step. These are ideal simulated
measurements, so they reflect motion and stalls, not just the target command.
Invalid samples are null. Existing firmware telemetry remains unchanged.
In simulator mode the dashboard uses this feedback for Obs. and refreshes every
100 ms with Auto Refresh on; missing feedback displays a dash. Physical mode
retains its existing telemetry and 250 ms refresh interval.

## Navigation display

Select Navigate, click an unshaded goal (or enter coordinates), then Apply State.
Selecting a point never starts movement. Applying Navigate enables telemetry
refresh; the website shows planning failures explicitly. `navigation-grid.js`
is generated together with firmware `mapInfo.h`, including clearance-inflated
blocked cells. The default spawn puts the front Vive point in free cell (12,12),
connected to the central field. Driving into a shaded clearance area can prevent
a new plan: move back to unshaded space before applying another goal.

The Webots controller is a Supervisor solely to draw a non-colliding teal route
from firmware waypoints. Both displays use cell centers, as the path follower
does. The world overlay clears when navigation stops or has no valid path.

The Webots navigation overlay shows a teal ribbon and destination dot after Apply State.
It follows ramp/platform height and adds no collision geometry. Returning to Manual
or clearing the active route removes the overlay.

## Ramp-entry exclusion experiment (December 3)

Pulled base commit `96a14c9` and ran 48 full-physics Webots trials using the real
firmware, PI controller and CAD collision geometry. Each map variant used 12
cases: both ramps, start x = ±1.60 m, start y = -0.20/0.10/0.40 m, heading toward
the field center, and goals at x = ±0.85 m (incline) or ±0.20 m (platform),
y = 0.51 m. Arms remained at 90 degrees. Each case had a 100 simulated-second
limit including one second of settling. The robot and firmware were reset
between cases. Other dynamic field objects were not reset between cases.

| Extra entry exclusion | Arrived | Timed out following path | No path |
| --- | ---: | ---: | ---: |
| Original map | 0 | 12 | 0 |
| 5 cm | 5 | 7 | 0 |
| 7.5 cm | 5 | 3 | 4 |
| 10 cm | 6 | 2 | 4 |

The experimental rectangles extend the first 35 cm of each inner ramp rail's
projected footprint toward the entrance and into the ramp, followed by the usual
107 mm robot clearance inflation. The 5 cm margin helped five platform cases,
but no incline cases. Wider margins helped some incline cases but rejected both
goals from each y = 0.40 m start. Rejection is not a successful climb.
Most baseline failures stopped at the ramp foot, near x = ±1.41 m.
This supports entry alignment as a contributor, but does not establish a reliable
fix or isolate the contact responsible. A useful next experiment is an explicit
flat-ground alignment waypoint and heading requirement before entering the ramp.

The production map is restored unchanged. Exclusions remain opt-in because none
of the tested margins reliably solved the problem. These are deterministic
scenario comparisons, not independent random samples or hardware validation.
Webots reported contact truncation warnings (only the deepest 10 contacts used)
during these runs; collision physics remains an approximation. Per-trial results
are in `tests/results/ramp_trials_2026-12-03.json`; full logs remain locally under
`firmware/build/ramp-trials/`.

Reproduce a variant (close the trial process before changing the generated map):

```sh
TEAM12_RAMP_ENTRY_EXCLUSION_M=.05 python3 code/sim/world/generate_map_obstacles.py
python3 code/sim/robot/tests/run_ramp_trials.py --label exclusion-05 --webots /path/to/webots
# Restore the normal firmware and dashboard map after experiments:
python3 code/sim/world/generate_map_obstacles.py
```

The trial runner creates a separate world/controller under ignored build output;
it does not modify the competition world. `--timeout` sets the simulated time
limit and `--scoop` allows separate arm-pose diagnostics (not part of these 48
trials). Rebuild/restart any existing simulator after restoring its map.

Validation: all 10 navigation tests and 9 obstacle-map tests passed. The full
76-test suite reports eight failing wall-follow/stamina assertions in unchanged
firmware behavior; the localhost HTTP test passes when run outside the sandbox.
The firmware map header and dashboard grid match the pulled revision after
restoration. No autonomous navigation or motor-control source was changed.

## Navigation-speed follow-up (December 3)

Ran another 48 physics trials with the same 12 scenarios, 100-second limit,
90-degree arm commands, and reset protocol. Only `NAV_FORWARD_SPEED_RPM` changed;
turn-speed limit (24 RPM), heading gain, motor controller, and physics stayed fixed.
These RPM values are the forward-speed setting, not a constant measured wheel
speed: navigation reduces forward motion with heading error and adds steering.

| Forward setting | Entry exclusion | Arrived | Timed out | No path |
| --- | --- | ---: | ---: | ---: |
| 30 RPM (earlier baseline) | None | 0 | 12 | 0 |
| 45 RPM | None | 1 | 11 | 0 |
| 60 RPM | None | 2 | 10 | 0 |
| 90 RPM | None | 0 | 12 | 0 |
| 30 RPM (earlier comparison) | 5 cm | 5 | 7 | 0 |
| 60 RPM | 5 cm | 5 | 7 | 0 |

Higher speed alone gave small, inconsistent improvements and did not solve the
stall. Combining 60 RPM with the exclusion did not improve the total arrival
count over the exclusion at 30 RPM. This does not establish an optimal speed;
it tests only the listed settings with unchanged steering gains. Production
speed remains 30 RPM and the original map is restored. Detailed results are in
`tests/results/ramp_speed_trials_2026-12-03.json`. The collision warnings and
physics limitations described above also apply here.

The runner now captures the navigation header in each run's settings and supports
a temporary speed override, restored on exit (including ordinary exceptions):

```sh
python3 code/sim/robot/tests/run_ramp_trials.py --label speed-60 --forward-rpm 60 --webots /path/to/webots
```

Run trials serially: the override temporarily changes the shared firmware header,
so do not rebuild another firmware instance during a trial. The 10 navigation
and 9 obstacle-map regression tests pass after restoration.

## Back-receiver reverse-navigation experiment (December 3)

Ran 24 additional trials on the original map, without entry exclusions or stuck
recovery, at the best previously tested speed-only setting (60 RPM). Planning,
waypoint advancement, and arrival used the back Vive receiver. Steering compared
the target heading with body heading + 180 degrees. Wheel commands were
`left = -forward - turn`, `right = -forward + turn`, preserving the angular
correction while reversing translation. All other control parameters stayed fixed.
A compiled-firmware check confirmed -60/-60 RPM for a straight rearward target
and zero output/arrival when the back receiver entered the goal cell.

| Mode at 60 RPM, original map | Arrived | Timed out | No path |
| --- | ---: | ---: | ---: |
| Forward, earlier comparison | 2 | 10 | 0 |
| Reverse, initially rear facing into field | 1 | 11 | 0 |
| Reverse, original body orientation | 0 | 12 | 0 |

Each row uses the same twelve start/goal combinations described above. The first
reverse row flips starting body yaw by 180 degrees so the rear initially faces
toward the field center; the second keeps the original body orientation and lets
the controller turn. Reference-receiver positions therefore differ between the
orientation variants even at identical chassis positions. Both use the same
100-second time limit and 90-degree servo commands. This is a ramp-approach
scenario suite, not a whole-map random coverage test. The earlier reset protocol
and collision-model limitations apply. Reverse navigation did not improve arrival
counts in these cases. Production navigation is restored to forward/front-sensor
operation at 30 RPM, with the original map. Stuck recovery was not part of this
experiment. The 10 navigation and 9 map regression tests pass after restoration.

Results: `tests/results/ramp_reverse_trials_2026-12-03.json`.
Reproduce the rear-first variant using:

```sh
python3 code/sim/robot/tests/run_ramp_trials.py --label reverse-60-rear-first --forward-rpm 60 --reverse --rear-first-start --webots /path/to/webots
```

Omit `--rear-first-start` for the original starting orientation. The runner
restores both navigation source and speed header on exit; run experiments
serially and do not build other firmware instances while overrides are active.

## Navigation stuck recovery experiment (December 3; subsequently reverted)

The tested navigation variant reported `Stuck` and used the wall-following thresholds and recovery
commands from `autonomous_wall_follow.h`: one second of the same commanded
movement, less than 30 Vive units of forward displacement or less than 10 degrees
of turn progress. A stalled left curve backs at -10/-20 RPM; straight/right
curves back at -20/-10 RPM. A jammed in-place turn reverses its last wheel commands.
Stops, reverse driving and one-wheel pivots do not start a stuck observation.
Movement-category changes and missing required readings reset the observation.

Recovery uses three seconds of commanded motion, paused when navigation cannot
move because of position/heading or stamina validity. Unlike wall following's
unconditional timer exit, navigation also requires measured recovery displacement
(or heading change for a turning recovery) before declaring it unstuck. It then
stops, discards the old path, preserves the goal and replans from the current front
Vive receiver. A new goal or mode re-entry clears recovery. No rear clearance
sensor, recovery timeout, retry limit or blocked-start escape planner was added;
a robot that cannot move during recovery remains in `Stuck`.

Ran the same 12 physical scenarios for five configurations (60 new trials), using
the same 100-second limit, initial orientations and 90-degree arm poses:

| Speed / extra entry exclusion | Earlier arrivals without recovery | Arrivals with recovery | No path | Timeout |
| --- | ---: | ---: | ---: | ---: |
| 30 RPM / none | 0 | 3 | 7 | 2 |
| 30 RPM / 5 cm | 5 | 5 | 4 | 3 |
| 30 RPM / 10 cm | 6 | 4 | 8 | 0 |
| 60 RPM / none | 2 | 4 | 5 | 3 |
| 60 RPM / 5 cm | 5 | 4 | 6 | 2 |

Timeout includes either still following/retrying or still stuck. Successful
recovery does not guarantee a new route: backing into a clearance-blocked cell
causes the existing planner to return `NoPathFound`. The 10 cm map also retains
its four initially invalid starts. The results support some benefit on the
original map, but do not establish a reliable climb strategy; recovery can also
interrupt otherwise successful routes. The recovery variant was subsequently reverted at the user’s request. Production
navigation matches the pulled revision: front-receiver forward navigation at
30 RPM, the original map, and no stuck-recovery/replanning substate.
Detailed trials and observed recovery counts are saved in
`tests/results/ramp_recovery_trials_2026-12-03.json`. The same deterministic-scenario
and collision-model limitations noted above apply.

Regression coverage checks the selected backup/turn response, mirrored curve
recovery, lack of false recovery completion without movement, pausing on stamina
or position loss, goal replacement, and replanning from the new position to the
original destination.

Validation: all 15 navigation tests pass, including five new recovery tests.
The 81-test full suite still reports the same eight wall-follow/stamina assertion
failures observed before this change; no additional full-suite failures appeared.

The five recovery-only regression tests were also removed with the revert.
Trial results above are retained as experiment history, not current behavior.

## Narrow ramp lanes (December 3)

Tested 204 cases while changing only the allowed ramp/entry cells. Navigation
remained the original front-receiver, forward-driving controller at 30 RPM,
without stuck recovery. Servo commands remained 90 degrees. A corridor selects
cell centers within a lateral band on both inclines and a short approach, and
ends at the platform edges (world x = ±0.4572 m). Original obstacle padding is
preserved everywhere, and **no extra exclusions are added on the flat platform**.
Widths describe allowable receiver-target positions, not the physical robot width.
The 2 cm band selects one grid row, whose tiles span about 21.8 mm laterally.

Initial 12-case suite, with ramp/platform goals on the selected lane or y = .51 m:

| Band width | Band center y | Entry extent abs(x) | Arrivals | No path | Timeout |
| --- | --- | --- | ---: | ---: | ---: |
| 2 cm | .51 m | 1.50 m | 8 | 0 | 4 |
| 6 cm | .51 m | 1.50 m | 5 | 0 | 7 |
| 10 cm | .51 m | 1.50 m | 6 | 0 | 6 |
| 2 cm | .53 m | 1.50 m | 10 | 0 | 2 |
| 2 cm | .55 m | 1.50 m | 12 | 0 | 0 |
| 2 cm | .55 m | 1.58 m | 8 | 4 | 0 |

The first three width cases were each repeated with an entry extent of 1.54 m.
Grid quantization makes 1.50 m and 1.54 m identical maps; all repeated counts
matched. These are repeatability checks, not three additional distinct layouts.
The 1.58 m extent changes the grid and pushes alignment one column farther back,
but excludes four starting poses from the original suite.

Expanded validation used chassis starts x = ±1.62 m, y = -.40/-.10/.20/.45/.51/.60 m,
both ramps and destinations at either incline x = ±.85 m, y = .55 m or platform
x = ±.20 m. Each validation set contains 24 cases and retains the 100-second limit.

| Entry extent | Heading offset | Platform goal y | Arrivals | No path | Timeout |
| --- | --- | --- | ---: | ---: | ---: |
| 1.50 m | +15 degrees | .60 m | 20 | 0 | 4 |
| 1.50 m | -15 degrees | .40 m | 10 | 0 | 14 |
| 1.58 m | +15 degrees | .60 m | 24 | 0 | 0 |
| 1.58 m | -15 degrees | .40 m | 12 | 0 | 12 |

Both heading and platform destination differ between these validation sets, so
the difference cannot be attributed to heading alone. In the last set all twelve
incline goals succeeded and all twelve platform goals timed out. Several failed
platform runs climbed partway before drifting into the rail. The .55 m lane is
strong on the original scenarios, but the expanded suite does **not** establish
reliable navigation to every open platform location. A static grid specifies
waypoints; it does not guarantee that the physical chassis stays inside its lane.

The original production map remains in place; the corridor is saved as an opt-in
experiment. Inspect its exact valid/invalid cells in the generated dashboard map
when enabled. The original navigation code, speed, and platform obstacles are
unchanged. To reproduce the 12/12 original-suite candidate:

```sh
TEAM12_RAMP_CORRIDOR_WIDTH_M=.02 TEAM12_RAMP_CORRIDOR_CENTER_Y_M=.55 TEAM12_RAMP_CORRIDOR_ENTRY_X_M=1.50 python3 code/sim/world/generate_map_obstacles.py
python3 code/sim/robot/tests/run_ramp_trials.py --label corridor-center-0.55 --ramp-y .55 --webots /path/to/webots
# Restore the original map (with no corridor environment overrides):
python3 code/sim/world/generate_map_obstacles.py
```

For the extended validation, add `--start-x 1.62 --start-ys -.4 -.1 .2 .45 .51 .6`
and either `--yaw-offset 15 --platform-y .60` or
`--yaw-offset -15 --platform-y .40`. Set the entry extent to 1.58 for the longer
approach. Ramp goals must lie on the narrow lane; other incline cells are invalid.
The .55 m lane corresponds to row 60, raw Vive Y 7000–7099 (target center 7050).

Detailed settings and outcomes: `tests/results/ramp_corridor_trials_2026-12-03.json`.
These are deterministic scenario tests using approximate collision physics, not
independent random samples or hardware guarantees. Original contact truncation
warnings and reset limitations remain applicable. A new map regression verifies
that corridor exclusions preserve all original obstacles and leave the platform
unchanged.

The structured clearance calibration report and illustration media are in
[calibration/robot_clearance](../../../calibration/robot_clearance/README.md).
