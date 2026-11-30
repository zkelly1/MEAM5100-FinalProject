# Team12 CAD robot

Open `../world/worlds/sportsball.wbt` in Webots R2025a and press **Play** in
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
its `src` directory. Set `CXX` to select another compiler. macOS, Linux, and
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

The visible robot is converted from `WholeCar1129.STEP`, exported by SolidWorks
2026 as STEP AP214. All 36 leaf component instances and their assembly placements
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
and spawns it in `../world/worlds/sportsball.wbt`. There is only one world.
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
| `distance_front`, `distance_right` | Ideal single-ray distance, lookup table returns millimeters |
| `ground_truth_position` | GPS at robot origin, meters; enable in a future controller |
| `ground_truth_attitude` | Ideal attitude; enable in a future controller |
| `scoop_servo`, `scoop_position` | CAD kicker joint and actual joint angle |
| `swing_servo`, `swing_position` | Upper horizontal-sweep joint and fitted supplemental arm |
| `beacon_ir_receiver` | Forward-facing Webots infrared receiver for the field beacon |

The distance controller samples at 50 ms, matching the requested firmware
interval and a multiple of the world's 2 ms step. Values at the assumed
2 m maximum are treated as invalid/out-of-range and reported as zero with
`valid: false`; this cannot distinguish an object exactly at the maximum from
no return. Both sensors must be valid for `all_readings_valid` to be true.
The single-ray range model omits real VL53L0X field of view, noise, reflectivity,
I2C failures, and initialization timing.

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
physical manufacturing accuracy. The 681,512 triangles are split into 75 material-separated meshes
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

The kicker, servo output shaft, horn and retaining screw move together. Its axis
is the measured common axis of the MG996R shaft/horn and opposite bearing:
robot x=89.2875 mm, z=66.1 mm, parallel to +y. The small servo belongs in the upper
rectangular opening and turns around +z, sweeping horizontally off the side,
as confirmed by the user. The STEP includes that mounting plate but not the small
servo or arm. At the user's request, `supplemental_hardware.py` adds a fitted blue
9g servo body (23 x 12 x 23 mm), a 75 x 6 x 3 mm light plastic arm, and twelve gray
metal standoffs at shared CAD mounting holes. These are **supplemental approximations**,
kept separate from the 36 STEP-derived instances. The upper joint is placed at
(-56.797, -54, 176.05 mm); its shaft offset and 12 mm height above the plate are
assumptions. At 90 commanded degrees the arm extends along robot -y, off the right
side; its +z hinge makes the sweep horizontal. Dimensions and zero orientation
can be calibrated in `config/robot.json` when actual hardware/CAD is available.

The front/right virtual ToF devices are placed just beyond the corresponding
CAD sensor packages; all four exported packages remain visible, but the firmware
continues to use two channels. IR/Vive mounting and sensor models remain idealized.
The website and physical firmware are unchanged.

## Collision geometry and dynamics assumptions

Chassis/mount plate and kicker collisions use their imported meshes, preserving
openings. Batteries and the servo case use CAD-aligned bounding boxes. Fine
fasteners/electrical details are visual only. Tire contacts use cylinders and the
multidirectional rear wheel uses a low-friction sphere at its CAD center; its
individual rollers are not simulated. Body self-collision remains disabled.

Total mass is provisionally 1.2 kg: 0.941 kg body, 0.13 kg kicker assembly, 0.009 kg
upper servo endpoint, two 0.05 kg wheels, and 0.02 kg rear support. These are not
CAD material-derived or measured masses. Inertias are estimated from complete collision geometry.
The thin upper arm uses a provisional explicit inertia (including output-shaft inertia)
to avoid Webots' thin-body solver edge case. These values still need physical calibration.
Wheel torque is capped at 0.196 N m. The original firmware PI loop produces PWM;
the provisional DC motor plant applies `stall_torque * (duty - velocity/free_speed)`
with 220 RPM free speed, clamped to stall torque. Zero PWM coasts. Tire/field
friction is 0.8 and rear support friction is 0.01. Traction, lifting capacity and
ramp performance require hardware measurements before drawing conclusions.

The current firmware remains the source of truth for software behavior, sensor
channels, 100 RPM speed limit, 50 ms range interval and 451.74 encoder edges/turn.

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

All state selections are enabled. Existing TODOs remain TODOs: wall following and
goal control are placeholders, and navigation plans a path but does not yet drive
it. This is the current robot behavior, not a substitute simulator algorithm.

Position is ideal GPS/attitude mapped into the dashboard's 1000–8000 coordinate
range, with virtual receivers 40 mm ahead/behind the axle. Range readings are
ideal front/right rays. `simulation_inputs` in `config/robot.json` supplies stamina
(default 100, or null for an invalid reading).

The movable beacon is a Webots `Robot` with an omnidirectional `infra-red`
Emitter at the ring's 3.75-inch height. Its `beacon_emitter` controller broadcasts
25 Hz during simulation seconds [0, 30), 662 Hz during [30, 60), then repeats.
Pausing freezes this schedule; resetting the world restarts it at 25 Hz.
The emitter sends the decoded frequency in a packet every 50 ms. Transport
channel 12 is an identifier, not the modulation frequency.

The robot's forward-facing infrared Receiver accepts packets within a provisional
60-degree full cone. Webots checks the emitter's 4 m range and collision geometry
blocking the sightline; the emitter moves with the beacon when pushed. Receiver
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
chassis travel. Zero PWM still coasts, so releasing the drive input does not
instantly eliminate physical motion. These checks establish software operation,
not a calibrated physical model. Clearance, stopping distance, traction and gain
tuning still depend on measured wheel track, sensor poses, mass, friction and
motor parameters.

Webots node semantics were checked against the upstream R2025a
[Cylinder](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/cylinder.md),
[HingeJointParameters](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/hingejointparameters.md), and
[DistanceSensor](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/distancesensor.md)
references.
