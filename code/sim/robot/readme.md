# Team12 provisional robot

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
its `src` directory. Set `CXX` to select another compiler. macOS and Linux native
builds are supported; Windows needs a separate toolchain adapter.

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

This is a **provisional, simplified mechanical model**, not a conversion of the
SolidWorks assembly. The original CAD and build references are preserved in
`../../../admin/project_documents/robot_building/`. The user approved using a
provisional model while no complete neutral assembly export is available.

## Layout

- `config/robot.json`: dimensions, their provenance categories, and provisional physics.
- `generate_robot.py`: standard-library generator; run from any working directory.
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

The distance controller samples at 64 ms: the requested firmware interval of
50 ms rounded up to a multiple of the world's 16 ms step. Values at the assumed
2 m maximum are treated as invalid/out-of-range and reported as zero with
`valid: false`; this cannot distinguish an object exactly at the maximum from
no return. Both sensors must be valid for `all_readings_valid` to be true.
The single-ray range model omits real VL53L0X field of view, noise, reflectivity,
I2C failures, and initialization timing.

## Source-based dimensions and assumptions

The November 5 design plan supplies the planned 10 × 8 in footprint, 70 × 8 mm
wheels, axle roughly 3.25 in behind the front, and 3.5 × 5.8 in front bay. These
are planning dimensions, **not measurements of the November 29 CAD**. The latest
CAD archive confirms named wheel, motor, chassis, ToF mount, servo and rear-wheel
parts exist; its native SolidWorks geometry has not been decoded here.

Track width (195.2 mm), chassis width (180 mm), plate thickness (3 mm), sensor
mount poses, rear-support location, and electronics envelope are assumptions.
The U-shaped chassis retains an open front bay. The rear electronics block is a
coarse collision envelope, not a component-by-component assembly. No moving
scoop/kicker, servo mechanisms, Top Hat geometry, or beacon receiver is modeled.

Total mass is provisionally 1.2 kg (1.08 kg body, two 0.05 kg wheels, 0.02 kg rear
support), following the design plan's calculation assumption, not a scale reading.
Wheel torque is capped at an assumed 0.196 N m. The original firmware PI loop
produces PWM; a provisional linear DC motor plant applies
`torque = stall_torque * (signed_duty - angular_velocity/free_speed)` with a
220 RPM free speed, clamped to the stall torque. Zero PWM coasts. This is a
simulation assumption rather than a measured motor/driver model. Tire/field friction is assumed 0.8. The rear support
is a low-friction fixed sphere (0.01), approximating a caster/omni support; it is
not the CAD skate wheel's actual mechanism. These values are unsuitable for
traction or ramp-performance conclusions until measured and calibrated.

The current firmware in `../../src/robot/` is the source of truth for sensor
channels, device roles, control behavior and software constants. The simulator
uses its front/right distance channels, 100 RPM motor limit, 50 ms requested
range interval and 451.74 encoder edges per wheel turn. Ground-truth devices
provide simulator pose information for checkout.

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
hardware; the provisional robot still has no articulated arm geometry.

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
(default 100, or null for an invalid reading) and beacon readings (default null).
To inject a detected beacon for a test, set `beacon` to an object such as
`{"raw_25hz": 25, "clamped_25hz": 25}` and restart the controller. These explicit
test inputs do not model the Top Hat game referee or beacon optics. The native
runtime also accepts changing these inputs on each step for automated tests.

## Verification

```sh
python3 -m unittest discover -s code/sim/robot/tests -v
```

Tests compile/load fresh firmware instances and exercise all six state selections,
real A* path output, beacon transitions, zero-stamina stopping, PWM/PI output,
encoder callbacks, arm commands, watchdog expiration, original JSON rejection,
and HTTP requests into the firmware. No firmware source edits were required.
JavaScript/Python syntax and generator references were checked.

Webots itself was unavailable during implementation, so wheel/contact dynamics
and the complete live browser-to-Webots experience still need a simulator run.
The software behavior is shared, but physical clearance and gain tuning depend
on calibrating wheel track, sensor poses, mass, friction and motor parameters.

Webots node semantics were checked against the upstream R2025a
[Cylinder](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/cylinder.md),
[HingeJointParameters](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/hingejointparameters.md), and
[DistanceSensor](https://github.com/cyberbotics/webots/blob/R2025a/docs/reference/distancesensor.md)
references.
