MEAM5100 Final Project
======================

**University of Pennsylvania, MEAM 5100, Team 12**

We are building an ESP32-S3 robot for SportsBall, with manual control from a
webpage and autonomous behaviors for navigating the field, finding the beacon,
and scoring cubes. The drive base uses two motors with encoders and a DRV8833
driver. The encoders let us measure wheel speed and adjust the motor output to
match the requested RPM.

The robot is designed to support:

* **Beacon sensors:** Read the 25 Hz and 662 Hz signals and turn toward a beacon.
* **Vive receivers:** Use front and back position readings to locate the robot
  and calculate its heading.
* **Top Hat:** Report Wi-Fi usage over I²C, read stamina, and stop the motors
  when stamina reaches zero. The Top Hat provides the game whisker and LED ring.
* **Distance sensors:** Use VL53L0X sensors for wall following and obstacle detection.
* **Mechanisms and other inputs:** A servo arm for triggering an opponent's
  whisker, a cube lift, battery sensing, and a corral sensor.

The distance sensors and arms servo have drivers. Battery sensing and the corral
sensor still have reserved wiring. Set the hardware connection flags in
[`robot.h`](code/src/robot/robot.h) to match the connected devices.

## Operating the Robot

### Windows development tools

The complete project uses these tools:

* Arduino IDE with Espressif's **esp32 3.3.12** board package and
  **ArduinoJson 7.4.3** for firmware. Add
  `https://espressif.github.io/arduino-esp32/package_esp32_index.json` to
  Additional Boards Manager URLs. Select **ESP32S3 Dev Module** for a generic
  ESP32-S3 build; confirm the actual board and USB port before uploading.
* Python 3 for the controller HTTP server and field generator. Both use only
  the standard library; no pip packages are required.
* **Webots R2025a** for `code/sim/world/worlds/full_game_map.wbt`.
* MiKTeX with XeLaTeX for the report, which uses Windows fonts. From
  `submission`, run `xelatex -interaction=nonstopmode -halt-on-error report.tex`.
  MiKTeX can install missing LaTeX packages on demand.

The archived magnetometer lecture example additionally uses **Adafruit LIS3MDL**
and its Adafruit Unified Sensor and BusIO dependencies. The robot's Vive and
course HTML libraries are already included in this repository.

Restart your terminal after installing tools or changing PATH. On Windows,
`python` can be used wherever the instructions below show `python3`.

### Firmware and controller

Open [`robot.ino`](code/src/robot/robot.ino) in the Arduino IDE. Install the
**esp32 board package by Espressif Systems** through Boards Manager and
**ArduinoJson** through Library Manager, then select the ESP32-S3 board and its
port. We compiled this version with ESP32 package **3.3.12** and ArduinoJson
**7.4.3**. WiFi, WebServer, and Wire come with the board package; the Vive code
is included in the repository. Check the pin assignments and connected-device
flags before uploading.

The robot and the computer communicate over Wi-Fi. The robot creates its own
Wi-Fi access point and runs a web server using HTTP over TCP. The webpage acts
as the client, and the server and client exchange JSON messages with each other.
The client sends a `POST` to `/state` with commands grouped by subsystem:

```json
{
  "state": { "requested_state_idx": 0 },
  "motor": { "leftRPM": 0, "rightRPM": 0 },
  "arms": { "swing": { "angleDegrees": 90 }, "scoop": {} },
  "vive": { "goal": null },
  "metadata": { "timestamp": 123 }
}
```

For autonomous navigation (state `1`), `vive.goal` must be supplied as an
`[x, y]` integer pair within the bounds in `vive_detection.h` (currently
1000–8000 inclusive). The controller exposes goal fields when navigation is
selected, and both the browser and device validate them. The start comes from
the robot's front Vive sensor when a new goal is accepted. The device converts
raw Vive coordinates into coarser planning cells. A null goal is allowed for
other states. Old packets with top-level state, motor, or timestamp fields are
no longer accepted.

A `GET` to the same endpoint returns the robot's readings, also grouped by
subsystem. ArduinoJson parses commands and generates responses on the ESP32.

The response also includes a `navigator` object with `mode_idx`, `mode_name`,
`path`, `startPosXY`, `startCellXY`, `goalPosXY`, and `goalCellXY`. Modes are
`AutoNAV_OFF` (0), `Planning` (1), and `FollowingPath` (2). Position pairs use raw
Vive units; cell pairs use planning-grid coordinates. `path` contains integer
cell IDs in start-to-goal order, or `[NAV_NO_PATH]` (serialized as `-2147483647`
on the ESP32) when no route exists. Before a goal is accepted, navigation is off,
the path is empty, and the coordinate pairs are `[0, 0]`.

The Wi-Fi network settings are configured in
[`wifi_info.cpp`](code/src/robot/src/sensors/web_and_wifi/wifi_info.cpp). Connect the
computer to that network. With Python 3 installed, run this from the repository
root to serve the webpage:

```sh
python3 -m http.server 8000 --directory code/src/desktop_controller
```

Open [localhost:8000](http://localhost:8000/) in the browser. The page connects
to the robot at `http://192.168.1.131:8080/state`. If that address changes,
update `ROBOT_ADDRESS` in [`index.html`](code/src/desktop_controller/index.html).

### Running in Webots

Two maps are available: `full_game_map.wbt` contains the complete game course;
[`wall_following_map.wbt`](code/sim/world/worlds/wall_following_map.wbt) is the
enclosure with the course's ramps, raised platform, and railings for isolated wall-following laps.

Open [`full_game_map.wbt`](code/sim/world/worlds/full_game_map.wbt) in Webots R2025a
and run in real-time mode. The robot controller builds the shared firmware and
serves the web control at [127.0.0.1:8080/?sim=1](http://127.0.0.1:8080/?sim=1).
No separate HTTP server is needed. Keep **Demo Only off** and enable **Auto
Refresh**. Select keyboard or mouse controls to drive the simulated robot.
The field beacon alternates 25 Hz and 662 Hz every 30 simulation seconds;
the robot detects it through a directional, line-of-sight infrared receiver.

Python 3.9+, ArduinoJson 7, and a C++17 compiler are required. Windows can use
Webots' bundled MinGW-w64 compiler, which the build detects automatically.
See [the simulator setup and limitations](code/sim/robot/readme.md) for details.
The visible robot uses the exported STEP assembly, with articulated wheels and
kicker. Fitted upper-servo/arm and standoff geometry fills hardware absent from
the export; plates use plywood/MDF styling and components use realistic colors. Dynamics remain provisional. Navigation currently
plans a route without driving it. Releasing the drive command removes motor power; the model coasts.

### Selecting a State

Choose a behavior from **Requested behavior**, then press **Send data** to send
the state change to the robot. Choosing an entry alone does not submit it.

| State | Behavior |
| --- | --- |
| **Manual control (0)** | Drive from the webpage. Set the speed slider and hold a direction button to move; release it to stop. Selecting a direction also switches to manual control. |
| **Autonomous · Navigate (1)** | Plans a grid path from the front Vive sensor to the supplied goal. Planning only: motors remain stopped, and there are no automatic state transitions. |
| **Autonomous · Wall follow (2)** | Planned wall-following circuit using distance sensors. The state is defined, but its behavior is not implemented yet. |
| **Autonomous · Goal (3)** | Planned autonomous cube scoring. The state is defined, but its behavior is not implemented yet. |
| **Autonomous · Find beacon (4)** | Planned beacon search. The state is defined, but its behavior is not implemented yet. |
| **Autonomous · Turn to beacon (5)** | Keep the left wheel stopped and request 10 RPM on the right wheel. When a 25 Hz or 662 Hz beacon is detected, stop and return to manual control. |

Press **Refresh** to request the latest current and previous state, requested
and measured wheel speeds, encoder counts, beacon readings, Vive coordinates
and heading, and Top Hat stamina. These readings update when you refresh;
sending a command does not automatically refresh the displayed sensor values.

## Code Organization

The main sketch brings the sensor readings together, applies requested state
changes, and calls the selected behavior in `src/states`. Each state receives
const references to the readings and supplies its own `MotorInput`. Each hardware
module keeps its setup and reading functions in its own folder under `src/sensors`.
Unfinished autonomous states send a stop command until their behavior is implemented.
Each state sets both motor RPMs to zero when a valid stamina reading is zero.

| File or folder | What it contains |
| --- | --- |
| [`code/src/robot/robot.ino`](code/src/robot/robot.ino) | Device setup, the main loop, state transitions, and the behavior switch. |
| [`src/states`](code/src/robot/src/states) | One source/header pair per state, including manual control and turn-to-beacon behavior. |
| [`robot.h`](code/src/robot/robot.h) / [`robot.cpp`](code/src/robot/robot.cpp) | Hardware flags, state IDs and names, and current and previous state. |
| [`src/sensors/motor`](code/src/robot/src/sensors/motor) | Motor pins, encoder interrupts, requested RPM, PI feedback, and output timing. |
| [`src/sensors/web_and_wifi`](code/src/robot/src/sensors/web_and_wifi) | Access-point settings and the JSON command and telemetry endpoints. |
| [`src/sensors/beacon_detection`](code/src/robot/src/sensors/beacon_detection) | Pulse counting, frequency measurements, and beacon classification. |
| [`src/sensors/vive_detection`](code/src/robot/src/sensors/vive_detection) | Front and back receiver readings, position filtering, and heading calculation. |
| [`src/sensors/tophat`](code/src/robot/src/sensors/tophat) | I²C communication for Wi-Fi usage and stamina. |
| [`src/sensors/distance_sensors`](code/src/robot/src/sensors/distance_sensors) / [`src/sensors/arms`](code/src/robot/src/sensors/arms) | Two VL53L0X distance sensors and the arms servo driver. |
| [`code/src/desktop_controller`](code/src/desktop_controller) | The browser interface, including its HTML, styling, and JavaScript. |
| [`code/test/arms_servo_test`](code/test/arms_servo_test) | Standalone servo test. Send an angle from 0–180 in Serial Monitor. |
| [`code/test/tophat_test`](code/test/tophat_test) | Standalone Top Hat test. Send a packet count from 0–255 in Serial Monitor. |
| [`code/sim`](code/sim) | The Webots field model, dimensions, and generation script. |
| [`calibration/wall_following`](calibration/wall_following/README.md) | Wall-following calibration history, motor/threshold comparisons, and flat/hill simulation GIFs. |
| [`calibration/robot_clearance`](calibration/robot_clearance/README.md) | Navigation clearance and cube-retention calibration, results, and GIFs. |
| [`admin`](admin) | Course materials and project documents. |
| [`media`](media) | Project images and videos. |
| [`submission`](submission) | Report source and PDF. |

## Hardware Test Sketches

Open either test sketch in Arduino IDE and select **ESP32S3 Dev Module**.
Each sketch reuses its robot driver and runs only that peripheral. Keep the
sketch inside this repository so its relative driver includes resolve.
Use Serial Monitor at **115200 baud**, with **Newline** or **Both NL & CR**.
Both tests write once and print one reading only after a serial command.

The servo test starts at 90 degrees on GPIO 48. Send an angle such as `45`
to change it. The output reports the commanded angle and pulse width, not
measured position; the servo has no position feedback.

The Top Hat test uses SDA GPIO 8, SCL GPIO 17, address `0x28`, and a 40 kHz
bus. Send a packet count such as `5`; the test writes that count once, then reads
stamina once. Output distinguishes a failed I²C write from a missing stamina
byte. This test uses the driver’s individual transactions for each command without
changing the robot’s normal 500 ms polling interval.

Uploading either test replaces the robot firmware. Upload `robot.ino` again
when you finish testing.

### Time-of-flight distance sensors

Install **Adafruit VL53L0X** and its dependencies through Arduino Library Manager.
The two sensors share `Wire1`: SDA GPIO 1 and SCL GPIO 39. Connect their XSHUT
lines to GPIO 40 (`front`) and GPIO 41 (`right`). The breakout boards must
provide XSHUT pull-ups; setup releases each line to assign addresses 0x30 and 0x31.
GPIO 21 remains reserved. `ROBOT_DISTANCE_IS_CONNECTED` controls setup and reads.

`setupDistance()` starts continuous measurements. `readDistance()` polls every
50 ms and returns cached data between polls. Each `TimeOfFlightReading` contains
`distance_mm`, `valid`, and `last_update_ms`; `DistanceReading.all_readings_valid` requires both
sensors to be valid. Unready, failed, and rejected measurements return invalid
readings with distance zero. The loop polls this driver and reports `distance.front` and `distance.right`
in millimeters through GET /state, using null for invalid readings. State behavior
is not yet wired to these readings.

Arm telemetry is grouped under `arms.swing` and `arms.scoop`, each with
`requestedAngleDegrees`, `pulseWidthUs`, and `last_update_ms` (null when invalid).
Commands use `angleDegrees` inside each arm object. Swing is required; an empty
or omitted scoop object leaves scoop unchanged. The website currently controls
and displays only swing.
