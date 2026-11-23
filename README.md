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

The distance sensors, servo mechanisms, battery sensing, and corral sensor still
have reserved wiring rather than complete drivers. Motors and beacon sensing are
currently enabled; Vive and Top Hat support must be enabled in
[`robot.h`](code/src/robot/robot.h) when their hardware is connected.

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
* Node.js for the desktop controller checks (no npm packages required):
  `node code/test/desktop_controller/gamepad.test.cjs` and
  `node code/test/desktop_controller/whisker.test.cjs`.
* A C++17-capable `g++` for the [host tests](code/test/states/README.md).
* **Webots R2025a** for `code/sim/world/worlds/sportsball.wbt`.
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
The client sends a `POST` to `/state` containing the requested state, left and right
wheel RPM, and a timestamp. A `GET` to the same endpoint returns the robot's
state and sensor readings. ArduinoJson parses incoming commands and builds the
responses on the ESP32.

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

### Selecting a State

Choose a behavior from **Requested behavior**, then press **Send data** to send
the state change to the robot. Choosing an entry alone does not submit it.

| State | Behavior |
| --- | --- |
| **Manual control (0)** | Drive from the webpage. Set the speed slider and hold a direction button to move; release it to stop. Selecting a direction also switches to manual control. |
| **Autonomous · Navigate (1)** | Planned navigation to Vive locations. The state is defined, but its behavior is not implemented yet. |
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
| [`src/sensors/distance_sensors`](code/src/robot/src/sensors/distance_sensors) / [`src/sensors/whisker`](code/src/robot/src/sensors/whisker) | Reserved distance-sensor and whisker-arm wiring. |
| [`code/src/desktop_controller`](code/src/desktop_controller) | The browser interface, including its HTML, styling, and JavaScript. |
| [`code/test/web_and_wifi`](code/test/web_and_wifi) | A standalone API test sketch with default sensor readings and no motor output. |
| [`code/sim`](code/sim) | The Webots field model, dimensions, and generation script. |
| [`admin`](admin) | Course materials and project documents. |
| [`media`](media) | Project images and videos. |
| [`submission`](submission) | Report source and PDF. |
