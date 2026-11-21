MEAM5100 Final Project
======================

**University of Pennsylvania, MEAM 5100, Team 12**

This repository contains our robot code and browser controller for SportsBall.
The robot uses an ESP32-S3, two drive motors with encoders, and a DRV8833 motor
driver. We use the webpage to send wheel speeds and select a behavior. The ESP32
reads the sensors and handles motor control in its main loop.

## Current Implementation

We have manual driving and an autonomous turn-to-beacon state implemented. In
manual mode, holding a direction button sends a command every 150 ms. Releasing
it sends a stop command. The speed slider sets the requested wheel RPM, up to
20 RPM. Left and right turn the wheels in opposite directions.

For turning toward a beacon, the robot keeps the left wheel stopped and requests
10 RPM on the right wheel. Once either sensor recognizes its beacon frequency,
the robot stops and returns to manual control. We classify the two inputs
independently as 25 Hz or 662 Hz, with -1 meaning that the frequency is outside
the expected range.

The other autonomous states are still placeholders. Vive position readings and
Top Hat communication are implemented, but both are currently disabled in
[`robot.h`](code/src/robot/robot.h). The motor and beacon flags are enabled.
These flags need to match the hardware connected for a given test.

## Motor Control

We separate receiving a command from applying it. `updateMotorRPM()` saves the
requested speeds. `updateMotorControl()` runs from the main loop and updates
the output every 50 ms, even when no new command arrives.

The controller measures wheel speed from encoder pulses and uses PI feedback
to adjust the duty cycle. The current gains are `Kp = 1.0` and `Ki = 1.0`.
Normal duty is limited to 60%, with a 100 ms pulse at full duty when a wheel
starts. A direction change turns the output off for 250 ms before reversing.
These settings still need tuning on the robot under load.

If no valid motor command arrives for 750 ms, the controller sets the targets
to zero. Autonomous turning supplies its own commands each loop. When the Top
Hat is enabled and reports zero stamina, the motor controller also stops both
wheels.

## Running the Robot

Open [`robot.ino`](code/src/robot/robot.ino) in the Arduino IDE and select the
ESP32-S3 board and its port. The current code compiles with ESP32 board package
3.3.12 and ArduinoJson 7.4.3. Check the pin assignments and connected-device flags
before uploading.

The robot creates its own Wi-Fi network. The network settings are in
[`wifi_info.cpp`](code/src/robot/src/web_and_wifi/wifi_info.cpp). Connect the
computer to that network, then serve the controller from the repository root:

```sh
python3 -m http.server 8000 --directory code/src/desktop_controller
```

Open [localhost:8000](http://localhost:8000/) in the browser. The webpage sends
requests to `http://192.168.1.131:8080/state`; this is the robot's API address.
If the robot address changes, update `ROBOT_ADDRESS` in
[`index.html`](code/src/desktop_controller/index.html) as well.

Use **Refresh** to read the current state, wheel speeds, beacon frequencies,
Vive coordinates, and stamina. To start the beacon turn, select **Autonomous ·
Turn to beacon** and press **Send data**. Selecting a manual direction returns
the robot to manual control.

## Code Organization

* [`robot.ino`](code/src/robot/robot.ino) reads the sensors, handles state
  transitions, and runs the selected behavior.
* [`motor`](code/src/robot/src/motor) contains the driver setup, encoder
  interrupts, PI calculations, and output timing.
* [`web_and_wifi`](code/src/robot/src/web_and_wifi) sets up the access point
  and the JSON API used by the webpage.
* The other folders under [`robot/src`](code/src/robot/src) contain the beacon,
  Vive, Top Hat, and remaining sensor code.
* [`code/test/web_and_wifi`](code/test/web_and_wifi) is a standalone sketch for
  testing the API with default sensor readings and no motor output.
* [`submission`](submission) contains the report source and PDF.

## Field Model

We also have a Webots model of the SportsBall field in
[`code/sim/world`](code/sim/world). It contains the ramps, goals, obstacles,
cubes, and beacon. Robot behavior and beacon signals are not simulated yet.
Open `worlds/sportsball.wbt` in Webots R2025a. The
[simulation README](code/sim/world/readme.md) explains the dimensions and the
assumptions used to build the field.
