# MEAM5100-FinalProject-MobileRobot

Authors: Zachary Kelly, Joseph Barrasse, Tina Jin

![Six robots with red and blue team flags driving around the SportsBall field in Webots](media/performance/sportsball-banner.gif)

## Overview

For our MEAM 5100 final project at the University of Pennslyvania, our team was tasked
with designing and building a mobile robot to compete in **SportsBall**. The
game combines collecting and scoring foam cubes, navigating ramps and obstacles,
and tackling opponents by triggering their whisker switches. An infrared beacon
signals which goal type is active, and a course-provided Top Hat device tracks stamina
and determines when the robot must stop to recover.

We were responsible for the complete robot development process: selecting parts
within the purchasing limit, designing the mechanical hardware and circuits,
fabricating and assembling the robot, soldering the electronics, writing the
firmware and control interface, and testing and refining the integrated system.
The project required both manual control and autonomous behaviors, including
Vive-based navigation, wall following, beacon detection, and cube scoring.

Please review the [project assignment](admin/course_materials/final_project_instructions/final_project_assignment_2026_c_docx.pdf)
and [SportsBall rules](admin/course_materials/final_project_instructions/sports_ball_rules_2026_a_v3_docx_1.pdf)
for more detailed information about the project tasks and game requirements.

### Parts Selection

We selected components around the robot's driving, sensing, and scoring needs
while working within the course budget of **$50 per team member ($150 for our
three-person team)** for budget-counted components. Course-provided parts and
lab supplies supplemented those purchases. Major components include an ESP32-S3 microcontroller,
two drive motors with encoders, a DRV8833 motor driver, servos, VL53L0X distance
sensors, Vive receivers, and infrared beacon detection circuitry.

Please review the [robot build documents](admin/project_documents/robot_building/)
for more detailed information about our parts selection, including the design
plan, electrical build document, and bill of materials (BOM).

### Hardware Design

The mechanical design brings together the drive base, chassis, cube scoop/lift,
and an arm for triggering an opponent's whisker. It also provides mounting for
the electronics, sensors, batteries, and Top Hat. The design had to account for
robot size limits, ramp clearance, cube handling, and access to components during
assembly and testing.

Please review the [robot build documents](admin/project_documents/robot_building/)
for more detailed information about the mechanical design, including the
[robot assembly](admin/project_documents/robot_building/robot.STEP). See the
[Webots simulation documentation](code/sim/robot/readme.md) for the CAD-derived robot model.

### Circuit Design

The electrical system connects the ESP32-S3 to the motor driver, encoders,
servos, distance sensors, Vive receivers, and beacon detection circuit. It also
communicates with the Top Hat over I2C to report wireless usage and read stamina.
Our circuit work included power distribution, sensor signal conditioning,
wiring, soldering, and testing each subsystem before integration.

Please review the
[electrical build document](admin/project_documents/robot_building/MEAM5100_Team12_Lab4.2_Circuits_1.docx)
for more detailed information about the circuit design, drawings, and wiring.
See the current pin assignments and device settings in the
[robot firmware](code/src/robot/).

### Software Design

The robot runs ESP32-S3 microcontroller firmware organized into hardware drivers and behavior
states. It is a modular finite state machine with an expandable number of states, with states able 
to be re-used as parts of other states, existing or to be developed in the future. A [browser controller](code/src/desktop_controller/) sends commands and displays
telemetry over Wi-Fi. The software also allows for the robot (or a reconstruction thereof) to be missing certain hardware sensors and still function. 
Only behaviors that require the missing sensors will not function. 

We further make use of Webots, a Robotics simulator, to provide a virtual testing ground 
for our robot's hardware and software, as well as for optimizing  parameters of certain functionality. 

Please review the [robot firmware](code/src/robot/) and
[browser controller source](code/src/desktop_controller/) for more detailed
information about the software implementation. 

See the
[Webots simulation documentation](code/sim/robot/readme.md) and
[calibration records](calibration/README.md) for simulation setup and testing details.

## Repository Layout

```text
MEAM5100-FinalProject-MobileRobot/
|-- README.md                       Project overview and performance results
|-- admin/
|   |-- course_materials/           Assignment, game rules, and project hardware references
|   `-- project_documents/
|       `-- robot_building/          Design plan, circuits, BOM details, and CAD files
|-- calibration/                    Calibration scripts and results
|   |-- robot_clearance/            Autonomous navigation clearance optimization and tuning
|   |-- wall_following/             Wall-following parameter optimization and tuning
|   `-- xbox_controller/            Controller mapping and characteristics measures
|-- code/
|   |-- src/
|   |   |-- robot/                  ESP32-S3 firmware and main Arduino sketch
|   |   |   `-- src/
|   |   |       |-- sensors/        Hardware drivers and Wi-Fi communication
|   |   |       `-- states/         Manual and autonomous behavior implementations
|   |   `-- desktop_controller/     Browser control interface and telemetry display
|   |-- test/                       Standalone hardware sketches and controller tests
|   `-- sim/
|       |-- robot/                  Webots robot model, firmware bridge, and tests
|       `-- world/                  Field models, map generators, and world files
|-- media/                          Project images and videos
`-- submission/                     Final report LaTeX source and PDF
```

## Performance

These simulator recordings show how our robot performs on the evaluation tasks.

### Manual control

You can manually control the robot’s drive motors, swing arm, and scoop. You can also record a sequence of inputs and have the robot replay it autonomously later.

- **On-screen joystick (mouse or touch).** Drag to drive and steer, then use the arm dials to position the swing arm and scoop.
- **Keyboard.** Drive and steer with WASD, move the swing arm with the arrow keys, and control the scoop with Q and E.
- **Xbox controller.** Use the triggers to drive, the left stick to steer, and the D-pad to turn in place. The bumpers control the swing arm and the right stick controls the scoop.

![Manual pickup, driving and scoring with the dashboard joystick](https://github.com/zkelly1/MEAM5100-FinalProject/blob/1869ed5fac3a64329f2282933c1c8a2943773950/media/performance/manual-webots.gif?raw=true)

**Saved route replay.** The operator records dashboard inputs, imports them into the C++ goal table, and selects the route. The robot uses wheel encoders to replay the drive segments and raises the scoop at the saved step.

![Saving, importing and replaying a route to the blue low goal](media/performance/naive-import-webots.gif)

### Autonomous Top Hat communication

The robot reports its Wi-Fi traffic to the Top Hat. The firmware counts incoming packets and sends the count over the I²C bus.

![Top Hat communication](media/performance/i2c.gif)

### Autonomous navigation

The robot uses Vive to locate itself and reach a requested point. A* finds a route through open grid cells and follows its waypoints. The naive method turns toward the destination and drives a direct leg using wheel encoders. The ground line shows the route or leg the robot has calculated.

| Open field · A* | Open field · naive |
| --- | --- |
| ![Open field · A*](media/performance/nav-open-astar.gif) | ![Open field · naive](media/performance/nav-open-naive.gif) |

| Ramp ascent · A* | Ramp ascent · naive |
| --- | --- |
| ![Ramp ascent · A*](media/performance/nav-ramp-astar.gif) | ![Ramp ascent · naive](media/performance/nav-ramp-naive.gif) |

For a sequence of Vive destinations, the robot plans the next A* path after reaching the current waypoint target.

![A* navigation through successive Vive destinations](media/performance/nav-astar.gif)

### Autonomous wall following

The robot follows a circuit with the wall on its right. The right-facing sensor guides steering corrections, and the lower front sensor detects corners where the robot needs to turn.

![Wall-following circuit in the practice enclosure](media/performance/wall.gif)

### Autonomous goal scoring

The robot carries a cube to a selected goal on the opposite side of the field. A* plans a path to the scoring approach and checks that the cube is still in the bay along the way. The naive method follows a saved sequence of wheel and scoop commands. The final approach positions the cube to cross the low sill or land in the high bin.

| A* approach to red high | Naive route to red high |
| --- | --- |
| ![A* approach to red high](media/performance/astar-red-high-score.gif) | ![Naive route to red high](media/performance/platform-red-high.gif) |

### Manual beacon reading

The operator points the infrared receiver toward the field beacon and reads its signal frequency on the dashboard.

![Read the beacon signal](media/performance/beacon.gif)

### Autonomous beacon finding and turning

Find Beacon sweeps for the signal and moves to another search point if the sweep misses. Turn to Beacon can rotate continuously or use Vive heading readings between turns. Both methods listen for the beacon as the robot turns.

![Find the beacon](media/performance/find.gif)

| Continuous turn | Vive-guided turn |
| --- | --- |
| ![Continuous turn](media/performance/turn-timed.gif) | ![Vive-guided turn](media/performance/turn-vive.gif) |

### Autonomous cube finding and scoring

The robot sweeps for a low object that the lower front sensor sees and the upper sensor clears. It turns toward the candidate, drives forward, and checks the bay sensor for capture. To score, it carries the cube along an A* path or a saved naive route. Repeating the search after delivery lets it attempt the next cube.

![Finding a loose cube and confirming capture in the bay](media/performance/cube.gif)

| Find and score · A* | Find and score · naive |
| --- | --- |
| ![Find and score · A*](media/performance/one-cube-blue-astar-score.gif) | ![Find and score · naive](media/performance/one-cube-naive.gif) |

### Autonomous beacon-selected goal scoring

The robot reads the beacon to select the active goal. A* plans an approach to that goal. The naive method selects the wheel and scoop sequence saved for it.

| Beacon-selected delivery · A* | Beacon-selected delivery · naive |
| --- | --- |
| ![Beacon-selected delivery · A*](media/performance/active-astar-score.gif) | ![Beacon-selected delivery · naive](https://github.com/zkelly1/MEAM5100-FinalProject/blob/1869ed5fac3a64329f2282933c1c8a2943773950/media/performance/active-naive-score.gif?raw=true) |
