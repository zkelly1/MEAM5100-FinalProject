# MEAM5100-FinalProject-MobileRobot

Authors: Zachary Kelly, Joseph Barrasse, Tina Jin

**TODO: Add a GIF of SportsBall being played by our robot here (either in real life or in the simulator).**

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
for more detailed information about the mechanical design, including SolidWorks
assembly archives and STEP exports. See the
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
|   |-- course_materials/           Assignment, game rules, lectures, and lab resources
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

Results, observations, and demonstration links will be added here after testing.
The checklist and task headings follow the project assignment; they do not
indicate that a task has been completed.

### Prerequisite and Progress Checks

| Check | Result |
| --- | --- |
| Meet robot dimensions and Top Hat mounting specifications | To be added |
| Manually control the robot to push a cube | To be added |
| Report Wi-Fi usage to the Top Hat over I2C at 2 Hz | To be added |
| Remain immobilized when the Top Hat reports zero stamina | To be added |
| Trigger a stationary whisker switch | To be added |
| Read the robot's position using Vive | To be added |
| Read the beacon frequency | To be added |

### Competition Attendance

To be added.

### Manual Cube Pickup and Scoring

To be added.

### Soldered Electronics

To be added.

### Ramp Climbing

To be added.

### Beacon Reading

To be added.

### Tackling a Moving TA Robot

To be added.

### Autonomous Navigation to Three Vive Locations

To be added.

### Autonomous Full-Circuit Wall Following

To be added.

### Autonomous Low-Goal Scoring

To be added.

### Autonomous High-Goal Scoring

To be added.

### Autonomous Beacon Finding and Reading

To be added.

### Autonomous Cube Finding and Scoring Three Times

To be added.

### Autonomous Beacon Reading and Active-Goal Scoring

To be added.
