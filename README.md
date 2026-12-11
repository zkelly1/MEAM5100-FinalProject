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

These Webots trials ran the firmware from `199911a` through its dashboard command interface. Each replay shows one starting pose and one field layout. The clock starts at the first task command, after one simulation second for setup. The field view and the close-up replay measured positions. Green shows the driven trajectory. Blue shows the A* grid path published by the firmware or the current straight leg calculated by naive navigation.

### Prerequisite and Progress Checks

| Check | Result |
| --- | --- |
| Dimensions and Top Hat mounting | Requires measurement and inspection of the assembled robot. |
| Manual cube push | The robot drove into a loose cube, detected it in the bay, and pushed it across the field. See the manual scoring replay below. |
| Wi-Fi packet count over I2C at 2 Hz | The production Top Hat driver wrote to `0x28` 16 times in 8 s, at 500 ms intervals. A test bus supplied five simulated packet receipts per interval. |
| Stop at zero stamina | With a 55 RPM command held, both wheel targets dropped to zero at 2 s and returned to 55 RPM at 5 s when stamina recovered. |
| Trigger a stationary whisker | The swing arm crossed the fixture's 0.15 rad switch threshold 0.12 s after the first task command. |
| Read Vive position | Both receivers supplied coordinates during the three-location navigation trials below. |
| Read beacon frequency | The manual receiver test below recorded both field frequencies. |

| Top Hat writes | Zero-stamina stop | Stationary whisker |
| --- | --- | --- |
| ![Sixteen writes to the simulated I2C bus](media/performance/i2c.gif) | ![Wheel commands during stamina loss and recovery](media/performance/stamina.gif) | ![Stationary test whisker deflection](media/performance/stationary.gif) |

### Competition Attendance

Attendance requires the team's competition record.

### Manual Cube Pickup and Scoring

**Blue low goal, 19.10 s.** The cube started 20 cm ahead of the axle. With scripted manual wheel and scoop inputs, the bay sensor read 22 mm at 0.8 s and the cube crossed the low sill at 19.10 s.

![Manual pickup, carry, and blue low-goal shot](media/performance/manual.gif)

### Soldered Electronics

Physical inspection of the solder joints and wiring is pending.

### Ramp Climbing

The robot drove up the red ramp in manual control. The axle entered the platform footprint at 15.2 s and reached a height of 21.6 cm.

![Robot elevation and trajectory during the manual ramp climb](media/performance/ramp.gif)

### Beacon Reading

With the robot facing the beacon, the receiver reported 25 Hz and then 662 Hz. The change occurred at 29 s on the task clock, corresponding to 30 s on the field clock.

![Manual beacon frequency reading across a field transition](media/performance/beacon.gif)

### Tackling a Moving TA Robot

The moving fixture carried the same spring-loaded whisker as the stationary test and traveled at 4.5 cm/s. The arm deflected the whisker beyond 0.15 rad at 0.39 s on the task clock. Contact with a physical TA robot remains unverified.

![Moving target, robot heading, and measured switch deflection](media/performance/moving.gif)

### Autonomous Navigation to Three Vive Locations

Both methods started at (Ã¢Ë†â€™1.35, 0.13) m facing +X and received the same three destinations in order. The allowance was 30 s per destination. After arrival or timeout, the next command started from the robot's actual position. An arrival required the firmware to finish the requested leg and return to manual control.

| Requested Vive (X, Y) | A* | Naive |
| --- | ---: | ---: |
| (2969, 5051) | 4.6 s | 4.6 s |
| (4500, 4900) | 9.0 s | Timed out |
| (6100, 5100) | 9.6 s | Timed out |

**A* reached 3/3.** The blue line joins the grid cells in the robot's current plan. All three terminal axle positions were within 4 cm of the requested coordinates.

![A* planner waypoints and measured trajectory across three destinations](media/performance/nav-astar.gif)

**Naive reached 1/3.** It averages the Vive pose, turns toward the target, drives up to 300 mm, and measures again. The blue segment uses the origin, bearing, and distance recorded at each firmware calculation. Near the red high bin, it repeatedly requested a forward leg from almost the same position. Its final axle position was (Ã¢Ë†â€™0.50, 0.15) m.

![Naive navigator showing each calculated drive leg and the actual movement](media/performance/nav-naive.gif)

### Autonomous Full-Circuit Wall Following

All four runs used the same wall controller and a 60 s limit. The circuit check requires the robot to reach the east, north, and west sides in order and return to the southern start lane. The counts below are ordered checkpoints reached. They do not measure distance around the perimeter.

| Easy enclosure | Medium enclosure with ramps |
| --- | --- |
| **4/4 in 49.8 s.** East at 12.0 s, north at 20.0 s, west at 37.0 s, then back to the start lane. | **2/4.** Reached north at 20.0 s. West and return were outstanding at 60 s. |
| ![Completed circuit on the easy layout](media/performance/wall.gif) | ![Partial circuit on the medium layout](media/performance/wall-medium.gif) |
| **Hard enclosure with bins** | **SportsBall field** |
| **2/4.** Reached east at 23.4 s and north at 31.2 s. | **0/4.** The robot stayed on the red side through 60 s. |
| ![Partial circuit through the hard enclosure](media/performance/wall-hard.gif) | ![Wall-follow attempt on the SportsBall field](media/performance/wall-field.gif) |

### Autonomous Goal Scoring

Each red/blue pair used the same cross-field starting pose for both methods and a free cube preloaded in the bay. The low-goal check sampled the cube center every 2 ms for an outward crossing inside the opening above the sill. A high score required the cube to remain inside the bin at its resting height for one second. The assignment allows 60 s per goal.

#### Naive approach

**Both low goals scored. Both high goals missed.** The firmware plays a calibrated sequence of wheel speeds and scoop commands. Both high runs reached platform height, but the cubes came to rest on the platform outside their bins. These trials observed each completed sequence through 24 s.

| Goal | Red | Blue |
| --- | --- | --- |
| Low | **19.12 s** ![Timed route scoring in red low](media/performance/naive-red-low.gif) | **19.07 s** ![Timed route scoring in blue low](media/performance/naive-blue-low.gif) |
| High | **Miss** ![Timed red high shot missing the bin](media/performance/naive-red-high.gif) | **Miss** ![Timed blue high shot missing the bin](media/performance/naive-blue-high.gif) |

**Timing sensitivity.** In a separate test build, extending the first red-high drive from 15.2 s to 17.5 s moved the cube's final X from +0.006 m to Ã¢Ë†â€™0.003 m. The bin center is at Ã¢Ë†â€™0.387 m. This trial gives no basis for adopting the longer drive. Earlier Webots recordings in the repository show successful high shots from calibrated starts. [Timing trial](media/performance/sensitivity-red-high.gif) Ã‚Â· [Earlier red high](media/videos/red-high-goal.gif) Ã‚Â· [Earlier blue high](media/videos/blue-high-goal.gif)

#### A* approach

**0/4 scored from the cross-field starts.** The routine checks for a cube, plans to a saved approach point, then aligns, drives, and extends the scoop. On both low runs the robot reached the approach point. Red lost the cube in midfield, while blue finished with the cube beside the opening. Red high stopped making progress near the foot of the ramp. Blue high reported `NoPathFound` at the start. A scoop timing adjustment alone cannot address those two high-goal outcomes.

| Goal | Red | Blue |
| --- | --- | --- |
| Low | ![Red low A* approach, driven track, and lost cube](media/performance/astar-red-low.gif) | ![Blue low A* approach and cube beside the sill](media/performance/astar-blue-low.gif) |
| High | ![Red high A* path and ramp approach](media/performance/astar-red-high.gif) | ![Blue high attempt reporting no path](media/performance/astar-blue-high.gif) |

### Autonomous Beacon Finding and Reading

**Find Beacon** recorded 25 Hz at 4.2 s and returned to manual control at 5.2 s, within the 60 s allowance. The robot started facing away from the beacon. The replay shows its initial A* search leg.

![Find Beacon search leg and receiver reading](media/performance/find.gif)

**Turn to Beacon** was also tested directly from that pose. With Vive disabled, it rotated continuously until detection. With Vive enabled, it paused to sample heading between turns. Both returned to manual with a 25 Hz reading.

| Continuous rotation Ã‚Â· 3.8 s | Vive-sampled rotation Ã‚Â· 4.6 s |
| --- | --- |
| ![Continuous beacon sweep](media/performance/turn-timed.gif) | ![Beacon turn with Vive sampling](media/performance/turn-vive.gif) |

### Autonomous Cube Finding and Scoring Three Times

**Find Cube** started with an empty bay and a loose field cube. It reported `CAPTURED` at 5.2 s with a 23 mm bay reading. Cube 01 remained alongside the front of the robot for the rest of the run.

![Standalone cube search and capture](media/performance/cube.gif)

**Three-score test.** The robot started empty at the same pose and targeted blue low for 90 s. The harness reissued the goal command after each return to manual. It never moved or reloaded a cube. A* reached its scoring phase twice. The timed method replayed its fixed route from this empty-bay start. The score check tracked all 12 field cubes.

| A* Ã‚Â· 0/3 | Naive Ã‚Â· 0/3 |
| --- | --- |
| ![A* find-and-score attempts across the 90-second window](media/performance/three-cubes.gif) | ![Repeated timed goal attempts with loose field cubes](media/performance/three-cubes-naive.gif) |

### Autonomous Beacon Reading and Active-Goal Scoring

**Neither method scored within 60 s.** Both started with a cube at the red-low route's calibrated starting pose. The receiver registered both beacon frequencies during the trial, while the parent goal state continued to report `FINDING_BEACON`. Neither run reached the scoring sequence.

| A* with automatic goal selection | Naive with automatic goal selection |
| --- | --- |
| ![Automatic goal request with A*](media/performance/active-astar.gif) | ![Automatic goal request with the timed method](media/performance/active-naive.gif) |

### Reproducing the trials

Run the recorder from the repository root with a Webots executable path. Its default cases exercise all seven states. The optional sensitivity case compiles a temporary scoring variant. The renderer uses Pillow. Traces, calculated naive legs, and score events are written under `code/sim/robot/firmware/build/performance/`.

```text
python code/sim/robot/tests/record_performance.py --webots "<path to Webots executable>"
python code/sim/robot/tests/record_performance.py --webots "<path to Webots executable>" sensitivity-red-high
python code/sim/robot/tests/render_performance.py
```

The existing Python simulator suite ran 112 tests and reported 55 assertion failures, including manual RPM limits, wall-follow commands, and navigation state expectations. All 13 desktop-controller tests passed. Physical course checkoffs remain open.
