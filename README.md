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

The autonomous replays use encoder-controlled wheel movements. Each run uses one starting pose and one field layout. The clock starts at the task command. Elapsed times are observations. Trials end on the task outcome or at the recorder’s observation limit.

The dashboard on the left shows the recorded telemetry. On the right, Webots shows the whole field from 20 degrees off vertical above a close-up of the robot. A turquoise line on the field follows the grid path published by A*, the current drive leg calculated by naive point navigation, or the nominal path of a preset wheel-command sequence. A run that reports no path has no route to draw.

The field replays use the original trial timestamps, axle positions, headings, arm readings, and cube centers. For older traces that omit body tilt and cube orientation, the visualization estimates tilt on the ramp and shows cubes axis-aligned. Score and circuit results come from the original trials. The I²C bus GIF shows writes measured by the standalone driver probe. The linked historical high-goal shots are preserved as originally recorded.

### Saved starting positions and replays

The manual blue-low, beacon-reading, Find Beacon, both Turn to Beacon, and both naive low-goal replays use the 25-degree distance sensors and 40-degree beacon receiver. The three-location navigation run and the original wall-follow comparison are the earlier baseline. Additional trials under each section give their own setup.

Each case name below selects the tested setup in [the performance recorder](code/sim/robot/tests/record_performance.py). The field is `full_game_map.wbt` except for the easy, medium and hard wall enclosures and the standalone bus probe. Positions are axle X and Y in meters from field center. Headings are counterclockwise from +X. The spawn height is 0.001 m for the listed full-field starts. The wheel command limit is 75 RPM.

| Task and replay | Starting position and heading | Settings used in the successful run |
| --- | --- | --- |
| [Red low](media/performance/naive-red-low.gif) / [blue low](media/performance/naive-blue-low.gif) | Red target: (1.67, -0.28), 175.35 degrees. Blue target: (-1.67, -0.24), 4.25 degrees | `naive-red-low`, `naive-blue-low`. Preload one cube, drive at 50 RPM for 15.15 wheel turns before lift. Both crossed the opposite sill. Red repeated in the independent loaded trial. Blue missed in that fixture. |
| [A* blue low](media/performance/astar-blue-low-delivery.gif) | (-1.67, -0.24), 4.25 degrees | `--profile low-delivery astar-blue-low`. One preloaded cube crossed the blue sill after A* recovered from lost bay readings. |
| [Hard circuit](media/performance/wall-hard-circuit.gif) / [faster circuit](media/performance/wall-hard-circuit-fast.gif) | (-1.54, -0.12), -69 degrees | `--profile wall-circuit wall-hard` or `--profile wall-circuit-fast wall-hard`. Both returned beside the green bin after a full lap. |
| [Three Vive locations](media/performance/nav-astar.gif) | (-1.35, 0.13), 0 degrees | `nav-astar`. Request (2969, 5051), (4500, 4900), then (6100, 5100) in Vive coordinates. |
| [Find Beacon](media/performance/find.gif), [continuous turn](media/performance/turn-timed.gif), [Vive turn](media/performance/turn-vive.gif) | (-0.85, -0.33), 2.6 radians (149 degrees) | `find`, `turn-timed`, `turn-vive`. All three acquired 25 Hz. |
| [Read both beacon frequencies](media/performance/beacon.gif) | (-0.85, -0.33), 0 degrees | `beacon`. Keep the receiver facing the beacon through its frequency change. |
| [Find Cube](media/performance/cube.gif) | (1.65, -0.32), 178.8 degrees | `--profile one-cube cube`. Start empty with one loose cube in front. Cube 01 entered the bay. |
| [Easy wall circuit](media/performance/wall.gif) | (-1.10, -0.50), 0 degrees | `wall`. Use the easy enclosure's built-in start and hardware wall-follow settings. |
| [Manual blue low](media/performance/manual-webots.gif) / [red ramp](media/performance/ramp.gif) | Blue low: (-1.67, -0.24), 4.25 degrees. Ramp: (-1.59, 0.545), 0 degrees | `manual` starts with a loose cube 0.20 m ahead. `ramp` uses a 30 RPM base command with heading correction. |
| [Stationary whisker](media/performance/stationary.gif) / [moving whisker](media/performance/moving.gif) | (-1.24, -0.20), 0 degrees | `stationary`, `moving`. Sweep the arm through 180 degrees. Moving target speed is 0.045 m/s. |
| [Stamina](media/performance/stamina.gif) / [Top Hat writes](media/performance/i2c.gif) | Stamina: (-1.35, 0.13), 0 degrees. Bus probe is independent of field position. | `stamina` holds a 55 RPM command across loss and recovery. `bus` supplies five packet receipts per interval. |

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

The controller website and Webots camera show the same run. From the red half at (-1.67, -0.24) m, the operator enables **Record input**, drives forward with the joystick, and raises the scoop at the opposite blue sill. The loose cube crosses the sill 19.19 simulated seconds after the drive begins. Releasing the joystick and turning off recording saves the dashboard JSON.

![Website joystick and scoop controls alongside the Webots pickup and blue-low score](media/performance/manual-webots.gif)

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

### Matched navigation demonstrations

Both open-field runs start at (-1.35, 0.13) m, facing +X, and request Vive (2969, 5051). Both reached the target in 4.6 s. The turquoise ground line shows the path or drive leg calculated by the firmware in each Webots view.

| Open field, A* | Open field, naive |
| --- | --- |
| ![A* open-field navigation](media/performance/nav-open-astar.gif) | ![Naive open-field navigation](media/performance/nav-open-naive.gif) |

On the red ramp approach, both methods start on the floor at (-1.62, 0.225) m, facing 80 degrees, and request Vive (2210, 7000). A* planned around the inner rail and reported arrival after 32.6 s. Its axle climbed 4.7 cm above the floor. The naive planner repeatedly drove toward the target at the foot of the rail.

| Red ramp approach, A* | Red ramp approach, naive |
| --- | --- |
| ![A* path around the rail and onto the incline](media/performance/nav-entry-astar.gif) | ![Naive drive legs at the rail](media/performance/nav-entry-naive.gif) |

A second matched pair starts square to the ramp at (-1.59, 0.545) m, facing +X, and requests Vive (3450, 7000), near the crest. The simulated firmware uses a 1,200 mm maximum drive leg, 50 RPM forward speed, 16 RPM turn speed, 7 degrees of heading tolerance and an A* smoothing factor of 15. Both methods reached this target. The A* run reached a peak axle height of 20.5 cm. Use the recorder's `--profile ramp-climb` with `nav-ramp-astar` or `nav-ramp-naive` to reproduce this pair. The open-field and lower ramp recordings used the previous firmware targets of 35 RPM forward and 12 RPM turning. The current robot targets are 60 and 20 RPM. The lower ramp approach uses the `nav-entry-astar` or `nav-entry-naive` case.

| Upper ramp, A* | Upper ramp, naive |
| --- | --- |
| ![A* driving from the floor toward the crest](media/performance/nav-ramp-astar.gif) | ![Naive drive from the same aligned start](media/performance/nav-ramp-naive.gif) |

### Autonomous Navigation to Three Vive Locations

Both methods started at (−1.35, 0.13) m facing +X. The harness sends the next destination only after the firmware reports arrival at the current target and returns to manual.

| Requested Vive (X, Y) | A* | Naive |
| --- | ---: | ---: |
| (2969, 5051) | 4.6 s | 4.6 s |
| (4500, 4900) | 26.0 s | Incomplete |
| (6100, 5100) | 16.4 s | Never requested |

**A* reached 3/3.** The turquoise ground line follows the robot’s published grid path. Each waypoint uses the same encoder-based turn and drive as naive navigation.

![A* planner waypoints and measured trajectory across three destinations](media/performance/nav-astar.gif)

**Naive reached 1/3.** It replans straight legs of up to 300 mm toward the destination. Its direct route to the second point runs into the red high-bin area. Both the earlier timed run and the encoder run repeatedly measured an axle position near (−0.50, 0.14) m while commanding further travel. It has no obstacle detour in this mode.

![Naive navigator showing each calculated drive leg and the actual movement](media/performance/nav-naive.gif)

### Autonomous Full-Circuit Wall Following

All four runs use the default hardware wall-follow profile and each world's authored starting pose. The lower front sensor triggers a turn below 300 mm, and the robot resumes driving when that sensor clears 400 mm. Wall following succeeds when the robot drives a closed circuit. A local loop counts. For these perimeter trials we also recorded east, north, west, and the southern return lane as ordered checkpoints. The full game field and the hard practice enclosure are separate worlds.

| Easy enclosure | Medium enclosure with ramps |
| --- | --- |
| **4/4.** East at 18.8 s, north at 31.6 s, west at 54.0 s, return at 74.4 s. | **2/4.** Reached north at 31.6 s, then caught on the inner posts at the entrance to the blue ramp. |
| ![Completed circuit on the easy layout](media/performance/wall.gif) | ![Blue ramp entrance on the medium layout](media/performance/wall-medium.gif) |
| **Hard enclosure with bins** | **SportsBall field** |
| **2/4.** Reached north at 43.0 s. The right-front and lower-front readings settled at 719 mm and 1,682 mm while the scoop and chassis were in contact with the rail posts. | **2/4.** Reached east at 27.6 s and north at 40.8 s. The robot carried the preloaded cube and stopped against the blue ramp's inner rail. |
| ![Rail contact on the hard layout](media/performance/wall-hard.gif) | ![Full-field approach to the blue ramp](media/performance/wall-field.gif) |

Webots contact probes identified the original single-ray failures. On medium, the swing arm hit the right side of the blue high goal and the chassis touched its floor. On hard, the scoop and chassis hit the last blue inner ramp post. On the full field, the robot remained in contact with its preloaded cube; a separate empty-bay run also missed the east checkpoint. Giving the two wall sensors a 25-degree field of view improved the full-field result from zero to two checkpoints with the same firmware. Additional starts in the southern lane (-1.10, -0.60, heading 0 degrees) and at the blue ramp (1.60, 0.53, heading 180 degrees) also produced no full lap on medium, hard, or the full field. The rail geometry, sensor mounts and arm calibration still need comparison with the physical course.

#### Simulator-only wall tuning

The medium and full-field runs below start at (1.10, -0.57) m facing +X. They use a separate desktop firmware build. In millimeters, the front blocked/clear thresholds are 210/315 and the side minimum/maximum/acquire thresholds are 50/115/95. The left/right wheel commands in RPM are 38/38 following, 18/40 too close, 40/14 finding the wall, and -18/18 turning away. The lower front sensor pitches up 6 degrees in the trial model and retains its 25-degree field of view. That pitch is a simulation setting pending measurement of the installed mount. The runs keep the course obstacles and use no steering commands from the recorder.

| Medium enclosure | Full game field |
| --- | --- |
| **4/4.** Back within 12 cm of the chosen start at 83.8 s. | **4/4.** Back within 12 cm of the chosen start at 87.0 s. |
| ![Complete autonomous medium circuit](media/performance/wall-medium-circuit.gif) | ![Complete autonomous full-field circuit](media/performance/wall-field-circuit.gif) |

Reproduce these with the performance recorder's `--profile wall-circuit wall-medium wall-field` option.

**Hard practice enclosure, completed circuit.** Start at (-1.54, -0.12) m beside the green end bin, facing -69 degrees. This run uses the same simulator wall settings as medium and full field. The robot passed the bin, followed the southern lane, rounded the east end, crossed the northern ramp area and returned south. After 9.24 m of travel it crossed its starting Y coordinate 2.8 cm from its starting axle position, 138.2 s after the command. It subsequently wedged at the green bin on the next pass. Reproduce with `--profile wall-circuit wall-hard`.

![Hard wall circuit returning to its starting point](media/performance/wall-hard-circuit.gif)

A second simulator preset completed the same circuit in 68.8 s, crossing the starting Y coordinate within 0.9 cm of the start. It uses a 4-degree upward pitch, 100/200 mm front thresholds, 80/150/120 mm side thresholds, and 65/65, 52/65, 65/23, -40/40 RPM for following, correcting, searching, and turning. It also wedged after the completed lap. Reproduce with `--profile wall-circuit-fast wall-hard`.

![Hard wall circuit with the 65 RPM preset](media/performance/wall-hard-circuit-fast.gif)

**Earlier hard run from the southeast, 3/4 perimeter checkpoints.** With the same wheel commands and thresholds, the robot passed east, north, and west, then wedged against the green end bin before returning south. The axle settled near (-1.54, -0.18) m. Webots contact probes on this corner identified chassis contact with the bin. The green-bin start above cleared this corner on its first pass.

![Hard enclosure attempt ending at the green bin](media/performance/wall-hard-tuned.gif)

### Autonomous Goal Scoring

For the standard trials, both methods used the same cross-field starting pose for each named goal and a free cube preloaded in the bay. Autonomous scoring requires a red goal from a positive-X start or a blue goal from a negative-X start. A start on the center line earns no score. Close, same-side releases are diagnostic entries. The check samples the cube every 2 ms for an outward crossing above the low sill, or one second settled inside the high bin.

#### Naive approach

**Record and import a manual route.** The GIF starts with the website recording the joystick and scoop commands. The Python tool opens the saved JSON, previews two encoder-driven segments, and writes the blue-low entry in a simulator copy of `autonomous_goal.h`. After building that copy, the operator selects **Autonomous · Goal → Manually select a goal → Blue low → Naive** and clicks **Apply State**. The replay starts on the opposite half with the cube in the bay. It crosses the blue sill 18.94 simulated seconds after the goal command.

![Record dashboard inputs, import the JSON with the Python tool, and run the naive goal in Webots](media/performance/naive-import-webots.gif)

Run `python code/tools/import_goal_route.py` to open the [route importer](code/tools/import_goal_route.py). Choose the dashboard JSON, the destination route header, and the goal to replace. Preview the wheel RPMs, turns and scoop flag before writing. Rebuild the selected firmware copy to use the route. The tool combines consecutive identical wheel and scoop commands and omits stationary intervals. It estimates wheel turns from RPM and browser-recorded duration. Use a scale of 1 for real-time recordings. This Webots capture used a calibrated scale of 0.3716656 because the simulator ran slower than the browser clock during recording.

**2/4 scored.** From the listed starting poses, red low and blue low both scored with 50 RPM and 15.15 wheel turns before the scoop lifts. The previous 15.483333-turn target left both cubes against the sill. The performance recorder measured the red crossing at 19.20 s and the blue crossing at 18.87 s. In the separate loaded-goal fixture, red also scored and blue missed.

| Goal | Red | Blue |
| --- | --- | --- |
| Low | **Scored** ![Encoder route to red low](media/performance/naive-red-low.gif) | **Scored** ![Encoder route to blue low](media/performance/naive-blue-low.gif) |
| High | **Miss** ![Red high cube finishing outside the bin](media/performance/naive-red-high.gif) | **Miss** ![Blue high route stopping on the ramp](media/performance/naive-blue-high.gif) |

**Opposite-side platform starts.** Both preset routes scored from the opposite half of the platform with a cube already in the bay. In the red run the robot starts at (0.17, 0.55) m, facing -158 degrees, and drives both wheels 2.65 turns at 42 RPM. In the blue run it starts at (-0.17, 0.56) m, facing -22 degrees, drives 1.85 turns at 42 RPM, then arcs with left/right commands of 42/22 RPM for 1.0/0.54 turns. The cubes settled in the red and blue bins at 5.01 s and 5.36 s. Both spawn heights are 0.217 m. Reproduce these with `--profile platform-shot naive-red-high naive-blue-high`.

| Red high | Blue high |
| --- | --- |
| ![Opposite-side preset shot into red high](media/performance/platform-red-high.gif) | ![Opposite-side preset shot into blue high](media/performance/platform-blue-high.gif) |

**Earlier high-goal failures.** The timed routes reached platform height but released outside the bins. Extending red’s first drive by 2.3 s moved the cube’s final X by only 9 mm. The encoder red route still missed. The encoder blue route stopped on the ramp before release. [Earlier timed sensitivity trial](media/performance/sensitivity-red-high.gif) · [Archived successful red shot](media/videos/red-high-goal.gif) · [Archived successful blue shot](media/videos/blue-high-goal.gif)

#### A* approach

**0/4 original loaded cubes scored from the standard cross-field starts.** A* now checks the bay sensor on every navigation update. When it loses the cube reading, it stops, clears the old route and searches again with the same goal selected. Red low reacquired a bay reading but could not plan from cell (14, 18). Blue low recovered several times and reached its release sequence with the cube. The cube finished at (1.78, 0.24) m, to the side of the opening centered at Y = 0. Red high went back to Find Cube, and blue high started in blocked cell (1, 32).

| Goal | Red | Blue |
| --- | --- | --- |
| Low | ![Red low A* approach and lost cube](media/performance/astar-red-low.gif) | ![Blue low A* approach and cube beside the sill](media/performance/astar-blue-low.gif) |
| High | ![Red high A* path and ramp approach](media/performance/astar-red-high.gif) | ![Blue high attempt reporting no path](media/performance/astar-blue-high.gif) |

**Direct A* scores into both red goals with the bay check enabled.** For red low, the robot starts on the blue half at (1.67, -0.28) m facing 175.35 degrees. A* targets Vive (2750, 4190) in the clear lane. A 48-cell waypoint interval and 4000 mm maximum leg let the robot carry the cube through the straight section at 50 RPM. The final 735 mm drive at 175 degrees carried the original cube over the opposite sill at 18.86 s. For red high, the robot starts on the blue half of the platform at (0.07, 0.57) m facing -160 degrees. A* targets Vive (3900, 6613) with a 100 mm bay threshold and 40 RPM release drive. The original cube settled in red high at 6.58 s. Reproduce both with `--profile scoring-demo astar-red-low astar-red-high`.

| Red low from across the field | Red high from across the platform |
| --- | --- |
| ![A* path and opposite red-low score](media/performance/astar-red-low-score.gif) | ![A* path and opposite red-high score](media/performance/astar-red-high-score.gif) |

**Blue low with a simulator-only final approach.** From the same (-1.67, -0.24) m start and 4.25-degree heading as the baseline, A* stopped for lost bay readings and resumed after new detections. The loaded cube crossed the opposite blue sill at 46.80 s after the command. The goal approach still targets Vive (7409, 4573). The trial sets its release heading to -52 degrees, release drive to 145 mm, and scoring speed to 35 RPM. Reproduce with `--profile low-delivery astar-blue-low`.

![A* carrying the original cube across the field and scoring blue low](media/performance/astar-blue-low-delivery.gif)

**A* from opposite platform halves.** For red, start at (0.17, 0.52, 0.217) m facing -155.5 degrees. For blue, start at (-0.17, 0.52, 0.217) m facing -24.5 degrees. The saved simulator approach targets are Vive (3940, 6613) for red and (5060, 6613) for blue. Both use a 12-cell waypoint interval, an 800 mm maximum drive leg, 6 degrees heading tolerance, and the existing -90-degree release heading and 110 mm release drive. The red trial preloads the cube 95 mm forward and 9 mm left of the axle. The blue trial seats it 75 mm forward and 24 mm left. The red GIF shows the earlier successful shot. With the bay check enabled, the blue preset scored again at 36.59 s after the command (current blue GIF). The red preset reached release and missed. Reproduce with `--profile platform-shot astar-red-high astar-blue-high`.

| A*, red high | A*, blue high |
| --- | --- |
| ![Planned route and opposite-side red high score](media/performance/platform-astar-red-high.gif) | ![Planned route and opposite-side blue high score](media/performance/platform-astar-blue-high.gif) |

### Autonomous Beacon Finding and Reading

**Find Beacon** started facing away, swept in place, detected 25 Hz at 5.0 s, and returned to manual. If the first sweep misses, A* navigates to three open sampling positions for additional sweeps. Their Vive coordinates are (2100, 2100), (4100, 4100), and (6100, 6500).

![Find Beacon sweeping in place and detecting 25 Hz](media/performance/find.gif)

**Turn to Beacon** was also tested directly from that pose. With Vive disabled, it rotated continuously until detection. With Vive enabled, it paused to sample heading between turns. Both returned to manual with a 25 Hz reading.

| Continuous rotation · 4.0 s | Vive-sampled rotation · 5.0 s |
| --- | --- |
| ![Continuous beacon sweep](media/performance/turn-timed.gif) | ![Beacon turn with Vive sampling](media/performance/turn-vive.gif) |

### Autonomous Cube Finding and Scoring

**Find Cube** acquired the loose cube 2.20 s after the search command. The standalone replay uses the same setup as the complete scoring run below. The recorder checked the cube center against the moving bay bounds.

![Standalone cube search and capture](media/performance/cube.gif)

**One cube from search to score.** Start at (1.65, -0.32) m on the blue half, facing 178.8 degrees. This fixture has one loose cube, initially 0.18 m ahead and 0.009 m to the robot's left, on the full-field terrain with its beacon. The recorder requests Find Cube, waits for physical capture, then requests the naive red-low route. The same cube crossed the opposite sill at 20.82 s. This simulator-only route uses 50 RPM, lifts after 14.85 wheel turns, and drives one more turn during the lift. A 14.6-turn trial also scored. Reproduce the standalone and combined runs with `--profile one-cube cube one-cube-naive`.

![Continuous search, pickup, carry and opposite-side red-low score](media/performance/one-cube-naive.gif)

**A* from a loose cube to blue high.** From (-0.16, 0.46) m on the red half of the platform, facing +X, Find Cube located the single loose cube staged 0.18 m ahead and 9 mm left. Its center entered the physical bay 2.20 s after the search command. The recorder then requested blue high using A*. The same cube settled in the opposite bin at 8.96 s and stayed there for the one-second scoring check. This run uses an 85 mm bay threshold and 45 RPM final drive. Only the simulator copy omits the ten-second capture-approach timeout. Pickup completed before the original timeout. Reproduce with `--profile scoring-demo one-cube-blue-astar`.

![Find Cube, physical capture, and A* delivery to the opposite blue high bin](media/performance/one-cube-blue-astar-score.gif)

**A* one-cube attempt.** From (1.69, -0.28) m facing 175.35 degrees, the robot captured cube 01 at 1.80 s after the search command. It stopped for a lost bay reading 8.4 s after the command and resumed navigation at 11.8 s after a new detection. Later it reported no path to red low from cell (18, 7). Cube 01 never crossed the sill. Other field cubes were present, so a later bay reading cannot identify which cube was detected.

![A* search, pickup, planned path, and unsuccessful red-low delivery](media/performance/one-cube-astar.gif)

**Earlier three-score test.** Both methods started empty and targeted blue low. The harness reissued the goal command after each return to manual and tracked all 12 cubes. Those recordings used the previous A* routine, which checked for capture only before navigation. The naive method repeats the same calibrated route from its new position on each request.

| A* · 0/3 | Naive · 0/3 |
| --- | --- |
| ![A* find-and-score attempts during the recording](media/performance/three-cubes.gif) | ![Repeated encoder route attempts with loose field cubes](media/performance/three-cubes-naive.gif) |

### Autonomous Beacon Reading and Active-Goal Scoring

**Beacon-selected goals from opposite platform halves.** Both runs begin on the blue half with one cube in the bay. The recorder requests the automatic goal. The firmware detects the 25 Hz beacon, selects red high, and delivers the original cube into that bin. The cube must remain in the bin for one second to count. Times below are relative to the command.

| A* | Naive |
| --- | --- |
| Start at (0.10, 0.59) m, heading -110 degrees. The A* approach targets Vive (3900, 6613), with a 100 mm bay threshold and 40 RPM release drive. Scored at **13.64 s**. | Start at (0.12, 0.54) m, heading -110 degrees. After detection, pivot at 22/-22 RPM for 0.215 turns per wheel and drive forward 2.5 turns at 42 RPM. Scored at **6.04 s**. |
| ![A* beacon selection and red high score](media/performance/active-astar-score.gif) | ![Naive beacon selection and red high score](media/performance/active-naive-score.gif) |

Reproduce with `--profile scoring-demo active-astar active-naive`. The [saved simulator settings](code/sim/robot/tests/scoring_demos.json) include starting poses, cube offsets, and the changes applied to each disposable firmware build.

**Earlier standard starts.** Both methods found the beacon and entered goal navigation. Neither scored from these starts. From the standard start, the first sweep detected the red beacon in place. Both methods left the beacon search by 1.2 s on the recording clock. The naive run returned to manual without scoring. A* selected red high at Vive (3759, 6613), stopped for a lost bay reading, and resumed goal navigation once. It then lost the reading again and finished the observation searching for a cube. In the earlier firmware the initial front-receiver waypoint fell in blocked cell (34, 11) and the search kept restarting.

| A* with automatic goal selection | Naive with automatic goal selection |
| --- | --- |
| ![Automatic goal request with A*](media/performance/active-astar.gif) | ![Automatic goal request with the preset route](media/performance/active-naive.gif) |

### Reproducing the trials

Run the recorder from the repository root with a Webots executable path. Its default cases exercise all seven states. To replay a chosen pose, pass `--start-pose X Y Z YAW`: axle coordinates in meters from field center and heading in degrees counterclockwise from +X. For example, `--start-pose 1.67 -0.28 0.001 175.35 naive-red-low` runs the red low route from the blue half. Set `TEAM12_OBSERVATION_SECONDS` to change the autonomous recording horizon (default 120 s). The optional sensitivity case changes red high’s first encoder target in a test build. The diagnostic field-plan renderer uses Pillow. Traces, calculated naive legs, and score events are written under `code/sim/robot/firmware/build/encoder-performance/`.

```text
python code/sim/robot/tests/record_performance.py --webots "<path to Webots executable>"
python code/sim/robot/tests/record_performance.py --webots "<path to Webots executable>" sensitivity-red-high
```

All 109 Python simulator regression tests and all 13 desktop-controller tests passed. The regression suite checks the 75 RPM wheel limit in both directions, wall following with the lower front and right distance sensors, encoder travel on each wheel, stamina pauses, and encoder stalls. Physical course checkoffs remain open.
