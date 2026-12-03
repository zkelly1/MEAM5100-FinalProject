Robot Clearance Calibration
===========================

**MEAM 5100, Team 12 — December 3, 2026**

## Objective

This study evaluated whether navigation clearance constraints improve ramp
traversal by the Team 12 robot. Initial failures occurred at the ramp entrance
and along the rails despite the existence of a planned route. The experiments
examined entrance exclusions, forward speed, reverse navigation, recovery with
replanning, and narrow corridors while retaining the same robot geometry and
motor controller.

The selected corridor reached all 12 destinations in the original scenario set,
compared with 0 of 12 for the original map at 30 RPM. In an expanded set with
additional starting poses and platform destinations, the same corridor reached
30 of 48 destinations. These results indicate improved performance within the
original test conditions, with substantial sensitivity to approach and goal
location. The corridor remains an experimental configuration; the repository's
default map is unchanged.

## Experimental Configuration

| Item | Value |
| --- | --- |
| Starting repository revision | `96a14c9` |
| Simulator | Local Webots, using the repository's R2025a-format world |
| World | `code/sim/world/worlds/full_game_map.wbt` |
| Robot | CAD-based Team 12 robot with simulated contact and motor dynamics |
| Controller | Compiled robot firmware, including A*, path following, motor PI and servo driver |
| Physics step | 2 ms |
| Default navigation | Front Vive receiver, forward driving, 30 RPM forward setting |
| Steering | 24 RPM turn limit; 0.45 RPM per degree heading gain |
| Arm commands | 90 degrees for both servos |
| Original clearance padding | 102 mm robot radius + 5 mm margin |
| Navigation grid | 100 raw Vive units per cell; 71 rows and columns, including the boundary row/column |
| Trial limit | 100 simulated seconds, including about one second of settling |
| Recorded experiment trials | 384 across five experiment phases; recording runs excluded |

The forward RPM setting is not a constant measured wheel speed. Navigation
reduces forward motion with heading error and adds a steering correction.
The Vive axes also have different physical scales: one interior cell spans
about 52.3 mm along the field and 21.8 mm across it.

Each configuration was evaluated in an isolated Webots project. Between cases,
the robot's saved state and pose were restored, its physics and encoder
accumulation were reset, and a fresh firmware instance was loaded. Other dynamic
field objects retained their state between cases. The scenario set was
deterministic; trial counts therefore describe coverage of the specified cases
rather than an estimate from independent random sampling.

## Protocol and Outcome Measures

For each configuration, the firmware obstacle map and website grid were generated
from the same clearance specification. Navigation goals were submitted through
the firmware interface. Recorded outcomes comprised final status, elapsed time
and chassis position. Later experiments additionally logged attitude, remaining
path and recovery counts.

| Outcome | Meaning |
| --- | --- |
| Arrived | Firmware reported `ArrivedAtDestination`; its reference receiver reached the goal cell |
| No path | Firmware reported `NoPathFound`; classified as an unsuccessful trial |
| Timeout | No arrival within 100 seconds; the robot could still be following, retrying, or in `Stuck` during recovery experiments |

The original suite contained twelve cases: both ramps, three starting lateral
positions, and two destination types. World coordinates are in meters.

| Parameter | Original suite |
| --- | --- |
| Chassis start X | −1.60 for the red side, +1.60 for the blue side |
| Chassis start Y | −0.20, +0.10, +0.40 |
| Initial heading | Front facing toward the field center, except the explicitly rear-first experiment |
| Incline goal | X = ±0.85, Y = 0.51 initially; moved onto the allowed row for shifted-lane tests |
| Platform goal | X = ±0.20, Y = 0.51 |

## Results: Entrance Exclusions

The exclusion beside each inner ramp rail was extended toward the entrance and
into the incline. The original obstacle-clearance padding was applied to the
extended shape. Each setting was evaluated on the same twelve scenarios.

| Extra exclusion | Arrived | Timeout | No path |
| --- | ---: | ---: | ---: |
| None | 0 | 12 | 0 |
| 5 cm | 5 | 7 | 0 |
| 7.5 cm | 5 | 3 | 4 |
| 10 cm | 6 | 2 | 4 |

Arrival counts increased with additional entrance clearance. The 7.5 cm and
10 cm settings also excluded four starting cases. These rejected starts are
reported separately from timeouts. This phase comprised 48 trials.

## Results: Speed and Direction of Travel

Forward speed was varied with fixed steering and motor-control parameters.
The best-performing speed-only setting was subsequently combined with the
5 cm entrance exclusion. This phase comprised 48 additional trials.

| Forward setting | Extra exclusion | Arrived / 12 |
| --- | --- | ---: |
| 45 RPM | None | 1 |
| 60 RPM | None | 2 |
| 90 RPM | None | 0 |
| 60 RPM | 5 cm | 5 |

The 60 RPM / 5 cm result matched the 5/12 obtained at 30 RPM with that exclusion.
Increasing forward speed alone produced limited improvement.

Reverse navigation used the rear Vive receiver for planning, waypoint advancement
and arrival detection at a 60 RPM setting. Two initial orientations were tested:
rear facing toward the field center, and the original forward-facing orientation.
The comparison comprised 24 additional trials on the original map.

| Reverse setup | Arrived / 12 |
| --- | ---: |
| Rear initially facing into the field | 1 |
| Original body orientation; controller turns before reversing | 0 |

The corresponding forward-navigation result was 2/12. Subsequent experiments
used front-receiver, forward navigation.

## Results: Recovery and Replanning

A navigation variant incorporated the wall-following recovery responses.
Stall detection used one second of the same commanded motion, with less than 30 Vive units
of forward displacement or less than 10 degrees of turn progress. A forward
stall selected −20/−10 RPM backing, mirrored for a left curve; a jammed turn
reversed the wheel commands. Recovery required three seconds of commanded
motion and measured movement before discarding the old path and replanning
from the current position to the same goal.

| Speed / extra exclusion | Arrived without recovery | Arrived with recovery | Timeout with recovery | No path with recovery |
| --- | ---: | ---: | ---: | ---: |
| 30 RPM / none | 0 | 3 | 2 | 7 |
| 30 RPM / 5 cm | 5 | 5 | 3 | 4 |
| 30 RPM / 10 cm | 6 | 4 | 0 | 8 |
| 60 RPM / none | 2 | 4 | 3 | 5 |
| 60 RPM / 5 cm | 5 | 4 | 2 | 6 |

This phase contained 60 new trials; the comparison counts came from earlier
runs. Backing out sometimes left the robot in a clearance-blocked cell, so
replanning returned `NoPathFound`. Other cases stayed stuck during recovery.
The recovery variant was reverted before the corridor experiments. Wall-following
recovery remained unchanged.

## Results: Narrow Ramp Corridors

Both inclines and a short approach region were restricted to a lateral band of
admissible receiver-target cells. The restriction terminates at the platform
edges, X = ±0.4572 m. Original obstacle exclusions are retained throughout the
field; the flat platform receives no additional corridor restrictions.

![Full field and ramp detail showing valid cells, original exclusions and added lane exclusions](media/narrow-lane-grid.png)

**Figure 1.** Navigation grid for the selected corridor. Green indicates
admissible targets, gray denotes original exclusions, and orange denotes added
corridor exclusions. Outlines identify the ramps and platform. The plot shows
70 × 70 interior tiles; the firmware grid includes an additional boundary row
and column.

Band width specifies the admissible positions of the navigation reference point.
A 2 cm band selects one grid row. The selected configuration uses row 60: raw
Vive Y 7000–7099, with target center 7050, corresponding to approximately
Y = 0.555 m in world coordinates.

| Band width | Band center Y | Approach extent, absolute X | Arrived / 12 | No path |
| --- | --- | --- | ---: | ---: |
| 2 cm | 0.51 m | 1.50 m | 8 | 0 |
| 6 cm | 0.51 m | 1.50 m | 5 | 0 |
| 10 cm | 0.51 m | 1.50 m | 6 | 0 |
| 2 cm | 0.53 m | 1.50 m | 10 | 0 |
| **2 cm** | **0.55 m** | **1.50 m** | **12** | **0** |
| 2 cm | 0.55 m | 1.58 m | 8 | 4 |

Remaining unsuccessful cases timed out. Repetition of the first three widths
with a 1.54 m extent produced the same outcomes. The 1.50 m and 1.54 m extents
quantize to identical cell masks; these repetitions assess repeatability within
the same layout.

## Validation Across Additional Poses and Destinations

Validation varied starting position and heading while including platform goals
offset from the corridor center. Each set contained 24 cases: both sides, six
starting Y positions, and incline and platform destinations.

| Parameter | Expanded suite |
| --- | --- |
| Chassis start X | ±1.62 m |
| Chassis start Y | −0.40, −0.10, +0.20, +0.45, +0.51, +0.60 m |
| Heading offset from the original orientation | +15° or −15° |
| Incline goal | X = ±0.85 m, Y = 0.55 m |
| Platform goal | X = ±0.20 m, Y = 0.60 m or 0.40 m |

| Approach extent | Heading offset | Platform goal Y | Arrived / 24 | Timeout | No path |
| --- | --- | --- | ---: | ---: | ---: |
| 1.50 m | +15° | 0.60 m | 20 | 4 | 0 |
| 1.50 m | −15° | 0.40 m | 10 | 14 | 0 |
| 1.58 m | +15° | 0.60 m | 24 | 0 | 0 |
| 1.58 m | −15° | 0.40 m | 12 | 12 | 0 |

Heading and platform destination vary jointly between these sets; their individual
effects cannot be separated from this comparison. The longer entry forces alignment
one grid column earlier. It helped some cases, but all twelve platform goals in
its −15° / Y = 0.40 m set still timed out. The incline goals in that set succeeded.

![Recorded chassis endpoints for original-map stalls and the narrow-lane validation](media/recorded-stuck-positions.png)

**Figure 2.** Final chassis positions from the original-map trials and the
corridor validation set with a −15° heading offset. Coincident endpoints overlap.
Original-map failures clustered near the ramp foot; several platform-goal
failures in the validation set terminated farther up the incline near a rail.

The corridor phase comprised 204 trials, including repetitions and expanded
validation. The selected configuration's 12/12 result on the original set and
30/48 result on the expanded set demonstrate sensitivity to the evaluated
initial conditions and destinations.

## Representative Runs

Two cases were rerun with rendering enabled: an original-map failure and a
successful corridor traversal. Both used a red-side start at (−1.60, −0.20) m,
a platform goal at (−0.20, 0.51) m, and 30 RPM navigation. Recording runs are
excluded from the 384 experimental trials reported above.

![Original-map navigation run](media/original-map-stall.gif)

**Figure 3.** Original-map run. The robot ascends part of the ramp, returns toward
the entrance, and remains short of the goal at the 100 s limit.

![Successful narrow-corridor navigation run](media/narrow-lane-success.gif)

**Figure 4.** Selected corridor run. The robot reaches the platform goal in 29.2 s.

Frames were sampled every 0.5 simulated seconds. Both animations play at 4× speed
with a two-second hold on the final frame. The displayed clock gives simulation
time. Recording parameters, still images and telemetry are documented in
[media/CREDITS.md](media/CREDITS.md).

### Rollback During the Original-Map Run

Telemetry recorded during the unsuccessful run confirms rearward motion while
navigation continued to request forward travel. The navigation state remained
`FollowingPath`; recovery logic was disabled.

| Simulation time (s) | Requested left/right speed (RPM) | Signed simulated left/right speed (RPM) | Output state |
| --- | --- | --- | --- |
| 23.0 | +29.2 / +29.8 | +30.1 / +29.8 | Forward drive |
| 27.0 | +23.8 / −1.8 | +19.6 / +18.7 | Steering correction |
| 30.0 | +22.7 / +28.6 | −50.4 / −50.4 | Both wheels braking |
| 32.0 | +25.2 / +29.1 | −50.3 / −50.4 | Both wheels braking |

Signed wheel speeds were obtained from simulated joint-angle differences. The
firmware's encoder feedback measures speed magnitude, and its PI calculation
compares that magnitude with the absolute requested RPM. Backward rotation can
therefore produce an overspeed error despite a forward command. During the
sustained descent, drive duty was zero and dynamic braking was active; the
simulated brake did not maintain a stationary position on the incline.

This observation identifies a control-feedback limitation in addition to route
clearance. It does not establish the contact event that initiated rollback.
The controller was retained unchanged for this study. The synchronized record
is available in [original-map-stall-telemetry.jsonl](media/original-map-stall-telemetry.jsonl).

## Cube Retention While Climbing

A follow-up calibration tested pushing a **10 g, 50.8 mm (2-inch) cube** up
the ramp with the scoop already tucked at 0°. The cube was placed in the front
bay after the scoop settled, then left free to slide and rotate under contact
physics. It was not attached to the robot. Its starting center was
(0.095, 0.009, 0.0254) m relative to the chassis; this position clears the tucked
scoop. Cube pickup was outside the scope of this test.

![Robot pushing a 10-gram cube onto the platform with the scoop tucked](media/cube-ramp.gif)

**Figure 5.** Successful cube delivery, recorded locally on Windows. The robot
reaches the platform in **32.8 simulated seconds**, with the cube still in its
front bay. Playback is 1× speed, with frames sampled every 0.125 s (8 fps,
matching the other GIFs' displayed frame rate) and a two-second final hold.
The retention indicator uses the cube's measured position relative
to the chassis.

| Parameter | Successful recording |
| --- | --- |
| Chassis start | Red side, (−1.60, 0.40) m, facing +X |
| Platform goal | (−0.20, 0.51) m |
| Corridor | 2 cm band centered at Y = 0.55 m; approach extent abs(X) = 1.50 m |
| Navigation | Existing forward navigation, 30 RPM setting |
| Scoop | Tucked at 0° before cube placement and throughout navigation |
| Cube | 0.01 kg; free contact physics |

No navigation-code change was needed for this successful approach. The corridor
remains an experimental map configuration. The separate comparison suite tested
both ramps from Y = −0.20, 0.40 and 0.55 m at each speed, with a 45 s limit:

| Forward setting | Trials | Robot reached platform goal | Cube delivered and retained throughout |
| --- | ---: | ---: | ---: |
| 30 RPM | 6 | 1 | 1 |
| 60 RPM | 6 | 1 | 0 |

The successful 30 RPM comparison trial arrived in 33.9 s; Figure 5 is a fresh
recording of that setup. Other approaches stalled or lost the cube. Increasing
speed did not improve cube delivery, and robot arrival alone did not establish
delivery. These 12 follow-up trials are additional to the 384 clearance trials
above; recording runs are excluded from both counts.

Retention was sampled every 0.1 s using cube-center bounds in the chassis frame:
X = 0.04–0.14 m, Y = −0.03545–0.05345 m, Z = −0.01–0.09 m. The successful run
never left those bounds, and the cube finished on the platform. This demonstrates
a working simulated approach, not reliable delivery from arbitrary starts or
physical-hardware validation. Contact and friction parameters remain provisional.

See the [comparison results](media/cube-approach-trials.json),
[recorded outcome](media/cube-ramp-result.json), and
[synchronized cube and robot telemetry](media/cube-ramp-telemetry.jsonl).

## Reproduction

Run these commands from the repository root. A C++ compiler, ArduinoJson and
Webots must be available as described in the [simulator README](../../code/sim/robot/readme.md).

```sh
TEAM12_RAMP_CORRIDOR_WIDTH_M=.02 TEAM12_RAMP_CORRIDOR_CENTER_Y_M=.55 TEAM12_RAMP_CORRIDOR_ENTRY_X_M=1.50 python3 code/sim/world/generate_map_obstacles.py
python3 code/sim/robot/tests/run_ramp_trials.py --label corridor-center-0.55 --ramp-y .55 --webots /path/to/webots
```

For expanded validation, add `--start-x 1.62 --start-ys -.4 -.1 .2 .45 .51 .6`
and either `--yaw-offset 15 --platform-y .60` or
`--yaw-offset -15 --platform-y .40`. Use entry extent `1.58` for the longer approach.
The runner writes settings, results and Webots logs beneath
`code/sim/robot/firmware/build/ramp-trials/<label>/`.

These commands temporarily change the generated firmware and website maps.
Run experiments serially, then restore the original map with no corridor
environment overrides set:

```sh
python3 code/sim/world/generate_map_obstacles.py
```

Restart the simulator after a map change so its firmware uses the regenerated
header. Incline goals must lie on the allowed row. The platform keeps its normal
obstacle-based validity rules.

## Data and Supporting Material

| Phase | Trials | Recorded data |
| --- | ---: | --- |
| Initial entry exclusions | 48 | [ramp_trials](../../code/sim/robot/tests/results/ramp_trials_2026-12-03.json) |
| Speed comparisons | 48 | [ramp_speed_trials](../../code/sim/robot/tests/results/ramp_speed_trials_2026-12-03.json) |
| Reverse navigation | 24 | [ramp_reverse_trials](../../code/sim/robot/tests/results/ramp_reverse_trials_2026-12-03.json) |
| Recovery and replanning | 60 | [ramp_recovery_trials](../../code/sim/robot/tests/results/ramp_recovery_trials_2026-12-03.json) |
| Narrow lanes and validation | 204 | [ramp_corridor_trials](../../code/sim/robot/tests/results/ramp_corridor_trials_2026-12-03.json) |
| Tucked-scoop cube approaches | 12 | [cube-approach-trials](media/cube-approach-trials.json) |

The PNG figures have SVG versions in `media` for closer inspection. Rebuild the
plots with `python3 calibration/robotClearance/render_media.py`; this reads the
saved data and map generator without changing the production map. It requires
NumPy and Matplotlib. The [trial runner](../../code/sim/robot/tests/run_ramp_trials.py)
and [map generator](../../code/sim/world/generate_map_obstacles.py) contain the
experiment controls. The recording script reproduces the two animations,
including frame timing and telemetry:

```sh
python3 calibration/robotClearance/record_runs.py --webots /path/to/webots
```

Recording requires Pillow in addition to the simulator dependencies. Frames are
stored in the ignored simulator build directory; GIFs, telemetry and recording
metadata are written to `media`. The script restores the generated maps present
before recording. Use `--case original-map-stall` or `--case narrow-lane-success`
to record one case.

Reproduce the successful cube GIF and the separate 12-case comparison with:

```sh
python3 calibration/robotClearance/record_runs.py --case cube-ramp --webots /path/to/webots
python3 calibration/robotClearance/run_cube_trials.py --webots /path/to/webots
```

Run these commands serially. Both restore the original generated maps; the
comparison runner also restores the navigation speed. The cube recording defaults
to start Y = 0.40 m, platform goal Y = 0.51 m and 30 RPM. Use `--cube-start-y`,
`--cube-platform-y` or `--cube-rpm` to record another setup, or `--case all` to
regenerate all three GIFs.

## Limitations and Repository State

The original navigation code remains in use: front receiver, forward driving,
30 RPM, no navigation stuck/replanning substate, and the original production map.
The corridor is retained as an experimental configuration. Ten navigation tests and ten map tests
passed after the corridor work, including a check that the lane leaves the
platform unchanged. Earlier full-suite runs had eight existing wall-following/
stamina assertion failures; those are separate from the clearance tests.

Further evaluation should separate the effects of heading and destination,
inspect contact forces and signed speed feedback during rollback, and validate the clearance policy
on the physical robot. Webots reported contact truncation warnings. Contact,
friction, motor and CAD collision parameters remain approximate, and the grid
constrains reference-point waypoints rather than the chassis swept volume.
