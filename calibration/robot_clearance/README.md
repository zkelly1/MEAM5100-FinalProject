Robot Clearance Calibration
===========================

**MEAM 5100, Team 12 — December 2026**

We tested navigation through the course ramps and rails, then tested pushing a
10 g cube up the ramp. The most useful result was a narrow navigation corridor
that improved ramp clearance. It remains an experimental map configuration;
the production map is unchanged.

## Trials and Findings

All navigation trials used the shared firmware in Webots with the CAD robot.
The original scenario set covered both ramps, starts at Y = −0.20, 0.10 and
0.40 m, and either an incline or platform destination. Unless stated otherwise,
trials allowed 100 simulated seconds. The first five phases total **384 trials**,
excluding GIF recordings.

| Phase | Trials | Main result |
| --- | ---: | --- |
| Ramp entrance exclusions | 48 | Original map: 0/12 arrivals. Extra 5, 7.5 and 10 cm exclusions gave 5/12, 5/12 and 6/12; larger exclusions also blocked some starts. |
| Speed comparisons | 48 | At 45, 60 and 90 RPM on the original map: 1/12, 2/12 and 0/12. Speed alone did not solve clearance. |
| Reverse navigation | 24 | Rear-facing start: 1/12. Turning before reversing: 0/12. Forward navigation was retained. |
| Stuck recovery and replanning | 60 | Some additional arrivals, but backing out could leave the robot in a blocked planning cell. Other cases remained trapped. The navigation recovery variant was reverted. |
| Narrow corridors and validation | 204 | The selected corridor reached 12/12 original destinations. Expanded starts/headings/goals exposed substantial sensitivity. |

These counts describe deterministic scenarios, not independent random trials.
A firmware `ArrivedAtDestination` result means its tracked receiver reached the
goal cell. It does not establish arbitrary-start reliability or hardware success.

## Corridor Configuration We Kept for Calibration

The corridor limits navigation reference-point targets on each incline and its
approach. Original obstacle exclusions remain; the flat platform gets no added
corridor restriction.

| Parameter | Selected value |
| --- | --- |
| Allowed band width | 0.02 m, selecting one grid row |
| Band center | World Y = 0.55 m |
| Approach extent | abs(X) = 1.50 m |
| Extra ramp-entry exclusion | 0 m |
| Navigation | Front Vive receiver, forward driving, 30 RPM setting |
| Steering | 24 RPM turn limit; 0.45 RPM per degree heading gain |

![Selected navigation corridor and original obstacle exclusions](media/narrow-lane-grid.png)

The band selects receiver-target cells, not the entire swept robot body. One
interior planning cell spans about 52.3 mm in X and 21.8 mm in Y; row 60 targets
approximately Y = 0.555 m.

| Band width | Center Y | Approach extent | Arrivals / 12 |
| --- | --- | --- | ---: |
| 2 cm | 0.51 m | 1.50 m | 8 |
| 6 cm | 0.51 m | 1.50 m | 5 |
| 10 cm | 0.51 m | 1.50 m | 6 |
| 2 cm | 0.53 m | 1.50 m | 10 |
| **2 cm** | **0.55 m** | **1.50 m** | **12** |
| 2 cm | 0.55 m | 1.58 m | 8, with 4 starts rejected |

Expanded validation used starts at X = ±1.62 m and six Y positions, ±15° heading
offsets, and off-center platform goals. The selected 1.50 m extent reached
**30/48 destinations**. Extending the approach to 1.58 m reached 36/48, but all
12 platform goals in its −15° / Y = 0.40 m set still timed out. Heading and goal
position changed together, so their effects cannot be separated by these trials.

## Original Map Versus Selected Corridor

Both recordings start on the red side at (−1.60, −0.20) m and target
(−0.20, 0.51) m using the same 30 RPM navigation.

![Original-map navigation stall](media/original-map-stall.gif)

**Original map:** the robot ascends partway, returns toward the entrance, and
fails to reach the goal within 100 s. Telemetry also showed backward wheel motion
while navigation requested forward travel. The firmware's encoder-speed feedback
uses magnitude, so rollback can appear as overspeed and trigger braking rather
than forward duty. This is a separate control limitation; the trace does not
identify the contact event that initiated rollback.

![Successful navigation using the narrow corridor](media/narrow-lane-success.gif)

**Selected corridor:** the robot reaches the platform goal in **29.2 s**.
Both GIFs sample every 0.5 simulated seconds and play at **4× speed**, giving
about 8 displayed frames per second, followed by a two-second final hold.

## Pushing a Cube With the Scoop Tucked

We placed a **10 g, 50.8 mm (2-inch) cube** in the front bay after the scoop
settled at 0°. The cube was free to slide and rotate; it was not attached to
the robot. Pickup was not tested. Its starting center was
(0.095, 0.009, 0.0254) m relative to the chassis, clear of the tucked scoop.

![Robot pushing a 10-gram cube onto the platform with the scoop tucked](media/cube-ramp.gif)

**Result:** the robot and cube reached the platform in **32.8 s**, with the cube
remaining in the bay throughout. No navigation-code change was needed for this
successful approach.

| Parameter | Successful cube recording |
| --- | --- |
| Chassis start | Red side, (−1.60, 0.40) m, facing +X |
| Platform goal | (−0.20, 0.51) m |
| Route | Selected 2 cm corridor centered at Y = 0.55 m |
| Navigation | Existing forward navigation, 30 RPM |
| Scoop / cube | Tucked at 0°; free 0.01 kg cube |

The separate comparison suite tested both ramps from Y = −0.20, 0.40 and
0.55 m at each speed, with a 45 s limit:

| Forward setting | Trials | Robot reached goal | Cube delivered and retained throughout |
| --- | ---: | ---: | ---: |
| 30 RPM | 6 | 1 | 1 |
| 60 RPM | 6 | 1 | 0 |

The successful comparison trial arrived in 33.9 s; the GIF is a fresh recording
of that setup. Other approaches stalled or lost the cube. Increasing speed did
not improve delivery, and robot arrival alone did not establish cube delivery.
These **12 follow-up trials** are additional to the 384 clearance trials.

The cube GIF plays at **1× speed**, with captures every **0.125 s (8 fps)**.
Retention is sampled every 0.1 s using cube-center bounds relative to the chassis:
X = 0.04–0.14 m, Y = −0.03545–0.05345 m, Z = −0.01–0.09 m. The successful run
never left those bounds and finished with the cube on the platform. This is a
working simulated approach, not reliable delivery from arbitrary starts.

All GIFs follow the [shared two-line header format](../README.md#gif-labels).

## Reproduce the Recordings and Cube Trials

With the [simulator prerequisites](../../code/sim/robot/readme.md) and Pillow,
run these serially from the repository root:

```sh
python calibration/robot_clearance/record_runs.py --case all --webots /path/to/webots
python calibration/robot_clearance/run_cube_trials.py --webots /path/to/webots
```

Use `--case original-map-stall`, `--case narrow-lane-success`, or `--case cube-ramp`
to record one GIF. Cube options are `--cube-start-y`, `--cube-platform-y`, and
`--cube-rpm`. The scripts restore the generated maps; speed experiments also
restore navigation speed. Frames and isolated worlds remain under the ignored
simulator build directory, while GIFs and results are saved in `media`.

To generate and test the selected corridor directly in a POSIX shell:

```sh
TEAM12_RAMP_ENTRY_EXCLUSION_M=0 TEAM12_RAMP_CORRIDOR_WIDTH_M=.02 TEAM12_RAMP_CORRIDOR_CENTER_Y_M=.55 TEAM12_RAMP_CORRIDOR_ENTRY_X_M=1.50 python code/sim/world/generate_map_obstacles.py
python code/sim/robot/tests/run_ramp_trials.py --label corridor-center-0.55 --ramp-y .55 --webots /path/to/webots
```

That direct command changes generated maps. Restore them afterward by rerunning
`generate_map_obstacles.py` without the environment overrides. Restart Webots
after a map change so the firmware uses the new header. On Windows, set the
corresponding environment variables in PowerShell or use the recording scripts.

## Supporting Data and Limits

| Phase | Saved results |
| --- | --- |
| Entrance exclusions | [ramp_trials](../../code/sim/robot/tests/results/ramp_trials_2026-12-03.json) |
| Speed comparisons | [ramp_speed_trials](../../code/sim/robot/tests/results/ramp_speed_trials_2026-12-03.json) |
| Reverse navigation | [ramp_reverse_trials](../../code/sim/robot/tests/results/ramp_reverse_trials_2026-12-03.json) |
| Recovery and replanning | [ramp_recovery_trials](../../code/sim/robot/tests/results/ramp_recovery_trials_2026-12-03.json) |
| Corridors and validation | [ramp_corridor_trials](../../code/sim/robot/tests/results/ramp_corridor_trials_2026-12-03.json) |
| Cube approaches | [cube-approach-trials](media/cube-approach-trials.json) |
| Cube recording | [outcome](media/cube-ramp-result.json), [telemetry](media/cube-ramp-telemetry.jsonl) |
| Recording parameters | [metadata](media/recording-metadata.json), [media credits](media/CREDITS.md) |

The plotting script `calibration/robot_clearance/render_media.py` rebuilds the
saved grid/endpoint figures using NumPy and Matplotlib. It does not change the
production map. The original navigation logic remains in use, with no stuck/
replanning substate added by this calibration. Contact, friction, motor dynamics,
and CAD collision parameters remain approximate. Physical clearance and cube
retention still require hardware validation. For the separate state-based
behavior, see [wall-following calibration](../wall_following/README.md).
