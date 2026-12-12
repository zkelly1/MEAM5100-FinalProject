Wall-Following Calibration
=========================

**MEAM 5100, Team 12 — December 2026**

The calibrated firmware completes the hill enclosure in **51.2 autonomous
seconds** and the flat enclosure in **51.1 seconds**. These are simulation
results from the specified starting pose; hardware calibration is still needed.

## Trials and Findings

| Trial | Finding / result kept |
| --- | --- |
| Early flat enclosure | Earlier 30 RPM versions completed laps in 77.1–83.3 s. These predate the current robot/settings. |
| Historical hill and full map, 600 s each | The hill run passed lower-floor checkpoints around 96.3 s without crossing the platform. The full-map robot became confined near an obstacle. Floor checkpoints alone were insufficient. |
| State transitions | Issuing the new state's motor command immediately removed one-iteration stops and unnecessary startup pulses. |
| Nine jitter comparisons | Natural runs had no invalid required inputs. Coasting worsened tracking. Startup/reversal overshoot occurred before braking engaged. |
| Five manual motor variants | Lower startup duty and PI/filter tuning reduced overshoot and cruise error; retained settings below. |
| Eight threshold variants on each map | Hysteresis and clearance timing reduced rapid switching but did not validate hill traversal. Later revisions replaced the minimum-turn timers. |
| Previous 10 RPM controller | Flat circuit: 255.0 s. Hill: no crossing within 300 s. |
| Eight initial hill-speed/sensor cases | Faster lower-sensor cases either missed the deadline or bypassed the hill. Upper sensor at 60 RPM passed in 51.0 s; 80 RPM failed. |
| Three repeats of selected settings | All crossed the hill and returned in 51.0–51.2 s. |
| Four pose variations: yaw ±3°, starting Y ±2 cm | None completed under 60 s. Three crossed the hill; the lower starting position missed the west-floor checkpoint. |
| Sixteen steering refinements | Tested 55/58/60 RPM, 30/35/45 RPM turns, correction ratios 0.70/0.85/0.90, and alternative front thresholds. Only the 60 RPM / 35 RPM-turn variant passed (51.4 s); it offered no nominal speed improvement. |
| Additional 65 RPM case | No full hill crossing within 60 s. |

The latest tuning contains **32 trials**, preserving failures as well as
successes. Nominal repeats are controlled scenario checks, not a random
reliability estimate. Starting-pose sensitivity remains.

## Motor Tuning We Kept

The manual sequence used straight driving, a gentle turn, a spin, reverse, then
forward. It reproduced surges without wall-following logic.

| Setting | Before | Kept |
| --- | ---: | ---: |
| Startup duty | 35% | 18% |
| Proportional gain | 0.50 | 0.25 |
| Integral gain | 1.50 | 2.50 |
| Speed-filter alpha | 0.30 | 0.60 |

![Measured motor response before and after tuning](media/historical-motor-comparison.png)

For the historical 30 RPM manual target, startup peak fell from **58.6 to
29.9 RPM**, cruise RMSE from **2.36 to 0.27 RPM**, and cruise minimum improved
from 22.8 to 29.1 RPM. We retained the 80 ms startup duration, 50 ms updates,
250 ms reversal delay, braking, and watchdog. Removing braking worsened hill
tracking RMSE from 7.14 to 12.06 RPM.

## Wall-Following Settings We Kept

The native simulator build used for the recordings below enabled `TEAM12_HILL_WALL_CALIBRATION=1`. At the time, physical
builds used the 10/8 RPM settings and ±20 RPM turns. Both builds used
`frontTop` for wall following. That hardware driver populated only
`frontBottom` and `frontRight`, so wall following waited for a valid upper reading.
The table below describes that historical simulator profile. Current Webots builds use the default firmware profile, which reads the lower front and right sensors.

| Setting | Value |
| --- | --- |
| Straight / correct away / seek wall | 60/60, 48/60, 60/48 RPM (left/right) |
| Blocked turn | −40/+40 RPM |
| Front sensor | Upper (`frontTop`); side input remains `frontRight` |
| Front blocked / clear thresholds | 100 / 200 mm |
| Side too close / lost / reacquired while searching | 80 / 150 / 120 mm |
| Invalid-input hold | Last valid command for up to 750 ms, then stop |
| Stuck check | 1 s of the same commanded movement type; 30 raw Vive units forward or 10° turning |
| Recovery | 3 s of commanded motion; curved reverse −20/−10 RPM, mirrored as needed, or reverse a stalled turn |

The lower front beam sees the incline as an obstacle; speed alone did not fix
that. The upper beam allows the climb but can miss low obstacles, so this is an
enclosure calibration, not general obstacle avoidance. Enabled Top Hat stamina
stops retain priority. See the [header](../../code/src/robot/src/states/autonomous_wall_follow.h)
and [implementation](../../code/src/robot/src/states/autonomous_wall_follow.cpp).

## Basic Map: No Hill

![Calibrated wall following in the flat enclosure](media/flat-wall-follow.gif)

**Result: 51.1 s**, using the calibrated simulator build of the shared firmware.

## Map With the Hill

![Calibrated wall following over both ramps and the platform](media/hill-wall-follow.gif)

**Result: 51.2 s**, including blue-ramp ascent at 25.4 s, platform entry at
28.5 s, red-ramp descent at 33.0 s, and return to the west floor at 37.6 s.
Maximum chassis-origin height was 216.5 mm.

A pass requires ordered east, north, west, and return checkpoints **plus**
blue ascent, platform, red descent, and west-floor checkpoints. A lower-floor
shortcut does not pass. Timing starts when autonomous mode begins, after one
second of settling. Both recordings start at (−1.10, −0.50) m facing +X with
tucked arms; only the hill/railing group differs.

Images are sampled every simulated second and played at **8× speed, about
8 fps**, with a two-second final hold. The [shared header](../README.md#gif-labels)
shows map, simulation time, playback multiplier, then robot state. Telemetry is
sampled at 10 Hz. The [cube/navigation calibration](../robot_clearance/README.md)
uses a separate goal-directed behavior.

## Reproduce

With the [simulator prerequisites](../../code/sim/robot/readme.md) and Pillow:

```sh
python calibration/wall_following/record_runs.py --webots /path/to/webots --duration 60
python calibration/wall_following/tune_hill.py --webots /path/to/webots --cases calibration/wall_following/initial-cases.json --label initial
```

The recorder accepts `--case flat` or `--case hill` and stops at completion or
the time limit. Repeat the other sweeps with `validation-cases.json` and
`refinement-cases.json`. On Windows, pass `webots.exe` and set `WEBOTS_HOME` if
needed. Generated worlds and isolated tuning firmware live under
`code/sim/robot/firmware/build/`; these tools do not alter production settings.

## Supporting Data

* Current [flat result](media/flat-result.json), [hill result](media/hill-result.json), and [recording metadata](media/recording-metadata.json).
* Tuning [initial cases](media/tuning-initial.json), [repeat/pose validation](media/tuning-validation.json), and [steering refinements](media/tuning-refinement.json).
* Previous 10 RPM [flat result](media/baseline-10rpm-flat-result.json) and [hill result](media/baseline-10rpm-hill-result.json).
* Historical [jitter comparisons](media/historical-jitter-results.json), [motor variants](media/historical-motor-variants.json), [manual metrics](media/historical-manual-metrics.json), and [wall metrics](media/historical-wall-metrics.json).
* [Media provenance and history sources](media/CREDITS.md).

Regression checks after this change ran 77 tests with the same eight pre-existing
wall-follow/stamina assertion failures as the baseline; no new failures.
Historical evidence was checked against project chat history and saved reports.
Simulation contact, motor, and sensor approximations still require physical validation.
