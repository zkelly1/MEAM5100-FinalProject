Media and Evidence Sources
==========================

All media are project-generated Webots recordings or plots of project telemetry.
No stock images or synthetic robot-motion frames are used.

## New recordings

`flat-wall-follow.gif` and `hill-wall-follow.gif` are fresh runs made by
[`../record_runs.py`](../record_runs.py) using the current shared firmware and
CAD robot. The flat world is an isolated copy of the wall-following map with
the hill group removed; the hill world keeps that group. The start is
(−1.10, −0.50, 0.001) m, yaw 0, with state 2 requested after one second.

Both stop at circuit completion or 60 autonomous seconds. Images are captured every simulated second,
displayed at 8× speed (about 8 fps), and held for two seconds at the end.
The shared two-line overlay shows map, simulation time, playback multiplier,
and sampled robot state. Telemetry is recorded
every 0.1 s. GIF timing is quantized to 10 ms.

`flat-end.png` and `hill-end.png` are the final labelled frames.
`flat-result.json` and `hill-result.json` contain independent floor and hill
checkpoint outcomes. The corresponding `*-telemetry.jsonl` files preserve
positions, attitudes, ranges, requested/actual RPM, duty and brake state.
`recording-metadata.json` records platform, source commit, key source hashes,
frame count and results. No production tuning is changed during capture.

## Historical evidence

The historical files were copied from the local ignored
`code/sim/robot/firmware/build/reports/` directory. They describe older source
snapshots and must not be read as measurements of the new GIFs.

| Preserved file | Original report-relative source |
| --- | --- |
| `historical-hill-analysis.json` | `hill-laps-2026-12-01/wall_following_map/analysis.json` |
| `historical-full-map-analysis.json` | `hill-laps-2026-12-01/full_game_map/analysis.json` |
| `historical-reversal-diagnosis.png` | `jitter-solid-rear/reversal-diagnosis.png` |
| `historical-jitter-results.json` | `jitter-solid-rear/all_results.json` |
| `historical-reversal-evidence.json` | `jitter-solid-rear/causal_evidence.json` |
| `historical-dropout-control.json` | `jitter-solid-rear/injected_dropout_check.json` |
| `historical-motor-comparison.png` | `response-tuning/before-after.png` |
| `historical-motor-variants.json` | `response-tuning/configs.json` |
| `historical-manual-metrics.json` | `response-tuning/manual_metrics.json` |
| `historical-wall-metrics.json` | `response-tuning/wall_metrics.json` |
| `historical-low-speed-errors.json` | `response-tuning/low_speed_validation.json` |

`historical-variant-headers.json` collects each retained response-tuning variant's
wall-follow and motor headers directly from its saved source copy. It documents
parameter values; headers alone are not complete executable historical snapshots.

The narrative was cross-checked against the project chat **“Add files and push
sanity commit”**, especially the December 1 hill tests, jitter diagnosis,
manual-control comparisons, and tuning report. The later behavior changes were
checked against Git revisions `bdd327c`, `3a9ee32`, and `2776792` and the current
source. Only project-relevant conclusions were included; raw chat history is
not published here. Earlier flat-lap timings are attributed to the simulator
README because their original raw traces were not found among these local reports.

The two historical plots were generated from saved simulator traces. Their
source experiments used the then-current robot and controller; neither plot
depicts the current 60 RPM wall-following configuration.

## Hill tuning

`tuning-initial.json`, `tuning-validation.json`, and `tuning-refinement.json`
preserve all 32 isolated sweep outcomes and parameters. The corresponding case
files and `../tune_hill.py` reproduce the experiment. Physics and robot geometry
remain unchanged. `baseline-10rpm-*-result.json` preserve the earlier 300-second
recordings' results; the current GIFs show the calibrated firmware.
