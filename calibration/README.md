Calibration records
===================

* [Robot clearance and cube navigation](robot_clearance/README.md)
* [Wall following](wall_following/README.md)

Keep each record focused on trials, findings, retained settings, and illustrative GIFs.

## GIF labels

All calibration/navigation GIFs use [`gif_labels.py`](gif_labels.py):

```text
<Map name> | Simulation time: <seconds> s | <multiplier>x playback
State: <robot state / substate>
```

Do not add RPM, firmware/version descriptions, cube/bay indicators, or other
annotations to this header. Put experimental setup and outcomes in the README
and retain measured quantities in telemetry. Use actual sampled robot state.
Playback time follows simulation timestamps; record enough frames for roughly
8 displayed frames per second. A two-second final hold is separate from playback.
