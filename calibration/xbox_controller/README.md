Xbox Controller Calibration
===========================

**MEAM 5100, Team 12 — November 22, 2026**

We tested the Xbox controller over USB to make sure the webpage reads the
correct buttons and maps the analogue trigger values to the requested wheel
RPM. We first checked RT, LT, RB, and LB individually, then slowly pressed and
released each trigger to check its range. Both triggers reached 0 when released
and 1 when fully pressed, with intermediate values between them. The existing
RPM mapping worked, so we did not need to change the scaling.

These tests only read controller inputs and calculate requested RPM. They do
not send commands to the robot. We still need to test the motors and encoder
readings to check whether the actual wheel speeds match the requested speeds.

## Test Setup

| Item | Value |
| --- | --- |
| Connection | Xbox controller connected to the computer by USB |
| Windows edition | Windows 11 Pro, 64-bit |
| Windows version | 25H2, OS build 26200.9974 |
| Browser-reported controller | `Xbox 360 Controller (XInput STANDARD GAMEPAD)` |
| Browser mapping | `standard` |
| Browser controller index | `0` |
| Inputs exposed to the webpage | 17 buttons and 4 axes |
| Windows USB device | `Xbox Controller`, class `XboxComposite`, status `OK` |
| USB hardware IDs | Vendor `045E`, product `0B12` |
| Windows input device | `XINPUT compatible HID device`, class `HIDClass`, status `OK` |
| HID hardware IDs | Vendor `045E`, product `02FF`, interface `IG_00` |
| Python version | 3.14.2 |
| Web server | Python HTTP server on local port 8000 |
| Speed used for calibration | 20 RPM maximum |

The browser identifies the controller through XInput. We did not record the
physical model number, controller firmware, or browser version. The Windows
and driver details were checked on the computer after the test.

### Windows Drivers

Windows reports two Microsoft driver entries for the connected controller:

| Device | Provider | Driver version | INF file |
| --- | --- | --- | --- |
| Xbox Controller | Microsoft | `10.0.26100.9818` | `dc1-controller.inf` |
| XINPUT compatible HID device | Microsoft | `10.0.26100.9974` | `xinputhid.inf` |

Both devices reported `OK`. We used the drivers already installed on the
computer; no driver installation or replacement was needed for this test.

## Button Identification

![Front and rear Xbox controller photos labelled with browser button indices 0–16](images/controller-button-indices.png)

The reference photos show the standard browser button indices.
Indices 10 and 11 are the stick clicks, not the stick axes. Share has no index
in the 17-button layout recorded here, and Pair is not a Gamepad input.
The rear photo reverses left and right from the player's view.

Photos by Kyu3a, Wikimedia Commons, CC BY-SA 4.0; labels added.
Full credits are in `images/CREDITS.md`.

We connected the controller by USB and used the webpage to record the button
indices. We pressed and released **RT, LT, RB, then LB**, one at a time.

| Physical button | Browser button index | Peak value | Website action |
| --- | --- | --- | --- |
| RT | 7 | 1.000 | Forward |
| LT | 6 | 1.000 | Reverse |
| RB | 5 | 1.000 | Turn right |
| LB | 4 | 1.000 | Turn left |

All four buttons released correctly. These indices matched the existing
constants in `gamepad.js`.

## Analogue Trigger Range

With both bumpers released, we slowly squeezed RT fully over about 5 seconds
and then slowly released it. We repeated this with LT. The webpage recorded
the minimum, maximum, and intermediate values for each trigger.

| Trigger | Minimum | Maximum | Value after release | Distinct values captured | Intermediate values captured |
| --- | --- | --- | --- | --- | --- |
| RT | 0.0000 | 1.0000 | 0.0000 | 37 | 35 |
| LT | 0.0000 | 1.0000 | 0.0000 | 30 | 28 |

Both triggers returned to zero and reached full input. The counts above are
samples from these two presses, not the controller's maximum resolution.

## Mapping Inputs to RPM

The test page and controller website use the same `mapGamepadRPM()` function
in `gamepad.js`. Each trigger value
is clamped to 0–1. Values at or below 0.01 are treated as zero. Above that
deadzone, the value is used directly; it is not rescaled.

With both bumpers released:

```text
left RPM = right RPM = maximum RPM × (RT − LT)
```

The maximum comes from the website's speed slider. At the 20 RPM setting used
for this test, a single trigger at 25%, 50%, or 100% requests 5, 10, or 20 RPM.
RT gives positive RPM and LT gives negative RPM. If both triggers are pressed,
their values subtract.

Examples captured during the test are shown below. The page calculates RPM
from the full input value before rounding the displayed numbers.

| Trigger | Recorded input | Requested RPM for both wheels |
| --- | --- | --- |
| RT | 0.0000 | 0.000 |
| RT | 0.1183 | 2.366 |
| RT | 0.5220 | 10.440 |
| RT | 0.8211 | 16.422 |
| RT | 1.0000 | 20.000 |
| LT | 0.0029 | 0.000 |
| LT | 0.1789 | -3.578 |
| LT | 0.5503 | -11.007 |
| LT | 0.7517 | -15.034 |
| LT | 1.0000 | -20.000 |

The LT reading of 0.0029 produced zero RPM, which checks the deadzone behavior.
Both triggers reached the full requested range and returned to zero. No offset
or gain correction was needed based on this test.

Bumpers override the trigger inputs. LB requests left/right speeds of
`-10 / +10 RPM`; RB requests `+10 / -10 RPM`. Both bumpers together request
`0 / 0 RPM`. The bumper turn speed is fixed at 10 RPM, independent of the
speed slider.

## Remaining Test

The input range and RPM calculation matched what we expected. All 12 existing
software checks also passed, including the deadzone, opposing triggers, and
bumper priority. We still need to run the robot and compare the requested RPM
with the encoder readings, especially at low trigger values.
