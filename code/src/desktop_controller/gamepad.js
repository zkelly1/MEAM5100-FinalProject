const GAMEPAD_A = 0;
const GAMEPAD_B = 1;
// W3C standard gamepad indices. Raw indices remain visible in the demo for
// verification on the connected controller before enabling robot output.
const GAMEPAD_X = 2;
const GAMEPAD_Y = 3;
const GAMEPAD_LEFT_BUMPER = 4;
const GAMEPAD_RIGHT_BUMPER = 5;
const GAMEPAD_LEFT_TRIGGER = 6;
const GAMEPAD_RIGHT_TRIGGER = 7;
const GAMEPAD_TURN_RPM = 10;
const GAMEPAD_TRIGGER_DEADZONE = 0.01;
const GAMEPAD_STICK_DEADZONE = 0.3;

// Distance sets speed, while direction mixes forward motion and turning.
function mapJoystickRPM(x, y, maximumRPM)
{
    const radius = Math.min(1, Math.hypot(x, y));
    if (radius < 0.03) return [0, 0];
    const left = -y + x;
    const right = -y - x;
    const scale = Math.max(Math.abs(left), Math.abs(right));
    return [left / scale * radius * maximumRPM, right / scale * radius * maximumRPM];
}

// The upper half of the left stick maps left, up, right to 0, 90, 180 degrees.
// Centering the stick or moving below this arc keeps the last requested angle.
function mapGamepadArms(axes, previousAngle, buttons = [])
{
    // Endpoint buttons override the stick. Conflicting buttons hold position.
    const extend = buttons[GAMEPAD_X]?.pressed;
    const retract = buttons[GAMEPAD_Y]?.pressed;
    if (extend && retract) return previousAngle;
    if (extend) return 180;
    if (retract) return 0;
    const [x, y] = axes;
    if (!Number.isFinite(x) || !Number.isFinite(y)
        || Math.hypot(x, y) < GAMEPAD_STICK_DEADZONE || y > 0) return previousAngle;
    return Math.round(Math.atan2(Math.max(0, -y), -x) * 180 / Math.PI);
}

// Pure conversion shared by live output and demo. Bumpers take priority;
// opposing bumpers stop, and opposing triggers subtract. Preserve analog RPM.
function mapGamepadRPM(buttons, maximumRPM)
{
    const left = buttons[GAMEPAD_LEFT_BUMPER].pressed;
    const right = buttons[GAMEPAD_RIGHT_BUMPER].pressed;
    if (left && right) return [0, 0];
    if (left) return [-GAMEPAD_TURN_RPM, GAMEPAD_TURN_RPM];
    if (right) return [GAMEPAD_TURN_RPM, -GAMEPAD_TURN_RPM];
    const trigger = index => {
        const value = Math.max(0, Math.min(1, buttons[index].value));
        return value <= GAMEPAD_TRIGGER_DEADZONE ? 0 : value;
    };
    const rpm = (trigger(GAMEPAD_RIGHT_TRIGGER) - trigger(GAMEPAD_LEFT_TRIGGER)) * maximumRPM;
    return [rpm, rpm];
}

// Right semicircle matches the side view: down 0°, right 90°, up 180°.
// Center and the left half hold position. A = 0°, B = 180°.
function mapGamepadScoop(axes, previousAngle, buttons = [])
{
    const endpoints = [];
    endpoints[GAMEPAD_X] = buttons[GAMEPAD_B];
    endpoints[GAMEPAD_Y] = buttons[GAMEPAD_A];
    return mapGamepadArms([ -axes[3], -axes[2] ], previousAngle, endpoints);
}
