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
const GAMEPAD_TURN_RPM = 15;
const GAMEPAD_DPAD_LEFT = 14;
const GAMEPAD_DPAD_RIGHT = 15;
const GAMEPAD_WHISKER_DEGREES_PER_SECOND = 60;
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

// D-pad turns in place; left-stick steering mixes trigger-driven wheel speeds.
function mapGamepadRPM(buttons, maximumRPM, axes = [])
{
    const left = buttons[GAMEPAD_DPAD_LEFT]?.pressed;
    const right = buttons[GAMEPAD_DPAD_RIGHT]?.pressed;
    if (left && right) return [0, 0];
    if (left) return [-GAMEPAD_TURN_RPM, GAMEPAD_TURN_RPM];
    if (right) return [GAMEPAD_TURN_RPM, -GAMEPAD_TURN_RPM];
    const trigger = index => {
        const raw = buttons[index]?.value;
        const value = Number.isFinite(raw) ? Math.max(0, Math.min(1, raw)) : 0;
        return value <= GAMEPAD_TRIGGER_DEADZONE ? 0 : value;
    };
    const throttle = trigger(GAMEPAD_RIGHT_TRIGGER) - trigger(GAMEPAD_LEFT_TRIGGER);
    const x = Number.isFinite(axes[0]) ? Math.max(-1, Math.min(1, axes[0])) : 0;
    const steering = Math.abs(x) <= GAMEPAD_STICK_DEADZONE ? 0
        : Math.sign(x) * (Math.abs(x)-GAMEPAD_STICK_DEADZONE)/(1-GAMEPAD_STICK_DEADZONE);
    const scale = 1 + Math.abs(steering);
    return [throttle * maximumRPM * (1+steering)/scale,
            throttle * maximumRPM * (1-steering)/scale];
}

// Bumpers sweep at a frame-rate-independent speed; release holds the angle.
function mapGamepadWhisker(buttons, previousAngle, elapsedSeconds)
{
    const extend = buttons[GAMEPAD_X]?.pressed;
    const retract = buttons[GAMEPAD_Y]?.pressed;
    if (extend && retract) return previousAngle;
    if (extend) return 180;
    if (retract) return 0;
    const direction = Number(!!buttons[GAMEPAD_RIGHT_BUMPER]?.pressed)
        - Number(!!buttons[GAMEPAD_LEFT_BUMPER]?.pressed);
    return Math.max(0, Math.min(180,
        previousAngle + direction * GAMEPAD_WHISKER_DEGREES_PER_SECOND * elapsedSeconds));
}

const SCOOP_MAX_DEGREES = 165;
const SCOOP_BUTTON_DEGREES_PER_SECOND = 90;

// Latch a button's destination and approach it without a full-range servo step.
// Retain fractional progress between frames; rounding happens in the dashboard.
function createGamepadScoopControl() {
    let angle = null;
    let target = null;
    return {
        reset() { angle = null; target = null; },
        update(axes, previousAngle, buttons, elapsedSeconds) {
            if (angle === null) angle = previousAngle;
            const tuck = !!buttons[GAMEPAD_A]?.pressed;
            const extend = !!buttons[GAMEPAD_B]?.pressed;
            if (tuck && extend) { target = null; angle = previousAngle; return angle; }
            if (tuck || extend) target = tuck ? 0 : SCOOP_MAX_DEGREES;
            else {
                const x = axes[2], y = axes[3];
                if (Number.isFinite(x) && Number.isFinite(y) && x >= 0
                    && Math.hypot(x,y) >= GAMEPAD_STICK_DEADZONE) {
                    target = null;
                    angle = mapGamepadScoop(axes, previousAngle);
                    return angle;
                }
            }
            if (target === null) { angle = previousAngle; return angle; }
            const step = SCOOP_BUTTON_DEGREES_PER_SECOND * Math.max(0, Math.min(.05, elapsedSeconds));
            angle += Math.sign(target-angle)*Math.min(Math.abs(target-angle), step);
            return angle;
        }
    };
}

// Right stick sweeps the full scoop range. Center or left holds position.
function mapGamepadScoop(axes, previousAngle, buttons = [])
{
    const tuck = buttons[GAMEPAD_A]?.pressed;
    const extend = buttons[GAMEPAD_B]?.pressed;
    if (tuck && extend) return previousAngle;
    if (tuck) return 0;
    if (extend) return SCOOP_MAX_DEGREES;
    const [x, y] = axes.slice(2, 4);
    if (!Number.isFinite(x) || !Number.isFinite(y) || x < 0
        || Math.hypot(x, y) < GAMEPAD_STICK_DEADZONE) return previousAngle;
    return Math.round(Math.atan2(x, y) * SCOOP_MAX_DEGREES / Math.PI);
}
