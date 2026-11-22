// W3C standard gamepad indices. Raw indices remain visible in the demo for
// verification on the connected controller before enabling robot output.
const GAMEPAD_LEFT_BUMPER = 4;
const GAMEPAD_RIGHT_BUMPER = 5;
const GAMEPAD_LEFT_TRIGGER = 6;
const GAMEPAD_RIGHT_TRIGGER = 7;
const GAMEPAD_TURN_RPM = 10;
const GAMEPAD_TRIGGER_DEADZONE = 0.01;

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
