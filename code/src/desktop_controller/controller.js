// Browser controls and robot telemetry. HTML IDs are defined in index.html.
const ROBOT_ADDRESS = "http://192.168.1.131:8080";
// Keep state IDs aligned with robot.h and timing aligned with the motor watchdog.
const STATE_MANUAL_CONTROL = 0;
const DRIVE_COMMAND_INTERVAL_MS = 150;
const REQUEST_TIMEOUT_MS = 5000;
const GAMEPAD_MAX_RPM = 20;
const AUTO_REFRESH_INTERVAL_MS = 250;

function element(id)
{
    return document.getElementById(id);
}

// Only show input options for the selected manual behavior. This sends no command.
function updateManualControlOptions()
{
    const requestedState = Number(element('requested_state').value);
    const manual = requestedState === STATE_MANUAL_CONTROL;
    element('manual_control_options').hidden = !manual;
    element('screen_speed').hidden = !manual || controlSource !== 'screen';
    element('screen_hint').hidden = !manual || controlSource !== 'screen';
    document.querySelector('.drive_pad').hidden = !manual || controlSource !== 'screen';
    element('gamepad_panel').hidden = !manual || controlSource !== 'gamepad';
}

// Switching to controller input requires neutral triggers and bumpers first.
let controlSource = 'screen';
let gamepadRPM = [0, 0];
let gamepadArmed = false;
let gamepadIndex = null;
let gamepadLastSend = 0;
let gamepadWasMoving = false;

let driveDirection = 'stop';
function driveRPM()
{
    if (controlSource === 'gamepad') return gamepadRPM;
    // Target wheel speed from the slider; the PI controller holds it.
    const rpm = Number(element('drive_speed').value);
    const signs = { forward: [1, 1], back: [-1, -1], left: [-1, 1], right: [1, -1], stop: [0, 0] };
    return signs[driveDirection].map(sign => sign * rpm);
}
function updateDriveControls()
{
    element('speed_value').textContent = `${element('drive_speed').value} RPM`;
    document.querySelectorAll('[data-direction]').forEach(button => {
        button.setAttribute('aria-pressed', String(button.dataset.direction === driveDirection));
    });
}
element('drive_speed').addEventListener('input', updateDriveControls);
let holdTimer = null;
let heldButton = null;
let heldInput = null;
let pendingCommand = null;
let sendingCommand = false;

// Serialize POSTs and keep only the latest intent: release replaces any
// queued movement with stop, without an accumulating request backlog.
async function sendDriveCommand()
{
    const [leftRPM, rightRPM] = driveRPM();
    // Show the local command immediately, including a queued release/stop.
    // These values are not an acknowledgement from the robot.
    updateMotorGauge('leftRequestedRPM', leftRPM);
    updateMotorGauge('rightRequestedRPM', rightRPM);
    pendingCommand = {
        requested_state_idx: Number(element('requested_state').value),
        leftRPM, rightRPM,
        timestamp: Math.floor(performance.now()) >>> 0
    };
    if (sendingCommand) return;
    sendingCommand = true;
    try {
        while (pendingCommand) {
            const command = pendingCommand;
            pendingCommand = null;
            await requestState({
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(command)
            });
            element('connection').textContent = 'Request Succeeded';
            element('connection').dataset.status = 'good';
            element('request_error').hidden = true;
        }
    } catch (error) {
        endHold(false);
        stopGamepad(false);
        updateMotorGauge('leftRequestedRPM', 0);
        updateMotorGauge('rightRequestedRPM', 0);
        pendingCommand = null;
        element('request_error').hidden = false;
        element('message').textContent = `Request failed: ${error.message}. Hold again to retry. The robot stops when commands time out.`;
        element('connection').textContent = 'Request Failed';
        element('connection').dataset.status = 'bad';
    } finally {
        sendingCommand = false;
    }
}

function endHold(sendStop = true)
{
    const wasHolding = heldButton !== null;
    clearInterval(holdTimer);
    holdTimer = null;
    heldButton = null;
    heldInput = null;
    driveDirection = 'stop';
    updateDriveControls();
    if (sendStop && wasHolding) sendDriveCommand();
}

function beginHold(button, input)
{
    if (heldButton || controlSource !== 'screen') return;
    heldButton = button;
    heldInput = input;
    driveDirection = button.dataset.direction;
    element('requested_state').value = String(STATE_MANUAL_CONTROL);
    updateManualControlOptions();
    updateDriveControls();
    sendDriveCommand();
    if (driveDirection !== 'stop') holdTimer = setInterval(sendDriveCommand, DRIVE_COMMAND_INTERVAL_MS);
}

document.querySelectorAll('[data-direction]').forEach(button => {
    button.addEventListener('pointerdown', event => {
        if (event.button !== 0 || heldButton) return;
        event.preventDefault();
        button.focus();
        button.setPointerCapture(event.pointerId);
        beginHold(button, event.pointerId);
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
        button.addEventListener(type, event => {
            if (heldButton === button && heldInput === event.pointerId) endHold();
        });
    }
    button.addEventListener('keydown', event => {
        if (![' ', 'Enter'].includes(event.key)) return;
        event.preventDefault();
        if (!event.repeat) beginHold(button, event.key);
    });
    button.addEventListener('keyup', event => {
        if (heldButton === button && heldInput === event.key) {
            event.preventDefault();
            endHold();
        }
    });
    button.addEventListener('blur', () => {
        if (heldButton === button) endHold();
    });
    button.addEventListener('contextmenu', event => event.preventDefault());
});
window.addEventListener('blur', stopAllInputs);
window.addEventListener('pagehide', stopAllInputs);
document.addEventListener('visibilitychange', () => {
    if (document.hidden) stopAllInputs();
});
element('requested_state').addEventListener('change', () => {
    stopAllInputs();
    updateManualControlOptions();
});
updateManualControlOptions();

// GET and POST use the same endpoint; the HTTP method selects the handler.
async function requestState(options = {})
{
    const response = await fetch(`${ROBOT_ADDRESS}/state`, {
        ...options,
        cache: 'no-store',
        signal: AbortSignal.timeout(REQUEST_TIMEOUT_MS)
    });
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
    return data;
}

function updateMotorGauge(field, value)
{
    const gauge = element(`${field}_gauge`);
    const valid = typeof value === 'number' && Number.isFinite(value);
    const rpm = valid ? value : 0;
    const position = 50 - Math.max(-20, Math.min(20, rpm)) / 20 * 50;
    gauge.style.setProperty('--position', `${position}%`);
    gauge.style.setProperty('--fill-top', `${Math.min(position, 50)}%`);
    gauge.style.setProperty('--fill-height', `${Math.abs(position - 50)}%`);
    gauge.dataset.empty = String(!valid);
    gauge.setAttribute('role', valid ? 'meter' : 'group');
    element(field).textContent = valid ? rpm.toFixed(1) : '—';
    if (valid) gauge.setAttribute('aria-valuenow', Math.max(-20, Math.min(20, rpm)));
    else gauge.removeAttribute('aria-valuenow');
    gauge.setAttribute('aria-valuetext', valid ? `${rpm.toFixed(1)} RPM` : 'No Reading');
}

function formatStateName(name)
{
    if (!name) return '—';
    return String(name).replace(/^STATE_/, '').replaceAll('_', ' ').toLowerCase()
        .replace(/\b[a-z]/g, letter => letter.toUpperCase())
        .replace(/\bTo\b/g, 'to');
}

async function refreshState()
{
    const response = await requestState();
    const state = response.state;
    element('current_idx').textContent = state.current_state_idx;
    element('current_name').textContent = formatStateName(state.current_state_name);
    element('last_idx').textContent = state.last_state_idx;
    element('last_name').textContent = formatStateName(state.last_state_name);
    element('stamina').textContent = response.tophat.stamina ?? '—';
    element('received_packets').textContent = response.tophat.received_packets ?? '—';
    const mobile = response.tophat.is_mobile;
    element('mobility').textContent = mobile ? 'Mobile' : 'Immobilized';
    element('mobility').dataset.status = mobile ? 'good' : 'bad';
    for (const field of ['raw_25hz', 'clamped_25hz', 'raw_662hz', 'clamped_662hz']) {
        element(field).textContent = response.beacon[field] ?? '—';
    }
    for (const field of ['leftEncoderCount', 'rightEncoderCount']) {
        element(field).textContent = response.motor[field] ?? '—';
    }
    for (const field of ['leftObservedRPM', 'rightObservedRPM']) {
        updateMotorGauge(field, response.motor[field]);
    }
    const front = response.vive.vive_front_position_x_y;
    const back = response.vive.vive_back_position_x_y;
    element('front_position').textContent = `(${front[0] ?? '—'}, ${front[1] ?? '—'})`;
    element('back_position').textContent = `(${back[0] ?? '—'}, ${back[1] ?? '—'})`;
    element('heading').textContent = response.vive.heading ?? '—';
    element('last_refresh').textContent = new Date().toLocaleTimeString();
}

// Manual and automatic GETs share one in-flight guard. Drive POSTs stay independent.
let refreshingTelemetry = false;
let autoRefreshTimer = null;
async function refreshTelemetry(automatic = false)
{
    if (refreshingTelemetry || (automatic && document.hidden)) return;
    refreshingTelemetry = true;
    element('refresh').disabled = true;
    if (!automatic) {
        element('connection').textContent = 'Refreshing';
        element('connection').dataset.status = 'waiting';
    }
    try {
        await refreshState();

        element('request_error').hidden = true;
        element('connection').textContent = 'Request Succeeded';
        element('connection').dataset.status = 'good';
    } catch (error) {
        element('request_error').hidden = false;
        element('message').textContent = `Request failed: ${error.message}. Check Wi-Fi. Any displayed readings are from the last successful refresh.`;
        element('connection').textContent = 'Request Failed';
        element('connection').dataset.status = 'bad';
    } finally {
        refreshingTelemetry = false;
        element('refresh').disabled = false;
    }
}

function toggleAutoRefresh()
{
    const enabled = autoRefreshTimer === null;
    if (enabled) {
        autoRefreshTimer = setInterval(() => refreshTelemetry(true), AUTO_REFRESH_INTERVAL_MS);
        refreshTelemetry(true);
    } else {
        clearInterval(autoRefreshTimer);
        autoRefreshTimer = null;
    }
    element('auto_refresh').setAttribute('aria-pressed', String(enabled));
    element('auto_refresh').textContent = `Auto Refresh: ${enabled ? 'On' : 'Off'}`;
}

element('refresh').addEventListener('click', () => refreshTelemetry());
element('auto_refresh').addEventListener('click', toggleAutoRefresh);
element('state_form').addEventListener('submit', event => {
    event.preventDefault();
    sendDriveCommand();
});


// Stop before changing input source. Require neutral input
// after focus loss, disconnection, request failure, or a mode change.
function stopGamepad(sendStop = true)
{
    const wasMoving = gamepadWasMoving;
    gamepadRPM = [0, 0];
    gamepadWasMoving = false;
    gamepadArmed = false;
    updateDriveControls();
    if (sendStop && wasMoving) sendDriveCommand();
}

function stopAllInputs()
{
    endHold();
    stopGamepad();
}

function selectControlSource(source)
{
    stopAllInputs();
    controlSource = source;
    element('screen_control').setAttribute('aria-pressed', String(source === 'screen'));
    element('xbox_control').setAttribute('aria-pressed', String(source === 'gamepad'));
    updateManualControlOptions();
    updateDriveControls();
}

element('screen_control').addEventListener('click', () => selectControlSource('screen'));
element('xbox_control').addEventListener('click', () => selectControlSource('gamepad'));
function pollGamepad(now)
{
    requestAnimationFrame(pollGamepad);
    if (controlSource !== 'gamepad') return;
    let controllers;
    try {
        if (!navigator.getGamepads) throw new Error('Gamepad input unavailable in this browser.');
        controllers = Array.from(navigator.getGamepads());
    } catch (error) {
        stopGamepad();
        return;
    }
    const controller = controllers.find(pad => pad && pad.connected && pad.mapping === 'standard');
    const active = !document.hidden && document.hasFocus()
        && Number(element('requested_state').value) === STATE_MANUAL_CONTROL;
    if (!controller || !active || controller.buttons.length < 8) {
        stopGamepad();
        gamepadIndex = null;
        return;
    }
    if (gamepadIndex !== controller.index) {
        stopGamepad();
        gamepadIndex = controller.index;
    }
    const neutral = [4, 5, 6, 7].every(index => !controller.buttons[index].pressed && controller.buttons[index].value <= GAMEPAD_TRIGGER_DEADZONE);
    if (!gamepadArmed && neutral) gamepadArmed = true;
    gamepadRPM = gamepadArmed ? mapGamepadRPM(controller.buttons, GAMEPAD_MAX_RPM) : [0, 0];
    updateDriveControls();
    const moving = gamepadRPM.some(rpm => rpm !== 0);
    // Repeat motion within the firmware watchdog window; send release immediately.
    if ((moving && now - gamepadLastSend >= DRIVE_COMMAND_INTERVAL_MS) || (!moving && gamepadWasMoving)) {
        gamepadLastSend = now;
        sendDriveCommand();
    }
    gamepadWasMoving = moving;
}
requestAnimationFrame(pollGamepad);
for (const field of ['leftRequestedRPM', 'leftObservedRPM', 'rightRequestedRPM', 'rightObservedRPM']) {
    updateMotorGauge(field, field.includes('Requested') ? 0 : null);
}
