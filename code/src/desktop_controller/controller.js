// Browser controls and robot telemetry. HTML IDs are defined in index.html.
const ROBOT_ADDRESS = "http://192.168.1.131:8080";
// Keep state IDs aligned with robot.h and timing aligned with the motor watchdog.
const STATE_MANUAL_CONTROL = 0;
const DRIVE_COMMAND_INTERVAL_MS = 150;
const REQUEST_TIMEOUT_MS = 5000;

function element(id)
{
    return document.getElementById(id);
}

// Only show input options for the selected manual behavior. This sends no command.
function updateManualControlOptions()
{
    const requestedState = Number(element('requested_state').value);
    element('manual_control_options').hidden = requestedState !== STATE_MANUAL_CONTROL;
}

// Controller input is opt-in and starts in a read-only demo.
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
function updateDrivePreview()
{
    element('speed_value').textContent = `${element('drive_speed').value} RPM`;
    const [left, right] = driveRPM();
    element('drive_preview').textContent = `Left ${left.toFixed(1)} RPM · Right ${right.toFixed(1)} RPM`;
    document.querySelectorAll('[data-direction]').forEach(button => {
        button.setAttribute('aria-pressed', String(button.dataset.direction === driveDirection));
    });
}
element('drive_speed').addEventListener('input', updateDrivePreview);
let holdTimer = null;
let heldButton = null;
let heldInput = null;
let pendingCommand = null;
let sendingCommand = false;

// Serialize POSTs and keep only the latest intent: release replaces any
// queued movement with stop, without an accumulating request backlog.
async function sendDriveCommand()
{
    if (controlSource === 'gamepad' && element('gamepad_demo').checked) return;
    const [leftRPM, rightRPM] = driveRPM();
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
            element('connection').textContent = 'Request succeeded';
            element('connection').dataset.status = 'good';
            element('request_error').hidden = true;
        }
    } catch (error) {
        endHold(false);
        stopGamepad(false);
        pendingCommand = null;
        element('request_error').hidden = false;
        element('message').textContent = `Request failed: ${error.message}. Hold again to retry. The robot stops when commands time out.`;
        element('connection').textContent = 'Request failed';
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
    updateDrivePreview();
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
    updateDrivePreview();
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

async function refreshState()
{
    const response = await requestState();
    const state = response.state;
    element('current_idx').textContent = state.current_state_idx;
    element('current_name').textContent = state.current_state_name;
    element('last_idx').textContent = state.last_state_idx;
    element('last_name').textContent = state.last_state_name;
    element('stamina').textContent = response.tophat.stamina ?? '—';
    element('received_packets').textContent = response.tophat.received_packets ?? '—';
    const mobile = response.tophat.is_mobile;
    element('mobility').textContent = mobile ? 'Mobile' : 'Immobilized';
    element('mobility').dataset.status = mobile ? 'good' : 'bad';
    for (const field of ['raw_25hz', 'clamped_25hz', 'raw_662hz', 'clamped_662hz']) {
        element(field).textContent = response.beacon[field] ?? '—';
    }
    for (const field of ['leftRequestedRPM', 'leftEncoderCount', 'leftObservedRPM', 'rightRequestedRPM', 'rightEncoderCount', 'rightObservedRPM']) {
        element(field).textContent = response.motor[field] ?? '—';
    }
    const front = response.vive.vive_front_position_x_y;
    const back = response.vive.vive_back_position_x_y;
    element('front_position').textContent = `(${front[0] ?? '—'}, ${front[1] ?? '—'})`;
    element('back_position').textContent = `(${back[0] ?? '—'}, ${back[1] ?? '—'})`;
    element('heading').textContent = response.vive.heading ?? '—';
    element('last_refresh').textContent = new Date().toLocaleTimeString();
}

// Manual telemetry refresh; drive commands use their own serialized queue.
async function performAction(action)
{
    element('refresh').disabled = true;
    element('send').disabled = true;
    element('request_error').hidden = true;
    element('connection').textContent = 'Requesting';
    element('connection').dataset.status = 'waiting';
    try {
        await action();

        element('connection').textContent = 'Request succeeded';
        element('connection').dataset.status = 'good';
    } catch (error) {
        element('request_error').hidden = false;
        element('message').textContent = `Request failed: ${error.message}. Check Wi-Fi. Any displayed readings are from the last successful refresh.`;
        element('connection').textContent = 'Request failed';
        element('connection').dataset.status = 'bad';
    } finally {
        element('refresh').disabled = false;
        element('send').disabled = false;
    }
}

element('refresh').addEventListener('click', () => performAction(refreshState));
element('state_form').addEventListener('submit', event => {
    event.preventDefault();
    sendDriveCommand();
});


// Stop before changing input source or enabling live output. Require neutral input
// after focus loss, disconnection, request failure, or a mode change.
function stopGamepad(sendStop = true)
{
    const wasMoving = gamepadWasMoving;
    gamepadRPM = [0, 0];
    gamepadWasMoving = false;
    gamepadArmed = false;
    updateDrivePreview();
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
    element('gamepad_panel').hidden = source !== 'gamepad';
    document.querySelector('.drive_pad').hidden = source !== 'screen';
    updateDrivePreview();
}

element('screen_control').addEventListener('click', () => selectControlSource('screen'));
element('xbox_control').addEventListener('click', () => selectControlSource('gamepad'));
// Stop while the previous demo/live setting still applies.
element('gamepad_demo').addEventListener('click', () => {
    const demo = element('gamepad_demo').checked;
    element('gamepad_demo').checked = !demo;
    stopGamepad();
    element('gamepad_demo').checked = demo;
});

function pollGamepad(now)
{
    requestAnimationFrame(pollGamepad);
    if (controlSource !== 'gamepad') return;
    let controllers;
    try {
        if (!navigator.getGamepads) throw new Error('Gamepad API unavailable. Open this page in Safari or Chrome.');
        controllers = Array.from(navigator.getGamepads());
    } catch (error) {
        stopGamepad();
        element('gamepad_status').textContent = error.message;
        return;
    }
    const controller = controllers.find(pad => pad && pad.connected && pad.mapping === 'standard');
    const active = !document.hidden && document.hasFocus()
        && Number(element('requested_state').value) === STATE_MANUAL_CONTROL;
    if (!controller || !active || controller.buttons.length < 8) {
        stopGamepad();
        gamepadIndex = null;
        element('gamepad_status').textContent = !active ? 'Paused — focus this page in manual mode.'
            : controllers.some(Boolean) ? 'Controller detected without a standard mapping. Live output is disabled; use the diagnostic page to inspect raw inputs.'
            : 'No controller exposed by this browser. Press a button; if still undetected, check the macOS connection or try Safari/Chrome. USB device detection alone does not confirm gamepad support.';
        return;
    }
    if (gamepadIndex !== controller.index) {
        stopGamepad();
        gamepadIndex = controller.index;
    }
    const inputs = controller.buttons.map((button, index) => ({index, value: button.value, pressed: button.pressed}));
    const pressed = inputs.filter(button => button.pressed || button.value > 0.01);
    const raw = pressed.map(button => `button ${button.index}: ${button.value.toFixed(3)}`).join(' · ');
    element('gamepad_inputs').textContent = raw || 'All buttons released.';
    if (raw) element('gamepad_last_input').textContent = `Last input: ${raw}`;
    const neutral = [4, 5, 6, 7].every(index => !inputs[index].pressed && inputs[index].value <= 0.01);
    if (!gamepadArmed && neutral) gamepadArmed = true;
    element('gamepad_status').textContent = `${controller.id} · ${controller.mapping} · `
        + (gamepadArmed ? (element('gamepad_demo').checked ? 'Demo only' : 'Live output') : 'Release triggers and bumpers to start.');
    gamepadRPM = gamepadArmed ? mapGamepadRPM(controller.buttons, Number(element('drive_speed').value)) : [0, 0];
    updateDrivePreview();
    const moving = gamepadRPM.some(rpm => rpm !== 0);
    // Repeat motion within the firmware watchdog window; send release immediately.
    if ((moving && now - gamepadLastSend >= DRIVE_COMMAND_INTERVAL_MS) || (!moving && gamepadWasMoving)) {
        gamepadLastSend = now;
        sendDriveCommand();
    }
    gamepadWasMoving = moving;
}
requestAnimationFrame(pollGamepad);
