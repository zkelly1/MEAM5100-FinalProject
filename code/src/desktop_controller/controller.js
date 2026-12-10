// Browser controls and robot telemetry. HTML IDs are defined in index.html.
const SIMULATOR_MODE = new URLSearchParams(window.location.search).get('sim') === '1'
    && ['127.0.0.1', 'localhost'].includes(window.location.hostname);
const ROBOT_ADDRESS = SIMULATOR_MODE ? window.location.origin : "http://192.168.1.131:8080";
// Keep state IDs aligned with robot.h and timing aligned with the motor watchdog.
// The simulated scoop uses December 2 tucked CAD pose at command 0.
const SCOOP_TUCKED_PITCH = 182;
const STATE_MANUAL_CONTROL = 0;
const STATE_AUTONOMOUS_NAVIGATE = 1;
const STATE_AUTONOMOUS_GOAL = 3;
const STATE_AUTONOMOUS_GO_TO_POINT = 8;
const STATE_AUTONOMOUS_GO_TO_POINT_AVOID = 9;
const STATE_AUTONOMOUS_CUBE_RUN = 10;
// These states take the same raw Vive {x, y} goal from the navigation inputs.
const usesViveGoal = state => state === STATE_AUTONOMOUS_NAVIGATE
    || state === STATE_AUTONOMOUS_GO_TO_POINT || state === STATE_AUTONOMOUS_GO_TO_POINT_AVOID;
let selectedFieldGoal = null;
// Keep these raw-coordinate bounds aligned with vive_detection.h.
const VIVE_MIN_COORD = 1000;
const VIVE_MAX_COORD = 8000;
const DRIVE_COMMAND_INTERVAL_MS = 50;
const REQUEST_TIMEOUT_MS = 5000;
const GAMEPAD_MAX_RPM = 50;
const AUTO_REFRESH_INTERVAL_MS = SIMULATOR_MODE ? 100 : 250;
let demoOnly = false;
let requestGeneration = 0;
const activeRequests = new Set();
const ARMS_DEFAULT_ANGLE = 43;
const SCOOP_DEFAULT_ANGLE = 0;
// Only send a servo command after the user operates that control.
// Otherwise, the device holds its existing position, including on state changes.
let manualSwingEnabled = false;
let manualScoopEnabled = false;
let requestedArmsAngle = ARMS_DEFAULT_ANGLE;
let lastSentArmsAngle = ARMS_DEFAULT_ANGLE;
let requestedScoopAngle = SCOOP_DEFAULT_ANGLE;
let lastSentScoopAngle = SCOOP_DEFAULT_ANGLE;
let scoopPointer = null;
let scoopSendTimer = null;
let servoPointer = null;
let servoSendTimer = null;

function element(id)
{
    return document.getElementById(id);
}

// Record dispatched commands, excluding queued intentions and telemetry.
let inputRecording = null;
let unsavedRecording = null;
let recordingBusy = false;

function recordDispatchedInput(command)
{
    const recording = inputRecording;
    if (!recording || command.state.requested_state_idx !== STATE_MANUAL_CONTROL) return null;
    const elapsed = performance.now() - recording.startClock;
    const previous = recording.data.commands.at(-1);
    if (previous) previous.duration_ms = elapsed - previous.elapsed_ms;
    const entry = {
        timestamp: new Date().toISOString(), elapsed_ms: elapsed, duration_ms: null,
        source: controlSource, command: JSON.parse(JSON.stringify(command)), outcome: 'pending'
    };
    recording.data.commands.push(entry);
    element('record_input_status').textContent = `Recording: ${recording.data.commands.length} commands. Uncheck to save.`;
    return entry;
}

async function saveInputRecording()
{
    if (!unsavedRecording || recordingBusy) return;
    recordingBusy = true;
    element('record_input').disabled = true;
    const recording = unsavedRecording;
    try {
        await Promise.allSettled(recording.pending);
        const contents = JSON.stringify(recording.data, null, 2);
        if (recording.handle) {
            const stream = await recording.handle.createWritable();
            await stream.write(contents);
            await stream.close();
        } else {
            const url = URL.createObjectURL(new Blob([contents], { type: 'application/json' }));
            const link = document.createElement('a');
            link.href = url;
            link.download = recording.filename;
            link.click();
            setTimeout(() => URL.revokeObjectURL(url), 60000);
        }
        unsavedRecording = null;
        element('record_input_status').textContent = recording.handle
            ? `Saved ${recording.data.commands.length} commands to ${recording.filename}.`
            : `Downloaded ${recording.filename} (${recording.data.commands.length} commands).`;
    } catch (error) {
        element('record_input_status').textContent = `Save failed: ${error.message}. Recording retained; retry saving.`;
    } finally {
        recordingBusy = false;
        element('save_input_recording').hidden = !unsavedRecording;
        element('record_input').disabled = demoOnly || !!unsavedRecording;
    }
}

function finishInputRecording(reason)
{
    const recording = inputRecording;
    if (!recording) return;
    inputRecording = null;
    const elapsed = performance.now() - recording.startClock;
    const last = recording.data.commands.at(-1);
    if (last) last.duration_ms = elapsed - last.elapsed_ms;
    Object.assign(recording.data, { ended_at: new Date().toISOString(), duration_ms: elapsed, end_reason: reason });
    unsavedRecording = recording;
    element('record_input').checked = false;
    void saveInputRecording();
}

async function toggleInputRecording()
{
    if (!element('record_input').checked) {
        finishInputRecording('unchecked');
        return;
    }
    if (recordingBusy || unsavedRecording || demoOnly) {
        element('record_input').checked = false;
        return;
    }
    recordingBusy = true;
    element('record_input').disabled = true;
    try {
        let filename = `manual-input-${new Date().toISOString().replace(/[:.]/g, '-')}.json`;
        let handle = null;
        if (window.showSaveFilePicker) {
            handle = await window.showSaveFilePicker({ suggestedName: filename,
                types: [{ description: 'Input recording (JSON)', accept: { 'application/json': ['.json'] } }] });
            filename = handle.name;
        } else {
            filename = window.prompt('Save input recording as (downloaded when recording stops):', filename);
            if (!filename?.trim()) { element('record_input').checked = false; return; }
            if (!filename.endsWith('.json')) filename += '.json';
        }
        if (demoOnly || Number(element('requested_state').value) !== STATE_MANUAL_CONTROL) {
            element('record_input').checked = false;
            return;
        }
        inputRecording = { handle, filename, startClock: performance.now(), pending: [], data: {
            version: 1, started_at: new Date().toISOString(), device_url: ROBOT_ADDRESS,
            timing: 'Milliseconds on the browser monotonic clock. Each duration ends at the next dispatched manual command or recording end; not measured actuator motion. Outcomes describe HTTP responses, not device execution.',
            commands: []
        } };
        element('record_input_status').textContent = 'Recording inputs sent to the device. Uncheck to save before closing this page.';
    } catch (error) {
        element('record_input').checked = false;
        element('record_input_status').textContent = error.name === 'AbortError'
            ? 'Recording cancelled.' : `Could not start recording: ${error.message}`;
    } finally {
        recordingBusy = false;
        element('record_input').disabled = demoOnly;
    }
}

element('record_input').addEventListener('change', toggleInputRecording);
element('save_input_recording').addEventListener('click', saveInputRecording);
window.addEventListener('beforeunload', event => {
    if (!inputRecording && !unsavedRecording) return;
    event.preventDefault();
    event.returnValue = '';
});

// Only show input options for the selected manual behavior. This sends no command.
function updateManualControlOptions()
{
    const requestedState = Number(element('requested_state').value);
    const manual = requestedState === STATE_MANUAL_CONTROL;
    const navigating = usesViveGoal(requestedState);
    element('navigation_options').hidden = !navigating;
    // Only Navigate has a method to choose; Go To Point always turns, then drives.
    const goToPoint = requestedState === STATE_AUTONOMOUS_GO_TO_POINT;
    const goToPointAvoid = requestedState === STATE_AUTONOMOUS_GO_TO_POINT_AVOID;
    for (const id of ['navigation_method_label', 'navigation_method', 'navigation_method_hint']) {
        element(id).hidden = goToPoint || goToPointAvoid;
    }
    element('go_to_point_hint').hidden = !goToPoint;
    element('go_to_point_avoid_hint').hidden = !goToPointAvoid;
    element('cube_run_hint').hidden = requestedState !== STATE_AUTONOMOUS_CUBE_RUN;
    const goalMode = requestedState === STATE_AUTONOMOUS_GOAL;
    const manualGoal = goalMode && element('goal_source').value === 'manual';
    const expanded = navigating || goalMode;
    element('goal_options').hidden = !goalMode;
    const mapSlot = element(goalMode ? 'goal_map_slot' : navigating ? 'navigation_map_slot' : 'manual_map_slot');
    const mapCard = element('map_card');
    if (mapCard.parentElement !== mapSlot) mapSlot.appendChild(mapCard);
    element('manual_map_slot').hidden = expanded;
    element('manual_map_slot').parentElement.classList.toggle('navigation_selected', expanded);
    element('controller_dashboard').classList.toggle('navigation_selected', expanded);
    mapCard.dataset.selectable = String(navigating);
    mapCard.dataset.manualGoal = String(manualGoal);
    window.robotMap?.setGoalMode?.(manualGoal);
    if (goalMode) window.robotMap?.setGoal(manualGoal ? selectedFieldGoal?.coordinates : null);
    else updateGoalMarker();
    for (const id of ['goal_x', 'goal_y']) {
        element(id).disabled = !navigating;
        element(id).required = navigating;
        element(id).min = VIVE_MIN_COORD;
        element(id).max = VIVE_MAX_COORD;
    }
    element('manual_control_options').hidden = !manual;
    element('record_input_options').hidden = !manual;
    element('record_input').disabled = demoOnly || recordingBusy || !!unsavedRecording;
    if (!manual) finishInputRecording('left_manual_control');
    element('screen_speed').hidden = !manual || controlSource === 'gamepad';
    element('screen_hint').hidden = !manual || controlSource !== 'screen';
    element('mouse_drive').hidden = !manual || controlSource !== 'screen';
    element('gamepad_panel').hidden = !manual || controlSource !== 'gamepad';
    element('keyboard_panel').hidden = !manual || controlSource !== 'keyboard';
    element('servo_control').hidden = !manual || controlSource !== 'screen';
    element('scoop_control').hidden = !manual || controlSource !== 'screen';
}

// Switching to controller input requires neutral triggers and bumpers first.
let controlSource = 'screen';
let controlSourceSelectedByUser = false;
const keyboardKeys = new Set();
let keyboardTimer = null;
let gamepadRPM = [0, 0];
let gamepadArmed = false;
let gamepadIndex = null;
let gamepadLastSend = 0;
let gamepadWasMoving = false;
let gamepadLastPoll = null;
let gamepadWhiskerAngle = ARMS_DEFAULT_ANGLE;
const gamepadScoopControl = createGamepadScoopControl();

let mouseRPM = [0, 0];
let mouseSpeed = 0;
let keyboardSpeed = GAMEPAD_MAX_RPM;
let joystickPointer = null;
function driveRPM()
{
    if (controlSource === 'gamepad') return gamepadRPM;
    // Target wheel speed from the slider; the PI controller holds it.
    const rpm = keyboardSpeed;
    if (controlSource === 'keyboard') {
        const forward = Number(keyboardKeys.has('KeyW')) - Number(keyboardKeys.has('KeyS'));
        const turn = Number(keyboardKeys.has('KeyD')) - Number(keyboardKeys.has('KeyA'));
        const scale = Math.max(1, Math.abs(forward) + Math.abs(turn));
        return [(forward + turn) * rpm / scale, (forward - turn) * rpm / scale];
    }
    return mouseRPM;
}
function updateDriveControls()
{
    const speed = controlSource === 'screen' ? mouseSpeed : keyboardSpeed;
    element('drive_speed').value = speed;
    element('speed_value').textContent = `${speed.toFixed(1)} RPM`;
}
let holdTimer = null;
let pendingCommand = null;
let sendingCommand = false;

// Coordinates are absent until the user supplies a navigation request.
function readStateArgs(requestedState)
{
    const args = {};
    if (requestedState === STATE_AUTONOMOUS_GOAL) {
        const method = element('goal_method').value;
        if (element('goal_source').value === 'beacon') return { goal: 'auto', method };
        if (!selectedFieldGoal) throw new Error('Select a goal on the map before applying the state.');
        return { goal: selectedFieldGoal.value, method };
    }
    if (!usesViveGoal(requestedState)) return args;
    const values = ['x', 'y'].map(axis => element(`goal_${axis}`).value.trim());
    const coordinates = values.map(Number);
    if (values.some(value => value === '') || coordinates.some(value =>
        !Number.isInteger(value) || value < VIVE_MIN_COORD || value > VIVE_MAX_COORD)) {
        throw new Error(`Navigation goal needs X and Y integers from ${VIVE_MIN_COORD} to ${VIVE_MAX_COORD}.`);
    }
    args.goal = coordinates;
    if (requestedState === STATE_AUTONOMOUS_NAVIGATE) args.method = element('navigation_method').value || 'a*';
    return args;
}

// Serialize POSTs and keep only the latest intent: release replaces any
// queued movement with stop, without an accumulating request backlog.
async function sendDriveCommand()
{
    const requestedState = Number(element('requested_state').value);
    let args;
    try {
        args = readStateArgs(requestedState);
    } catch (error) {
        pendingCommand = null;
        element('request_error').hidden = false;
        element('message').textContent = error.message;
        return;
    }
    const [leftRPM, rightRPM] = driveRPM();
    // Show the local command immediately, including a queued release/stop.
    // These values are not an acknowledgement from the robot.
    updateMotorGauge('leftRequestedRPM', leftRPM);
    updateMotorGauge('rightRequestedRPM', rightRPM);
    if (demoOnly) {
        pendingCommand = null;
        lastSentArmsAngle = requestedArmsAngle;
        lastSentScoopAngle = requestedScoopAngle;
        return;
    }
    pendingCommand = {
        state: { requested_state_idx: requestedState, args },
        motor: { leftRPM, rightRPM },
        arms: {
            swing: requestedState === STATE_MANUAL_CONTROL && manualSwingEnabled ? { angleDegrees: requestedArmsAngle } : {},
            scoop: requestedState === STATE_MANUAL_CONTROL && manualScoopEnabled ? { angleDegrees: requestedScoopAngle } : {}
        },
        metadata: { timestamp: Math.floor(performance.now()) >>> 0 }
    };
    if (sendingCommand) return;
    sendingCommand = true;
    const generation = requestGeneration;
    try {
        while (pendingCommand) {
            const command = pendingCommand;
            pendingCommand = null;
            const entry = recordDispatchedInput(command);
            const request = requestState({
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(command)
            }).then(data => {
                if (entry) entry.outcome = 'acknowledged';
                return data;
            }, error => {
                if (entry) { entry.outcome = 'failed_or_unconfirmed'; entry.error = error.message; }
                throw error;
            }).finally(() => {
                if (entry) entry.response_timestamp = new Date().toISOString();
            });
            if (entry) inputRecording.pending.push(request);
            await request;
            if (generation !== requestGeneration) return;
            if (Number.isFinite(command.arms.swing.angleDegrees)) lastSentArmsAngle = command.arms.swing.angleDegrees;
            if (Number.isFinite(command.arms.scoop.angleDegrees)) lastSentScoopAngle = command.arms.scoop.angleDegrees;
            element('connection').textContent = 'Request Succeeded';
            element('connection').dataset.status = 'good';
            element('request_error').hidden = true;
        }
    } catch (error) {
        if (generation !== requestGeneration) return;
        lastSentArmsAngle = NaN;
        lastSentScoopAngle = NaN;
        endHold(false);
        stopGamepad(false);
        stopKeyboard(false);
        updateMotorGauge('leftRequestedRPM', 0);
        updateMotorGauge('rightRequestedRPM', 0);
        pendingCommand = null;
        element('request_error').hidden = false;
        element('message').textContent = `Request failed: ${error.message}. Hold again to retry. The robot stops when commands time out.`;
        element('connection').textContent = 'Request Failed';
        element('connection').dataset.status = 'bad';
    } finally {
        sendingCommand = false;
        if (pendingCommand && !demoOnly) sendDriveCommand();
    }
}

function endHold(sendStop = true)
{
    const wasHolding = joystickPointer !== null;
    clearInterval(holdTimer);
    holdTimer = null;
    joystickPointer = null;
    mouseRPM = [0, 0];
    mouseSpeed = 0;
    element('drive_handle').setAttribute('cx', 100);
    element('drive_handle').setAttribute('cy', 100);
    updateDriveControls();
    if (sendStop && wasHolding) sendDriveCommand();
}

function moveDriveJoystick(event)
{
    const point = new DOMPoint(event.clientX, event.clientY)
        .matrixTransform(element('drive_joystick').getScreenCTM().inverse());
    const rawX = (point.x - 100) / 75;
    const rawY = (point.y - 100) / 75;
    const length = Math.hypot(rawX, rawY);
    const x = rawX / Math.max(1, length);
    const y = rawY / Math.max(1, length);
    mouseRPM = mapJoystickRPM(x, y, GAMEPAD_MAX_RPM);
    mouseSpeed = Math.max(...mouseRPM.map(Math.abs));
    element('drive_handle').setAttribute('cx', 100 + x * 75);
    element('drive_handle').setAttribute('cy', 100 + y * 75);
    updateDriveControls();
    // Draw immediately; the timer sends the latest input every 50 ms.
    updateMotorGauge('leftRequestedRPM', mouseRPM[0]);
    updateMotorGauge('rightRequestedRPM', mouseRPM[1]);
}

element('drive_joystick').addEventListener('pointerdown', event => {
    if (event.button !== 0 || joystickPointer !== null || controlSource !== 'screen'
        || Number(element('requested_state').value) !== STATE_MANUAL_CONTROL) return;
    event.preventDefault();
    joystickPointer = event.pointerId;
    element('drive_joystick').setPointerCapture(event.pointerId);
    moveDriveJoystick(event);
    sendDriveCommand();
    holdTimer = setInterval(sendDriveCommand, DRIVE_COMMAND_INTERVAL_MS);
});
element('drive_joystick').addEventListener('pointermove', event => {
    if (event.pointerId === joystickPointer) moveDriveJoystick(event);
});
for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    element('drive_joystick').addEventListener(type, event => {
        if (event.pointerId === joystickPointer) endHold();
    });
}
element('drive_joystick').addEventListener('contextmenu', event => event.preventDefault());
window.addEventListener('blur', stopAllInputs);
window.addEventListener('pagehide', stopAllInputs);
document.addEventListener('visibilitychange', () => {
    if (document.hidden) stopAllInputs();
});
element('requested_state').addEventListener('change', () => {
    manualSwingEnabled = false;
    manualScoopEnabled = false;
    stopAllInputs();
    updateManualControlOptions();
});
updateManualControlOptions();

// GET and POST use the same endpoint; the HTTP method selects the handler.
async function requestState(options = {})
{
    // Keep the network boundary closed in demo mode, including direct refreshes.
    if (demoOnly) throw new Error('Demo Only is enabled');
    const generation = requestGeneration;
    const controller = new AbortController();
    activeRequests.add(controller);
    try {
        const response = await fetch(`${ROBOT_ADDRESS}/state`, {
            ...options,
            cache: 'no-store',
            signal: AbortSignal.any([controller.signal, AbortSignal.timeout(REQUEST_TIMEOUT_MS)])
        });
        const data = await response.json();
        // Ignore responses from before a mode change, even if they finished parsing.
        if (generation !== requestGeneration) throw new Error('Input mode changed');
        if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
        return data;
    } finally {
        activeRequests.delete(controller);
    }
}

function updateMotorGauge(field, value)
{
    const gauge = element(`${field}_gauge`);
    const valid = typeof value === 'number' && Number.isFinite(value);
    const rpm = valid ? value : 0;
    const position = 50 - Math.max(-GAMEPAD_MAX_RPM, Math.min(GAMEPAD_MAX_RPM, rpm)) / GAMEPAD_MAX_RPM * 50;
    gauge.style.setProperty('--position', `${position}%`);
    gauge.style.setProperty('--fill-top', `${Math.min(position, 50)}%`);
    gauge.style.setProperty('--fill-height', `${Math.abs(position - 50)}%`);
    gauge.dataset.empty = String(!valid);
    gauge.setAttribute('role', valid ? 'meter' : 'group');
    element(field).textContent = valid ? rpm.toFixed(1) : '—';
    if (valid) gauge.setAttribute('aria-valuenow', Math.max(-GAMEPAD_MAX_RPM, Math.min(GAMEPAD_MAX_RPM, rpm)));
    else gauge.removeAttribute('aria-valuenow');
    gauge.setAttribute('aria-valuetext', valid ? `${rpm.toFixed(1)} RPM` : 'No Reading');
}

// Both arms share a pivot. The wider observed arm remains visible underneath.
function drawArms(id, angle)
{
    const radians = angle * Math.PI / 180;
    const onRobot = id !== 'control_arm';
    // CAD plan: screen right = robot -y; screen down = robot -x.
    const x = onRobot ? 44 + 75 * Math.sin(radians) : 100 + 80 * Math.cos(radians);
    // The former 180-degree endpoint is now 0 (tucked).
    const y = onRobot ? 48.8407 + 75 * Math.cos(radians) : 100 - 80 * Math.sin(radians);
    element(id).setAttribute('x2', x);
    element(id).setAttribute('y2', y);
    return { x, y };
}
function setRequestedArmsAngle(angle, explicitCommand = true)
{
    if (explicitCommand) manualSwingEnabled = true;
    requestedArmsAngle = Math.round(Math.max(0, Math.min(180, angle)));
    drawArms('requested_arm', requestedArmsAngle);
    const point = drawArms('control_arm', requestedArmsAngle);
    element('servo_handle').setAttribute('cx', point.x);
    element('servo_handle').setAttribute('cy', point.y);
    element('requested_angle').textContent = `${requestedArmsAngle}°`;
    element('servo_control_value').textContent = `${requestedArmsAngle}°`;
    element('servo_dial').setAttribute('aria-valuenow', requestedArmsAngle);
    element('servo_dial').setAttribute('aria-valuetext', `${requestedArmsAngle} degrees from tucked`);
}
function updateObservedArms(angle)
{
    const valid = typeof angle === 'number' && Number.isFinite(angle) && angle >= 0 && angle <= 180;
    drawArms('observed_arm', valid ? angle : ARMS_DEFAULT_ANGLE);
    element('observed_angle').textContent = valid ? `${angle.toFixed(0)}°` : '—';
    element('observed_arm').style.opacity = valid ? '1' : '0';
}
function rotateArmsFromPointer(event)
{
    const dial = element('servo_dial');
    const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(dial.getScreenCTM().inverse());
    const x = point.x - 100;
    const y = Math.min(0, point.y - 100);
    if (Math.hypot(x, y) < 8) return;
    setRequestedArmsAngle(Math.atan2(Math.max(0, -y), x) * 180 / Math.PI);
}
function endServoDrag()
{
    const wasDragging = servoPointer !== null;
    servoPointer = null;
    clearInterval(servoSendTimer);
    servoSendTimer = null;
    if (wasDragging) sendDriveCommand();
}
element('servo_dial').addEventListener('pointerdown', event => {
    if (event.button !== 0 || servoPointer !== null || controlSource !== 'screen') return;
    event.preventDefault();
    servoPointer = event.pointerId;
    element('servo_dial').focus();
    element('servo_dial').setPointerCapture(event.pointerId);
    rotateArmsFromPointer(event);
    sendDriveCommand();
    servoSendTimer = setInterval(() => {
        if (requestedArmsAngle !== lastSentArmsAngle) sendDriveCommand();
    }, DRIVE_COMMAND_INTERVAL_MS);
});
element('servo_dial').addEventListener('pointermove', event => {
    if (event.pointerId === servoPointer) rotateArmsFromPointer(event);
});
for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    element('servo_dial').addEventListener(type, event => {
        if (event.pointerId === servoPointer) endServoDrag();
    });
}
element('servo_dial').addEventListener('keydown', event => {
    const change = { ArrowLeft: -1, ArrowDown: -1, ArrowRight: 1, ArrowUp: 1 }[event.key];
    if (change === undefined && !['Home', 'End'].includes(event.key)) return;
    event.preventDefault();
    setRequestedArmsAngle(event.key === 'Home' ? 0 : event.key === 'End' ? 180
        : requestedArmsAngle + change * (event.shiftKey ? 10 : 1));
    sendDriveCommand();
});
// At full extension the linkage points forward, about 8° above horizontal.
function scoopPitch(angle) {
    return SIMULATOR_MODE ? 151.298319 - angle : SCOOP_TUCKED_PITCH - angle;
}

// A rigid linkage and curved bucket rotate together around the scoop pivot.
function drawScoop(id, angle)
{
    // The scoop pitches about the front transverse shaft; it does not sweep sideways.
    element(id).setAttribute('transform', id === 'control_scoop'
        ? `rotate(${SCOOP_TUCKED_PITCH - angle} 30 100)`
        : `scale(1 ${Math.cos(scoopPitch(angle) * Math.PI / 180)})`);
    const radians = (SCOOP_TUCKED_PITCH - angle) * Math.PI / 180;
    return { x: 30 + 70 * Math.cos(radians), y: 100 + 70 * Math.sin(radians) };
}

function setRequestedScoopAngle(angle, explicitCommand = true)
{
    if (explicitCommand) manualScoopEnabled = true;
    requestedScoopAngle = Math.round(Math.max(0, Math.min(SCOOP_MAX_DEGREES, angle)));
    drawScoop('requested_scoop', requestedScoopAngle);
    element('requested_scoop_side').setAttribute('transform', `rotate(${scoopPitch(requestedScoopAngle)})`);
    element('requested_scoop_side_angle').textContent = `${requestedScoopAngle}°`;
    const point = drawScoop('control_scoop', requestedScoopAngle);
    element('scoop_handle').setAttribute('cx', point.x);
    element('scoop_handle').setAttribute('cy', point.y);
    element('requested_scoop_angle').textContent = `${requestedScoopAngle}°`;
    element('scoop_control_value').textContent = `${requestedScoopAngle}°`;
    element('scoop_dial').setAttribute('aria-valuenow', requestedScoopAngle);
    element('scoop_dial').setAttribute('aria-valuetext', `${requestedScoopAngle} Degrees`);
}

function updateObservedScoop(angle)
{
    const valid = typeof angle === 'number' && Number.isFinite(angle) && angle >= 0 && angle <= SCOOP_MAX_DEGREES;
    drawScoop('observed_scoop', valid ? angle : SCOOP_DEFAULT_ANGLE);
    element('observed_scoop').style.opacity = valid ? '1' : '0';
    element('observed_scoop_side').setAttribute('transform', `rotate(${scoopPitch(valid ? angle : SCOOP_DEFAULT_ANGLE)})`);
    element('observed_scoop_side').style.opacity = valid ? '1' : '0';
    element('observed_scoop_side_angle').textContent = valid ? `${angle.toFixed(0)}°` : '—';
    element('observed_scoop_angle').textContent = valid ? `${angle.toFixed(0)}°` : '—';
}

function rotateScoopFromPointer(event)
{
    const dial = element('scoop_dial');
    const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(dial.getScreenCTM().inverse());
    const x = point.x - 30;
    const y = point.y - 100;
    if (Math.hypot(x, y) < 8) return;
    const pitch = Math.atan2(y, x) * 180 / Math.PI;
    const raw = SCOOP_TUCKED_PITCH - pitch;
    const angle = (raw + 360) % 360;
    setRequestedScoopAngle(angle > (360 + SCOOP_MAX_DEGREES) / 2 ? 0 : angle);
}

function endScoopDrag()
{
    const wasDragging = scoopPointer !== null;
    scoopPointer = null;
    clearInterval(scoopSendTimer);
    scoopSendTimer = null;
    if (wasDragging) sendDriveCommand();
}

element('scoop_dial').addEventListener('pointerdown', event => {
    if (event.button !== 0 || scoopPointer !== null || controlSource !== 'screen'
        || Number(element('requested_state').value) !== STATE_MANUAL_CONTROL) return;
    event.preventDefault();
    scoopPointer = event.pointerId;
    element('scoop_dial').focus();
    element('scoop_dial').setPointerCapture(event.pointerId);
    rotateScoopFromPointer(event);
    sendDriveCommand();
    scoopSendTimer = setInterval(() => {
        if (requestedScoopAngle !== lastSentScoopAngle) sendDriveCommand();
    }, DRIVE_COMMAND_INTERVAL_MS);
});
element('scoop_dial').addEventListener('pointermove', event => {
    if (event.pointerId === scoopPointer) rotateScoopFromPointer(event);
});
for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    element('scoop_dial').addEventListener(type, event => {
        if (event.pointerId === scoopPointer) endScoopDrag();
    });
}
element('scoop_dial').addEventListener('keydown', event => {
    if (controlSource !== 'screen' || Number(element('requested_state').value) !== STATE_MANUAL_CONTROL) return;
    const change = { ArrowLeft: -1, ArrowDown: -1, ArrowRight: 1, ArrowUp: 1 }[event.key];
    if (change === undefined && !['Home', 'End'].includes(event.key)) return;
    event.preventDefault();
    setRequestedScoopAngle(event.key === 'Home' ? 0 : event.key === 'End' ? SCOOP_MAX_DEGREES
        : requestedScoopAngle + change * (event.shiftKey ? 10 : 1));
    sendDriveCommand();
});

function formatStateName(name)
{
    if (!name) return '—';
    return String(name).replace(/^STATE_/, '').replaceAll('_', ' ').toLowerCase()
        .replace(/\b[a-z]/g, letter => letter.toUpperCase())
        .replace(/\bTo\b/g, 'to');
}

// Show the robot's reported status, independently of the selected form state.
function updateRobotStatus(status)
{
    element('robot_status').textContent = typeof status === 'string' ? status : 'Awaiting Data';
}

// Editing the goal updates the marker only; Apply State sends the command.
function updateGoalMarker()
{
    try {
        const args = readStateArgs(STATE_AUTONOMOUS_NAVIGATE);
        window.robotMap?.setGoal(args.goal);
    } catch (error) {
        window.robotMap?.setGoal(null);
        const anyInput = element('goal_x').value !== '' || element('goal_y').value !== '';
        if (anyInput) element('map_goal_status').textContent = error.message;
    }
}

for (const id of ['goal_x', 'goal_y']) {
    element(id).addEventListener('input', updateGoalMarker);
}
element('goal_source').addEventListener('change', updateManualControlOptions);
element('field_map').addEventListener('field-goal-selected', event => {
    selectedFieldGoal = event.detail;
    updateManualControlOptions();
});
element('field_map').addEventListener('goal-selected', event => {
    if (!usesViveGoal(Number(element('requested_state').value))) return;
    const [x, y] = event.detail;
    if (![x, y].every(value => Number.isInteger(value) && value >= VIVE_MIN_COORD && value <= VIVE_MAX_COORD)) {
        element('map_goal_status').textContent = 'That map location is outside the configured Vive bounds.';
        return;
    }
    element('goal_x').value = String(x);
    element('goal_y').value = String(y);
    updateGoalMarker();
});
updateGoalMarker();

// Show each distance independently; a missing reading is not a distance of zero.
function updateDistanceReadings(distance)
{
    for (const readout of document.querySelectorAll('[data-distance]')) {
        const value = distance?.[readout.dataset.distance];
        const valid = typeof value === 'number' && Number.isFinite(value) && value >= 0;
        readout.textContent = valid ? Math.round(value) : '—';
        readout.closest('[data-valid]').dataset.valid = String(valid);
    }
}

// Slow schematic motion keeps both supported frequencies readable on a display.
// Two separate traces preserve both detections if both channels match.
function updateBeaconDisplay(beacon)
{
    const frequencies = [25, 662].filter(hz => beacon?.[`clamped_${hz}hz`] === hz);
    const detected = frequencies.length > 0;
    const label = detected ? `${frequencies.join(' Hz + ')} Hz detected` : 'No supported frequency detected';
    element('beacon_signal').dataset.detected = String(detected);
    element('beacon_frequency').textContent = label;
    element('beacon_wave_title').textContent = label;
    const wave = (hz, center, amplitude) => {
        const cycles = hz === 25 ? 3 : 12;
        const points = [];
        for (let x = 0; x <= 640; x++) {
            const y = center - amplitude * Math.sin(x / 320 * cycles * 2 * Math.PI);
            points.push(`${x === 0 ? 'M' : 'L'}${x} ${y.toFixed(2)}`);
        }
        return points.join(' ');
    };
    const dual = frequencies.length === 2;
    element('beacon_wave').setAttribute('d', detected
        ? wave(frequencies[0], dual ? 17 : 32, dual ? 11 : 22) : 'M0 32 H640');
    element('beacon_wave_secondary').setAttribute('d', dual ? wave(frequencies[1], 47, 11) : '');
}

function updateObservedTelemetry(response, simulated = SIMULATOR_MODE)
{
    const servo = name => simulated ? response.simulation?.servo_angle_degrees?.[name]
        : response.arms?.[name]?.requestedAngleDegrees;
    updateObservedArms(servo('swing'));
    updateObservedScoop(servo('scoop'));
    for (const side of ['left', 'right']) {
        updateMotorGauge(`${side}ObservedRPM`, simulated ? response.simulation?.motor_rpm?.[side]
            : response.motor?.[`${side}ObservedRPM`]);
    }
}

async function refreshState()
{
    const response = await requestState();
    window.robotMap?.update(response);
    updateObservedTelemetry(response);
    // Seed untouched controls from the device, not the browser's startup defaults.
    const swing = response.arms?.swing?.requestedAngleDegrees;
    const scoop = response.arms?.scoop?.requestedAngleDegrees;
    if (!manualSwingEnabled && Number.isFinite(swing)) {
        setRequestedArmsAngle(swing, false);
        gamepadWhiskerAngle = swing;
        lastSentArmsAngle = swing;
    }
    if (!manualScoopEnabled && Number.isFinite(scoop)) {
        setRequestedScoopAngle(scoop, false);
        lastSentScoopAngle = scoop;
    }
    updateDistanceReadings(response.distance);
    const state = response.state;
    element('current_idx').textContent = state.current_state_idx;
    element('current_name').textContent = formatStateName(state.current_state_name);
    element('previous_idx').textContent = state.previous_state_idx;
    element('previous_name').textContent = formatStateName(state.previous_state_name);
    updateRobotStatus(response.state.status);
    element('stamina').textContent = response.tophat.stamina ?? '—';
    element('received_packets').textContent = response.tophat.received_packets ?? '—';
    const mobile = response.tophat.is_mobile;
    element('mobility').textContent = mobile == null ? 'Unknown Mobility' : mobile ? 'Mobile' : 'Immobilized';
    element('mobility').dataset.status = mobile == null ? '' : mobile ? 'good' : 'bad';
    updateBeaconDisplay(response.beacon);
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
    if (demoOnly || refreshingTelemetry || (automatic && document.hidden)) return;
    const generation = requestGeneration;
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
        if (generation !== requestGeneration) return;
        element('request_error').hidden = false;
        element('message').textContent = `Request failed: ${error.message}. Check Wi-Fi. Any displayed readings are from the last successful refresh.`;
        element('connection').textContent = 'Request Failed';
        element('connection').dataset.status = 'bad';
    } finally {
        refreshingTelemetry = false;
        element('refresh').disabled = demoOnly;
    }
}

function toggleAutoRefresh()
{
    if (demoOnly) return;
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

function toggleDemoOnly()
{
    window.robotMap?.reset();
    finishInputRecording('demo_mode_changed');
    const enabled = !demoOnly;
    manualSwingEnabled = false;
    manualScoopEnabled = false;
    // Stop local holds while networking is blocked in either direction.
    demoOnly = true;
    ++requestGeneration;
    pendingCommand = null;
    for (const controller of activeRequests) controller.abort();
    clearInterval(autoRefreshTimer);
    autoRefreshTimer = null;
    stopAllInputs();
    setRequestedArmsAngle(ARMS_DEFAULT_ANGLE, false);
    setRequestedScoopAngle(SCOOP_DEFAULT_ANGLE, false);
    lastSentScoopAngle = SCOOP_DEFAULT_ANGLE;
    lastSentArmsAngle = ARMS_DEFAULT_ANGLE;
    for (const field of ['leftRequestedRPM', 'rightRequestedRPM']) updateMotorGauge(field, 0);
    for (const field of ['leftObservedRPM', 'rightObservedRPM']) updateMotorGauge(field, null);
    updateObservedArms(enabled ? ARMS_DEFAULT_ANGLE : null);
    updateObservedScoop(enabled ? SCOOP_DEFAULT_ANGLE : null);
    for (const field of ['current_idx', 'current_name', 'previous_idx', 'previous_name', 'stamina',
        'received_packets',
        'heading', 'last_refresh']) element(field).textContent = '—';
    updateRobotStatus(null);
    updateBeaconDisplay(null);
    element('front_position').textContent = '(—, —)';
    element('back_position').textContent = '(—, —)';
    element('mobility').textContent = 'Unknown Mobility';
    element('mobility').dataset.status = '';
    demoOnly = enabled;
    updateDistanceReadings(enabled ? { front_top: 600, front_bottom: 450, front_right: 280, left: 320, cube_bay: 85 } : null);
    updateManualControlOptions();
    element('demo_only').setAttribute('aria-pressed', String(enabled));
    element('demo_only').textContent = `Demo Only: ${enabled ? 'On' : 'Off'}`;
    element('refresh').disabled = enabled || refreshingTelemetry;
    element('auto_refresh').disabled = enabled;
    element('auto_refresh').setAttribute('aria-pressed', 'false');
    element('auto_refresh').textContent = 'Auto Refresh: Off';
    element('connection').textContent = enabled ? 'Demo Only' : 'Awaiting Data';
    element('connection').dataset.status = '';
    element('request_error').hidden = true;
}

// Demo planning uses the selected goal but never sends a command to the robot.
function previewNavigation()
{
    try {
        const { goal } = readStateArgs(STATE_AUTONOMOUS_NAVIGATE);
        const result = window.planDemoPath(goal);
        const navigator = { mode_idx: 2, mode_name: 'FollowingPath', path: result.path };
        window.robotMap.update({
            preview: true,
            navigator,
            vive: {
                vive_front_position_x_y: [result.start[0] + 200, result.start[1]],
                vive_back_position_x_y: [result.start[0] - 200, result.start[1]],
                heading: 0
            },
            arms: { swing: { requestedAngleDegrees: 90 }, scoop: {} }
        });
        updateRobotStatus(navigator.mode_name);
        element('request_error').hidden = true;
    } catch (error) {
        element('request_error').hidden = false;
        element('message').textContent = error.message;
    }
}

element('demo_only').addEventListener('click', toggleDemoOnly);
element('refresh').addEventListener('click', () => refreshTelemetry());
element('auto_refresh').addEventListener('click', toggleAutoRefresh);
element('state_form').addEventListener('submit', event => {
    event.preventDefault();
    if (demoOnly && Number(element('requested_state').value) === STATE_AUTONOMOUS_NAVIGATE) {
        previewNavigation();
        return;
    }
    // Keep the status updating while these states drive themselves.
    const applied = Number(element('requested_state').value);
    if ((usesViveGoal(applied) || applied === STATE_AUTONOMOUS_CUBE_RUN) && autoRefreshTimer === null) toggleAutoRefresh();
    sendDriveCommand();
});


// Stop before changing input source. Require neutral input
// after focus loss, disconnection, request failure, or a mode change.
function stopGamepad(sendStop = true)
{
    gamepadScoopControl.reset();
    const wasMoving = gamepadWasMoving;
    gamepadRPM = [0, 0];
    gamepadWasMoving = false;
    gamepadArmed = false;
    gamepadWhiskerAngle = requestedArmsAngle;
    updateDriveControls();
    if (sendStop && wasMoving) sendDriveCommand();
}

function stopAllInputs()
{
    endHold();
    stopGamepad();
    stopKeyboard();
    endServoDrag();
    endScoopDrag();
}

function selectControlSource(source, selectedByUser = true)
{
    if (selectedByUser) controlSourceSelectedByUser = true;
    stopAllInputs();
    controlSource = source;
    element('screen_control').setAttribute('aria-pressed', String(source === 'screen'));
    element('xbox_control').setAttribute('aria-pressed', String(source === 'gamepad'));
    element('keyboard_control').setAttribute('aria-pressed', String(source === 'keyboard'));
    updateManualControlOptions();
    updateDriveControls();
}

element('screen_control').addEventListener('click', () => selectControlSource('screen'));
element('xbox_control').addEventListener('click', () => selectControlSource('gamepad'));
element('keyboard_control').addEventListener('click', () => selectControlSource('keyboard'));

const KEYBOARD_CODES = ['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ShiftLeft', 'ControlLeft',
    'ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'KeyQ', 'KeyE'];

function keyboardCode(event)
{
    if (KEYBOARD_CODES.includes(event.code)) return event.code;
    return { w: 'KeyW', a: 'KeyA', s: 'KeyS', d: 'KeyD', q: 'KeyQ', e: 'KeyE' }[event.key?.toLowerCase()] || event.code;
}

// Temporary bounded trace for diagnosing physical keyboard input in demo mode.
const keyboardTrace = [];
function traceKeyboardEvent(event)
{
    if (!demoOnly || controlSource !== 'keyboard') return;
    keyboardTrace.push({key: event.key, code: event.code, type: event.type,
        repeat: event.repeat, focused: document.hasFocus(), hidden: document.hidden,
        target: event.target?.id, state: element('requested_state').value});
    if (keyboardTrace.length > 80) keyboardTrace.shift();
    element('keyboard_panel').dataset.inputTrace = JSON.stringify(keyboardTrace);
}

function showKeyboardKeys()
{
    const indicators = {
        w: 'KeyW', a: 'KeyA', s: 'KeyS', d: 'KeyD',
        shift: 'ShiftLeft', ctrl: 'ControlLeft',
        left: 'ArrowLeft', right: 'ArrowRight', up: 'ArrowUp', down: 'ArrowDown',
        q: 'KeyQ', e: 'KeyE'
    };
    for (const [key, code] of Object.entries(indicators)) {
        element(`key_${key}`).dataset.pressed = String(keyboardKeys.has(code));
    }
}

function stopKeyboard(sendStop = true)
{
    const wasActive = keyboardKeys.size > 0;
    keyboardKeys.clear();
    showKeyboardKeys();
    clearInterval(keyboardTimer);
    keyboardTimer = null;
    if (sendStop && wasActive && controlSource === 'keyboard') sendDriveCommand();
}

function updateKeyboardInput()
{
    const throttle = Number(keyboardKeys.has('ShiftLeft')) - Number(keyboardKeys.has('ControlLeft'));
    // Preserve the original 1 RPM and 3 degree steps per 150 ms.
    const intervalScale = DRIVE_COMMAND_INTERVAL_MS / 150;
    keyboardSpeed = Math.max(0, Math.min(GAMEPAD_MAX_RPM, keyboardSpeed + throttle * intervalScale));
    const angle = Number(keyboardKeys.has('ArrowRight')) + Number(keyboardKeys.has('ArrowUp'))
        - Number(keyboardKeys.has('ArrowLeft')) - Number(keyboardKeys.has('ArrowDown'));
    const scoop = Number(keyboardKeys.has('KeyE')) - Number(keyboardKeys.has('KeyQ'));
    if (scoop) setRequestedScoopAngle(requestedScoopAngle + scoop * 3 * intervalScale);
    if (angle) setRequestedArmsAngle(requestedArmsAngle + Math.sign(angle) * 3 * intervalScale);
    updateDriveControls();
    sendDriveCommand();
}

function keyboardDown(event)
{
    const code = keyboardCode(event);
    traceKeyboardEvent(event);
    if (controlSource !== 'keyboard' || document.hidden || !document.hasFocus()
        || Number(element('requested_state').value) !== STATE_MANUAL_CONTROL
        || !KEYBOARD_CODES.includes(code)) return;
    // Let text fields and the state selector keep their usual keyboard behavior.
    if (event.target?.closest('input, select, textarea, [contenteditable="true"]')
        && event.target.id !== 'drive_speed') return;
    event.preventDefault();
    event.stopPropagation?.();
    if (event.repeat || keyboardKeys.has(code)) return;
    keyboardKeys.add(code);
    showKeyboardKeys();
    updateKeyboardInput();
    if (keyboardTimer === null) keyboardTimer = setInterval(updateKeyboardInput, DRIVE_COMMAND_INTERVAL_MS);
}

function keyboardUp(event)
{
    traceKeyboardEvent(event);
    const code = keyboardCode(event);
    if (!keyboardKeys.has(code)) return;
    event.preventDefault();
    event.stopPropagation?.();
    keyboardKeys.delete(code);
    showKeyboardKeys();
    if (!keyboardKeys.size) {
        clearInterval(keyboardTimer);
        keyboardTimer = null;
    }
    // Send releases immediately rather than waiting for the next interval.
    sendDriveCommand();
}

window.addEventListener('keydown', keyboardDown, true);
window.addEventListener('keyup', keyboardUp, true);
// Show why an input source is waiting instead of silently ignoring controls.
function updateInputStatus(controllers = [], error = '')
{
    const status = element('input_status');
    status.hidden = controlSource === 'screen'
        || Number(element('requested_state').value) !== STATE_MANUAL_CONTROL;
    if (status.hidden) return;
    let message;
    if (document.hidden || !document.hasFocus()) {
        message = 'Controls paused: click this website to focus it. Keep this window focused while driving.';
    } else if (controlSource === 'keyboard') {
        const editing = document.activeElement?.closest('input, select, textarea, [contenteditable="true"]');
        message = editing ? 'Click Keyboard Controls again to leave the text field, then hold W/A/S/D.'
            : 'Keyboard ready: hold W/A/S/D to drive; release to stop.';
    } else {
        const connected = controllers.filter(pad => pad && pad.connected);
        const supported = connected.find(pad => pad.mapping === 'standard' && pad.buttons.length >= 8);
        if (error) message = error;
        else if (!connected.length) message = 'No controller detected: connect it, then press and release a controller button while this page is focused.';
        else if (!supported) message = 'Controller detected, but its button mapping is unsupported. Use Xbox/XInput mode.';
        else if (!gamepadArmed) message = 'Controller detected: release both triggers, bumpers, sticks, D-pad and A/B/X/Y to enable driving.';
        else message = 'Controller ready: RT/LT drive, left stick steers, D-pad left/right spins, LB/RB sweep whisker.';
    }
    if (status.textContent !== message) status.textContent = message;
}

function pollGamepad(now)
{
    requestAnimationFrame(pollGamepad);
    const elapsedSeconds = gamepadLastPoll === null ? 0 : Math.max(0, Math.min(.05, (now-gamepadLastPoll)/1000));
    gamepadLastPoll = now;
    let controllers;
    try {
        if (!navigator.getGamepads) throw new Error('Gamepad input unavailable in this browser.');
        controllers = Array.from(navigator.getGamepads());
    } catch (error) {
        if (controlSource === 'gamepad') stopGamepad();
        updateInputStatus([], error.message);
        return;
    }
    const controller = controllers.find(pad => pad && pad.connected && pad.mapping === 'standard' && pad.buttons.length >= 8);
    if (controller && !controlSourceSelectedByUser && controlSource !== 'gamepad') {
        selectControlSource('gamepad', false);
    }
    updateInputStatus(controllers);
    if (controlSource !== 'gamepad') return;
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
    const neutral = [GAMEPAD_A, GAMEPAD_B, GAMEPAD_X, GAMEPAD_Y, 4, 5, 6, 7, GAMEPAD_DPAD_LEFT, GAMEPAD_DPAD_RIGHT].every(index => !controller.buttons[index]?.pressed && (controller.buttons[index]?.value ?? 0) <= GAMEPAD_TRIGGER_DEADZONE)
        && Math.hypot(controller.axes[0] ?? 0, controller.axes[1] ?? 0) < GAMEPAD_STICK_DEADZONE
        && Math.hypot(controller.axes[2] ?? 0, controller.axes[3] ?? 0) < GAMEPAD_STICK_DEADZONE;
    if (!gamepadArmed && neutral) gamepadArmed = true;
    updateInputStatus(controllers);
    gamepadRPM = gamepadArmed ? mapGamepadRPM(controller.buttons, GAMEPAD_MAX_RPM, controller.axes) : [0, 0];
    if (gamepadArmed) {
        gamepadWhiskerAngle = mapGamepadWhisker(controller.buttons, gamepadWhiskerAngle, elapsedSeconds);
        setRequestedArmsAngle(gamepadWhiskerAngle, controller.buttons[GAMEPAD_X]?.pressed || controller.buttons[GAMEPAD_Y]?.pressed || Math.round(gamepadWhiskerAngle) !== requestedArmsAngle);
    }
    if (gamepadArmed) {
        const scoop = gamepadScoopControl.update(controller.axes, requestedScoopAngle, controller.buttons, elapsedSeconds);
        const buttonPressed = controller.buttons[GAMEPAD_A]?.pressed || controller.buttons[GAMEPAD_B]?.pressed;
        setRequestedScoopAngle(scoop, buttonPressed || Math.round(scoop) !== requestedScoopAngle);
    }
    updateDriveControls();
    const moving = gamepadRPM.some(rpm => rpm !== 0);
    // Repeat motion within the firmware watchdog window; send release immediately.
    const servoChanged = gamepadArmed && (requestedArmsAngle !== lastSentArmsAngle
        || requestedScoopAngle !== lastSentScoopAngle);
    const endpointHeld = gamepadArmed && [GAMEPAD_A, GAMEPAD_B, GAMEPAD_X, GAMEPAD_Y]
        .some(index => controller.buttons[index]?.pressed);
    if (((moving || servoChanged || endpointHeld) && now - gamepadLastSend >= DRIVE_COMMAND_INTERVAL_MS) || (!moving && gamepadWasMoving)) {
        gamepadLastSend = now;
        sendDriveCommand();
    }
    gamepadWasMoving = moving;
}
requestAnimationFrame(pollGamepad);
setRequestedArmsAngle(ARMS_DEFAULT_ANGLE, false);
setRequestedScoopAngle(SCOOP_DEFAULT_ANGLE, false);
updateObservedArms(null);
updateObservedScoop(null);
for (const field of ['leftRequestedRPM', 'leftObservedRPM', 'rightRequestedRPM', 'rightObservedRPM']) {
    updateMotorGauge(field, field.includes('Requested') ? 0 : null);
}


updateDriveControls();

// Simulator uses this same dashboard and API, with a clearly identified target.
if (SIMULATOR_MODE) {
    document.title = 'Robot Controller — Simulator';
    element('simulator_notice').hidden = false;
    document.querySelector('h1').textContent = 'Controller — Simulator';
    refreshTelemetry();
}
