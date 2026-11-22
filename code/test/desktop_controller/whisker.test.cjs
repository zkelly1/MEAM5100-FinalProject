const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');

// Run the controller against a small DOM and a fake robot; no network requests.
const nodes = new Map();
function node(id) {
    if (!nodes.has(id)) nodes.set(id, {
        value: id === 'drive_speed' ? '20' : '0',
        hidden: false, textContent: '', dataset: {}, attrs: {}, events: {},
        style: { setProperty() {} },
        setAttribute(key, value) { this.attrs[key] = String(value); },
        removeAttribute(key) { delete this.attrs[key]; },
        addEventListener(type, handler) { this.events[type] = handler; },
        focus() {}, setPointerCapture() {},
        getScreenCTM() { return { inverse() { return {}; } }; }
    });
    return nodes.get(id);
}
let telemetry = {
    state: {}, tophat: {}, beacon: {}, motor: {},
    vive: { vive_front_position_x_y: [], vive_back_position_x_y: [] },
    whisker: { requestedAngleDegrees: 35 }
};
const posts = [];
let requestCount = 0;
let finishRequest = null;
let delayResponse = false;
let pad = null;
const context = vm.createContext({
    document: { getElementById: node, querySelector: node, querySelectorAll: () => [],
        addEventListener() {}, hidden: false, hasFocus: () => true },
    window: { addEventListener() {} },
    navigator: { getGamepads: () => [pad] },
    performance: { now: () => 123 }, AbortSignal, AbortController,
    setInterval: () => 1, clearInterval() {}, requestAnimationFrame() {},
    DOMPoint: class { constructor(x, y) { this.x = x; this.y = y; } matrixTransform() { return this; } },
    fetch: async (_, options) => {
        ++requestCount;
        if (options.method === 'POST') posts.push(JSON.parse(options.body));
        if (delayResponse) await new Promise(resolve => { finishRequest = resolve; });
        return { ok: true, json: async () => options.method === 'POST' ? { ok: true } : telemetry };
    }
});
const run = code => vm.runInContext(code, context);
for (const file of ['gamepad.js', 'controller.js']) {
    run(fs.readFileSync(path.join(__dirname, '../../src/desktop_controller', file), 'utf8'));
}

(async () => {
    assert.equal(node('observed_angle').textContent, '90° · Default');
    run('setRequestedWhiskerAngle(135)');
    await run('sendDriveCommand()');
    assert.equal(posts.at(-1).whisker.angleDegrees, 135);
    assert.equal(posts.at(-1).leftRPM, 0);
    await run('refreshState()');
    assert.equal(node('observed_angle').textContent, '35°');
    assert.equal(node('requested_angle').textContent, '135°');
    telemetry.whisker.requestedAngleDegrees = null;
    await run('refreshState()');
    assert.equal(node('observed_angle').textContent, '90° · Default');
    run('rotateWhiskerFromPointer({clientX: 180, clientY: 100})');
    assert.equal(node('requested_angle').textContent, '180°');
    run('rotateWhiskerFromPointer({clientX: 20, clientY: 100})');
    assert.equal(node('requested_angle').textContent, '0°');
    node('servo_dial').events.keydown({ key: 'End', preventDefault() {} });
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(posts.at(-1).whisker.angleDegrees, 180);

    pad = { connected: true, mapping: 'standard', index: 0, axes: [1, 0],
        buttons: Array.from({length: 17}, () => ({pressed: false, value: 0})) };
    run("selectControlSource('gamepad'); pollGamepad(200)");
    assert.equal(run('gamepadArmed'), false);
    pad.axes = [0, 0];
    run('pollGamepad(400)');
    assert.equal(run('gamepadArmed'), true);
    pad.axes = [0, -1];
    run('pollGamepad(600)');
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(posts.at(-1).whisker.angleDegrees, 90);
    assert.equal(posts.at(-1).leftRPM, 0); // Servo-only input must send commands.
    pad.axes = [0, 0];
    run('pollGamepad(800)');
    assert.equal(node('requested_angle').textContent, '90°');
    assert.equal(node('servo_control').hidden, true);

    // Demo inputs still animate, but no GET or POST may reach fetch.
    run('toggleDemoOnly()');
    const beforeDemo = requestCount;
    assert.equal(node('refresh').disabled, true);
    assert.equal(node('auto_refresh').disabled, true);
    run("selectControlSource('screen'); moveDriveJoystick({clientX: 100, clientY: 25}); setRequestedWhiskerAngle(45)");
    await run('sendDriveCommand()');
    assert.equal(node('leftRequestedRPM').textContent, '20.0');
    assert.equal(node('requested_angle').textContent, '45°');
    await run('refreshTelemetry()');
    run('toggleAutoRefresh()');
    await assert.rejects(run('requestState()'), /Demo Only/);
    assert.equal(requestCount, beforeDemo);
    assert.equal(run('autoRefreshTimer'), null);
    assert.equal(node('observed_angle').textContent, '90° · Default');
    run('toggleDemoOnly()');
    assert.equal(requestCount, beforeDemo); // Leaving demo sends no stored input.
    assert.equal(node('leftRequestedRPM').textContent, '0.0');
    assert.equal(node('refresh').disabled, false);
    await run('sendDriveCommand()');
    assert.equal(posts.at(-1).leftRPM, 0);
    assert.equal(posts.at(-1).whisker.angleDegrees, 90);

    // Late telemetry cannot overwrite the demo display, even if fetch ignores abort.
    delayResponse = true;
    const refresh = run('refreshTelemetry()');
    run('toggleDemoOnly()');
    assert.equal(run('Array.from(activeRequests)[0].signal.aborted'), true);
    finishRequest();
    await refresh;
    assert.equal(node('connection').textContent, 'Demo Only');
    assert.equal(node('last_refresh').textContent, '—');
    assert.equal(node('refresh').disabled, true);
    delayResponse = false;
    run('toggleDemoOnly()');
    await run('refreshTelemetry()');
    assert.equal(node('connection').textContent, 'Request Succeeded');
    run("toggleDemoOnly(); selectControlSource('keyboard')");
    const key = code => ({code, preventDefault() {}, target: null});
    context.testKey = key('KeyW');
    run('keyboardDown(testKey)');
    assert.equal(node('leftRequestedRPM').textContent, '20.0');
    context.testKey = key('KeyA');
    run('keyboardDown(testKey)');
    assert.equal(node('leftRequestedRPM').textContent, '0.0');
    assert.equal(node('rightRequestedRPM').textContent, '20.0');
    context.testKey = key('KeyW');
    run('keyboardUp(testKey)');
    assert.equal(node('leftRequestedRPM').textContent, '-20.0');
    context.testKey = key('ControlLeft');
    run('keyboardDown(testKey)');
    assert.equal(Number(node('drive_speed').value), 19);
    context.testKey = key('ControlRight');
    run('keyboardDown(testKey)');
    assert.equal(Number(node('drive_speed').value), 19);
    context.testKey = key('ArrowRight');
    run('keyboardDown(testKey)');
    assert.equal(node('requested_angle').textContent, '93°');
    run('stopAllInputs()');
    assert.equal(node('leftRequestedRPM').textContent, '0.0');
    assert.equal(node('rightRequestedRPM').textContent, '0.0');
    assert.equal(run('keyboardKeys.size'), 0);
    assert.equal(run('keyboardTimer'), null);
    context.testKey = {...key('KeyW'), repeat: true};
    run('keyboardDown(testKey)');
    assert.equal(run('keyboardKeys.size'), 0);
    // The target-speed slider must not swallow movement keys after a mouse adjustment.
    run('keyboardSpeed = 20');
    context.testKey = {...key('KeyD'), target: {id: 'drive_speed', closest: () => true}};
    run('keyboardDown(testKey)');
    assert.equal(node('leftRequestedRPM').textContent, '20.0');
    assert.equal(node('rightRequestedRPM').textContent, '-20.0');
    run('keyboardUp(testKey)');
    assert.equal(node('leftRequestedRPM').textContent, '0.0');
    assert.equal(node('rightRequestedRPM').textContent, '0.0');
    context.testKey = {...key('KeyD'), target: {id: 'requested_state', closest: () => true}};
    run('keyboardDown(testKey)');
    assert.equal(run('keyboardKeys.size'), 0);
    context.testKey = {key: 'd', code: '', preventDefault() {}, target: null};
    run('keyboardDown(testKey)');
    assert.equal(node('key_d').dataset.pressed, 'true');

    run('keyboardUp(testKey)');
    assert.equal(node('key_d').dataset.pressed, 'false');
    run("selectControlSource('screen')");
    node('drive_joystick').events.pointerdown({button: 0, pointerId: 1, clientX: 100, clientY: 62.5, preventDefault() {}});
    assert.equal(node('leftRequestedRPM').textContent, '10.0');
    assert.equal(node('rightRequestedRPM').textContent, '10.0');
    assert.equal(Number(node('drive_speed').value), 10);
    node('drive_joystick').events.pointermove({pointerId: 1, clientX: 175, clientY: 100});
    assert.equal(node('leftRequestedRPM').textContent, '20.0');
    assert.equal(node('rightRequestedRPM').textContent, '-20.0');
    node('drive_joystick').events.pointercancel({pointerId: 1});
    assert.equal(node('leftRequestedRPM').textContent, '0.0');
    assert.equal(Number(node('drive_speed').value), 0);
    assert.equal(run('holdTimer'), null);
    console.log('Mouse joystick distance, turn, indicator and release checks passed.');
    console.log('Keyboard movement, combined turns, throttle, whisker and focus reset checks passed.');
    console.log('Demo network isolation, input preview, mode reset and late-response checks passed.');
    console.log('Whisker telemetry, fallback, pointer, keyboard, POST and gamepad integration passed.');
})().catch(error => { console.error(error); process.exitCode = 1; });
