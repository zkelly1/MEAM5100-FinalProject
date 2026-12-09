const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const root = path.resolve(__dirname, '../../src/desktop_controller');
const context = vm.createContext({});
vm.runInContext(fs.readFileSync(path.join(root, 'gamepad.js'), 'utf8'), context);
const map = (axes, pressed = []) => context.mapGamepadScoop(axes, 67,
    Array.from({length: 8}, (_, i) => ({pressed: pressed.includes(i), value: +pressed.includes(i)})));

test('scoop button taps complete, reverse immediately, and repeat without joystick input', () => {
    for (const hz of [30, 60, 144]) {
        const control = context.createGamepadScoopControl();
        let angle = 0;
        const tick = (pressed = {}) => angle = Math.round(control.update([0,0,0,0], angle, buttons(pressed), 1/hz));
        tick({1:1}); // One out tap continues after release.
        for (let i=0; i<2*hz; i++) tick();
        assert.equal(angle, 165);
        for (let i=0; i<hz/2; i++) tick({0:1});
        const retracting = angle;
        assert.ok(retracting < 165 && retracting > 0);
        for (let i=0; i<10; i++) tick({1:1});
        assert.ok(angle > retracting);
        tick({0:1});
        for (let i=0; i<2*hz; i++) tick();
        assert.equal(angle, 0);
        tick({1:1});
        for (let i=0; i<2*hz; i++) tick();
        assert.equal(angle, 165);
        // Joystick cancels the destination, and neutral then holds its position.
        angle = control.update([0,0,1,0], angle, buttons(), 1/hz);
        const manual = angle;
        for (let i=0; i<hz; i++) tick();
        assert.equal(angle, manual);
        tick({0:1});
        control.reset();
        const stopped = angle;
        for (let i=0; i<hz; i++) tick();
        assert.equal(angle, stopped);
    }
});
test('right semicircle maps endpoints and midpoint independently of left stick', () => {
    assert.equal(map([1, 0, 0, 1]), 0);
    assert.equal(map([-1, 0, 1, 0]), 82);
    assert.equal(map([0, -1, 0, -1]), 165);
});
test('center, left arc and invalid input hold position', () => {
    for (const axes of [[0, 0, 0, 0], [0, 0, .1, -.1], [0, 0, -.1, -1], [], [0, 0, NaN, -1]])
        assert.equal(map(axes), 67);
});
test('A and B override stick, conflicting buttons hold, X/Y do not affect scoop', () => {
    assert.equal(map([0, 0, 1, 0], [0]), 0);
    assert.equal(map([0, 0, -1, 0], [1]), 165);
    assert.equal(map([0, 0, 0, -1], [0, 1]), 67);
    assert.equal(map([0, 0, 0, 0], [2, 3]), 67);
});
test('dashboard sends both angles and displays independent telemetry', async () => {
    const nodes = new Map();
    const node = id => {
        if (!nodes.has(id)) nodes.set(id, {value: id === 'requested_state' ? '0' : '', textContent: '',
            dataset: {}, style: {setProperty() {}}, classList: {toggle() {}},
            listeners: {}, setAttribute(k,v) {this[k] = v;}, removeAttribute() {},
            addEventListener(name, handler) {this.listeners[name] = handler;},
            appendChild(child) {child.parentElement = this;}});
        return nodes.get(id);
    };
    node('manual_map_slot').parentElement = node('parent');
    const requests = [];
    let rejectNext = false;
    const ctx = vm.createContext({URLSearchParams, AbortController, AbortSignal, performance,
        window: {location: {search: '', hostname: 'localhost'}, addEventListener() {}},
        document: {getElementById: node, addEventListener() {}}, requestAnimationFrame() {},
        setInterval, clearInterval, navigator: {}, fetch: async (url, options) => {
            if (options.body) requests.push(JSON.parse(options.body));
            if (options.body && rejectNext) { rejectNext = false; throw new Error("test lost request"); }
            return {ok:true, json:async()=>({state: {current_state_idx:1, previous_state_idx:0},
                tophat:{}, vive:{vive_front_position_x_y:[2472,2203],vive_back_position_x_y:[2319,2203]},motor:{}})};
        }});
    vm.runInContext(fs.readFileSync(path.join(root, 'gamepad.js'), 'utf8'), ctx);
    vm.runInContext(fs.readFileSync(path.join(root, 'controller.js'), 'utf8'), ctx);
    for (const [input, label, detected] of [
        [{clamped_25hz:25}, '25 Hz detected', 'true'],
        [{clamped_662hz:662}, '662 Hz detected', 'true'],
        [{clamped_25hz:25, clamped_662hz:662}, '25 Hz + 662 Hz detected', 'true'],
        [{clamped_25hz:24, clamped_662hz:661}, 'No supported frequency detected', 'false'],
        [{raw_25hz:25, raw_662hz:662}, 'No supported frequency detected', 'false'],
        [null, 'No supported frequency detected', 'false']
    ]) {
        ctx.beaconInput = input;
        vm.runInContext('updateBeaconDisplay(beaconInput)', ctx);
        assert.equal(node('beacon_frequency').textContent, label);
        assert.equal(node('beacon_signal').dataset.detected, detected);
        if (detected === 'false') assert.equal(node('beacon_wave').d, 'M0 32 H640');
    }
    await vm.runInContext('setRequestedScoopAngle(145); setRequestedArmsAngle(30); sendDriveCommand()', ctx);
    assert.equal(requests[0].arms.scoop.angleDegrees, 145);
    assert.equal(requests[0].arms.swing.angleDegrees, 30);
    rejectNext = true;
    await vm.runInContext('setRequestedScoopAngle(165); sendDriveCommand()', ctx);
    assert.ok(vm.runInContext('Number.isNaN(lastSentScoopAngle)', ctx));
    await vm.runInContext('sendDriveCommand()', ctx);
    assert.equal(requests.at(-1).arms.scoop.angleDegrees, 165);
    assert.equal(vm.runInContext('lastSentScoopAngle', ctx), 165);
    // A state change must not replay either old slider angle.
    node('requested_state').value = '2';
    node('requested_state').listeners.change();
    node('requested_state').value = '0';
    node('requested_state').listeners.change();
    await vm.runInContext('sendDriveCommand()', ctx);
    assert.deepEqual(requests.at(-1).arms, {swing: {}, scoop: {}});
    await vm.runInContext('setRequestedScoopAngle(145); sendDriveCommand()', ctx);
    assert.deepEqual(requests.at(-1).arms, {swing: {}, scoop: {angleDegrees: 145}});

    vm.runInContext('updateObservedScoop(75)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '75°');
    assert.equal(node('requested_scoop_angle').textContent, '145°');
    assert.equal(node('requested_scoop_side').transform, 'rotate(37)');
    assert.equal(node('control_scoop').transform, 'rotate(37 30 100)');
    assert.equal(node('observed_scoop_side').transform, 'rotate(107)');
    assert.equal(node('observed_scoop_side').style.opacity, '1');
    assert.equal(node('requested_scoop_side_angle').textContent, '145°');
    vm.runInContext("keyboardKeys.add('KeyQ'); updateKeyboardInput()", ctx);
    assert.equal(node('requested_scoop_angle').textContent, '144°');
    vm.runInContext('updateObservedScoop(null)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '—');
    assert.equal(node('observed_scoop_side').style.opacity, '0');
    assert.equal(node('observed_scoop_side_angle').textContent, '—');
    ctx.feedback = {
        arms: {scoop: {requestedAngleDegrees: 165}, swing: {requestedAngleDegrees: 0}},
        motor: {leftObservedRPM: 50, rightObservedRPM: 50},
        simulation: {servo_angle_degrees: {scoop: 63, swing: 42}, motor_rpm: {left: -12.5, right: 0}}
    };
    vm.runInContext('updateObservedTelemetry(feedback, true)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '63°');
    assert.equal(node('observed_angle').textContent, '42°');
    assert.equal(node('leftObservedRPM').textContent, '-12.5');
    assert.equal(node('rightObservedRPM').textContent, '0.0');
    assert.equal(node('requested_scoop_angle').textContent, '144°');
    vm.runInContext('updateObservedTelemetry({...feedback, simulation: undefined}, true)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '—');
    assert.equal(node('leftObservedRPM').textContent, '—');
    vm.runInContext('updateObservedTelemetry(feedback, false)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '165°');
    assert.equal(node('leftObservedRPM').textContent, '50.0');
    await new Promise(resolve => setImmediate(resolve));
    node('requested_state').value = '1';
    const beforeSelection = requests.length;
    await node('field_map').listeners['goal-selected']({detail:[3000,2300]});
    assert.equal(requests.length, beforeSelection);
    try {
        node('state_form').listeners.submit({preventDefault(){}});
        await new Promise(resolve => setImmediate(resolve));
    } finally {
        vm.runInContext('if (autoRefreshTimer !== null) toggleAutoRefresh()', ctx);
    }
    assert.equal(requests.at(-1).state.requested_state_idx, 1);
    assert.deepEqual(requests.at(-1).state.args.goal, [3000,2300]);
    assert.equal(node('auto_refresh')['aria-pressed'], 'false');
    const count = requests.length;
    await node('field_map').listeners['goal-selected']({detail:[9000,2300]});
    assert.equal(requests.length, count);
    node('requested_state').value = '3';
    node('goal_source').value = 'manual';
    node('goal_method').value = 'a*';
    for (const value of ['red high', 'red low', 'blue high', 'blue low']) {
        node('field_map').listeners['field-goal-selected']({detail: {value, coordinates: [3000,2300]}});
        await vm.runInContext('sendDriveCommand()', ctx);
        assert.deepEqual(requests.at(-1).state, {requested_state_idx: 3, args: {goal: value, method: 'a*'}});
    }
    node('goal_source').value = 'beacon';
    node('goal_method').value = 'naive';
    await vm.runInContext('sendDriveCommand()', ctx);
    assert.deepEqual(requests.at(-1).state.args, {goal: 'auto', method: 'naive'});
});

const buttons = (values = {}) => Array.from({length: 16}, (_, i) =>
    ({pressed: (values[i] || 0) > .5, value: values[i] || 0}));
const rpm = (values, x = 0) => Array.from(context.mapGamepadRPM(buttons(values), 100, [x, 0]));
test('triggers drive and reverse; left stick steers only with throttle', () => {
    assert.deepEqual(rpm({7: .5}), [50, 50]);
    assert.deepEqual(rpm({6: .4}), [-40, -40]);
    assert.deepEqual(rpm({}, 1), [0, 0]);
    assert.deepEqual(rpm({7: 1}, -1), [0, 100]);
    assert.deepEqual(rpm({7: 1}, 1), [100, 0]);
    assert.deepEqual(rpm({6: 1}, 1), [-100, -0]);
    assert.deepEqual(rpm({7: .5}, .2), [50, 50]);
    assert.deepEqual(rpm({7: .5, 6: .5}), [0, 0]);
});
test('D-pad spins at 15 RPM and bumpers no longer steer', () => {
    assert.deepEqual(rpm({14: 1, 7: 1}), [-15, 15]);
    assert.deepEqual(rpm({15: 1}), [15, -15]);
    assert.deepEqual(rpm({14: 1, 15: 1}), [0, 0]);
    assert.deepEqual(rpm({4: 1, 7: .5}), [50, 50]);
    assert.deepEqual(rpm({5: 1}), [0, 0]);
});
test('held bumpers sweep whisker equally across frame rates, clamp and hold on release', () => {
    for (const hz of [30, 60, 144]) {
        let angle = 90;
        for (let i=0; i<hz; ++i) angle=context.mapGamepadWhisker(buttons({5:1}),angle,1/hz);
        assert.ok(Math.abs(angle-150)<1e-8);
    }
    assert.equal(context.mapGamepadWhisker(buttons({4:1}),90,.5),60);
    assert.equal(context.mapGamepadWhisker(buttons({4:1,5:1}),90,.5),90);
    assert.equal(context.mapGamepadWhisker(buttons(),73,.5),73);
    assert.equal(context.mapGamepadWhisker(buttons({5:1}),179,.5),180);
    assert.equal(context.mapGamepadWhisker(buttons({4:1}),1,.5),0);
    assert.equal(context.mapGamepadWhisker(buttons({2:1}),90,.01),180);
    assert.equal(context.mapGamepadWhisker(buttons({3:1}),90,.01),0);
});
