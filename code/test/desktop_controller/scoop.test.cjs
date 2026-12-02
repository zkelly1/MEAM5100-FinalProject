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
test('right semicircle maps endpoints and midpoint independently of left stick', () => {
    assert.equal(map([1, 0, 0, 1]), 0);
    assert.equal(map([-1, 0, 1, 0]), 90);
    assert.equal(map([0, -1, 0, -1]), 180);
});
test('center, left arc and invalid input hold position', () => {
    for (const axes of [[0, 0, 0, 0], [0, 0, .1, -.1], [0, 0, -.1, -1], [], [0, 0, NaN, -1]])
        assert.equal(map(axes), 67);
});
test('A and B override stick, conflicting buttons hold, X/Y do not affect scoop', () => {
    assert.equal(map([0, 0, 1, 0], [0]), 0);
    assert.equal(map([0, 0, -1, 0], [1]), 180);
    assert.equal(map([0, 0, 0, -1], [0, 1]), 67);
    assert.equal(map([0, 0, 0, 0], [2, 3]), 67);
});
test('dashboard sends both angles and displays independent telemetry', async () => {
    const nodes = new Map();
    const node = id => {
        if (!nodes.has(id)) nodes.set(id, {value: id === 'requested_state' ? '0' : '', textContent: '',
            dataset: {}, style: {setProperty() {}}, classList: {toggle() {}},
            setAttribute(k,v) {this[k] = v;}, removeAttribute() {}, addEventListener() {},
            appendChild(child) {child.parentElement = this;}});
        return nodes.get(id);
    };
    node('manual_map_slot').parentElement = node('parent');
    const requests = [];
    const ctx = vm.createContext({URLSearchParams, AbortController, AbortSignal, performance,
        window: {location: {search: '', hostname: 'localhost'}, addEventListener() {}},
        document: {getElementById: node, addEventListener() {}}, requestAnimationFrame() {},
        setInterval, clearInterval, navigator: {}, fetch: async (url, options) => {
            requests.push(JSON.parse(options.body)); return {ok:true, json:async()=>({})};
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
    vm.runInContext('updateObservedScoop(75)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '75°');
    assert.equal(node('requested_scoop_angle').textContent, '145°');
    assert.equal(node('requested_scoop_side').transform, 'rotate(-55)');
    assert.equal(node('control_scoop').transform, 'rotate(-55 30 100)');
    assert.equal(node('observed_scoop_side').transform, 'rotate(15)');
    assert.equal(node('observed_scoop_side').style.opacity, '1');
    assert.equal(node('requested_scoop_side_angle').textContent, '145°');
    vm.runInContext("keyboardKeys.add('KeyQ'); updateKeyboardInput()", ctx);
    assert.equal(node('requested_scoop_angle').textContent, '142°');
    vm.runInContext('updateObservedScoop(null)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '—');
    assert.equal(node('observed_scoop_side').style.opacity, '0');
    assert.equal(node('observed_scoop_side_angle').textContent, '—');
});
