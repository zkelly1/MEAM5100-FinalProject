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
test('right upper arc maps endpoints and midpoint independently of left stick', () => {
    assert.equal(map([1, 0, -1, 0]), 0);
    assert.equal(map([-1, 0, 0, -1]), 90);
    assert.equal(map([0, -1, 1, 0]), 180);
});
test('center, lower arc and invalid input hold position', () => {
    for (const axes of [[0, 0, 0, 0], [0, 0, .1, -.1], [0, 0, 1, .1], [], [0, 0, NaN, -1]])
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
    await vm.runInContext('setRequestedScoopAngle(145); setRequestedArmsAngle(30); sendDriveCommand()', ctx);
    assert.equal(requests[0].arms.scoop.angleDegrees, 145);
    assert.equal(requests[0].arms.swing.angleDegrees, 30);
    vm.runInContext('updateObservedScoop(75)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '75°');
    assert.equal(node('requested_scoop_angle').textContent, '145°');
    vm.runInContext("keyboardKeys.add('KeyQ'); updateKeyboardInput()", ctx);
    assert.equal(node('requested_scoop_angle').textContent, '142°');
    vm.runInContext('updateObservedScoop(null)', ctx);
    assert.equal(node('observed_scoop_angle').textContent, '—');
});
