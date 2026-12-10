const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const root = path.resolve(__dirname, '../../src/desktop_controller');

// Minimal page: elements are created on first lookup, as in scoop.test.cjs.
function loadController() {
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
    const ctx = vm.createContext({URLSearchParams, AbortController, AbortSignal, performance,
        window: {location: {search: '', hostname: 'localhost'}, addEventListener() {}},
        document: {getElementById: node, addEventListener() {}}, requestAnimationFrame() {},
        setInterval, clearInterval, navigator: {}, fetch: async (url, options) => {
            if (options.body) requests.push(JSON.parse(options.body));
            return {ok:true, json:async()=>({state: {current_state_idx:8, previous_state_idx:0, status:'MEASURING'},
                tophat:{}, vive:{vive_front_position_x_y:[2472,2203],vive_back_position_x_y:[2319,2203]},motor:{}})};
        }});
    vm.runInContext(fs.readFileSync(path.join(root, 'gamepad.js'), 'utf8'), ctx);
    vm.runInContext(fs.readFileSync(path.join(root, 'controller.js'), 'utf8'), ctx);
    return {node, requests, ctx};
}

test('page lists Go To Point with the index used in robot.h', () => {
    const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
    assert.match(html, /<option value="8">Autonomous · Go To Point<\/option>/);
    const header = fs.readFileSync(path.resolve(root, '../robot/robot.h'), 'utf8');
    assert.match(html, /<option value="9">Autonomous · Go To Point \(Avoid\)<\/option>/);
    assert.match(header, /AUTONOMOUS_GO_TO_POINT = 8/);
    assert.match(header, /AUTONOMOUS_GO_TO_POINT_AVOID = 9/);
    assert.match(html, /<option value="10">Autonomous · Find Cubes and Score<\/option>/);
    assert.match(header, /AUTONOMOUS_CUBE_RUN = 10/);
    assert.match(header, /STATE_COUNT = 11/);
});

test('Go To Point shows the goal inputs without a method and sends only the goal', async () => {
    const {node, requests, ctx} = loadController();
    node('requested_state').value = '8';
    node('requested_state').listeners.change();
    assert.equal(node('navigation_options').hidden, false);
    assert.equal(node('goal_options').hidden, true);
    assert.equal(node('goal_x').disabled, false);
    assert.equal(node('map_card').dataset.selectable, 'true');
    for (const id of ['navigation_method_label', 'navigation_method', 'navigation_method_hint'])
        assert.equal(node(id).hidden, true);
    assert.equal(node('go_to_point_hint').hidden, false);
    assert.equal(node('go_to_point_avoid_hint').hidden, true);

    // A map click fills the goal but sends nothing until Apply State.
    await node('field_map').listeners['goal-selected']({detail: [3000, 2300]});
    assert.equal(node('goal_x').value, '3000');
    assert.equal(node('goal_y').value, '2300');
    assert.equal(requests.length, 0);
    try {
        node('state_form').listeners.submit({preventDefault() {}});
        await new Promise(resolve => setImmediate(resolve));
    } finally {
        vm.runInContext('if (autoRefreshTimer !== null) toggleAutoRefresh()', ctx);
    }
    const sent = requests.find(request => request.state);
    assert.deepEqual(sent.state, {requested_state_idx: 8, args: {goal: [3000, 2300]}});
    assert.deepEqual(sent.motor, {leftRPM: 0, rightRPM: 0});
    assert.deepEqual(sent.arms, {swing: {}, scoop: {}});

    // A goal outside the Vive bounds is not sent.
    const count = requests.length;
    node('goal_x').value = '900';
    await vm.runInContext('sendDriveCommand()', ctx);
    assert.equal(requests.length, count);
});

test('Go To Point (Avoid) takes the same goal and shows its own hint', async () => {
    const {node, requests, ctx} = loadController();
    node('requested_state').value = '9';
    node('requested_state').listeners.change();
    assert.equal(node('navigation_options').hidden, false);
    assert.equal(node('goal_x').disabled, false);
    assert.equal(node('map_card').dataset.selectable, 'true');
    for (const id of ['navigation_method_label', 'navigation_method', 'navigation_method_hint', 'go_to_point_hint'])
        assert.equal(node(id).hidden, true);
    assert.equal(node('go_to_point_avoid_hint').hidden, false);
    await node('field_map').listeners['goal-selected']({detail: [4100, 3900]});
    await vm.runInContext('sendDriveCommand()', ctx);
    assert.deepEqual(requests.at(-1).state, {requested_state_idx: 9, args: {goal: [4100, 3900]}});
});

test('Find Cubes and Score needs no goal and sends an empty args object', async () => {
    const {node, requests, ctx} = loadController();
    node('requested_state').value = '10';
    node('requested_state').listeners.change();
    assert.equal(node('navigation_options').hidden, true);
    assert.equal(node('goal_options').hidden, true);
    assert.equal(node('cube_run_hint').hidden, false);
    try {
        node('state_form').listeners.submit({preventDefault() {}});
        await new Promise(resolve => setImmediate(resolve));
        // Applying it turns auto refresh on so the status keeps updating.
        assert.equal(node('auto_refresh')['aria-pressed'], 'true');
    } finally {
        vm.runInContext('if (autoRefreshTimer !== null) toggleAutoRefresh()', ctx);
    }
    const sent = requests.find(request => request.state);
    assert.deepEqual(sent.state, {requested_state_idx: 10, args: {}});
    assert.deepEqual(sent.motor, {leftRPM: 0, rightRPM: 0});
    node('requested_state').value = '8';
    node('requested_state').listeners.change();
    assert.equal(node('cube_run_hint').hidden, true);
});

test('Navigate still shows and sends its method', async () => {
    const {node, requests, ctx} = loadController();
    node('requested_state').value = '1';
    node('requested_state').listeners.change();
    for (const id of ['navigation_method_label', 'navigation_method', 'navigation_method_hint'])
        assert.equal(node(id).hidden, false);
    assert.equal(node('go_to_point_hint').hidden, true);
    assert.equal(node('go_to_point_avoid_hint').hidden, true);
    node('goal_x').value = '3000';
    node('goal_y').value = '2300';
    node('navigation_method').value = 'naive';
    await vm.runInContext('sendDriveCommand()', ctx);
    assert.deepEqual(requests.at(-1).state, {requested_state_idx: 1, args: {goal: [3000, 2300], method: 'naive'}});
});
