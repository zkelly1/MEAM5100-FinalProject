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
        if (!nodes.has(id)) nodes.set(id, {id, value: id === 'requested_state' ? '0' : '', textContent: '',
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


test('rate sliders replace active timers and can stop repeating', () => {
    const {node, ctx} = loadController();
    const timers = new Map();
    let nextId = 0;
    ctx.setInterval = (callback, ms) => {
        timers.set(++nextId, ms);
        return nextId;
    };
    ctx.clearInterval = id => timers.delete(id);
    function slide(id, step) {
        const target = node(id);
        target.value = String(step);
        target.listeners.input({target});
    }

    slide('auto_refresh', 1);
    assert.deepEqual([...timers.values()], [2000]);
    slide('auto_refresh', 8);
    assert.deepEqual([...timers.values()], [25]);
    assert.equal(node('auto_refresh_value').textContent, 'Refresh (Hz): 40');
    slide('auto_refresh', 0);
    assert.equal(timers.size, 0);
    assert.equal(node('auto_refresh_value').textContent, 'Refresh (Hz): Off');

    vm.runInContext('joystickPointer = 1; updateCommandTimer()', ctx);
    assert.deepEqual([...timers.values()], [50]);
    slide('command_frequency', 1);
    assert.deepEqual([...timers.values()], [250]);
    slide('command_frequency', 7);
    assert.deepEqual([...timers.values()], [25]);
    slide('command_frequency', 0);
    assert.equal(timers.size, 0);
});
