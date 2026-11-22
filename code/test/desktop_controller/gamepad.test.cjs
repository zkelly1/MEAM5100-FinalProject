const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const context = vm.createContext({});
vm.runInContext(fs.readFileSync(path.join(__dirname, '../../src/desktop_controller/gamepad.js'), 'utf8'), context);
function check(values, expected, max = 20) {
    const buttons = Array.from({length: 17}, (_, index) => ({value: values[index] || 0, pressed: (values[index] || 0) > 0.5}));
    assert.deepEqual(Array.from(context.mapGamepadRPM(buttons, max)), expected);
}
check({}, [0, 0]);
check({7: 0.25}, [5, 5]);
check({7: 1}, [20, 20]);
check({6: 0.5}, [-10, -10]);
check({6: 1}, [-20, -20]);
check({4: 1, 7: 1}, [-10, 10]);
check({5: 1, 6: 1}, [10, -10]);
check({4: 1, 5: 1, 7: 1}, [0, 0]);
check({6: 0.25, 7: 0.75}, [10, 10]);
check({7: 0.005}, [0, 0]);
check({7: 0.5}, [4, 4], 8);
check({4: 1}, [-10, 10], 0);
console.log('12 controller mapping checks passed');
