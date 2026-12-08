const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');

function config(search = '') {
    const context = { window: { location: { search, hostname: 'localhost' } }, URLSearchParams };
    vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../../src/desktop_controller/map-config.js'), 'utf8'), context);
    return context.window.ROBOT_MAP_CONFIG;
}
function near(actual, expected, tolerance = 1e-8) {
    actual.forEach((n, i) => assert.ok(Math.abs(n-expected[i]) < tolerance, `${actual} != ${expected}`));
}

test('all four measured corners map to their field corners', () => {
    const c = config();
    for (const [raw, field] of [
        [[6680,2334],[0,60]], [[5110,5131],[0,0]],
        [[1246,5214],[144,0]], [[1361,2827],[144,60]]
    ]) {
        near(c.project(raw), field);
        near(c.unproject(...field), raw);
    }
});
test('map clicks round trip throughout the field, with consistent headings', () => {
    const c = config();
    for (let x=5; x<140; x+=10) for (let y=5; y<55; y+=5) {
        near(c.project(c.unproject(x,y)), [x,y]);
        const back=c.project(c.unproject(x,y));
        for (const [dx,dy,angle] of [[2,0,0],[0,2,90],[2,2,45],[-2,0,180]]) {
            const front=c.project(c.unproject(x+dx,y+dy));
            const heading=Math.atan2(front[1]-back[1],front[0]-back[0])*180/Math.PI;
            assert.ok(Math.abs(Math.abs(heading)-angle)<1e-8);
        }
    }
});
test('simulator keeps its synthetic coordinate system', () => {
    const c = config('?sim=1');
    near(c.project([1000,1000]), [0,0]);
    near(c.project([8000,8000]), [144,60]);
    near(c.unproject(72,30), [4500,4500]);
});
