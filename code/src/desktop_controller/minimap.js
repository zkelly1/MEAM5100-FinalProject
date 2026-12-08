(() => {
    const config = window.ROBOT_MAP_CONFIG;
    const robot = document.getElementById('map_robot');
    const status = document.getElementById('map_status');
    const finite = Number.isFinite;
    const pair = p => Array.isArray(p) && p.length === 2 && p.every(finite);
    const attrs = (id, values) => Object.entries(values).forEach(([k,v]) => document.getElementById(id).setAttribute(k,v));
    let staleTimer;
    let beaconTimer;
    const showBeacons = beacon => {
        const red = beacon?.clamped_25hz === 25;
        const blue = beacon?.clamped_662hz === 662;
        attrs('map_goal_red', {'data-detected': String(red)});
        attrs('map_goal_blue', {'data-detected': String(blue)});
        document.getElementById('map_beacon_status').textContent =
            red && blue ? 'Goals: red 25 Hz + blue 662 Hz detected.' :
            red ? 'Red goals · 25 Hz detected' : blue ? 'Blue goals · 662 Hz detected' : 'Goals: no beacon detected.';
    };
    // Use the same calibration in both directions so clicks and typed goals agree.
    const calibrationValid = () => {
        const m = config.viveToField;
        return Array.isArray(m) && m.length === 6 && m.every(finite)
            && Math.abs(m[0] * m[4] - m[1] * m[3]) >= 1e-12;
    };
    const project = p => {
        const m = config.viveToField;
        return [m[0] * p[0] + m[1] * p[1] + m[2], m[3] * p[0] + m[4] * p[1] + m[5]];
    };
    const fieldToVive = (x, y) => {
        const m = config.viveToField;
        const determinant = m[0] * m[4] - m[1] * m[3];
        return [
            Math.round(((x - m[2]) * m[4] - m[1] * (y - m[5])) / determinant),
            Math.round((m[0] * (y - m[5]) - (x - m[2]) * m[3]) / determinant)
        ];
    };
    const goalStatus = document.getElementById('map_goal_status');
    const grid = config.navigationGrid;
    const blocked = new Set(grid.blockedCells.map(([x,y]) => `${x},${y}`));
    const blockedPoint = ([x,y]) => blocked.has(`${Math.floor((x-grid.origin[0])/grid.unitsPerCell)},${Math.floor((y-grid.origin[1])/grid.unitsPerCell)}`);
    if (calibrationValid()) {
        const tiles = grid.blockedCells.map(([x,y]) => {
            const [a,b] = project([grid.origin[0]+x*grid.unitsPerCell,grid.origin[1]+y*grid.unitsPerCell]);
            const [c,d] = project([Math.min(8000,grid.origin[0]+(x+1)*grid.unitsPerCell),Math.min(8000,grid.origin[1]+(y+1)*grid.unitsPerCell)]);
            return `M${a} ${b}H${c}V${d}H${a}Z`;
        }).join(' ');
        attrs('map_blocked', {d: tiles});
    }
    const marker = document.getElementById('map_selected_goal');
    const map = document.getElementById('field_map');
    const field = document.getElementById('map_coordinates');
    const goals = map.querySelectorAll('[data-field-goal]');
    function selectFieldGoal(event) {
        if (document.getElementById('map_card').dataset.manualGoal !== 'true') return;
        const goal = event.target.closest('[data-field-goal]');
        if (!goal || !calibrationValid()) return;
        const box = goal.getBBox();
        map.dispatchEvent(new CustomEvent('field-goal-selected', { detail: {
            value: goal.dataset.fieldGoal,
            name: goal.getAttribute('aria-label'),
            coordinates: fieldToVive(box.x + box.width / 2, box.y + box.height / 2)
        }}));
    }
    map.addEventListener('keydown', event => {
        if ((event.key === 'Enter' || event.key === ' ') && event.target.matches('[data-field-goal]')) {
            event.preventDefault();
            selectFieldGoal(event);
        }
    });
    map.addEventListener('click', selectFieldGoal);
    map.addEventListener('click', event => {
        if (document.getElementById('map_card').dataset.selectable !== 'true') return;
        if (!calibrationValid()) {
            goalStatus.textContent = 'Map calibration is unavailable. Enter the goal coordinates manually.';
            return;
        }
        // The field group includes the SVG scaling and the upward-pointing Y axis.
        const matrix = field.getScreenCTM();
        if (!matrix) return;
        const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(matrix.inverse());
        if (point.x < 0 || point.x > 144 || point.y < 0 || point.y > 60) return;
        map.dispatchEvent(new CustomEvent('goal-selected', { detail: fieldToVive(point.x, point.y) }));
    });

    // Decode each planner cell into Vive coordinates before applying field calibration.
    // Use the cell's lower bound, matching the planner's floor-based conversion.
    const showPath = (navigator, preview = false) => {
        attrs('map_route', { visibility: 'hidden' });
        attrs('map_path', { points: '' });
        const label = document.getElementById('map_path_status');
        const path = navigator?.path;
        label.textContent = 'No planned path received.';
        if (!navigator || navigator.mode_name === 'AutoNAV_OFF') return;
        if (navigator.mode_name === 'NoPathFound' || path?.[0] === -2147483647) {
            label.textContent = 'No route found: the start or goal may be blocked or disconnected. Move to open space or choose another goal.';
            return;
        }
        if (!Array.isArray(path) || !path.length) {
            label.textContent = navigator.mode_name === 'Planning' ? 'Planning — waiting for a path.' : 'No planned path received.';
            return;
        }
        const grid = config.navigationGrid;
        if (!calibrationValid() || !grid || !pair(grid.origin) ||
            !Number.isInteger(grid.width) || grid.width <= 0 ||
            !Number.isInteger(grid.height) || grid.height <= 0 ||
            !finite(grid.unitsPerCell) || grid.unitsPerCell <= 0 ||
            !path.every(id => Number.isInteger(id) && id >= 0 && id < grid.width * grid.height)) {
            label.textContent = 'Cannot display path: check grid configuration and received cell IDs.';
            return;
        }
        const points = path.map(id => project([
            Math.min(8000, grid.origin[0] + ((id % grid.width) + .5) * grid.unitsPerCell),
            Math.min(8000, grid.origin[1] + (Math.floor(id / grid.width) + .5) * grid.unitsPerCell)
        ]));
        attrs('map_path', { points: points.map(p => p.join(',')).join(' ') });
        attrs('map_path_start', { cx: points[0][0], cy: points[0][1] });
        const last = points[points.length - 1];
        attrs('map_path_goal', { cx: last[0], cy: last[1] });
        attrs('map_route', { visibility: 'visible' });
        label.textContent = `${preview ? 'Sample path · Demo only' : 'Received planned path'} · ${path.length} cells · Teal: route, filled: start, ring: destination.`;
    };

    window.robotMap = {
        setGoalMode(manualGoal) {
            map.setAttribute('role', manualGoal ? 'group' : 'img');
            map.setAttribute('aria-label', manualGoal ? 'Select a field goal' : 'Field map');
            for (const goal of goals) goal.setAttribute('tabindex', manualGoal ? '0' : '-1');
        },
        setGoal(coordinates) {
            marker.setAttribute('visibility', 'hidden');
            if (!pair(coordinates)) {
                goalStatus.textContent = 'Click the map or enter coordinates to choose a goal.';
                return;
            }
            if (!calibrationValid()) {
                goalStatus.textContent = 'Map calibration is unavailable. The entered goal is still available to send.';
                return;
            }
            const [x, y] = project(coordinates);
            if (x < -1e-8 || x > 144 + 1e-8 || y < -1e-8 || y > 60 + 1e-8) {
                goalStatus.textContent = 'The entered goal is outside the displayed field.';
                return;
            }
            marker.setAttribute('transform', `translate(${x} ${y})`);
            marker.setAttribute('visibility', 'visible');
            goalStatus.textContent = `Selected goal: X ${coordinates[0]} · Y ${coordinates[1]}`;
            goalStatus.textContent += blockedPoint(coordinates) ? ' · Blocked by planner clearance—choose an unshaded point.' : ' · Click Apply State to navigate.';
        },
        reset() {
            clearTimeout(staleTimer);
            clearTimeout(beaconTimer);
            showBeacons(null);
            showPath(null);
            robot.setAttribute('visibility','hidden');
            status.textContent = 'Waiting for calibrated Vive telemetry.';
        },
        update(response) {
            clearTimeout(staleTimer);
            clearTimeout(beaconTimer);
            showBeacons(response.beacon);
            showPath(response.navigator, response.preview);
            if (!response.preview) beaconTimer = setTimeout(() => showBeacons(null), 5000);
            robot.setAttribute('visibility','hidden');
            const m = config.viveToField;
            if (!Array.isArray(m) || m.length !== 6 || !m.every(finite) ||
                Math.abs(m[0]*m[4]-m[1]*m[3]) < 1e-12 ||
                ![config.bodyLength,config.bodyWidth,config.armsLength].every(n => finite(n) && n > 0) ||
                !pair(config.bodyCenter) || !pair(config.armsPivot)) {
                status.textContent = 'Field calibration and robot dimensions required.';
                return;
            }
            const front = response.vive?.vive_front_position_x_y;
            const back = response.vive?.vive_back_position_x_y;
            if (!pair(front) || !pair(back) || !finite(response.vive.heading) ||
                front.some(n => n <= 0) || back.some(n => n <= 0)) {
                status.textContent = 'No valid Vive pose.';
                return;
            }
            const f=project(front), b=project(back);
            const x=(f[0]+b[0])/2, y=(f[1]+b[1])/2;
            if (Math.hypot(f[0]-b[0],f[1]-b[1]) < .001) { status.textContent='Heading unavailable.'; return; }
            // Transform the receiver baseline too: raw heading is in Vive coordinates.
            const heading=Math.atan2(f[1]-b[1],f[0]-b[0])*180/Math.PI;
            robot.setAttribute('transform',`translate(${x} ${y}) rotate(${heading})`);
            attrs('map_body',{x:config.bodyCenter[0]-config.bodyLength/2,y:config.bodyCenter[1]-config.bodyWidth/2,width:config.bodyLength,height:config.bodyWidth,rx:1});
            const nose=config.bodyCenter[0]+config.bodyLength/2;
            attrs('map_front',{d:`M${nose-2} ${config.bodyCenter[1]+2} L${nose} ${config.bodyCenter[1]} L${nose-2} ${config.bodyCenter[1]-2}`});
            const angle=response.arms?.swing?.requestedAngleDegrees;
            const valid=finite(angle) && angle>=0 && angle<=180;
            // Match the main view: the former 180-degree endpoint is now tucked 0.
            const theta=(180-angle)*Math.PI/180, [px,py]=config.armsPivot;
            attrs('map_arms',{x1:px,y1:py,x2:px+config.armsLength*Math.cos(theta),y2:py+config.armsLength*Math.sin(theta),visibility:valid?'visible':'hidden'});
            robot.setAttribute('visibility','visible');
            status.textContent=`X ${x.toFixed(1)} in · Y ${y.toFixed(1)} in · ${heading.toFixed(1)}°${x<0||x>144||y<0||y>60?' · Outside field':''}${valid?'':' · Arms unavailable'}`;
            if (!response.preview) staleTimer=setTimeout(()=>{ robot.setAttribute('visibility','hidden'); status.textContent='Vive pose stale — refresh telemetry.'; },5000);
        }
    };
    window.robotMap.update({preview:true, vive:{vive_front_position_x_y:[4700,4800],vive_back_position_x_y:[4300,4200],heading:56},arms:{swing:{requestedAngleDegrees:55},scoop:{}}});
    status.textContent="Sample pose - Placeholder geometry";
})();
