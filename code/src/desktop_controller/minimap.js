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
    window.robotMap = {
        reset() {
            clearTimeout(staleTimer);
            clearTimeout(beaconTimer);
            showBeacons(null);
            robot.setAttribute('visibility','hidden');
            status.textContent = 'Waiting for calibrated Vive telemetry.';
        },
        update(response) {
            clearTimeout(staleTimer);
            clearTimeout(beaconTimer);
            showBeacons(response.beacon);
            if (!response.preview) beaconTimer = setTimeout(() => showBeacons(null), 5000);
            robot.setAttribute('visibility','hidden');
            const m = config.viveToField;
            if (!Array.isArray(m) || m.length !== 6 || !m.every(finite) ||
                Math.abs(m[0]*m[4]-m[1]*m[3]) < 1e-12 ||
                ![config.bodyLength,config.bodyWidth,config.whiskerLength].every(n => finite(n) && n > 0) ||
                !pair(config.bodyCenter) || !pair(config.whiskerPivot)) {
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
            const project = p => [m[0]*p[0]+m[1]*p[1]+m[2],m[3]*p[0]+m[4]*p[1]+m[5]];
            const f=project(front), b=project(back);
            const x=(f[0]+b[0])/2, y=(f[1]+b[1])/2;
            if (Math.hypot(f[0]-b[0],f[1]-b[1]) < .001) { status.textContent='Heading unavailable.'; return; }
            // Transform the receiver baseline too: raw heading is in Vive coordinates.
            const heading=Math.atan2(f[1]-b[1],f[0]-b[0])*180/Math.PI;
            robot.setAttribute('transform',`translate(${x} ${y}) rotate(${heading})`);
            attrs('map_body',{x:config.bodyCenter[0]-config.bodyLength/2,y:config.bodyCenter[1]-config.bodyWidth/2,width:config.bodyLength,height:config.bodyWidth,rx:1});
            const nose=config.bodyCenter[0]+config.bodyLength/2;
            attrs('map_front',{d:`M${nose-2} ${config.bodyCenter[1]+2} L${nose} ${config.bodyCenter[1]} L${nose-2} ${config.bodyCenter[1]-2}`});
            const angle=response.whisker?.requestedAngleDegrees;
            const valid=finite(angle) && angle>=0 && angle<=180;
            // Servo 0=left, 90=forward, 180=right, matching the main robot view.
            const theta=(90-angle)*Math.PI/180, [px,py]=config.whiskerPivot;
            attrs('map_whisker',{x1:px,y1:py,x2:px+config.whiskerLength*Math.cos(theta),y2:py+config.whiskerLength*Math.sin(theta),visibility:valid?'visible':'hidden'});
            robot.setAttribute('visibility','visible');
            status.textContent=`X ${x.toFixed(1)} in · Y ${y.toFixed(1)} in · ${heading.toFixed(1)}°${x<0||x>144||y<0||y>60?' · Outside field':''}${valid?'':' · Whisker unavailable'}`;
            if (!response.preview) staleTimer=setTimeout(()=>{ robot.setAttribute('visibility','hidden'); status.textContent='Vive pose stale — refresh telemetry.'; },5000);
        }
    };
    window.robotMap.update({preview:true, vive:{vive_front_position_x_y:[4700,4800],vive_back_position_x_y:[4300,4200],heading:56},whisker:{requestedAngleDegrees:55}});
    status.textContent="Sample pose - Placeholder geometry";
})();
