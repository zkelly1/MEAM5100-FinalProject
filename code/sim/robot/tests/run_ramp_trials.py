"""Run repeatable full-physics ramp trials in an isolated Webots project."""
import argparse
import json
import os
import re
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def run(args):
    project = ROOT/'firmware/build/ramp-trials'/args.label
    controller = project/'controllers/ramp_probe'
    controller.mkdir(parents=True, exist_ok=True)
    (project/'worlds').mkdir(exist_ok=True)
    source = (ROOT/'controllers/robot_io/robot_io.py').read_text()
    source = source.replace('HERE = Path(__file__).resolve().parent', f'HERE = Path({str(ROOT / "controllers/robot_io")!r})')
    source = source.replace("int(os.environ.get('TEAM12_SIM_PORT', '8080'))", '0')
    setup = '''
    trials = [(side, y, target) for side in (-1, 1) for y in (-.2, .1, .4)
              for target in ('ramp', 'platform')]
    results = []
    trial = -1
    started = 0
    sent = False
    recovery_count = 0
    last_mode = None
    body = robot.getSelf()
    body.saveState('initial')
    def reset_trial():
        nonlocal trial, started, sent, firmware, previous_angles, travel, recovery_count, last_mode
        trial += 1
        if trial == len(trials):
            Path(REPORT).write_text(json.dumps(results, indent=2))
            robot.simulationQuit(0)
            return False
        side, y, target = trials[trial]
        body.loadState('initial')
        body.getField('translation').setSFVec3f([side*1.60, y, .001])
        body.getField('rotation').setSFRotation([0,0,1,0 if side == -1 else math.pi])
        body.resetPhysics()
        firmware.close()
        firmware = Firmware()
        previous_angles = [None, None]
        travel = [0.,0.]
        started = robot.getTime()
        sent = False
        recovery_count = 0
        last_mode = None
        return True
    reset_trial()
'''.replace('REPORT', repr(str(project/'results.json')))
    source = source.replace('    try:\n        while', setup+'    try:\n        while')
    source = source.replace('            request = exchange.take()', '''            request = None
            elapsed = now-started
            if elapsed > 1 and not sent:
                side, y, target = trials[trial]
                gx = side*.85 if target == 'ramp' else side*.2
                gy = .51
                goal = [round(1000+(gx/.0254+72)*7000/144), round(1000+(gy/.0254+30)*7000/60)]
                cmd = {'state': {'requested_state_idx': 1}, 'motor': {'leftRPM':0,'rightRPM':0},
                       'arms': {'swing': {'angleDegrees':90}, 'scoop': {'angleDegrees':SCOOP}},
                       'vive': {'goal': goal}, 'metadata': {'timestamp':12}}
                request = {'method':'POST', 'body':json.dumps(cmd)}
                sent = True
''')
    source = source.replace("                exchange.complete(request, (result['http_status'], result['http_body']))", '                pass')
    source = source.replace("            calibration = result['encoder_edges_per_turn']", '''            if sent and round(now*1000) % 100 == 0:
                data = json.loads(firmware.step(inputs, 'GET')['http_body'])
                mode = data['navigator']['mode_name']
                if mode == 'Stuck' and last_mode != 'Stuck':
                    recovery_count += 1
                last_mode = mode
                if mode in ('ArrivedAtDestination', 'NoPathFound') or elapsed >= 100:
                    results.append({'trial':trials[trial], 'mode':mode, 'seconds':elapsed,
                                    'position':list(position), 'goal':goal, 'attitude':list(attitude.getRollPitchYaw()),
                                    'path':data['navigator'].get('path', []),
                                    'recovery_count':recovery_count,
                                    'completed_recoveries':recovery_count - int(mode == 'Stuck')})
                    print('RAMP_TRIAL '+json.dumps(results[-1]), flush=True)
                    Path(REPORT).write_text(json.dumps(results, indent=2))
                    if not reset_trial():
                        break
                    continue
            calibration = result['encoder_edges_per_turn']'''.replace('REPORT', repr(str(project/'results.json'))))
    source = source.replace('elapsed >= 100', f'elapsed >= {args.timeout}').replace('SCOOP', str(args.scoop))
    source = source.replace('(-.2, .1, .4)', repr(tuple(args.start_ys)))
    source = source.replace('for side in (-1, 1)', f'for side in {tuple(args.sides)!r}')
    source = source.replace("for target in ('ramp', 'platform')", f'for target in {tuple(args.targets)!r}')
    source = source.replace('side*1.60', f'side*{args.start_x!r}')
    source = source.replace('gy = .51', f'gy = {args.ramp_y!r} if target == \"ramp\" else {args.platform_y!r}')
    source = source.replace('0 if side == -1 else math.pi',
                            f'(0 if side == -1 else math.pi) + math.radians({args.yaw_offset!r})')
    if args.cube:
        # Regulation cube, free to slide/tumble; place only once after servo settling.
        source = source.replace("(90-cfg['zero_degrees'])", f"(({args.scoop!r} if name == 'scoop' else 90)-cfg['zero_degrees'])")
        source = source.replace("    body.saveState('initial')", """    body.saveState('initial')
    cube = robot.getFromDef('CUBE_01')
    cube_mass = cube.getField('physics').getSFNode().getField('mass').getSFFloat()
    if abs(cube_mass-.01) > 1e-9:
        raise ValueError('Cube calibration requires the 10 gram course cube')
    cube_placed = False
    cube_prepared = False
    first_escape_s = None
    def cube_sample():
        relative = cube.getPose(body)
        local = [relative[3], relative[7], relative[11]]
        # Operational bay bounds, not a grasp or constraint. Include cube half-size.
        inside = .04 <= local[0] <= .14 and abs(local[1]-.009) <= .04445 and -.01 <= local[2] <= .09
        world_position = list(cube.getPosition())
        return {'position': world_position, 'robot_relative_position': local, 'mass_kg':cube_mass,
                'in_bay': inside, 'scoop_angle_degrees': -math.degrees(servo_positions['scoop'].getValue()),
                'on_platform': abs(world_position[0]) <= .4572 and .2667 <= world_position[1] <= .762 and world_position[2] >= .21}
""")
        source = source.replace('        trial += 1', '''        nonlocal cube_placed, cube_prepared, first_escape_s
        cube_placed = False
        cube_prepared = False
        first_escape_s = None
        trial += 1''')
        source = source.replace('            if elapsed > 1 and not sent:', '''            if not cube_prepared:
                request = {'method':'POST', 'body':json.dumps({
                    'state': {'requested_state_idx':0}, 'motor': {'leftRPM':0,'rightRPM':0},
                    'arms': {'swing': {'angleDegrees':90}, 'scoop': {'angleDegrees':CUBE_SCOOP}},
                    'vive': {'goal':None}, 'metadata': {'timestamp':1}})}
                cube_prepared = True
            if elapsed >= .8 and not cube_placed:
                pose = body.getPose()
                local = [.095, .009, .0254]
                cube.getField('translation').setSFVec3f([
                    pose[i*4+3] + sum(pose[i*4+j]*local[j] for j in range(3)) for i in range(3)])
                cube.getField('rotation').setSFRotation(body.getField('rotation').getSFRotation())
                cube.resetPhysics()
                cube_placed = True
            if elapsed > 1 and not sent:'''.replace('CUBE_SCOOP', str(args.scoop)))
        source = source.replace("                mode = data['navigator']['mode_name']", """                mode = data['navigator']['mode_name']
                cube_state = cube_sample()
                if not cube_state['in_bay'] and first_escape_s is None:
                    first_escape_s = elapsed""")
        source = source.replace("'recovery_count':recovery_count,", "'cube':cube_state, 'first_escape_s':first_escape_s, 'recovery_count':recovery_count,")
    if args.rear_first_start:
        source = source.replace('0 if side == -1 else math.pi', 'math.pi if side == -1 else 0')
    compile(source, 'ramp_probe.py', 'exec')
    (controller/'ramp_probe.py').write_text(source)
    world_root = ROOT.parent/'world'
    world = (world_root/'worlds/full_game_map.wbt').read_text()
    world = world.replace('../../robot/protos/', (ROOT/'protos').as_posix()+'/').replace('../textures/', (world_root/'textures').as_posix()+'/')
    world = world.replace('Team12Robot { translation', 'Team12Robot { controller "ramp_probe" translation')
    world = world.replace('controller "beacon_emitter"', 'controller "<none>"')
    dest = project/'worlds/trials.wbt'
    dest.write_text(world)
    (project/'results.json').unlink(missing_ok=True)
    (project/'settings.json').write_text(json.dumps({**vars(args), 'corridor_center_y_m': os.environ.get('TEAM12_RAMP_CORRIDOR_CENTER_Y_M', '.51'), 'corridor_width_m': os.environ.get('TEAM12_RAMP_CORRIDOR_WIDTH_M', '0'), 'corridor_entry_x_m': os.environ.get('TEAM12_RAMP_CORRIDOR_ENTRY_X_M', '1.50'), 'ramp_entry_exclusion_m': os.environ.get('TEAM12_RAMP_ENTRY_EXCLUSION_M', 'read generated mapInfo.h'), 'navigation_header': (ROOT.parents[1]/'src/robot/src/states/autonomous_navigate.h').read_text(), 'map_header': (ROOT.parents[1]/'src/robot/src/data/mapInfo.h').read_text()}, indent=2))
    with (project/'webots.log').open('w') as log:
        result = subprocess.run([args.webots, '--batch', '--mode=fast', '--no-rendering', '--minimize', '--stdout', '--stderr', str(dest)], stdout=log, stderr=subprocess.STDOUT)
    report = project/'results.json'
    print(report)
    if result.returncode:
        raise SystemExit(result.returncode)
    if not report.exists() or len(json.loads(report.read_text())) != len(args.sides) * len(args.targets) * len(args.start_ys):
        raise SystemExit('Incomplete trial run; inspect webots.log')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--webots', default='/Applications/Webots.app/Contents/MacOS/webots')
    p.add_argument('--label', default='baseline')
    p.add_argument('--timeout', type=float, default=100)
    p.add_argument('--scoop', type=float, help='Initial scoop command; defaults to tucked (0) for cube trials, otherwise 90')
    p.add_argument('--cube', action='store_true', help='Place a free 2-inch cube in the front bay after settling and track retention')
    p.add_argument('--forward-rpm', type=float, help='Temporarily override navigation forward RPM')
    p.add_argument('--reverse', action='store_true', help='Temporarily navigate backward using the back Vive receiver')
    p.add_argument('--rear-first-start', action='store_true', help='Start with the rear facing into the field')
    p.add_argument('--start-x', type=float, default=1.60)
    p.add_argument('--start-ys', type=float, nargs='+', default=[-.2, .1, .4])
    p.add_argument('--sides', type=int, choices=[-1,1], nargs='+', default=[-1,1])
    p.add_argument('--targets', choices=['ramp','platform'], nargs='+', default=['ramp','platform'])
    p.add_argument('--ramp-y', type=float, default=.51)
    p.add_argument('--platform-y', type=float, default=.51)
    p.add_argument('--yaw-offset', type=float, default=0)
    args = p.parse_args()
    if args.scoop is None:
        args.scoop = 0 if args.cube else 90
    header = ROOT.parents[1]/'src/robot/src/states/autonomous_navigate.h'
    original = header.read_text()
    navigation = header.with_suffix('.cpp')
    original_navigation = navigation.read_text()
    if args.forward_rpm is not None and not 0 < args.forward_rpm <= 100:
        p.error('--forward-rpm must be greater than zero and at most 100')
    try:
        if args.forward_rpm is not None:
            updated, count = re.subn(r'(NAV_FORWARD_SPEED_RPM = )[0-9.]+f',
                                     lambda m: m[1]+f'{args.forward_rpm:.6f}f', original)
            if count != 1:
                raise ValueError('Expected one navigation speed setting')
            header.write_text(updated)
        if args.reverse:
            modified = original_navigation.replace('position.front', 'position.back')
            modified = modified.replace('targetHeading - position.heading',
                                        'targetHeading - (position.heading + 180.0f)')
            modified = modified.replace('= forwardRpm - turnRpm', '= -forwardRpm - turnRpm')
            modified = modified.replace('= forwardRpm + turnRpm', '= -forwardRpm + turnRpm')
            navigation.write_text(modified)
        run(args)
    finally:
        if args.reverse:
            navigation.write_text(original_navigation)
        if args.forward_rpm is not None:
            header.write_text(original)


if __name__ == '__main__':
    main()
