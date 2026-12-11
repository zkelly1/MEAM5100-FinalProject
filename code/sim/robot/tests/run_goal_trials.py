"""Replay the four loaded goal routes in Webots and check the preloaded cube scores."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROBOT = Path(__file__).resolve().parents[1]
WORLD = ROBOT.parent / 'world'
# Axle center in meters, then degrees counterclockwise from facing the opposite end.
STARTS = {
    'red low': (1.67, -.28, -4.65),
    'blue low': (-1.67, -.24, 4.25),
    'red high': (1.67, .51, 12),
    'blue high': (-1.67, .65, -12),
}


def start_yaw(goal):
    inward = math.pi if STARTS[goal][0] > 0 else 0
    return inward + math.radians(STARTS[goal][2])


def trial_pose(goal, method):
    if method == 'naive':
        x, y, _ = STARTS[goal]
        return x, y, .001, start_yaw(goal)

    # Start loaded on the playing surface, one short navigation leg from the approach.
    side = -1 if goal.startswith('red') else 1
    if goal.endswith('low'):
        return side*1.40, side*.025, .001, math.radians(175.35 if side < 0 else -4.65)
    return side*.38735, .59, .217, -math.pi/2


def controller(goal, output, method="naive"):
    sys.path.insert(0, str(ROBOT / 'controllers/robot_io'))
    import robot_io

    robot = robot_io.Robot()
    body = robot.getSelf()
    cube = robot.getFromDef('CUBE_01')
    side = -1 if goal.startswith('red') else 1
    high = goal.endswith('high')
    dimensions = json.loads((WORLD / 'config/field.json').read_text())
    inch = .0254
    end_x = dimensions['measured']['field_length'] * inch / 2
    opening = dimensions['measured']['low_goal_width'] * inch
    sill = dimensions['assumed']['low_goal_sill_height'] * inch
    if high:
        floor = robot.getFromDef(goal.upper().replace(' ', '_') + '_GOAL_FLOOR')
        cx, cy, cz = floor.getPosition()
    entry = None
    finished = False

    class GoalTrial:
        def take(self):
            nonlocal entry
            ms = round(robot.getTime() * 1000)
            if ms == 800:
                # Place the regulation cube in the tucked bay once, then let physics move it.
                pose = body.getPose()
                local = (.095, .009, .0254)
                cube.getField('translation').setSFVec3f([
                    pose[i*4+3] + sum(pose[i*4+j]*value for j, value in enumerate(local))
                    for i in range(3)])
                cube.getField('rotation').setSFRotation([0, 0, 1, trial_pose(goal, method)[3]])
                cube.resetPhysics()
            if ms in (100, 1000):
                cmd = {'state': {'requested_state_idx': 3 if ms == 1000 else 0,
                                 'args': {'method': method, 'goal': goal}},
                       'motor': {'leftRPM': 0, 'rightRPM': 0},
                       'arms': {'swing': {'angleDegrees': 0}, 'scoop': {'angleDegrees': 0}},
                       'metadata': {'timestamp': ms}}
                return {'method': 'POST', 'body': json.dumps(cmd)}

            x, y, z = cube.getPosition()
            if high:
                # Require the cube to settle in the bin, one cube radius above its floor.
                radius = dimensions['measured']['cube_size'] * inch / 2
                center_z = cz + dimensions['assumed']['goal_wall_thickness'] * inch / 2 + radius
                in_goal = (abs(x-cx) < dimensions['measured']['high_goal_width']*inch/2-radius
                           and abs(y-cy) < dimensions['measured']['high_goal_depth']*inch/2-radius
                           and abs(z-center_z) < .004)
                if not in_goal:
                    entry = None
            else:
                # There is no catch bin outside the low notch. Record the outward crossing.
                in_goal = end_x <= side*x < end_x + .01 and abs(y) < opening/2 and z > sill
            if in_goal and entry is None and ms > 1000:
                entry = {'seconds_from_start': (ms-1000)/1000, 'cube_xyz_m': [x, y, z]}
            if ms == (11000 if method == 'a*' else 23000):
                scored = entry is not None and (finished or method == 'naive')
                if high and scored:
                    scored = entry['seconds_from_start'] < 21.5
                output.write_text(json.dumps({'goal': goal, 'scored': scored, 'entry': entry,
                                              'final_cube_xyz_m': [x, y, z]}))
                robot.simulationQuit(0)
            if method == 'a*' and ms > 1000 and ms % 100 == 0:
                return {'method': 'GET', 'body': ''}
            return None

        def complete(self, request, result):
            nonlocal finished
            if request['method'] == 'GET':
                state = json.loads(result[1])['state']
                finished |= state['current_state_idx'] == 0 and state['previous_state_idx'] == 3
            elif result[0] != 202:
                raise RuntimeError(result)

    robot_io.Robot = lambda: robot
    robot_io.Exchange = GoalTrial
    os.environ['TEAM12_SIM_PORT'] = '0'
    robot_io.main()


def run(webots, goal, project, method="naive"):
    project = project / goal.replace(' ', '_')
    probe = project / 'controllers/goal_probe'
    probe.mkdir(parents=True)
    worlds = project / 'worlds'
    worlds.mkdir()
    output = project / 'result.json'
    (probe / 'goal_probe.py').write_text(
        f'import sys\nsys.path.insert(0, {str(Path(__file__).resolve().parent)!r})\n'
        f'from pathlib import Path\nfrom run_goal_trials import controller\ncontroller({goal!r}, Path({str(output)!r}), {method!r})\n')
    world = (WORLD / 'worlds/full_game_map.wbt').read_text()
    world = world.replace('../../robot/protos/', str(ROBOT/'protos')+'/')
    world = world.replace('../textures/', str(WORLD/'textures')+'/')
    world = world.replace('controller "beacon_emitter"', 'controller "<none>"')
    x, y, z, yaw = trial_pose(goal, method)
    world, count = re.subn(r'Team12Robot \{ translation [^}]+}', f'Team12Robot {{ controller "goal_probe" '
                           f'translation {x} {y} {z} rotation 0 0 1 {yaw} }}', world)
    if count != 1:
        raise ValueError('Expected one robot start in the full game world')
    dest = worlds / 'goal.wbt'
    dest.write_text(world)
    subprocess.run([webots, '--batch', '--mode=fast', '--no-rendering', '--minimize',
                    '--stdout', '--stderr', str(dest)], check=True, timeout=200)
    return json.loads(output.read_text())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', default='/Applications/Webots.app/Contents/MacOS/webots')
    parser.add_argument('--method', choices=['naive', 'a*'], default='naive')
    parser.add_argument('--goal', choices=STARTS, action='append')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='team12-goal-trials-') as tmp:
        results = [run(args.webots, goal, Path(tmp), args.method) for goal in (args.goal or STARTS)]
    print(json.dumps(results, indent=2))
    sys.exit(0 if all(result['scored'] for result in results) else 1)
