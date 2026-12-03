"""Compare tucked-scoop, 10 g cube approaches on the successful corridor map.

Serial experiments restore the original map and navigation speed on exit.
Run with --webots /path/to/webots. Detailed settings remain in firmware/build.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', required=True)
    parser.add_argument('--rpms', type=float, nargs='+', default=[30, 60])
    args = parser.parse_args()
    maps = [ROOT/'code/src/robot/src/data/mapInfo.h',
            ROOT/'code/src/desktop_controller/navigation-grid.js']
    original = {path: path.read_bytes() for path in maps}
    env = {**os.environ, 'TEAM12_RAMP_ENTRY_EXCLUSION_M':'0',
           'TEAM12_RAMP_CORRIDOR_WIDTH_M':'.02',
           'TEAM12_RAMP_CORRIDOR_CENTER_Y_M':'.55',
           'TEAM12_RAMP_CORRIDOR_ENTRY_X_M':'1.50'}
    outcome = {'cube_mass_kg':.01, 'cube_size_m':.0508,
               'initial_cube_local_m':[.095,.009,.0254], 'scoop_degrees':0,
               'corridor_width_m':.02, 'corridor_center_y_m':.55,
               'trial_timeout_s':45, 'variants':{}, 'summary':{}}
    report = ROOT/'calibration/robot_clearance/media/cube-approach-trials.json'
    try:
        subprocess.run([sys.executable, str(ROOT/'code/sim/world/generate_map_obstacles.py')], env=env, check=True)
        for rpm in args.rpms:
            label = f'cube-tucked-{rpm:g}rpm'
            subprocess.run([sys.executable, str(ROOT/'code/sim/robot/tests/run_ramp_trials.py'),
                            '--webots',args.webots,'--label',label,'--cube','--scoop','0',
                            '--targets','platform','--start-ys','-.2','.4','.55',
                            '--platform-y','.51','--timeout','45','--forward-rpm',str(rpm)], env=env, check=True)
            results = ROOT/'code/sim/robot/firmware/build/ramp-trials'/label/'results.json'
            outcome['variants'][label] = json.loads(results.read_text())
            rows = outcome['variants'][label]
            outcome['summary'][label] = {
                'trials':len(rows),
                'robot_arrivals':sum(row['mode']=='ArrivedAtDestination' for row in rows),
                'cube_deliveries':sum(row['mode']=='ArrivedAtDestination' and row['cube']['in_bay']
                                      and row['cube']['on_platform'] and row['first_escape_s'] is None for row in rows)}
            report.write_text(json.dumps(outcome, indent=2)+'\n')
    finally:
        for path, data in original.items():
            path.write_bytes(data)


if __name__ == '__main__':
    main()
