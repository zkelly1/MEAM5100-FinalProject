"""Batch hill-circuit tuning in an isolated firmware copy; production is untouched.

All cases use the same physical model and 60-second deadline. Success requires
ordered east/north/west/return gates AND blue ascent/platform/red descent/west floor.
"""
import argparse, ctypes, importlib.util, json, os, re, shutil, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BUILD = ROOT/'code/sim/robot/firmware/build/hill-tuning'

PARAMS = ['speed','ratio','turn','front','clear','side_min','side_max','delta','upper','stuck_ms','recovery_ms']
DEFAULT = dict(speed=60,ratio=.8,turn=40,front=100,clear=200,side_min=80,side_max=150,delta=30,upper=0,stuck_ms=1000,recovery_ms=3000)

SETUP = r"""
    import ctypes
    cases = json.loads(Path(CASES).read_text())
    output = Path(OUTPUT)
    body = robot.getSelf()
    body.saveState('trial_start')
    results = []
    trial = -1
    started = 0
    sent = False
    next_sample = 0
    rows, gates, hill = [], [], []
    def reset_trial():
        nonlocal trial, firmware, previous_angles, travel, started, sent, rows, gates, hill, next_sample
        trial += 1
        if trial >= len(cases):
            robot.simulationQuit(0)
            return False
        body.loadState('trial_start')
        body.getField('translation').setSFVec3f(cases[trial].get('start',[-1.1,-.5,.001]))
        body.getField('rotation').setSFRotation([0,0,1,math.radians(cases[trial].get('yaw',0))])
        body.resetPhysics()
        firmware.close()
        firmware = Firmware()
        values = (ctypes.c_double*11)(*[cases[trial][key] for key in PARAM_NAMES])
        firmware.lib.calibration_configure.argtypes = [ctypes.POINTER(ctypes.c_double)]
        firmware.lib.calibration_configure(values)
        previous_angles = [None,None]
        travel = [0.,0.]
        rows, gates, hill = [], [], []
        started = robot.getTime()
        next_sample = 0
        sent = False
        return True
    reset_trial()
"""
REQUEST = r"""            request = None
            elapsed = now-started
            if elapsed >= 1 and not sent:
                request = {'method':'POST','body':json.dumps({
                    'state':{'requested_state_idx':2},'motor':{'leftRPM':0,'rightRPM':0},
                    'arms':{'swing':{'angleDegrees':0},'scoop':{'angleDegrees':0}},
                    'vive':{'goal':None},'metadata':{'timestamp':1}})}
                sent = True
"""
SAMPLE = r"""            if elapsed + 1e-8 >= next_sample:
                next_sample += .1
                x,y,z = position
                row = {'time_s':elapsed,'position':list(position),'attitude':list(attitude.getRollPitchYaw()),
                       'status':result['status'],'distance':inputs['distance'],
                       'rpm':[d/(step/1000)*30/math.pi for d in deltas]}
                rows.append(row)
                if elapsed >= 1:
                    conditions = [('east',x>1.3),('north',y>.35),('west',x<-1.3),('return',x>=-1.1 and y<-.35)]
                    if len(gates)<4 and conditions[len(gates)][1]:
                        gates.append({'name':conditions[len(gates)][0],'seconds':elapsed-1,'position':list(position)})
                    conditions = [('blue_ascent',.4572<x<1.4097 and y>.2667 and z>.08),
                        ('platform',abs(x)<.4572 and y>.2667 and z>.18),
                        ('red_descent',-1.4097<x<-.4572 and y>.2667 and z>.08),
                        ('west_floor',x<-1.4097 and z<.04)]
                    if len(hill)<4 and conditions[len(hill)][1]:
                        hill.append({'name':conditions[len(hill)][0],'seconds':elapsed-1,'position':list(position)})
                success = len(gates)==4 and len(hill)==4
                if success or elapsed >= 61:
                    report = {'case':cases[trial], 'passed':success and elapsed-1<60,
                              'seconds':elapsed-1,'gates':gates,'hill':hill,
                              'max_z':max(r['position'][2] for r in rows),'final':row,
                              'stuck_samples':sum(r['status']=='STUCK' for r in rows)}
                    results.append(report)
                    (output/'results.json').write_text(json.dumps(results,indent=2))
                    (output/(cases[trial]['name']+'-telemetry.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
                    print('HILL_TUNING '+json.dumps(report),flush=True)
                    if not reset_trial(): break
                    continue
"""


def prepare():
    repo = BUILD/'snapshot'
    for relative in ['code/src/robot','code/sim/robot/firmware']:
        src = ROOT/relative
        dest = repo/relative
        shutil.copytree(src,dest,dirs_exist_ok=True,ignore=shutil.ignore_patterns('build','__pycache__'))
    h = repo/'code/src/robot/src/states/autonomous_wall_follow.h'
    s=h.read_text()
    for line in s.splitlines():
        if 'constexpr' in line and 'WALL_FOLLOWING_' in line:
            s=s.replace(line,line.replace('constexpr','inline'))
    s+='\ninline unsigned short CALIBRATION_SIDE_DELTA = 30;\ninline bool CALIBRATION_UPPER_FRONT = false;\n'
    h.write_text(s)
    cpp=h.with_suffix('.cpp');s=cpp.read_text()
    s=s.replace('constexpr uint16_t SIDE_DISTANCE_DELTA_MM = 30;', 'const uint16_t SIDE_DISTANCE_DELTA_MM = CALIBRATION_SIDE_DELTA;')
    s=s.replace('WALL_FOLLOWING_USE_UPPER_FRONT ? distance.frontTop : distance.frontBottom',
                'CALIBRATION_UPPER_FRONT ? distance.frontTop : distance.frontBottom')
    cpp.write_text(s)
    runtime=repo/'code/sim/robot/firmware/runtime.cpp'
    with runtime.open('a') as f:
        f.write(r"""
#include "src/states/autonomous_wall_follow.h"
extern "C" void calibration_configure(const double* p) {
    WALL_FOLLOWING_FOLLOWING_SPEED={float(p[0]),float(p[0])};
    WALL_FOLLOWING_TOO_CLOSE_SPEED={float(p[0]*p[1]),float(p[0])};
    WALL_FOLLOWING_FINDING_WALL_SPEED={float(p[0]),float(p[0]*p[1])};
    WALL_FOLLOWING_PATH_BLOCKED_SPEED={float(-p[2]),float(p[2])};
    WALL_FOLLOWING_FRONT_DISTANCE_MM=p[3]; WALL_FOLLOWING_FRONT_CLEAR_DISTANCE_MM=p[4];
    WALL_FOLLOWING_SIDE_MIN_DISTANCE_MM=p[5]; WALL_FOLLOWING_SIDE_MAX_DISTANCE_MM=p[6];
    CALIBRATION_SIDE_DELTA=p[7]; CALIBRATION_UPPER_FRONT=p[8]!=0;
    WALL_FOLLOWING_BECOME_STUCK_CHECK_INTERVAL_MS=p[9]; WALL_FOLLOWING_RECOVERY_TIME_MS=p[10];
}
""")
    return repo


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--webots',required=True)
    p.add_argument('--cases',type=Path,required=True)
    p.add_argument('--label',required=True)
    a=p.parse_args()
    cases=[{**DEFAULT,**row} for row in json.loads(a.cases.read_text())]
    output=BUILD/a.label; output.mkdir(parents=True,exist_ok=True)
    cases_path=output/'cases.json';cases_path.write_text(json.dumps(cases,indent=2))
    repo=prepare()
    controller=output/'controllers/tuning_probe';controller.mkdir(parents=True,exist_ok=True)
    (output/'worlds').mkdir(exist_ok=True)
    source=(ROOT/'code/sim/robot/controllers/robot_io/robot_io.py').read_text()
    source=source.replace('HERE = Path(__file__).resolve().parent',f"HERE = Path({str(ROOT/'code/sim/robot/controllers/robot_io')!r})")
    source=source.replace('from native import Firmware',f"import native\nnative.ROOT = Path({str(repo/'code/sim/robot/firmware')!r})\nfrom native import Firmware")
    source=source.replace("int(os.environ.get('TEAM12_SIM_PORT', '8080'))",'0')
    setup=SETUP.replace('CASES',repr(str(cases_path))).replace('OUTPUT',repr(str(output))).replace('PARAM_NAMES',repr(PARAMS))
    source=source.replace('    try:\n        while',setup+'    try:\n        while')
    source=source.replace('            request = exchange.take()',REQUEST)
    source=source.replace("exchange.complete(request, (result['http_status'], result['http_body']))",'pass')
    source=source.replace("            calibration = result['encoder_edges_per_turn']",SAMPLE+"            calibration = result['encoder_edges_per_turn']")
    compile(source,'tuning_probe.py','exec');(controller/'tuning_probe.py').write_text(source)
    world=(ROOT/'code/sim/world/worlds/wall_following_map.wbt').read_text().replace('Team12Robot {','Team12Robot { controller "tuning_probe"',1)
    world=re.sub(r'"(\.\./[^"\n]+)"',lambda m:'"'+(ROOT/'code/sim/world/worlds'/m[1]).resolve().as_posix()+'"',world)
    dest=output/'worlds/tuning.wbt';dest.write_text(world)
    (output/'results.json').unlink(missing_ok=True)
    with (output/'webots.log').open('w') as log:
        subprocess.run([a.webots,'--batch','--mode=fast','--no-rendering','--minimize','--stdout','--stderr',str(dest)],stdout=log,stderr=subprocess.STDOUT,check=True,timeout=1800)
    rows=json.loads((output/'results.json').read_text())
    if len(rows)!=len(cases):raise RuntimeError('Incomplete suite')
    report=HERE/'media'/f'tuning-{a.label}.json'
    report.write_text(json.dumps(rows,indent=2)+'\n')
    print(report)

if __name__=='__main__':main()
