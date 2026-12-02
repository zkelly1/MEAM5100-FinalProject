"""Opt-in real Webots contact regression; runs in an isolated generated project.

Usage: python tests/run_webots_collision_check.py --webots /path/to/webots
The normal dashboard and full-map instance are not modified.
"""
import argparse
from pathlib import Path
import subprocess
import re
import sys

ROOT = Path(__file__).resolve().parents[1]

CONTROLLER = '''from controller import Supervisor
import json, math, traceback
from pathlib import Path
r = Supervisor()
step = int(r.getBasicTimeStep())
robot = r.getSelf()
cube = r.getFromDef("PROBE")
try:
    r.getDevice("scoop_servo").setPosition(-math.pi)
    r.getDevice("swing_servo").setPosition(-math.pi/2)
    for _ in range(1000):
        r.step(step)
    results = []
    def probe(x,y,z):
        cube.getField("translation").setSFVec3f([x,y,z])
        cube.getField("rotation").setSFRotation([0,0,1,0])
        cube.resetPhysics()
        r.step(step)
        return len(cube.getContactPoints())
    # Sweep a regulation 50.8 mm cube through the front mouth, at floor height.
    for mm in range(160,84,-1):
        contacts = probe(mm/1000, .009, .0254)
        assert contacts == 0, ("front bay blocked",mm,contacts)
    results.append("2-inch cube enters front bay without phantom contacts")
    assert probe(-.144, .045, .043) > 0, "chassis must remain solid"
    results.append("solid chassis still produces contacts")
    cube.getField("translation").setSFVec3f([.5,0,.0254])
    cube.resetPhysics()
    sensors = [r.getDevice(name+"_position") for name in ("scoop","swing")]
    motors = [r.getDevice(name+"_servo") for name in ("scoop","swing")]
    for sensor, motor in zip(sensors,motors):
        sensor.enable(step)
        motor.setPosition(0)
    for _ in range(600):
        r.step(step)
    assert all(abs(sensor.getValue()) < .02 for sensor in sensors)
    for motor in motors:
        motor.setPosition(-math.pi)
    start = r.getTime()
    times = [None,None]
    for _ in range(600):
        r.step(step)
        for i,sensor in enumerate(sensors):
            if times[i] is None and abs(sensor.getValue()+math.pi) < .02:
                times[i] = r.getTime()-start
        if all(t is not None for t in times):
            break
    assert all(t is not None and .55 < t < .9 for t in times), times
    results.append({"MG996R_4_8V_180_degree_travel_seconds":dict(zip(("scoop","swing"),times))})
    Path("result.json").write_text(json.dumps({"passed":True,"checks":results}))
    print("COLLISION_CHECK_PASS " + json.dumps(results), flush=True)
    r.step(step)
    r.simulationQuit(0)
except Exception:
    Path("result.json").write_text(json.dumps({"passed":False,"error":traceback.format_exc()}))
    traceback.print_exc()
    r.step(step)
    r.simulationQuit(1)
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', required=True)
    args = parser.parse_args()
    project = ROOT/'firmware/build/collision-check'
    for folder in ('worlds', 'protos', 'controllers/collision_probe'):
        (project/folder).mkdir(parents=True, exist_ok=True)
    proto = (ROOT/'protos/Team12Robot.proto').read_text()
    proto = proto.replace('../meshes/', (ROOT/'meshes').as_posix()+'/')
    proto = re.sub(r'    physics Physics \{ density -1 mass 0\.941.*?\n', '', proto)
    (project/'protos/Team12Robot.proto').write_text(proto, encoding='utf-8')
    (project/'controllers/collision_probe/collision_probe.py').write_text(CONTROLLER, encoding='utf-8')
    world = project/'worlds/collision_check.wbt'
    world.write_text('''#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/Team12Robot.proto"
WorldInfo { basicTimeStep 2 gravity 0 randomSeed 12 }
Viewpoint { position 1 1 1 }
Team12Robot { translation 0 0 0 controller "collision_probe" }
DEF PROBE Solid {
  translation .5 0 .0254
  children [ Shape { geometry DEF CUBE Box { size .0508 .0508 .0508 } } ]
  boundingObject USE CUBE
  physics Physics { density -1 mass .02 }
}
''', encoding='utf-8')
    report = project/"controllers/collision_probe/result.json"
    report.unlink(missing_ok=True)
    result = subprocess.run([args.webots, '--batch', '--mode=fast', '--no-rendering',
                             '--minimize', '--stdout', '--stderr', str(world)],
                            capture_output=True, text=True, timeout=120)
    print(result.stdout)
    print(result.stderr, file=sys.stderr)
    import json
    outcome = json.loads(report.read_text()) if report.exists() else {}
    print(json.dumps(outcome, indent=2))
    if result.returncode or not outcome.get('passed'):
        raise SystemExit(result.returncode or 1)


if __name__ == '__main__':
    main()
