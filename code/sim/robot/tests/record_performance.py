"""Record SportsBall performance trials through the Webots firmware bridge."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

from run_goal_trials import STARTS, opposite_half, trial_pose

SIM = Path(__file__).resolve().parents[2]
IO = SIM / "robot/controllers/robot_io"
OUT = SIM / "robot/firmware/build/encoder-performance"
GOALS = [[2969, 5051], [4500, 4900], [6100, 5100]]
SCORING_DEMOS = json.loads(Path(__file__).with_name("scoring_demos.json").read_text())
CASES = ["bus", "manual", "ramp", "stamina", "stationary", "moving", "beacon", "find", "turn-timed",
         "turn-vive", "cube", "three-cubes", "three-cubes-naive", "wall", "nav-naive", "nav-astar",
         "active-naive", "active-astar", "wall-field", "wall-medium", "wall-hard"] + [
             f"{method}-{goal.replace(' ', '-')}" for method in ("naive", "astar") for goal in STARTS]

# A matched pair uses the same start, field and target for both navigation methods.
NAV_DEMOS = {"open": ((-1.35, .13, .001, 0), [2969, 5051]),
             "ramp": ((-1.59, .545, .001, 0), [3450, 7000]),
             "entry": ((-1.62, .225, .001, math.radians(80)), [2210, 7000])}

def nav_goals(case):
    for layout, (_, target) in NAV_DEMOS.items():
        if case.startswith("nav-"+layout+"-"):
            return [target]
    return GOALS

def settings(case, profile=None):
    pose = (-1.35, .13, .001, 0)
    end = 60
    if case.startswith(("naive-", "astar-")):
        method, goal = case.split("-", 1)
        pose = trial_pose(goal.replace("-", " "), "naive")
        end = 24 if method == "naive" else 60
    elif case.startswith("active"):
        pose = trial_pose("red low", "naive")
    elif case == "manual":
        pose = trial_pose("blue low", "naive")
        end = 24
    elif case.startswith("one-cube"):
        pose = (1.69, -.28, .001, math.radians(175.35))
    elif case == "cube" or case.startswith("three-cubes"):
        pose = (-1.43, -.43, .001, 0)
        end = 90
    elif case.startswith(("turn", "find", "beacon")):
        pose = (-.85, -.33, .001, 0 if case == "beacon" else 2.6)
        end = 34 if case == "beacon" else 60
    elif case in ("stationary", "moving"):
        pose = (-1.24, -.20, .001, 0)
        end = 8
    elif case == "ramp":
        pose = (-1.59, .545, .001, 0)
        end = 35
    elif case == "stamina":
        end = 8
    elif case.startswith("wall"):
        pose = None  # Use the start built into each wall course.
    elif case.startswith("nav"):
        end = 90
        if len(case.split("-")) == 3:
            pose = NAV_DEMOS[case.split("-")[1]][0]
    if case not in ("manual", "ramp", "stamina", "stationary", "moving", "beacon"):
        observation = 145 if profile == "wall-circuit" and case == "wall-hard" else 120
        end = float(os.environ.get("TEAM12_OBSERVATION_SECONDS", observation))
    return pose, end

class Recorder:
    def __init__(self, robot, case, out, profile=None):
        self.profile = profile
        self.robot, self.case = robot, case
        self.log = (out / "trace.jsonl").open("w")
        self.body = robot.getSelf()
        self.cubes = [node for i in range(1, 13) if (node := robot.getFromDef(f"CUBE_{i:02}"))] if not case.startswith("wall") else []
        self.end = settings(case, profile)[1] + 1
        self.next_command = 1000
        self.leg = 0
        self.leg_start = 1
        self.submitted = False
        self.hits = []
        self.engaged = False
        self.whisker = 0
        self.scored = {}
        self.start_x = None
        self.out = out
        self.bin_entries = {}
        self.score_trial = case.startswith(("naive-", "astar-", "active-")) or (case == "manual" or case.startswith(("three-cubes", "one-cube")))
        self.bin_centers = {}
        if self.score_trial:
            for color in ("red", "blue"):
                self.bin_centers[color] = robot.getFromDef(color.upper()+"_HIGH_GOAL_FLOOR").getPosition()

    def request(self, ms, pos, yaw, inputs):
        c = self.case
        if ms == 1000:
            self.start_x = pos[0]
        if c == "stamina":
            inputs["stamina"] = 0 if 3000 <= ms < 6000 else 100
        if c in ("stationary", "moving"):
            if c == "moving":
                self.robot.getFromDef("TARGET").getField("translation").setSFVec3f([-1.41+.045*ms/1000,-.45,.06])
            orientation = self.robot.getFromDef("WHISKER").getOrientation()
            self.whisker = math.atan2(orientation[3], orientation[0])
            if abs(self.whisker) > .15 and not self.hits:
                self.hits.append(ms/1000)
        loaded = c.startswith(("naive-", "astar-", "active-"))
        if ms == 800 and (loaded or c == "manual"):
            pose = self.body.getPose()
            offset = (.095 if loaded else .20, .009, .0254)
            if self.profile == "platform-shot" and c == "astar-blue-high":
                offset = (.075, .024, .0254)
            if self.profile == "scoring-demo" and loaded:
                forward, left = SCORING_DEMOS[c]["cube_offset_m"]
                offset = (forward, left, .0254)
            cube = self.cubes[0]
            cube.getField("translation").setSFVec3f([pose[i*4+3]+sum(pose[i*4+j]*v for j,v in enumerate(offset)) for i in range(3)])
            cube.getField("rotation").setSFRotation([0,0,1,yaw])
            cube.resetPhysics()
        if ms != 100 and ms < self.next_command:
            return {"method":"GET","body":""} if ms % 200 == 2 else None
        state, args, left, right, swing, scoop = 0, {}, 0, 0, 0, 0
        self.next_command = 1000 if ms == 100 else 10**9
        if ms >= 1000:
            if c.startswith("nav"):
                state, args = 1, {"method":"naive" if c.endswith("naive") else "a*", "goal":nav_goals(c)[self.leg]}
                self.leg_start = ms/1000
            elif loaded or c.startswith("three-cubes"):
                state = 3
                goal = "auto" if c.startswith("active") else "blue low" if c.startswith("three-cubes") else c.split("-",1)[1].replace("-"," ")
                args = {"method":"naive" if "naive" in c else "a*", "goal":goal}
            elif c.startswith("wall"):
                state = 2
            elif c.startswith("one-cube"):
                if self.hits:
                    state, args = 3, {"method":"naive" if c.endswith("naive") else "a*", "goal":"blue low" if "-blue-" in c else "red low"}
                    if self.profile == "scoring-demo":
                        args["goal"] = SCORING_DEMOS[c]["goal"]
                else:
                    state = 6
            elif c == "find":
                state = 4
            elif c.startswith("turn"):
                state, args = 5, {"useViveData": c.endswith("vive")}
            elif c == "cube":
                state = 6
            else:
                self.next_command = ms + 100
                if c == "manual":
                    left = right = 50 if ms < 20800 else 0
                    scoop = 165 if ms >= 19580 else 0
                elif c == "ramp" and pos[0] < -.25:
                    steer = 30*(math.atan2(.545-pos[1],.24)-yaw)
                    left, right = 30-steer, 30+steer
                elif c == "stamina":
                    left = right = 55
                elif c in ("stationary","moving"):
                    swing = 180 if ms % 2000 >= 950 else 0
                    left = right = 23 if c == "stationary" and pos[0]<-1.02 else 0
            self.submitted = True
            self.engaged = False
        payload = {"state":{"requested_state_idx":state,"args":args},"motor":{"leftRPM":left,"rightRPM":right},
                   "arms":{"swing":{"angleDegrees":swing},"scoop":{"angleDegrees":scoop}},"metadata":{"timestamp":ms}}
        return {"method":"POST","body":json.dumps(payload)}

    def check_scores(self, now):
        # The existing goal check tests an outward low-sill crossing and a settled high bin.
        # Sample cube coordinates every physics step so a fast crossing cannot fall between GIF frames.
        for index, cube in enumerate(self.cubes if self.case.startswith(("three-cubes", "one-cube")) else self.cubes[:1], 1):
            if self.case.startswith("one-cube") and not any(hit["cube"] == cube.getDef() for hit in self.hits):
                continue
            if str(index) in self.scored:
                continue
            x,y,z = cube.getPosition()
            if 1.8288 <= abs(x) < 1.8388 and abs(y) < .0635 and z > .0254:
                color = "red" if x < 0 else "blue"
                if self.case == "manual" or opposite_half(self.start_x, color):
                    self.scored[str(index)] = [color+" low", round(now-1,3)]
            for color,(cx,cy,cz) in self.bin_centers.items():
                if self.case != "manual" and not opposite_half(self.start_x, color):
                    continue
                inside = (abs(x-cx) < .0635-.0254 and abs(y-cy) < .0635-.0254
                          and abs(z-(cz+.003175+.0254)) < .004)
                key = (index,color)
                if inside:
                    since = self.bin_entries.setdefault(key,now)
                    if now-since >= 1:
                        self.scored[str(index)] = [color+" high",round(since-1,3)]
                else:
                    self.bin_entries.pop(key,None)

    def observe(self, now, pos, yaw, inputs, req, result):
        if self.score_trial and now >= 1:
            self.check_scores(now)
        if req and req["method"] == "POST" and result["http_status"] != 202:
            raise ValueError(result["http_body"])
        if req and req["method"] == "GET":
            self.data = json.loads(result["http_body"])
        if req and req["method"] == "GET":
            data = self.data
            state = data["state"]
            self.engaged |= state["current_state_idx"] != 0
            row = dict(t=round(now,3), pos=list(pos), yaw=yaw, data=data, leg=self.leg, hits=list(self.hits),
                       scores=dict(self.scored), cubes=[n.getPosition() for n in self.cubes], whisker=self.whisker, stamina=inputs["stamina"])
            self.log.write(json.dumps(row)+"\n")
            self.log.flush()
            if self.case.startswith("nav") and self.submitted and self.leg < len(nav_goals(self.case)):
                arrived = self.engaged and data["navigator"]["goalPosXY"] == nav_goals(self.case)[self.leg] and data["navigator"]["mode_name"] == "ArrivedAtDestination" and state["current_state_idx"] == 0
                if arrived:
                    self.hits.append([self.leg+1, arrived, round(now-self.leg_start,2)])
                    self.leg += 1
                    if self.leg < len(nav_goals(self.case)):
                        self.next_command = round(now*1000)+2
                        self.submitted = False
                    else:
                        self.end = now+.5
            if self.case.startswith(("naive-", "astar-", "active-")) and self.engaged and state["current_state_idx"] == 0 and state["previous_state_idx"] == 3:
                self.end = min(self.end, now+2)
            if (self.case == "cube" or self.case.startswith("one-cube")) and state["status"] == "CAPTURED" and not self.hits:
                # Use the same robot-relative bay bounds as the loaded ramp trials.
                for cube in self.cubes:
                    pose = cube.getPose(self.body)
                    x, y, z = pose[3], pose[7], pose[11]
                    if .04 <= x <= .14 and abs(y - .009) <= .04445 and -.01 <= z <= .09:
                        self.hits.append({"cube": cube.getDef(), "seconds_from_command": round(now-1, 3)})
                        if self.case.startswith("one-cube"):
                            self.next_command = round(now*1000)+2
                        else:
                            self.end = min(self.end, now+2)
                        break
            if self.case.startswith("one-cube") and self.scored:
                self.end = min(self.end, now+1)
            if self.case.startswith("three-cubes") and len(self.scored) >= 3:
                self.end = min(self.end, now+.5)
            if self.case in ("find","turn-timed","turn-vive") and self.submitted and state["current_state_idx"] == 0 and state["previous_state_idx"] in (4, 5):
                self.end = min(self.end, now+1)
            if self.case.startswith("three-cubes") and self.engaged and self.submitted and state["current_state_idx"] == 0 and state["previous_state_idx"] == 3:
                self.next_command = round(now*1000)+2
                self.submitted = False
        if now >= self.end:
            (self.out/"finish.json").write_text(json.dumps({"end":now,"scores":self.scored,"hits":self.hits,"start_x_m":self.start_x}))
            self.log.close()
            self.robot.simulationQuit(0)
            return True

def run(case, webots, start_pose=None, profile=None):
    out = OUT / (f"{profile}--{case}" if profile else case)
    if case == "bus":
        probe = Path(__file__).parent/"tophat_probe"
        out.mkdir(parents=True,exist_ok=True)
        compiler = shutil.which("c++") or shutil.which("g++") or str(Path(webots).parent/"g++.exe")
        bin_dir = Path(compiler).parent
        env = {**os.environ, "PATH":os.pathsep.join([str(bin_dir/"cpp"),str(bin_dir),os.environ["PATH"]])}
        driver = SIM.parent/"src/robot/src/sensors/tophat"
        exe = out/("measure.exe" if os.name=="nt" else "measure")
        flags = ["-static"] if os.name=="nt" else []
        subprocess.run([compiler,"-std=c++17",*flags,"-I"+str(probe),"-I"+str(SIM/"robot/firmware/include"),"-I"+str(driver),
                        str(driver/"tophat.cpp"),str(probe/"measure.cpp"),"-o",str(exe)],env=env,check=True)
        (out/"trace.csv").write_text(subprocess.check_output([exe],text=True))
        return
    tuning_trial = case == "sensitivity-red-high"
    if tuning_trial:
        case = "naive-red-high"
    ctrl = out/"controllers/probe"
    ctrl.mkdir(parents=True, exist_ok=True)
    (out/"worlds").mkdir(exist_ok=True)
    beacon = out/"controllers/beacon_emitter"
    shutil.copytree(SIM/"world/controllers/beacon_emitter", beacon, dirs_exist_ok=True)
    shutil.copy(SIM/"beacon_signal.py", beacon)
    worlddir = SIM/"world/worlds"
    wall_maps = {"wall":"easy","wall-medium":"medium","wall-hard":"hard"}
    world_name = f"wall_following_{wall_maps[case]}.wbt" if case in wall_maps else "full_game_map.wbt"
    world = (worlddir/world_name).read_text()
    world = re.sub(r'"(\.\./[^"\n]+)"',lambda m: '"'+(worlddir/m[1]).resolve().as_posix()+'"',world)
    demo = SCORING_DEMOS[case] if profile == "scoring-demo" else None
    if demo and start_pose is None:
        x, y, z, degrees = demo["start_pose"]
        start_pose = (x, y, z, math.radians(degrees))
    if profile == "platform-shot" and start_pose is None:
        poses = {"naive-red-high": (.17, .55, -158), "naive-blue-high": (-.17, .56, -22),
                 "astar-red-high": (.17, .52, -155.5), "astar-blue-high": (-.17, .52, -24.5)}
        x, y, degrees = poses[case]
        start_pose = (x, y, .217, math.radians(degrees))
    if profile == "one-cube" and start_pose is None:
        start_pose = (1.65, -.32, .001, math.radians(178.8))
    if profile in ("wall-circuit", "wall-circuit-fast"):
        # Both trial mounts keep the measured 25-degree cone.
        pitch_degrees = 4 if profile == "wall-circuit-fast" else 6
        original = SIM / "robot/protos/Team12Robot.proto"
        model = re.sub(r'"(\.\./[^"\n]+)"', lambda m: '"'+(original.parent/m[1]).resolve().as_posix()+'"',
                       original.read_text())
        model, changed = re.subn(r'rotation 0 0 1 0(\s+name "front bottom")',
                                 lambda m: f'rotation 0 1 0 {-math.radians(pitch_degrees)}'+m[1], model)
        if changed != 1:
            raise ValueError("Could not locate the lower front sensor mount")
        local = out / "worlds/Team12Robot.proto"
        local.write_text(model)
        world = world.replace(original.as_posix(), local.as_posix())
        if start_pose is None:
            start_pose = ((-1.54, -.12, .001, math.radians(-69)) if case == "wall-hard"
                          else (1.1, -.57, .001, 0))
    pose = start_pose if start_pose is not None else settings(case)[0]
    if pose is None:
        world = world.replace('Team12Robot {', 'Team12Robot { controller "probe"', 1)
    else:
        x,y,z,yaw = pose
        world = re.sub(r'Team12Robot \{[^}]*}', f'Team12Robot {{ controller "probe" translation {x} {y} {z} rotation 0 0 1 {yaw} }}',world)
    if case.startswith("one-cube") or (case == "cube" and profile == "one-cube"):
        if profile == "one-cube" or demo:
            # The single-cube fixture keeps the terrain and beacon from the full field.
            world = re.sub(r"(?ms)^DEF CUBE_(?!01\b)\d+ Solid \{.*?^\}\s*", "", world)
        # Begin with a loose cube ahead of the bay, with no cube loading during the run.
        ahead, left = demo["cube_offset_m"] if demo else (.18, .009)
        cube_height = demo["loose_cube_z_m"] if demo else .0258
        cx = x + ahead*math.cos(yaw) - left*math.sin(yaw)
        cy = y + ahead*math.sin(yaw) + left*math.cos(yaw)
        world = re.sub(r"(DEF CUBE_01 Solid \{\s+translation )[^\n]+",
                       lambda match: match[1]+f"{cx} {cy} {cube_height}", world, count=1)
    if case in ("stationary","moving"):
        world += """
DEF TARGET Solid { translation -1.15 -.45 .06 children [
 Shape { geometry Box { size .18 .14 .12 } }
 HingeJoint { jointParameters HingeJointParameters { axis 0 0 1 anchor 0 .07 .103 springConstant .008 dampingConstant .001 }
 endPoint DEF WHISKER Solid { translation 0 .105 .103 children [Shape {geometry DEF W Box {size .008 .065 .014}}]
 boundingObject USE W physics Physics {mass .001 density -1} } } ] boundingObject Box {size .18 .14 .12} }
"""
    gif_name = "sensitivity-red-high" if tuning_trial else case
    if demo:
        gif_name = case + "-score"
    elif profile == "wall-circuit":
        gif_name = case + "-circuit"
    elif profile == "wall-circuit-fast":
        gif_name = case + "-circuit-fast"
    elif profile == "low-delivery":
        gif_name = case + "-delivery"
    elif profile == "platform-shot":
        gif_name = "platform-" + case.removeprefix("naive-")
    (out / "recording.json").write_text(json.dumps({"case": case, "profile": profile, "pose": pose,
                                                   "grid_width": 71, "grid_units": 100, "gif_name": gif_name}, indent=2))
    dest = out/"worlds/performance.wbt"
    dest.write_text(world)
    src = (IO/"robot_io.py").read_text().replace("HERE = Path(__file__).resolve().parent",f"HERE = Path({str(IO)!r})")
    src = src.replace("    exchange = Exchange()",f"    sys.path.insert(0,{str(Path(__file__).parent.resolve())!r})\n    from record_performance import Recorder\n    probe = Recorder(robot,{case!r},Path({str(out)!r}),profile={profile!r})\n    exchange = Exchange()")
    src = src.replace("request = exchange.take()", "request = probe.request(inputs['time_ms'], position, yaw, inputs)")
    src = src.replace("exchange.complete(request, (result['http_status'], result['http_body']))","pass")
    src = src.replace("            calibration = result", "            if probe.observe(now, position, yaw, inputs, request, result): break\n            calibration = result")
    if profile:
        from performance_probe_build import prepare_demo
        library = prepare_demo(SIM/"robot/firmware", out/"demo-firmware", profile, case, demo)
        src = src.replace("from native import Firmware", f"sys.path.insert(0,{str(library)!r})\nfrom native import Firmware")
    elif (case.startswith("nav-") and case.endswith("naive")) or tuning_trial:
        from performance_probe_build import prepare
        instrumented = out/"test_library"
        prepare(SIM/"robot/firmware", instrumented, tuning_trial)
        legs = out/"legs.csv"
        legs.unlink(missing_ok=True)
        src = src.replace("from native import Firmware", f"os.environ['TEAM12_LEGS'] = {str(legs)!r}\nsys.path.insert(0,{str(instrumented)!r})\nfrom native import Firmware")
    (ctrl/"probe.py").write_text(src)
    (out/"finish.json").unlink(missing_ok=True)
    with (out/"webots.log").open("w") as log:
        subprocess.run([webots,"--batch","--minimize","--mode=fast","--no-rendering","--stdout","--stderr",str(dest)],
                       env={**os.environ,"TEAM12_SIM_PORT":"0"},stdout=log,stderr=subprocess.STDOUT,timeout=480,check=True)
    if not (out/"finish.json").is_file():
        raise RuntimeError(f"Incomplete {case} trial. See {out/'webots.log'}")
    print(case, flush=True)

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--webots", required=True)
    p.add_argument("--profile", choices=("wall-circuit", "wall-circuit-fast", "ramp-climb", "one-cube", "platform-shot", "low-delivery", "scoring-demo"))
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--start-pose", nargs=4, type=float, metavar=("X", "Y", "Z", "YAW"),
                   help="Override the axle start in field meters and heading in degrees from +X")
    p.add_argument("cases", nargs="*")
    a = p.parse_args()
    if a.profile:
        matching = {
            "scoring-demo": tuple(SCORING_DEMOS),
            "wall-circuit-fast": ("wall-hard",),
            "low-delivery": ("astar-blue-low",),
            "wall-circuit": ("wall", "wall-medium", "wall-hard", "wall-field"),
            "ramp-climb": ("nav-ramp-astar", "nav-ramp-naive"),
            "one-cube": ("cube", "one-cube-naive"),
            "platform-shot": ("naive-red-high", "naive-blue-high", "astar-red-high", "astar-blue-high"),
        }[a.profile]
        if not a.cases or any(c not in matching for c in a.cases):
            p.error(f"{a.profile} requires one or more of {', '.join(matching)}")
    start = None
    if a.start_pose:
        x,y,z,degrees = a.start_pose
        if not all(math.isfinite(v) for v in a.start_pose):
            p.error('The starting pose must contain four finite numbers')
        start = (x,y,z,math.radians(degrees))
    with ThreadPoolExecutor(a.jobs) as pool:
        list(pool.map(lambda c: run(c,a.webots,start,a.profile), a.cases or CASES))
