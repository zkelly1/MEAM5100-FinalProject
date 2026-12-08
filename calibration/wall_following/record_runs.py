"""Record matched flat/hill wall-following tests using the current firmware.

Requires Webots and Pillow. Creates isolated worlds under firmware/build;
never edits the production controller, robot, maps or tuning constants.
"""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys

from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SIM = ROOT/'code/sim'
BUILD = SIM/'robot/firmware/build/wall-recording'
MEDIA = HERE/'media'
sys.path.insert(0, str(HERE.parent))
from gif_labels import label_frame

PROBE = r'''
import json, math
from pathlib import Path

class Recorder:
    def __init__(self, robot, output, duration, case):
        self.robot, self.output, self.duration = robot, Path(output), duration
        self.case = case
        self.sent = False
        self.next_frame = self.next_sample = 0
        self.rows = []
        self.gates = []
        self.hill = []

    def request(self, now):
        if now >= 1 and not self.sent:
            self.sent = True
            return {'method':'POST','body':json.dumps({
                'state':{'requested_state_idx':2,'args':{}},'motor':{'leftRPM':0,'rightRPM':0},
                'arms':{'swing':{'angleDegrees':0},'scoop':{'angleDegrees':0}},
                'metadata':{'timestamp':1}})}
        return None

    def capture(self, now):
        self.robot.exportImage(str(self.output/'frames'/f'{round(now*1000):08d}.png'), 95)

    def update(self, now, position, attitude, inputs, result, deltas, step, firmware):
        if now >= self.next_frame:
            self.capture(now)
            self.next_frame += 1
        if now + 1e-8 < self.next_sample:
            return False
        self.next_sample += .1
        data = json.loads(firmware.step(inputs, 'GET')['http_body'])
        x,y,z = position
        if not all(math.isfinite(v) for v in position):
            raise ValueError('Non-finite robot position')
        row = {'time_s':now,'position':list(position),'attitude':list(attitude.getRollPitchYaw()),
               'status':result['status'],'distance':inputs['distance'],
               'requested_rpm':[data['motor']['leftRequestedRPM'],data['motor']['rightRequestedRPM']],
               'actual_rpm':[d/(step/1000)*30/math.pi for d in deltas],
               'duty':[result['left_duty'],result['right_duty']],
               'brake':[result['left_brake'],result['right_brake']]}
        self.rows.append(row)
        if now >= 1:
            gates = [('east',x>1.3),('north',y>.35),('west',x<-1.3),('return',x>=-1.1 and y<-.35)]
            if len(self.gates)<4 and gates[len(self.gates)][1]:
                self.gates.append({'name':gates[len(self.gates)][0],'autonomous_s':now-1,'position':list(position)})
            hill = [('blue_ascent',.4572<x<1.4097 and y>.2667 and z>.08),
                    ('platform',abs(x)<.4572 and y>.2667 and z>.18),
                    ('red_descent',-1.4097<x<-.4572 and y>.2667 and z>.08),
                    ('west_floor',x<-1.4097 and z<.04)]
            if len(self.hill)<4 and hill[len(self.hill)][1]:
                self.hill.append({'name':hill[len(self.hill)][0],'autonomous_s':now-1,'position':list(position)})
        complete = len(self.gates)==4 and (self.case == 'flat' or len(self.hill)==4)
        if complete or now >= self.duration+1:
            self.capture(now)
            (self.output/'telemetry.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in self.rows))
            (self.output/'result.json').write_text(json.dumps({
                'autonomous_seconds':now-1,'completed_circuit':complete,'under_60_seconds':complete and now-1<60,'checkpoints':self.gates,'hill_checkpoints':self.hill,
                'passed_ordered_floor_checkpoints':len(self.gates)==4,
                'passed_hill_crossing':len(self.hill)==4,
                'max_robot_origin_z_m':max(r['position'][2] for r in self.rows),
                'final':row},indent=2)+'\n')
            self.robot.simulationQuit(0)
            return True
        return False
'''


def encode(case, output):
    rows = [json.loads(line) for line in (output/'telemetry.jsonl').read_text().splitlines()]
    files = sorted((output/'frames').glob('*.png'))
    frames, times = [], []
    for path in files:
        elapsed = int(path.stem)/1000
        with Image.open(path) as im:
            frame = im.convert('RGB')
        frame.thumbnail((960,540), Image.Resampling.LANCZOS)
        row = min(rows,key=lambda r:abs(r['time_s']-elapsed))
        state = 'Manual control' if elapsed < 1 else 'Autonomous wall follow / '+row['status']
        label_frame(frame, {'flat':'Flat enclosure','hill':'Hill enclosure','hill_obstacles':'Hill with obstacles'}[case], elapsed, 8, state)
        frames.append(frame)
        times.append(round(elapsed*1000/8/10)*10)
    durations = [max(10,b-a) for a,b in zip(times,times[1:])]+[2000]
    palette_samples = frames[::max(1,len(frames)//8)]
    sheet = Image.new('RGB',(frames[0].width,frames[0].height*len(palette_samples)))
    for i, frame in enumerate(palette_samples):
        sheet.paste(frame,(0,i*frame.height))
    palette = sheet.quantize(colors=128)
    indexed = [frame.quantize(palette=palette,dither=Image.Dither.NONE) for frame in frames]
    indexed[0].save(MEDIA/f'{case}-wall-follow.gif',save_all=True,append_images=indexed[1:],
                    duration=durations,loop=0,optimize=True,disposal=1)
    frames[-1].save(MEDIA/f'{case}-end.png')
    return len(frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots',required=True)
    parser.add_argument('--case',choices=['both','all','flat','hill','hill_obstacles'],default='both')
    parser.add_argument('--duration',type=float,default=60)
    args = parser.parse_args()
    if args.duration <= 0:
        parser.error('--duration must be positive')
    MEDIA.mkdir(parents=True,exist_ok=True)
    metadata_path = MEDIA/'recording-metadata.json'
    metadata = json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    maps = {'flat': 'wall_following_easy', 'hill': 'wall_following_medium',
            'hill_obstacles': 'wall_following_hard'}
    cases = {'both': ['flat', 'hill'], 'all': list(maps)}.get(args.case, [args.case])
    for case in cases:
        output = BUILD/case
        frames = output/'frames'
        frames.mkdir(parents=True,exist_ok=True)
        for path in frames.glob('*.png'):
            path.unlink()
        controller = output/'controllers/wall_probe'
        controller.mkdir(parents=True,exist_ok=True)
        (output/'worlds').mkdir(exist_ok=True)
        (controller/'recording_probe.py').write_text(PROBE)
        source = (SIM/'robot/controllers/robot_io/robot_io.py').read_text()
        source = source.replace('HERE = Path(__file__).resolve().parent',
            f"HERE = Path({str(SIM/'robot/controllers/robot_io')!r})\nfrom recording_probe import Recorder")
        source = source.replace("int(os.environ.get('TEAM12_SIM_PORT', '8080'))",'0')
        source = source.replace('    try:\n        while',
            f'    recorder = Recorder(robot, {str(output)!r}, {args.duration!r}, {case!r})\n    try:\n        while')
        source = source.replace('request = exchange.take()', 'request = recorder.request(now)')
        source = source.replace("exchange.complete(request, (result['http_status'], result['http_body']))",'pass')
        source = source.replace("            calibration = result['encoder_edges_per_turn']",
            "            if recorder.update(now, position, attitude, inputs, result, deltas, step, firmware):\n                break\n            calibration = result['encoder_edges_per_turn']")
        compile(source,'wall_probe.py','exec')
        (controller/'wall_probe.py').write_text(source)
        world = (SIM/'world/worlds'/f'{maps[case]}.wbt').read_text()
        world = world.replace('Team12Robot {','Team12Robot { controller "wall_probe"',1)
        world = re.sub(r'"(\.\./[^"\n]+)"',lambda m:'"'+(SIM/'world/worlds'/m[1]).resolve().as_posix()+'"',world)
        destination = output/'worlds/recording.wbt'
        destination.write_text(world)
        (output/'result.json').unlink(missing_ok=True)
        with (output/'webots.log').open('w') as log:
            subprocess.run([args.webots,'--batch','--mode=fast','--stdout','--stderr',str(destination)],
                           stdout=log,stderr=subprocess.STDOUT,check=True,timeout=1200)
        result = json.loads((output/'result.json').read_text())
        for name in ['result.json','telemetry.jsonl']:
            shutil.copy2(output/name,MEDIA/f'{case}-{name}')
        count = encode(case,output)
        watched = ['code/sim/robot/firmware/build.py', 'code/src/robot/src/states/autonomous_wall_follow.h',
                   'code/src/robot/src/states/autonomous_wall_follow.cpp',
                   'code/src/robot/src/sensors/motor/motor.h','code/sim/robot/config/robot.json']
        metadata[case] = {'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
            'platform':platform.platform(),'frames':count,'frame_interval_s':1,'playback_multiplier':8,
            'final_hold_ms':2000,'telemetry_interval_s':.1,'result':result,
            'source_sha256':{name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in watched}}
        metadata_path.write_text(json.dumps(metadata,indent=2)+'\n')
        print(case,json.dumps(result),flush=True)


if __name__ == '__main__':
    main()
