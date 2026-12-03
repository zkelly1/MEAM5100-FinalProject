"""Record the two representative Webots cases and encode time-labelled GIFs.

Run from any directory with --webots /path/to/webots. Requires Pillow and the
simulator prerequisites documented in README.md. Generated maps are restored.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ROBOT = ROOT/'code/sim/robot'
BUILD = ROBOT/'firmware/build/clearance-recording'
MEDIA = HERE/'media'


def encode(frames_dir, label):
    files = sorted(frames_dir.glob('*.png'))
    if len(files) < 2:
        raise RuntimeError('Insufficient captured frames')
    frames = []
    times = [int(p.stem)/1000 for p in files]
    title = 'Original map' if label == 'original-map-stall' else 'Narrow lane'
    font = ImageFont.load_default(size=20)
    for path, elapsed in zip(files, times):
        with Image.open(path) as image:
            frame = image.convert('RGB')
        frame.thumbnail((960, 540), Image.Resampling.LANCZOS)
        draw = ImageDraw.Draw(frame)
        draw.rectangle((0, 0, frame.width, 34), fill='#202a35')
        draw.text((12, 6), f'{title}  |  Simulation time: {elapsed:.1f} s  |  4x playback',
                  fill='white', font=font)
        frames.append(frame)
    playback_times=[round((t-times[0])*1000/4/10)*10 for t in times]
    durations=[max(10,b-a) for a,b in zip(playback_times,playback_times[1:])]+[2000]
    samples=frames[::max(1,len(frames)//8)]
    palette_image=Image.new('RGB',(frames[0].width,frames[0].height*len(samples)))
    for i,frame in enumerate(samples):palette_image.paste(frame,(0,i*frame.height))
    palette=palette_image.quantize(colors=128)
    frames=[frame.quantize(palette=palette,dither=Image.Dither.NONE) for frame in frames]
    frames[0].save(MEDIA/(label+'.gif'),save_all=True,append_images=frames[1:],
                   duration=durations,loop=0,optimize=True,disposal=1)
    return {'frames':len(frames),'first_time_s':times[0],'last_time_s':times[-1],
            'playback_multiplier':4,'final_hold_ms':2000}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', default='/Applications/Webots.app/Contents/MacOS/webots')
    parser.add_argument('--case', choices=['both','original-map-stall','narrow-lane-success'], default='both')
    args=parser.parse_args()
    BUILD.mkdir(parents=True,exist_ok=True)
    # Preserve the exact maps present before recording, including user changes.
    map_files=[ROOT/'code/src/robot/src/data/mapInfo.h',ROOT/'code/src/desktop_controller/navigation-grid.js']
    originals={p:p.read_bytes() for p in map_files}
    metadata_path=MEDIA/'recording-metadata.json'
    metadata=json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    try:
        for label,width in [('original-map-stall',0),('narrow-lane-success',.02)]:
            if args.case != 'both' and args.case != label: continue
            frames=BUILD/label
            if frames.exists(): shutil.rmtree(frames)
            frames.mkdir()
            source=(ROBOT/'tests/run_ramp_trials.py').read_text()
            source=source.replace('ROOT = Path(__file__).resolve().parents[1]',f'ROOT = Path({str(ROBOT)!r})')
            source=source.replace('    results = []', "    trials = [(-1, -.2, 'platform')]\n    next_capture = 0.0\n    results = []",1)
            capture=f"robot.exportImage(str(Path({str(frames)!r}) / (str(round(elapsed*1000)).zfill(8)+'.png')), 95)"
            source=source.replace('            elapsed = now-started',
                '            elapsed = now-started\n            if elapsed >= next_capture:\n                '+capture+'\n                next_capture += .5')
            source=source.replace("                    results.append({'trial'",'                    '+capture+"\n                    results.append({'trial'")
            trace=frames/'telemetry.jsonl'
            trace_line = ("                with open("+repr(str(trace))+", 'a') as trace_file:\n"
                "                    trace_file.write(json.dumps({'time_s':elapsed, 'position':list(position), "
                "'attitude':list(attitude.getRollPitchYaw()), 'mode':mode, "
                "'requested_rpm':[data['motor']['leftRequestedRPM'],data['motor']['rightRequestedRPM']], "
                "'actual_rpm':[d/(step/1000)*30/math.pi for d in deltas], "
                "'duty':[result['left_duty'],result['right_duty']], "
                "'brake':[result.get('left_brake'),result.get('right_brake')]})+chr(10))")
            source=source.replace("                mode = data['navigator']['mode_name']",
                                  "                mode = data['navigator']['mode_name']\n"+trace_line)
            source=source.replace("    dest = project/'worlds/trials.wbt'", "    world = world.replace('position 0 -3.7 4.25', 'position -0.8 -1.8 2.7')\n    dest = project/'worlds/trials.wbt'")
            source=source.replace("'--no-rendering', '--minimize',",'')
            source=source.replace('len(json.loads(report.read_text())) != 4 * len(args.start_ys)',
                                  'len(json.loads(report.read_text())) != 1')
            source=source.replace("    (controller/'ramp_probe.py').write_text(source)", "    compile(source, 'recorded_controller', 'exec')\n    (controller/'ramp_probe.py').write_text(source)")
            launcher=BUILD/'capture.py';launcher.write_text(source)
            env={**os.environ,'TEAM12_RAMP_ENTRY_EXCLUSION_M':'0',
                 'TEAM12_RAMP_CORRIDOR_WIDTH_M':str(width),
                 'TEAM12_RAMP_CORRIDOR_CENTER_Y_M':'.55',
                 'TEAM12_RAMP_CORRIDOR_ENTRY_X_M':'1.50'}
            subprocess.run([sys.executable,str(ROOT/'code/sim/world/generate_map_obstacles.py')],env=env,check=True)
            subprocess.run([sys.executable,str(launcher),'--label',label,'--webots',args.webots],env=env,check=True)
            result=ROBOT/'firmware/build/ramp-trials'/label/'results.json'
            shutil.copy2(result,MEDIA/(label+'-result.json'))
            shutil.copy2(trace, MEDIA/(label+'-telemetry.jsonl'))
            metadata[label]={**encode(frames,label),'result':json.loads(result.read_text())[0],
                             'camera_position_m':[-.8,-1.8,2.7],'frame_interval_s':.5}
        (MEDIA/'recording-metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
    finally:
        for path,contents in originals.items():path.write_bytes(contents)


if __name__=='__main__':
    main()
