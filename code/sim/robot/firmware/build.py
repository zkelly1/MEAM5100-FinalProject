#!/usr/bin/env python3
"""Build the original firmware sources against desktop hardware adapters."""
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
ROBOT = ROOT.parents[2] / 'src/robot'


def build():
    candidates = [Path(os.environ['ARDUINOJSON_INCLUDE'])] if 'ARDUINOJSON_INCLUDE' in os.environ else [
        Path.home()/'Documents/Arduino/libraries/ArduinoJson/src',
        Path.home()/'Arduino/libraries/ArduinoJson/src']
    include = next((p for p in candidates if (p/'ArduinoJson.h').is_file()), None)
    if include is None:
        raise RuntimeError('Install ArduinoJson 7, or set ARDUINOJSON_INCLUDE to its src directory.')
    sources = [ROOT/'runtime.cpp', ROBOT/'robot.cpp', ROBOT/'robot.ino',
               *sorted((ROBOT/'src/states').glob('*.cpp')),
               *[ROBOT/f'src/sensors/{name}/{name}.cpp' for name in ('motor', 'arms')],
               ROBOT/'src/sensors/web_and_wifi/webserver.cpp']
    compiler = shlex.split(os.environ.get('CXX', 'c++'))
    flags = ['-std=c++17', '-O2', '-fPIC', '-dynamiclib' if sys.platform == 'darwin' else '-shared',
             '-I'+str(ROOT/'include'), '-I'+str(ROBOT), '-I'+str(include), '-x', 'c++']
    dependencies = sorted(set(sources + list(ROBOT.rglob('*.h')) + list((ROOT/'include').glob('*.h')) + list(include.rglob('*.h')) + list(include.rglob('*.hpp'))))
    fingerprint = hashlib.sha256(json.dumps(compiler+flags).encode())
    for path in dependencies:
        fingerprint.update(str(path).encode()); fingerprint.update(path.read_bytes())
    digest = fingerprint.hexdigest()
    destination = ROOT/'build'/digest
    destination.mkdir(parents=True, exist_ok=True)
    library = destination/('firmware.dylib' if sys.platform == 'darwin' else 'firmware.so')
    if not library.exists():
        temporary = library.with_suffix('.tmp')
        subprocess.run(compiler+flags+[str(p) for p in sources]+['-o', str(temporary)], check=True)
        temporary.replace(library)
        (destination/'sources.json').write_text(json.dumps({
            'fingerprint': digest, 'sources': [str(p.relative_to(ROOT.parents[3])) for p in sources],
            'arduinojson_include': str(include)}, indent=2)+'\n')
    return library


if __name__ == '__main__':
    print(build())
