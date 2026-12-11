#!/usr/bin/env python3
"""Build the original firmware sources against desktop hardware adapters."""
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
ROBOT = ROOT.parents[2] / 'src/robot'


def build():
    candidates = [Path(os.environ['ARDUINOJSON_INCLUDE'])] if 'ARDUINOJSON_INCLUDE' in os.environ else [
        Path.home()/'Documents/Arduino/libraries/ArduinoJson/src',
        Path.home()/'Arduino/libraries/ArduinoJson/src',
        ROOT/'build/deps/ArduinoJson/src']
    include = next((p for p in candidates if (p/'ArduinoJson.h').is_file()), None)
    if include is None:
        raise RuntimeError('Install ArduinoJson 7, or set ARDUINOJSON_INCLUDE to its src directory.')
    sources = [ROOT/'runtime.cpp', ROBOT/'robot.cpp', ROBOT/'robot.ino',
               *sorted((ROBOT/'src/states').glob('*.cpp')),
               *[ROBOT/f'src/sensors/{name}/{name}.cpp' for name in ('motor', 'arms')],
               ROBOT/'src/sensors/vive_detection/vive_detection.cpp',
               ROBOT/'src/sensors/web_and_wifi/webserver.cpp']
    configured = os.environ.get('CXX')
    if configured:
        # A compiler path may contain spaces and Windows backslashes.
        compiler = [configured] if Path(configured).is_file() else shlex.split(configured, posix=os.name != 'nt')
        compiler = [part.strip('"') for part in compiler]
    else:
        executable = shutil.which('c++') or shutil.which('g++')
        if executable is None and os.name == 'nt':
            homes = [Path(os.environ[name]) for name in ('WEBOTS_HOME',) if name in os.environ]
            homes += [Path(os.environ.get('LOCALAPPDATA', str(Path.home()/'AppData/Local')))/'Programs/Webots',
                      Path(os.environ.get('PROGRAMFILES', 'C:/Program Files'))/'Webots']
            candidates = [home/'msys64/mingw64/bin/g++.exe' for home in homes]
            candidates += sorted(Path('C:/Qt/Tools').glob('mingw*/bin/g++.exe'), reverse=True)
            executable = next((str(path) for path in candidates if path.is_file()), None)
        if executable is None:
            raise RuntimeError('Install a C++17 compiler (MinGW-w64 on Windows), or set CXX to its executable.')
        compiler = [executable]
    platform_flags = (['-shared', '-static'] if os.name == 'nt' else
                      ['-fPIC', '-dynamiclib' if sys.platform == 'darwin' else '-shared'])
    flags = ['-std=c++17', '-O2', '-DTEAM12_HILL_WALL_CALIBRATION=1', '-DTEAM12_SIMULATION=1', *platform_flags,
             '-I'+str(ROOT/'include'), '-I'+str(ROBOT), '-I'+str(include), '-x', 'c++']
    dependencies = sorted(set(sources + list(ROBOT.rglob('*.h')) + list((ROOT/'include').glob('*.h')) + list(include.rglob('*.h')) + list(include.rglob('*.hpp'))))
    fingerprint = hashlib.sha256(json.dumps([sys.platform, *compiler, *flags]).encode())
    for path in dependencies:
        fingerprint.update(str(path).encode()); fingerprint.update(path.read_bytes())
    digest = fingerprint.hexdigest()
    destination = ROOT/'build'/digest
    destination.mkdir(parents=True, exist_ok=True)
    library = destination/('firmware.dll' if os.name == 'nt' else
                          'firmware.dylib' if sys.platform == 'darwin' else 'firmware.so')
    if not library.exists():
        temporary = library.with_suffix('.tmp')
        environment = os.environ.copy()
        if os.name == 'nt':
            # GCC's child processes also need the toolchain runtime DLLs.
            resolved = shutil.which(compiler[0]) or compiler[0]
            binary_dir = Path(resolved).resolve().parent
            # Webots keeps GCC runtime DLLs in bin/cpp to isolate its Qt runtime.
            environment['PATH'] = os.pathsep.join([str(binary_dir/'cpp'), str(binary_dir),
                                                  environment.get('PATH', '')])
        subprocess.run(compiler+flags+[str(p) for p in sources]+['-o', str(temporary)],
                       check=True, env=environment)
        temporary.replace(library)
        (destination/'sources.json').write_text(json.dumps({
            'fingerprint': digest, 'sources': [str(p.relative_to(ROOT.parents[3])) for p in sources],
            'arduinojson_include': str(include)}, indent=2)+'\n')
    return library


if __name__ == '__main__':
    print(build())
