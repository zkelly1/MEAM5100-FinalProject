"""Load an isolated instance of the compiled, unchanged robot firmware."""
import ctypes
import importlib.util
import json
import os
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parent


class Firmware:
    def __init__(self):
        spec = importlib.util.spec_from_file_location('team12_firmware_build', ROOT/'build.py')
        builder = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(builder)
        built = builder.build()
        # A unique library path gives each instance fresh C++ static state.
        self.directory = tempfile.TemporaryDirectory(prefix='team12-firmware-')
        library = Path(self.directory.name)/built.name
        shutil.copy2(built, library)
        self.lib = ctypes.CDLL(str(library))
        self.lib.firmware_setup.argtypes = []
        self.lib.firmware_setup.restype = None
        self.lib.firmware_step.argtypes = [ctypes.c_char_p]*3
        self.lib.firmware_step.restype = ctypes.c_char_p
        self.lib.firmware_setup()

    def close(self):
        # Windows locks a loaded DLL, so release it before removing its copy.
        if os.name == 'nt' and self.lib is not None:
            import _ctypes
            _ctypes.FreeLibrary(self.lib._handle)
            self.lib = None
        self.directory.cleanup()

    def step(self, inputs, method='', body=''):
        output = self.lib.firmware_step(json.dumps(inputs, allow_nan=False).encode(), method.encode(), body.encode())
        result = json.loads(output)
        if 'error' in result:
            raise RuntimeError(result['error'])
        return result
