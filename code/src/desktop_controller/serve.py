"""Serve the controller locally without retaining stale calibration scripts."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


class ControllerHandler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, max-age=0')
        super().end_headers()


if __name__ == '__main__':
    handler = partial(ControllerHandler, directory=str(Path(__file__).resolve().parent))
    with ThreadingHTTPServer(('127.0.0.1', 8765), handler) as server:
        print('Controller: http://127.0.0.1:8765 (caching disabled)', flush=True)
        server.serve_forever()
