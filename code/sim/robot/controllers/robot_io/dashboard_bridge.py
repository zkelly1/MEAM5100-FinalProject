"""Thread-safe dashboard transport. Webots calls stay on its controller thread."""
import collections
import json
import mimetypes
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


class Exchange:
    """Bounded request mailbox; the firmware loop owns validation and execution."""
    def __init__(self, timeout=2.0):
        self.lock = threading.Lock()
        self.requests = collections.deque()
        self.timeout = timeout

    def transact(self, method, body=''):
        request = {'method': method, 'body': body, 'done': threading.Event(),
                   'cancelled': False, 'deadline': time.monotonic()+self.timeout}
        with self.lock:
            if len(self.requests) >= 16:
                return 503, '{"error":"Simulator request queue is full"}'
            self.requests.append(request)
        if not request['done'].wait(self.timeout):
            with self.lock:
                request['cancelled'] = True
            return 503, '{"error":"Simulator is paused or not stepping"}'
        return request['result']

    def take(self):
        with self.lock:
            while self.requests:
                request = self.requests.popleft()
                if not request['cancelled'] and time.monotonic() < request['deadline']:
                    return request
        return None

    def complete(self, request, result):
        request['result'] = result
        request['done'].set()


def start_server(exchange, dashboard, port=8080):
    dashboard = dashboard.resolve()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, body, mime='application/json'):
            if mime == 'application/json':
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/state':
                status, body = exchange.transact('GET')
                self.reply(status, body.encode(), 'application/json; charset=utf-8')
                return
            if path in ('/', '/index.html') and urlsplit(self.path).query != 'sim=1':
                self.send_response(302)
                self.send_header('Location', '/?sim=1')
                self.end_headers()
                return
            # Only dashboard files can be served, never adjacent repository files.
            file = (dashboard / ('index.html' if path == '/' else path.lstrip('/'))).resolve()
            if not file.is_relative_to(dashboard) or not file.is_file():
                self.reply(404, {'error': 'Not found'})
                return
            self.reply(200, file.read_bytes(), mimetypes.guess_type(file.name)[0] or 'application/octet-stream')

        def do_POST(self):
            if urlsplit(self.path).path != '/state':
                self.reply(404, {'error': 'Unknown API endpoint'})
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 16384:
                    raise ValueError('Invalid command size')
                self.connection.settimeout(2)
                body = self.rfile.read(length).decode('utf-8')
                status, response = exchange.transact('POST', body)
            except (ValueError, OverflowError, OSError) as error:
                self.reply(400, {'ok': False, 'error': str(error)})
                return
            self.reply(status, response.encode(), 'application/json; charset=utf-8')

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server
