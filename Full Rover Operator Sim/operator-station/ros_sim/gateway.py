"""Local browser transport. ROS timer consumes only fresh, single-owner input."""
from collections import deque
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import json
from math import hypot
import re
from threading import Lock
from time import monotonic

from model import EMPTY, TIMEOUT

# IDs match usb_camera_publisher. FOV is vertical, matching the render lenses.
CAMERAS = {0: 78, 2: 76, 4: 66, 6: 82, 8: 78, 10: 78}
CLIENT = re.compile(r"[A-Za-z0-9_-]{12,80}")


class Gateway:
    def __init__(self, state):
        self.lock = Lock()
        self.owner = None
        self.resetting = False
        self.last = -1e9
        self.seq = -1
        self.input = EMPTY
        self.mode = "stop"
        self.events = deque(maxlen=24)
        self.frames = {}
        self.state = state

    def accept(self, packet, now=None):
        now = monotonic() if now is None else now
        client, seq = packet.get("client"), packet.get("seq")
        if not isinstance(client, str) or CLIENT.fullmatch(client) is None or type(seq) is not int or seq < 0:
            return False
        mode, motion, events = packet.get("mode"), packet.get("motion"), packet.get("events")
        if mode not in ("stop", "drive", "arm") or not isinstance(motion, dict) or not isinstance(events, list):
            return False
        with self.lock:
            if self.resetting:
                return False
            if client != self.owner:
                if now - self.last < TIMEOUT:
                    return False
                self.owner, self.seq = client, -1
                self.frames.clear()
                self.events.clear()
            if seq <= self.seq:
                return False
            self.seq, self.last = seq, now
            if self.mode != mode:
                self.events.clear()
            self.mode, self.input = mode, motion
            if mode == "arm":
                self.events.extend(events[:16])
            return True

    def take(self, now=None):
        now = monotonic() if now is None else now
        with self.lock:
            if self.resetting or now - self.last >= TIMEOUT:
                self.events.clear()
                self.frames.clear()
                return "stop", EMPTY, [], {}
            result = self.mode, self.input, list(self.events), self.frames
            self.events.clear()
            self.frames = {}
            return result


    def latest(self):
        with self.lock:
            return self.state

    def reset_position(self, action):
        with self.lock:
            if self.resetting:
                raise RuntimeError("The rover is already resetting.")
            self.resetting = True
            self.mode, self.input, self.last = "stop", EMPTY, -1e9
            self.events.clear()
        try:
            action()
        finally:
            with self.lock:
                self.resetting = False


def make_server(gateway, port, dist=None, *, suspension=None, reset=None):
    dist = dist or Path(__file__).resolve().parents[1] / "dist"
    origin = f"http://127.0.0.1:{port}"
    host = f"127.0.0.1:{port}"

    class Browser(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(dist), **kwargs)

        def log_request(self, code="-", size="-"):
            if str(code)[0] in "45" and str(code) not in ("409", "404"):
                super().log_request(code, size)

        def answer(self, status, body=None):
            self.send_response(status)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            if body is not None:
                data = json.dumps(body, allow_nan=False).encode()
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            if body is not None:
                self.wfile.write(data)

        def do_GET(self):
            if self.headers.get("Host") != host:
                return self.answer(403)
            if self.path == "/api/sim/state":
                with gateway.lock:
                    value = gateway.state
                return self.answer(200, value)
            if self.path == "/api/sim/suspension":
                if suspension is None:
                    return self.answer(404)
                return self.answer(200, suspension.state())
            return super().do_GET()

        def do_POST(self):
            if self.headers.get("Host") != host or self.headers.get("Origin") != origin:
                return self.answer(403)
            try:
                length = int(self.headers["Content-Length"])
            except (TypeError, ValueError):
                return self.answer(411)
            if self.path == "/api/sim/suspension":
                if suspension is None:
                    return self.answer(404)
                if not 0 < length <= 1024 or self.headers.get_content_type() != "application/json":
                    return self.answer(400)
                with gateway.lock:
                    state = gateway.state
                twist = state.get("twist")
                if state.get('backend') != 'gazebo' or not twist:
                    return self.answer(409, {'error': 'Waiting for fresh Gazebo motion feedback.'})
                if hypot(*twist[:2]) > .04 or abs(twist[2]) > .10:
                    return self.answer(409, {"error": "Stop the rover before applying settings."})
                try:
                    value = suspension.apply(json.loads(self.rfile.read(length)))
                except ValueError as error:
                    return self.answer(400, {"error": str(error)})
                except RuntimeError as error:
                    return self.answer(503, {"error": str(error)})
                return self.answer(200, value)
            if self.path == "/api/sim/reset-position":
                if reset is None:
                    return self.answer(404)
                if length != 2 or self.headers.get_content_type() != "application/json":
                    return self.answer(400)
                if self.rfile.read(2) != b"{}":
                    return self.answer(400)
                try:
                    gateway.reset_position(reset)
                except RuntimeError as error:
                    return self.answer(503, {"error": str(error)})
                return self.answer(200, {"ok": True})
            if self.path == "/api/sim/input":
                if not 0 < length <= 8192 or self.headers.get_content_type() != "application/json":
                    return self.answer(400)
                try:
                    packet = json.loads(self.rfile.read(length))
                except (ValueError, UnicodeError):
                    return self.answer(400)
                return self.answer(204 if isinstance(packet, dict) and gateway.accept(packet) else 409)
            match = re.fullmatch(r"/api/sim/camera/(\d+)", self.path)
            if match and int(match[1]) in CAMERAS:
                if not 0 < length <= 180_000 or self.headers.get_content_type() != "image/jpeg":
                    return self.answer(400)
                jpeg = self.rfile.read(length)
                if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
                    return self.answer(400)
                with gateway.lock:
                    if self.headers.get("X-Sim-Client") != gateway.owner or monotonic()-gateway.last >= TIMEOUT:
                        return self.answer(409)
                    gateway.frames[int(match[1])] = jpeg
                return self.answer(204)
            return self.answer(404)

    return ThreadingHTTPServer(("127.0.0.1", port), Browser)
