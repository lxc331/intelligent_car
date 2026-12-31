"""On-demand camera snapshots, independent of the 8780 drive process."""
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import select
import shlex
import subprocess
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot/wheeltec_sandbox_trial_20261223"))
from connect_car import CARS, load_vehicle_profile

PORT = 18890
ORIGINS = {"http://127.0.0.1:8780", "http://localhost:8780"}

# Runs only for the lifetime of the SSH pipe. Never writes frames to disk.
CAPTURE = r"""
from pathlib import Path
import sys, select, signal
if Path('/proc/device-tree/serial-number').read_bytes().strip(b'\0\n') != sys.argv[1].encode():
    sys.exit('camera identity mismatch')
import cv2
cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
try:
    if not cam.isOpened():
        sys.exit('camera unavailable')
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    while select.select([sys.stdin], [], [], 4)[0] and sys.stdin.buffer.read(1):
        signal.alarm(3)
        # Drop the buffered image left between requests.
        if not cam.grab():
            break
        ok, image = cam.read()
        if not ok:
            break
        ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            break
        sys.stdout.buffer.write(len(data).to_bytes(4,'big') + data.tobytes())
        sys.stdout.buffer.flush()
        signal.alarm(0)
finally:
    cam.release()
"""


def read_exact(pipe, size, deadline):
    data = bytearray()
    while len(data) < size:
        if not select.select([pipe], [], [], max(0, deadline - time.monotonic()))[0]:
            raise TimeoutError
        part = os.read(pipe.fileno(), size - len(data))
        if not part:
            raise EOFError
        data.extend(part)
    return data


class Camera:
    def __init__(self, vid):
        self.vid = vid
        self.lock = threading.Lock()
        self.proc = None

    def start(self):
        _, domain, serial, _ = CARS[self.vid]
        pins = ROOT / ".work/known_hosts_sticker1" if self.vid == "wheeltec-01" else None
        profile = load_vehicle_profile(self.vid, serial, domain, known_hosts=pins)
        command = shlex.join(["/usr/bin/python3", "-B", "-c", CAPTURE, str(serial)])
        self.proc = subprocess.Popen([*profile.build_ssh_options(), command],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        threading.Thread(target=self.proc.wait, daemon=True).start()

    def snapshot(self):
        with self.lock:
            cold = self.proc is None or self.proc.poll() is not None
            if cold:
                self.start()
            proc = self.proc
            deadline = time.monotonic() + (8 if cold else 0.85)
            try:
                proc.stdin.write(b"f")
                size = int.from_bytes(read_exact(proc.stdout, 4, deadline), "big")
                if not 4 <= size <= 524288:
                    raise ValueError
                data = read_exact(proc.stdout, size, deadline)
                if not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
                    raise ValueError
                return data
            except (OSError, EOFError, ValueError):
                proc.terminate()
                self.proc = None
                raise


cameras = {vid: Camera(vid) for vid in ("wheeltec-01", "wheeltec-02")}


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        origin = self.headers.get("Origin")
        if origin not in ORIGINS or self.headers.get("Host") != f"127.0.0.1:{PORT}":
            return self.send_error(403)
        target = urlsplit(self.path)
        camera = cameras.get(parse_qs(target.query).get("vehicle_id", [""])[0])
        if target.path != "/api/v1/camera/frame.jpg" or not camera:
            return self.send_error(404)
        try:
            data = camera.snapshot()
        except (OSError, EOFError, ValueError, RuntimeError):
            data = b""
        self.send_response(200 if data else 503)
        self.send_header("Access-Control-Allow-Origin", origin)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", "image/jpeg" if data else "text/plain")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        try:
            self.wfile.write(data)
        except ConnectionError:
            pass

    def log_request(self, code="-", size="-"):
        if code != 200:
            super().log_request(code, size)


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
