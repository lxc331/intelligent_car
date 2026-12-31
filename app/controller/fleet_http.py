"""Standalone LAN dashboard reader. No vehicle command or desktop GUI startup."""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlsplit

if __package__.startswith("app."):
    from app.carapp.core.dashboard_camera import DashboardCameraHub
    from app.carapp.core.dashboard_feed import DEFAULT_PROJECT_ID, DashboardFeed, load_vehicles
else:
    from carapp.core.dashboard_camera import DashboardCameraHub
    from carapp.core.dashboard_feed import DEFAULT_PROJECT_ID, DashboardFeed, load_vehicles


WEB_ORIGINS = frozenset(("http://127.0.0.1:8765", "http://localhost:8765"))
GET_PATHS = frozenset(("/api/health", "/api/fleet", "/api/fleet/poses", "/api/camera/stream"))


class FleetHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = os.name != "nt"
    daemon_threads = True
    request_queue_size = 64

    def __init__(self, address, feed, cameras):
        self.feed, self.cameras = feed, cameras
        self.vehicle_ids = frozenset(v["id"] for v in feed.vehicles)
        self.stopping = threading.Event()
        super().__init__(address, FleetHTTPHandler)

    def server_close(self):
        self.stopping.set()
        super().server_close()


class FleetHTTPHandler(BaseHTTPRequestHandler):
    server_version = "FleetDashboard/1.0"

    def setup(self):
        super().setup()
        self.connection.settimeout(3.)

    def end_headers(self):
        origin = self.headers.get("Origin")
        if origin in WEB_ORIGINS:
            self.send_header("Access-Control-Allow-Origin", origin)
        self.send_header("Vary", "Origin")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        super().end_headers()

    def _json(self, payload, status=200):
        data = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):
        if urlsplit(self.path).path not in GET_PATHS:
            self._json({"error": "接口不存在"}, 404)
            return
        headers = {v.strip().lower() for v in self.headers.get(
            "Access-Control-Request-Headers", "").split(",") if v.strip()}
        if (self.headers.get("Origin") not in WEB_ORIGINS
                or self.headers.get("Access-Control-Request-Method", "GET") != "GET"
                or headers - {"content-type"}):
            self._json({"error": "未授权的大屏预检请求"}, 403)
            return
        self.send_response(204)
        self.send_header("Access-Control-Allow-Methods", "GET, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Max-Age", "600")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        try:
            parsed = urlsplit(self.path)
            if parsed.path not in GET_PATHS:
                self._json({"error": "接口不存在"}, 404)
                return
            ids = parse_qs(parsed.query, keep_blank_values=True).get("vehicle_id", [])
            if len(ids) > 1 or (ids and not ids[0]):
                self._json({"error": "vehicle_id 必须是一个非空车辆 ID"}, 400)
                return
            vehicle_id = ids[0] if ids else None
            if vehicle_id is not None and vehicle_id not in self.server.vehicle_ids:
                self._json({"error": "车辆未配置"}, 404)
            elif parsed.path == "/api/health":
                self._json({"ok": True, "service": "fleet-dashboard-readonly"})
            elif parsed.path == "/api/fleet":
                self._json(self.server.feed.snapshot())
            elif parsed.path == "/api/fleet/poses":
                self._json(self.server.feed.poses.snapshot(vehicle_id))
            elif vehicle_id is None:
                self._json({"error": "缺少 vehicle_id"}, 400)
            else:
                self._stream(vehicle_id)
        except (BrokenPipeError, ConnectionError, TimeoutError):
            self.close_connection = True

    def _stream(self, vehicle_id):
        hub = self.server.cameras
        hub.acquire(vehicle_id)
        try:
            first = hub.wait_frame(vehicle_id, timeout=1.)
            if first is None:
                self._json({"error": "车辆离线或暂未收到有效 JPEG 画面",
                            "vehicle_id": vehicle_id}, 503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            self.close_connection = True
            item = first
            while item is not None and not self.server.stopping.is_set():
                _sequence, _stamp, data = item
                started = time.monotonic()
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(data)).encode("ascii") + b"\r\n\r\n"
                                 + data + b"\r\n")
                self.wfile.flush()
                if self.server.stopping.wait(max(0., .05 - (time.monotonic() - started))):
                    break
                # Keep the transport at 20 fps when the camera source is slower.
                # Only repeat still-fresh JPEGs. Stalled sources expire in the hub.
                item = hub.wait_frame(vehicle_id, timeout=1.5)
        except OSError:
            pass
        finally:
            hub.release(vehicle_id)

    def do_POST(self):
        self._json({"error": "只读服务不接受车辆控制请求"}, 405)

    do_PUT = do_PATCH = do_DELETE = do_POST

    def log_message(self, _format, *_args):
        pass


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--settings", type=Path,
                        default=Path(__file__).resolve().parents[1] / "config/settings.json")
    parser.add_argument("--project-id", default=DEFAULT_PROJECT_ID)
    parser.add_argument("--pose-source", default="http://127.0.0.1:8768/api/fleet/poses")
    args = parser.parse_args(argv)
    if not args.project_id.strip():
        parser.error("--project-id 不能为空")
    vehicles = load_vehicles(args.settings)
    cameras = DashboardCameraHub(vehicles)
    feed = DashboardFeed(vehicles, cameras, project_id=args.project_id, pose_source=args.pose_source)
    server = FleetHTTPServer((args.host, args.port), feed, cameras)
    try:
        cameras.start()
        feed.start()
        print("Fleet dashboard listening on %s:%d" % (args.host, server.server_port), flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        feed.close()
        cameras.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
