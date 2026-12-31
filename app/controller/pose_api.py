"""A LAN listener exposing only read-only fleet positions and health."""

from __future__ import annotations

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
import threading
from urllib.parse import parse_qs, urlsplit


DEFAULT_POSE_PORT = 8768


class _PoseServer(ThreadingHTTPServer):
    # Windows SO_REUSEADDR can bind a port already owned by another listener.
    allow_reuse_address = os.name != "nt"
    daemon_threads = True


class PoseApi:
    def __init__(self, poses=None, *, snapshot_provider=None,
                 host="0.0.0.0", port=DEFAULT_POSE_PORT):
        self.poses = poses
        self._snapshot = snapshot_provider if snapshot_provider is not None else poses.snapshot
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def _json(self, payload, status=200):
                body = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                url = urlsplit(self.path)
                if url.path == "/api/health":
                    self._json({"ok": True, "service": "fleet-poses-readonly"})
                    return
                if url.path != "/api/fleet/poses":
                    self._json({"error": "此端口仅提供只读车辆位置接口"}, 404)
                    return
                vehicle_id = (parse_qs(url.query).get("vehicle_id") or [None])[0]
                try:
                    self._json(owner._snapshot(vehicle_id))
                except KeyError:
                    self._json({"error": "车辆未配置"}, 404)
                except RuntimeError as exc:
                    self._json({"error": str(exc)}, 503)

            def do_OPTIONS(self):
                if urlsplit(self.path).path != "/api/fleet/poses":
                    self._json({"error": "接口不存在"}, 404)
                    return
                self.send_response(204)
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET, OPTIONS")
                self.send_header("Access-Control-Max-Age", "600")
                self.end_headers()

            def do_POST(self):
                self._json({"error": "只读接口不接受控制指令"}, 405)

            do_PUT = do_DELETE = do_PATCH = do_POST

            def log_message(self, _format, *_args):
                return

        self.server = _PoseServer((host, port), Handler)
        self._thread = None

    @property
    def port(self):
        return self.server.server_port

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self.server.serve_forever,
                                        kwargs={"poll_interval": .2},
                                        name="fleet-poses-readonly-http", daemon=True)
        self._thread.start()

    def stop(self):
        if self._thread is not None and self._thread.is_alive():
            self.server.shutdown()
            self._thread.join(timeout=1.5)
        self.server.server_close()
