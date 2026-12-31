"""Pure-stdlib ThreadingHTTPServer exposing REST JSON, SSE push, and Web UI.

Security defaults:
- Binds `127.0.0.1` by default (loopback only, never exposed to LAN unless opted-in).
- Strict `X-Content-Type-Options: nosniff`, `Referrer-Policy: no-referrer`, `no-store`.
- Bounded POST body reads (max 32 KiB).
- Motion endpoints are enabled for the sprint and forward commands to the configured
  vehicle control bridge.
"""
from __future__ import annotations

from http.client import HTTPConnection, HTTPException
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse

from .service import ConsoleBusinessService

MAX_POST_BYTES = 32 * 1024
DEFAULT_WEB_ORIGINS: tuple[str, ...] = (
    "http://127.0.0.1:8765",
    "http://localhost:8765",
)
UPSTREAM_LOCKED_POST_PREFIXES: tuple[str, ...] = ("/api/visual-pick/", "/api/terminal/")


def _normalize_web_origins(extra: list[str] | tuple[str, ...] | None) -> frozenset[str]:
    origins = set(DEFAULT_WEB_ORIGINS)
    for item in extra or ():
        raw = str(item or "").strip()
        if not raw:
            continue
        parsed = urlparse(raw)
        if parsed.scheme in ("http", "https") and parsed.netloc and parsed.path in ("", "/"):
            origins.add(f"{parsed.scheme}://{parsed.netloc}")
    return frozenset(origins)


def _make_handler(
    service: ConsoleBusinessService,
    web_dir: Path,
    *,
    web_origins: frozenset[str] = frozenset(DEFAULT_WEB_ORIGINS),
) -> type[SimpleHTTPRequestHandler]:
    web_root = str(web_dir.resolve())

    class ConsoleHTTPHandler(SimpleHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "WheeltecWebConsole/" + ConsoleBusinessService.version

        def __init__(self, *args: Any, **kwargs: Any) -> None:
            super().__init__(*args, directory=web_root, **kwargs)

        def end_headers(self) -> None:
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            req_path = urlparse(self.path).path.lower()
            if req_path.startswith("/api/"):
                self.send_header("Cache-Control", "no-store")
                origin = self.headers.get("Origin")
                self.send_header("Vary", "Origin")
                if origin in web_origins:
                    self.send_header("Access-Control-Allow-Origin", origin)
            elif req_path == "/" or req_path.endswith((".html", ".js", ".css")):
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            super().end_headers()

        def do_OPTIONS(self) -> None:
            req_path = urlparse(self.path).path
            origin = self.headers.get("Origin")
            method = self.headers.get("Access-Control-Request-Method")
            req_headers = {
                h.strip().lower()
                for h in (self.headers.get("Access-Control-Request-Headers") or "").split(",")
                if h.strip()
            }
            if (
                not req_path.startswith("/api/")
                or origin not in web_origins
                or method not in ("GET", "POST")
                or (req_headers - {"content-type"})
            ):
                self._send_json({"ok": False, "error": "cors_origin_not_allowed"}, status=403)
                return
            self.send_response(204)
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Max-Age", "600")
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _send_json(self, payload: dict[str, Any], status: int = 200) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _control_reply(self, result):
            status = 200
            if not result.get("ok"):
                if result.get("error") == "unsupported_servo":
                    status = 501
                elif result.get("state") == "offline":
                    status = 503
                else:
                    status = 409
            self._send_json(result, status)

        def _send_bytes(self, content: bytes, content_type: str, status: int = 200) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def _read_json_body(self) -> dict[str, Any]:
            raw_len = self.headers.get("Content-Length") or "0"
            try:
                length = int(raw_len)
            except ValueError as exc:
                raise ValueError("Invalid Content-Length") from exc
            if length < 0 or length > MAX_POST_BYTES:
                raise ValueError("Request body size out of bounds")
            if length == 0:
                return {}
            raw = self.rfile.read(length)
            # fetch(..., {keepalive:true}) uses text/plain while the body remains JSON.
            obj = json.loads(raw.decode("utf-8-sig"))
            if not isinstance(obj, dict):
                raise ValueError("JSON body must be an object")
            return obj

        def _local_connections(self):
            host = self.headers.get("Host", "")
            port = self.server.server_port
            if (host not in (f"127.0.0.1:{port}", f"localhost:{port}")
                    or self.client_address[0] != "127.0.0.1"
                    or self.headers.get("Origin", f"http://{host}") != f"http://{host}"
                    or self.headers.get("Sec-Fetch-Site", "same-origin") != "same-origin"):
                return {}
            return getattr(self.server, "connections", {})

        def _camera_frame(self, vid):
            port = getattr(self.server, "cameras", {}).get(vid)
            if not port:
                return self._send_json({"error": "camera_unconfigured"}, status=404)
            conn = HTTPConnection("127.0.0.1", port, timeout=0.6)
            try:
                conn.request("GET", "/snapshot.jpg", headers={"Cache-Control": "no-cache"})
                response = conn.getresponse()
                if response.status != 200 or response.headers.get_content_type() != "image/jpeg":
                    raise ValueError
                frame = response.read(524289)
                if len(frame) > 524288 or not frame.startswith(b"\xff\xd8") or not frame.endswith(b"\xff\xd9"):
                    raise ValueError
            except (OSError, HTTPException, ValueError):
                return self._send_json({"error": "camera_unavailable"}, status=503)
            finally:
                conn.close()
            return self._send_bytes(frame, "image/jpeg")

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            query = parse_qs(parsed.query)

            try:
                if path == "/api/v1/camera/frame.jpg":
                    return self._camera_frame(query.get("vehicle_id", [""])[0])
                if path == "/api/v1/connections":
                    self._send_json({vid: c.status() for vid, c in self._local_connections().items()})
                    return
                if path == "/api/gamepad/sample":
                    reader = getattr(self.server, "xinput", None)
                    if self.headers.get("Sec-Fetch-Site", "same-origin") != "same-origin":
                        self._send_json({"ok": False}, status=403)
                        return
                    self._send_json({"enabled": bool(reader), "sample": reader.sample() if reader else None})
                    return
                if path == "/api/v1/health":
                    self._send_json(dict(service.health(), plan_only=getattr(self.server, "plan_only", False),
                                         pose_reset_vehicles=list(self._local_connections())))
                    return
                if path == "/api/v1/overview":
                    self._send_json(service.get_fleet_overview())
                    return
                if path == "/api/v1/fleet/snapshot":
                    self._send_json(service.get_unified_fleet_snapshot())
                    return
                if path == "/api/v1/traffic-signal":
                    self._send_json(service.get_traffic_signal_snapshot())
                    return
                if path == "/api/v1/traffic-checkpoints":
                    self._send_json(service.get_traffic_checkpoints())
                    return
                if path == "/api/v1/traffic-checkpoints/teaching-files":
                    self._send_json(service.list_teaching_files())
                    return
                if path == "/api/v1/vehicles":
                    self._send_json(service.list_vehicles())
                    return
                if path == "/api/v1/map":
                    self._send_json(service.get_map_bundle())
                    return
                if path.startswith("/api/v1/map/layer/") and path.endswith(".png"):
                    layer = path[len("/api/v1/map/layer/") : -4]
                    png = service.get_map_layer_png(layer)
                    self._send_bytes(png, "image/png")
                    return
                if path == "/api/v1/logs":
                    vid = (query.get("vehicle_id") or [None])[0]
                    cat = (query.get("category") or [None])[0]
                    limit = int((query.get("limit") or ["120"])[0])
                    self._send_json({"logs": service.get_logs(vehicle_id=vid, category=cat, limit=limit)})
                    return
                if path == "/api/v1/events":
                    self._handle_sse()
                    return

                # Upstream `lxc331/intelligent_car` (`app_web` / `app_3_4` @ e49a08a) compatibility
                if path == "/api/health":
                    h = service.health()
                    self._send_json(
                        {
                            "ok": True,
                            "service": "wheeltec_app_3_4",
                            "offline": not h["vehicle_contacted"],
                            "simulated": h["simulated"],
                            "motion_enabled": h["motion_enabled"],
                            "numbers": [3, 4],
                        }
                    )
                    return
                if path == "/api/fleet":
                    req_vid = (query.get("vehicle_id") or [None])[0]
                    self._send_json(service.get_upstream_app_fleet(req_vid))
                    return
                if path == "/api/fleet/poses":
                    inc_sim = (query.get("include_sim") or ["0"])[0].lower() in ("1", "true", "yes")
                    self._send_json(service.get_upstream_fleet_poses(include_sim=inc_sim))
                    return
                if path == "/api/sandbox/state":
                    self._send_json(service.get_upstream_sandbox_state())
                    return
                if path == "/api/routes":
                    self._control_reply(service.submit_control("route_list", {
                        "vehicle_id": (query.get("vehicle_id") or [None])[0],
                        "network_id": (query.get("network_id") or [None])[0],
                    }))
                    return
                if path == "/api/control/state":
                    req_vid = (query.get("vehicle_id") or [None])[0]
                    if not req_vid:
                        raise ValueError("vehicle_id is required")
                    self._send_json(service.get_control_state(req_vid))
                    return

                parts = [unquote(p) for p in path.strip("/").split("/") if p]
                if len(parts) >= 4 and parts[:3] == ["api", "v1", "vehicles"]:
                    vid = parts[3]
                    sub = "/".join(parts[4:])
                    if sub == "snapshot":
                        self._send_json(service.get_vehicle_snapshot(vid))
                        return
                    if sub == "control/contract":
                        self._send_json(service.get_control_contract(vid))
                        return
                    if sub == "nav2/state":
                        self._send_json(service.get_nav2_state(vid))
                        return

                if path.startswith("/api/"):
                    self._send_json({"ok": False, "error": "endpoint_not_found", "path": path}, status=404)
                    return
            except KeyError as exc:
                self._send_json({"ok": False, "error": "not_found", "detail": str(exc)}, status=404)
                return
            except ValueError as exc:
                self._send_json({"ok": False, "error": "bad_request", "reason": str(exc), "detail": str(exc)}, status=400)
                return
            except Exception as exc:
                self._send_json({"ok": False, "error": "internal_error", "detail": str(exc)}, status=500)
                return

            super().do_GET()

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            try:
                origin = self.headers.get("Origin")
                if origin and origin != "http://" + self.headers.get("Host", "") and origin not in web_origins:
                    raise PermissionError("未授权的大屏来源")
                body = self._read_json_body()
                if path == "/api/routes/preview":
                    self._send_json(service.plan_route(body))
                    return
                if path == "/api/v1/traffic-checkpoints/calibrate" and body.get("apply") is not True:
                    self._send_json(service.calibrate_traffic_checkpoints(body))
                    return
                if getattr(self.server, "plan_only", False):
                    self._send_json({"ok": False, "reason": "plan_only"}, status=403)
                    return
                if path == "/api/v1/connections":
                    connection = self._local_connections().get(str(body.get("vehicle_id")))
                    if not connection or self.headers.get_content_type() != "application/json":
                        raise PermissionError("请通过本机 SSH 转发模式的同源控制台操作")
                    connection.request(body.get("action"), body.get("start_node", 1),
                                       body.get("rear_verified", False))
                    self._send_json({"ok": True}, status=202)
                    return
                if path in ("/api/routes/load", "/api/routes/save"):
                    action = "route_load" if path.endswith("/load") else "route_save"
                    self._control_reply(service.submit_control(action, body))
                    return
                if path == "/api/v1/logs/clear":
                    service.clear_logs()
                    self._send_json({"ok": True})
                    return
                if path == "/api/v1/traffic-signal/source":
                    host = self.headers.get("Host", "")
                    origin = self.headers.get("Origin")
                    if origin is not None and origin != f"http://{host}":
                        raise PermissionError("红绿灯监听模式切换仅允许本机同源控制台发起")
                    action = str(body.get("action") or "offline")
                    sig_snap = service.configure_traffic_signal(action, body)
                    self._send_json({"ok": True, "traffic_signal": sig_snap})
                    return
                if path == "/api/v1/traffic-checkpoints":
                    self._send_json(service.save_traffic_checkpoints(body))
                    return
                if path == "/api/v1/traffic-checkpoints/calibrate":
                    self._send_json(service.calibrate_traffic_checkpoints(body))
                    return

                if path == "/api/external/cruise/start":
                    self._control_reply(service.external_cruise_start(body))
                    return
                fleet = {"/api/fleet/cruise/start": "cruise_start", "/api/fleet/cruise/stop": "stop",
                         "/api/fleet/estop": "estop"}
                if path in fleet:
                    self._control_reply(service.fleet_command(fleet[path], body))
                    return
                if path.startswith("/api/control/"):
                    cmd = path.removeprefix("/api/control/")
                    if cmd == "relocalize":
                        if (str(body.get("vehicle_id")) not in self._local_connections()
                                or self.headers.get_content_type() != "application/json"):
                            raise PermissionError("请通过本机同源实车上位机重新定位")
                        self._control_reply(service.submit_control(cmd, body))
                        return
                    if cmd in ("press", "release", "servo", "stop", "estop", "reset", "start", "traffic_lights", "cruise_profile", "obstacle_stop", "red_bypass_296"):
                        self._control_reply(service.submit_control("cruise_start" if cmd == "start" else cmd, body))
                        return
                if path.startswith(UPSTREAM_LOCKED_POST_PREFIXES):
                    self._send_json({"ok": False, "locked": True, "reason": "该功能未接入"}, status=423)
                    return

                parts = [unquote(p) for p in path.strip("/").split("/") if p]
                if len(parts) >= 5 and parts[:3] == ["api", "v1", "vehicles"]:
                    vid = parts[3]
                    sub = "/".join(parts[4:])
                    if sub == "source":
                        action = str(body.get("action") or "select")
                        if action in ("ssh_connect", "live_ssh"):
                            host = self.headers.get("Host", "")
                            origin = self.headers.get("Origin")
                            hostname = urlparse(f"//{host}").hostname
                            if (hostname not in ("127.0.0.1", "localhost")
                                    or self.client_address[0] != "127.0.0.1"
                                    or (origin is not None and origin != f"http://{host}")
                                    or self.headers.get_content_type() != "application/json"):
                                raise PermissionError("实车入口须通过本机同源控制台访问")
                        snap = service.configure_source(vid, action, body)
                        self._send_json({"ok": True, "snapshot": snap})
                        return
                    if sub == "ssh-plan":
                        plan = service.plan_ssh_connection(vid, body)
                        self._send_json({"ok": True, "plan": plan})
                        return
                    if sub == "teleop/cmd_vel":
                        self._control_reply(service.submit_control("teleop", body, vid))
                        return
                    if sub == "teleop/stop":
                        self._control_reply(service.submit_control("estop", body, vid))
                        return
                    if sub == "gamepad/state":
                        res = service.submit_gamepad_preview(vid, body)
                        self._send_json({"ok": True, "locked": True, "preview": res}, status=200)
                        return
                    if sub == "nav2/navigate_to_pose":
                        res = service.submit_nav2_goal_dry_run(vid, body)
                        self._send_json({"ok": False, "locked": True, "dry_run": res}, status=423)
                        return
                    if sub == "nav2/cancel":
                        res = service.submit_nav2_cancel_dry_run(vid, body)
                        self._send_json({"ok": False, "locked": True, "dry_run": res}, status=423)
                        return

                self._send_json({"ok": False, "error": "endpoint_not_found", "path": path}, status=404)
            except KeyError as exc:
                self._send_json({"ok": False, "error": "not_found", "detail": str(exc)}, status=404)
            except PermissionError as exc:
                self._send_json({"ok": False, "error": "forbidden_in_v01", "detail": str(exc)}, status=403)
            except (ValueError, RecursionError) as exc:
                self._send_json({"ok": False, "error": "bad_request", "reason": str(exc), "detail": str(exc)}, status=400)
            except Exception as exc:
                self._send_json({"ok": False, "error": "internal_error", "detail": str(exc)}, status=500)

        def _handle_sse(self) -> None:
            self.close_connection = True
            sub = service.subscribe()
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            try:
                # Immediately push initial overview snapshot so UI hydrates without waiting
                init_payload = json.dumps(service.get_fleet_overview(), ensure_ascii=False).encode("utf-8")
                self.wfile.write(b"event: overview\ndata: " + init_payload + b"\n\n")
                self.wfile.flush()

                while not service.stopped:
                    try:
                        item = sub.get(timeout=8.0)
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
                        continue
                    ev = str(item.get("event", "message"))
                    if ev == "stop":
                        break
                    data = json.dumps(item.get("data"), ensure_ascii=False).encode("utf-8")
                    self.wfile.write(f"event: {ev}\n".encode("ascii") + b"data: " + data + b"\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                service.unsubscribe(sub)

        def log_message(self, fmt: str, *args: Any) -> None:
            if self.path.startswith("/api/"):
                return
            super().log_message(fmt, *args)

    return ConsoleHTTPHandler


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def build_http_server(
    service: ConsoleBusinessService,
    web_dir: Path,
    *,
    host: str = "127.0.0.1",
    port: int = 8780,
    web_origins: list[str] | tuple[str, ...] | None = None,
) -> ReusableThreadingHTTPServer:
    allowed_origins = _normalize_web_origins(web_origins)
    handler_cls = _make_handler(service, web_dir, web_origins=allowed_origins)
    return ReusableThreadingHTTPServer((host, int(port)), handler_cls)
