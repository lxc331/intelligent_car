"""Local HTTP entry point for the isolated dashboard prototype."""

from __future__ import annotations

import argparse
import json
import queue
import sys
import threading
import time
import urllib.request
import webbrowser
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app_new.core.dashboard_data import DashboardRepository
from app_new.core.camera_hub import CameraHub
from app_new.core.control_hub import ControlHub
from app_new.core.terminal_hub import TerminalHub
from app_new.core.visual_pick_service import VisualPickService
from app_new.core.probe import EndpointProbe
from app_new.core.sandbox_service import SandboxService


APP_NEW_DIR = Path(__file__).resolve().parent
ROOT_DIR = APP_NEW_DIR.parent
WEB_DIR = APP_NEW_DIR / "web"
SETTINGS_PATH = ROOT_DIR / "app" / "config" / "settings.json"
SAVED_MAPS_PATH = ROOT_DIR / "app" / "savedMap"
MAX_SNAPSHOT_BYTES = 4 * 1024 * 1024


class DashboardHandler(SimpleHTTPRequestHandler):
    repository: DashboardRepository
    camera_hub: CameraHub | None
    control_hub: ControlHub | None
    visual_pick: VisualPickService | None
    terminal_hub: TerminalHub | None
    sandbox_service: SandboxService | None
    server_version = "ClawPiDashboard/0.1"

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/api/dashboard":
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            try:
                payload = self.repository.snapshot(requested)
            except Exception as exc:
                self._json({"error": str(exc)}, status=500)
                return
            self._augment_control_state(payload)
            self._json(payload)
            return
        if parsed.path == "/api/control/state":
            if self.control_hub is None:
                self._json({"error": "控制服务未启用"}, status=503)
                return
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            if requested:
                self._json(self.control_hub.state(requested))
            else:
                self._json(self.control_hub.snapshot())
            return
        if parsed.path == "/api/visual-pick/state":
            if self.visual_pick is None:
                self._json({"error": "视觉夹取服务未启用"}, status=503)
                return
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            if requested:
                self._json(self.visual_pick.snapshot(requested))
            else:
                self._json(self.visual_pick.snapshot_all())
            return
        if parsed.path == "/api/terminal/state":
            if self.terminal_hub is None:
                self._json({"error": "终端服务未启用"}, status=503)
                return
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            if requested:
                self._json(self.terminal_hub.state(requested))
            else:
                self._json(self.terminal_hub.states())
            return
        if parsed.path == "/api/sandbox/state":
            if self.sandbox_service is None:
                self._json({"error": "沙盘生态服务未启用"}, status=503)
                return
            self._json(self.sandbox_service.snapshot())
            return
        if parsed.path == "/api/terminal/events":
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            self._terminal_events(requested)
            return
        if parsed.path in ("/api/terminal/files", "/api/terminal/file"):
            if self.terminal_hub is None:
                self._json({"error": "终端服务未启用"}, status=503)
                return
            query = parse_qs(parsed.query)
            vehicle_id = (query.get("vehicle_id") or [""])[0]
            path = (query.get("path") or ["~"])[0]
            scope = (query.get("scope") or ["host"])[0]
            try:
                if parsed.path.endswith("/files"):
                    result = self.terminal_hub.list_directory(
                        vehicle_id,
                        path,
                        scope,
                    )
                else:
                    result = self.terminal_hub.read_file(
                        vehicle_id,
                        path,
                        scope,
                    )
            except Exception as exc:
                self._json({"ok": False, "reason": str(exc)}, status=400)
                return
            self._json(result)
            return
        if parsed.path == "/api/camera/stream":
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            self._camera_stream(requested)
            return
        if parsed.path == "/api/camera":
            query = parse_qs(parsed.query)
            requested = (query.get("vehicle_id") or [None])[0]
            self._camera_snapshot(requested)
            return
        if parsed.path == "/api/health":
            self._json({"ok": True, "service": "app_new_dashboard"})
            return
        super().do_GET()

    def do_POST(self):
        parsed = urlparse(self.path)
        control_paths = (
            "/api/control/press",
            "/api/control/release",
            "/api/control/servo",
        )
        visual_paths = (
            "/api/visual-pick/analysis",
            "/api/visual-pick/color",
            "/api/visual-pick/prepare",
            "/api/visual-pick/calibrate",
            "/api/visual-pick/start",
            "/api/visual-pick/cancel",
        )
        terminal_paths = (
            "/api/terminal/connect",
            "/api/terminal/disconnect",
            "/api/terminal/input",
            "/api/terminal/resize",
            "/api/terminal/clear",
            "/api/terminal/container",
        )
        if parsed.path not in control_paths + visual_paths + terminal_paths:
            self._json({"error": "接口不存在"}, status=404)
            return
        is_visual = parsed.path in visual_paths
        is_terminal = parsed.path in terminal_paths
        if is_visual and self.visual_pick is None:
            self._json({"error": "视觉夹取服务未启用"}, status=503)
            return
        if is_terminal and self.terminal_hub is None:
            self._json({"error": "终端服务未启用"}, status=503)
            return
        if not is_visual and not is_terminal and self.control_hub is None:
            self._json({"error": "控制服务未启用"}, status=503)
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
            if length <= 0 or length > 16 * 1024:
                raise ValueError("请求体大小无效")
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("请求体必须是对象")
            vehicle_id = str(payload.get("vehicle_id") or "")
            if not vehicle_id:
                raise ValueError("缺少 vehicle_id")
            if is_terminal:
                try:
                    if parsed.path.endswith("/connect"):
                        state = self.terminal_hub.connect(
                            vehicle_id,
                            payload.get("username"),
                            payload.get("password"),
                            payload.get("port"),
                        )
                        result = {"ok": True, "state": state}
                    elif parsed.path.endswith("/disconnect"):
                        result = {
                            "ok": True,
                            "state": self.terminal_hub.disconnect(vehicle_id),
                        }
                    elif parsed.path.endswith("/input"):
                        result = {
                            "ok": self.terminal_hub.send(
                                vehicle_id,
                                payload.get("text", ""),
                            )
                        }
                    elif parsed.path.endswith("/resize"):
                        result = {
                            "ok": self.terminal_hub.resize(
                                vehicle_id,
                                payload.get("columns", 100),
                                payload.get("rows", 30),
                            )
                        }
                    elif parsed.path.endswith("/clear"):
                        result = {
                            "ok": self.terminal_hub.clear(vehicle_id)
                        }
                    else:
                        result = {
                            "ok": self.terminal_hub.enter_container(vehicle_id)
                        }
                except Exception as exc:
                    result = {"ok": False, "reason": str(exc)}
                status = 200 if result.get("ok") else 409
                self._json(result, status=status)
                return
            if is_visual:
                if parsed.path.endswith("/analysis"):
                    result = self.visual_pick.set_analysis_enabled(
                        vehicle_id,
                        bool(payload.get("enabled")),
                    )
                elif parsed.path.endswith("/color"):
                    result = self.visual_pick.set_color(
                        vehicle_id,
                        payload.get("color"),
                    )
                elif parsed.path.endswith("/prepare"):
                    result = self.visual_pick.prepare(vehicle_id)
                elif parsed.path.endswith("/calibrate"):
                    result = self.visual_pick.calibrate(vehicle_id)
                elif parsed.path.endswith("/start"):
                    result = self.visual_pick.start(
                        vehicle_id,
                        payload.get("distance"),
                    )
                else:
                    result = self.visual_pick.cancel(vehicle_id)
                status = 200 if result.get("ok") else 409
                self._json(result, status=status)
                return
            sequence = payload.get("sequence")
            if parsed.path.endswith("/servo"):
                result = self.control_hub.servo_action(
                    vehicle_id,
                    str(payload.get("action") or ""),
                )
            elif parsed.path.endswith("/press"):
                if "keys" in payload:
                    result = self.control_hub.press_keys(
                        vehicle_id,
                        payload.get("keys"),
                        payload.get("speed", 0.06),
                        sequence=sequence,
                    )
                else:
                    result = self.control_hub.press(
                        vehicle_id,
                        str(payload.get("action") or ""),
                        payload.get("speed", 0.06),
                        sequence=sequence,
                    )
            else:
                result = self.control_hub.release(
                    vehicle_id,
                    sequence=sequence,
                )
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._json({"ok": False, "reason": str(exc)}, status=400)
            return
        status = 200 if result.get("ok") else 409
        self._json(result, status=status)

    def end_headers(self):
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        request_path = urlparse(self.path).path.lower()
        if self.path.startswith("/api/"):
            self.send_header("Cache-Control", "no-store")
        elif request_path == "/" or request_path.endswith((".html", ".js", ".css")):
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Expires", "0")
        super().end_headers()

    def _json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _augment_control_state(self, payload: dict) -> None:
        if self.control_hub is None:
            return
        states = self.control_hub.snapshot()
        payload["control"] = states

        def merge(vehicle: dict) -> None:
            state = states.get(vehicle.get("id"))
            if not state:
                return
            vehicle["control_connected"] = bool(state.get("connected"))
            vehicle["battery_mv"] = state.get("battery_mv")
            vehicle["battery_voltage"] = state.get("battery_voltage")
            voltage = state.get("battery_voltage")
            vehicle["battery_label"] = (
                "%.2f V" % float(voltage)
                if voltage is not None
                else "--"
            )

        for vehicle in payload.get("vehicles") or ():
            merge(vehicle)
        merge(payload.get("vehicle") or {})

    def _terminal_events(self, requested_vehicle: str | None) -> None:
        if self.terminal_hub is None:
            self._json({"error": "终端服务未启用"}, status=503)
            return
        if not requested_vehicle:
            self._json({"error": "缺少 vehicle_id"}, status=400)
            return
        try:
            subscriber = self.terminal_hub.subscribe(requested_vehicle)
        except KeyError as exc:
            self._json({"error": str(exc)}, status=404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        try:
            while not self.terminal_hub.stopped:
                try:
                    event = subscriber.get(timeout=10.0)
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
                    continue
                if event.get("kind") == "stop":
                    break
                payload = json.dumps(event, ensure_ascii=False).encode("utf-8")
                self.wfile.write(b"data: " + payload + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.terminal_hub.unsubscribe(requested_vehicle, subscriber)

    def _camera_snapshot(self, requested_vehicle: str | None) -> None:
        try:
            target = self.repository.camera_target(requested_vehicle)
            url = "http://%s:%d%s" % (
                target["host"],
                target["port"],
                target["path"],
            )
            request = urllib.request.Request(
                url,
                headers={"User-Agent": "ClawPi-Dashboard/0.1"},
            )
            with urllib.request.urlopen(request, timeout=3.5) as response:
                payload = response.read(MAX_SNAPSHOT_BYTES + 1)
            if not payload or len(payload) > MAX_SNAPSHOT_BYTES:
                raise ValueError("画面为空或超过 4 MB")
            if payload.startswith(b"\xff\xd8"):
                content_type = "image/jpeg"
            elif payload.startswith(b"\x89PNG\r\n\x1a\n"):
                content_type = "image/png"
            else:
                raise ValueError("车辆返回的不是 JPEG/PNG 画面")
        except Exception as exc:
            self._json({"error": str(exc)[:120]}, status=502)
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def _camera_stream(self, requested_vehicle: str | None) -> None:
        if self.camera_hub is None:
            self._json({"error": "视频流服务未启用"}, status=503)
            return
        if not requested_vehicle:
            self._json({"error": "缺少 vehicle_id"}, status=400)
            return
        try:
            subscriber = self.camera_hub.subscribe(requested_vehicle)
            first_frame = subscriber.get(timeout=3.5)
        except KeyError as exc:
            self._json({"error": str(exc)}, status=404)
            return
        except queue.Empty:
            try:
                self.camera_hub.unsubscribe(requested_vehicle, subscriber)
            except Exception:
                pass
            state = self.camera_hub.state(requested_vehicle)
            self._json(
                {
                    "error": (
                        state.get("last_error")
                        or "%s 视频流暂未收到画面" % requested_vehicle
                    )
                },
                status=504,
            )
            return

        boundary = b"clawpi-frame"
        self.send_response(200)
        self.send_header(
            "Content-Type",
            "multipart/x-mixed-replace; boundary=%s" % boundary.decode(),
        )
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        self.close_connection = True
        try:
            self._write_stream_frame(boundary, first_frame)
            while not self.camera_hub.stopped:
                try:
                    item = subscriber.get(timeout=7.0)
                except queue.Empty:
                    break
                self._write_stream_frame(boundary, item)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.camera_hub.unsubscribe(requested_vehicle, subscriber)

    def _write_stream_frame(self, boundary: bytes, item: tuple) -> None:
        _timestamp, payload, mode = item
        content_type = "image/png" if mode == "png" else "image/jpeg"
        header = (
            b"--"
            + boundary
            + b"\r\nContent-Type: "
            + content_type.encode("ascii")
            + b"\r\nContent-Length: "
            + str(len(payload)).encode("ascii")
            + b"\r\n\r\n"
        )
        self.wfile.write(header)
        self.wfile.write(payload)
        self.wfile.write(b"\r\n")
        self.wfile.flush()

    def log_message(self, fmt, *args):
        # Keep the console useful during local development without request noise.
        if self.path.startswith("/api/"):
            return
        super().log_message(fmt, *args)


def _probe_targets(repository: DashboardRepository) -> list[dict]:
    return [
        {
            "id": vehicle["id"],
            "host": vehicle["endpoint"],
            "ws_port": vehicle["ws_port"],
            "http_port": vehicle["http_port"],
        }
        for vehicle in repository.snapshot()["vehicles"]
    ]


def build_server(
    host: str = "127.0.0.1",
    port: int = 8765,
    *,
    enable_probe: bool = True,
    enable_camera_stream: bool = True,
    enable_control: bool = True,
) -> tuple[
    ThreadingHTTPServer,
    DashboardRepository,
    EndpointProbe | None,
    CameraHub | None,
    ControlHub | None,
    VisualPickService | None,
    TerminalHub | None,
    SandboxService | None,
]:
    repository = DashboardRepository(SETTINGS_PATH, SAVED_MAPS_PATH)
    probe = None
    if enable_probe:
        probe = EndpointProbe(_probe_targets(repository))
        probe.start()
        repository.set_probe(probe)
    camera_hub = None
    if enable_camera_stream:
        camera_sources = [
            repository.camera_target(vehicle["id"])
            for vehicle in repository.snapshot()["vehicles"]
        ]
        camera_hub = CameraHub(camera_sources, log=print)
        camera_hub.start()
    control_hub = None
    control_targets = []
    if enable_control:
        control_targets = [
            repository.control_target(vehicle["id"])
            for vehicle in repository.snapshot()["vehicles"]
        ]
        control_hub = ControlHub(control_targets, log=print)
        control_hub.start()
    visual_pick = None
    if control_hub is not None and camera_hub is not None and control_targets:
        visual_pick = VisualPickService(
            control_targets,
            camera_hub,
            control_hub,
        )
    terminal_hub = None
    if control_targets:
        terminal_targets = []
        for target in control_targets:
            terminal_cfg = (target.get("config") or {}).get("terminal") or {}
            terminal_targets.append(
                {
                    "vehicle_id": target["vehicle_id"],
                    "host": target["host"],
                    "port": int(terminal_cfg.get("port") or 22),
                    "username": str(terminal_cfg.get("username") or "pi"),
                }
            )
        terminal_hub = TerminalHub(
            terminal_targets,
            known_hosts=ROOT_DIR / "app" / "config" / "ssh_known_hosts",
        )
        terminal_hub.start()
    sandbox_service = None
    try:
        sandbox_service = SandboxService(
            json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        )
        sandbox_service.start()
    except Exception:
        sandbox_service = None
    DashboardHandler.camera_hub = camera_hub
    DashboardHandler.control_hub = control_hub
    DashboardHandler.visual_pick = visual_pick
    DashboardHandler.terminal_hub = terminal_hub
    DashboardHandler.sandbox_service = sandbox_service
    DashboardHandler.repository = repository
    handler = partial(DashboardHandler, directory=str(WEB_DIR))
    server = ThreadingHTTPServer((host, int(port)), handler)
    server.daemon_threads = True
    return server, repository, probe, camera_hub, control_hub, visual_pick, terminal_hub, sandbox_service


def _open_after_delay(url: str) -> None:
    time.sleep(0.7)
    try:
        webbrowser.open(url)
    except Exception:
        pass


def run() -> int:
    parser = argparse.ArgumentParser(description="ClawPi isolated data dashboard")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--open", action="store_true", dest="open_browser")
    parser.add_argument("--no-probe", action="store_true")
    parser.add_argument("--no-control", action="store_true")
    args = parser.parse_args()

    server, _repository, probe, camera_hub, control_hub, visual_pick, terminal_hub, sandbox_service = build_server(
        args.host,
        args.port,
        enable_probe=not args.no_probe,
        enable_control=not args.no_control,
    )
    url_host = "127.0.0.1" if args.host in ("0.0.0.0", "::") else args.host
    url = "http://%s:%d" % (url_host, args.port)
    print("ClawPi data dashboard: %s" % url)
    print("Local control dashboard. Press Ctrl+C to stop.")
    if args.open_browser:
        threading.Thread(
            target=_open_after_delay,
            args=(url,),
            name="app-new-open-browser",
            daemon=True,
        ).start()
    try:
        server.serve_forever(poll_interval=0.35)
    except KeyboardInterrupt:
        pass
    finally:
        if probe is not None:
            probe.stop()
        if visual_pick is not None:
            visual_pick.stop()
        if terminal_hub is not None:
            terminal_hub.stop()
        if sandbox_service is not None:
            sandbox_service.stop()
        if camera_hub is not None:
            camera_hub.stop()
        if control_hub is not None:
            control_hub.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
