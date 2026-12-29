"""HTTP endpoints for the migrated ClawPi vehicle services."""

from __future__ import annotations

import json
import queue
import urllib.request
from http.server import BaseHTTPRequestHandler
from urllib.parse import parse_qs, urlparse

from app_1_2.core.credentials import local_password
from app_1_2.core.dashboard_map import load_dashboard_map
from app_1_2.core.fleet_cruise import start_fleet_cruise
from app_1_2.local_data import OVERVIEW_PROJECT


MAX_SNAPSHOT_BYTES = 4 * 1024 * 1024


class VehicleHandler(BaseHTTPRequestHandler):
    server_version = "ClawPiBackend/0.1"

    def do_OPTIONS(self):
        origin = self.headers.get("Origin")
        method = self.headers.get("Access-Control-Request-Method")
        headers = {
            name.strip().lower()
            for name in self.headers.get("Access-Control-Request-Headers", "").split(",")
            if name.strip()
        }
        if (origin not in self.server.web_origins or not self.path.startswith("/api/")
                or method not in ("GET", "POST") or headers - {"content-type"}):
            self._json({"error": "未授权的大屏请求"}, status=403)
            return
        self.send_response(204)
        self.send_header("Access-Control-Allow-Methods", "GET, POST")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Max-Age", "600")
        self.end_headers()

    def do_GET(self):
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)
        requested = (query.get("vehicle_id") or [None])[0]
        if (requested and parsed.path not in ("/api/health", "/api/fleet")
                and requested not in self.server.services.repository.configured_ids()):
            self._json({"error": "车辆未配置"}, status=404)
            return
        if parsed.path == "/api/fleet":
            try:
                payload = self.server.services.repository.snapshot(requested)
            except Exception as exc:
                self._json({"error": str(exc)}, status=500)
                return
            self._augment_control_state(payload)
            self._json(payload)
            return
        if parsed.path == "/api/fleet/cruise/state":
            service = self.server.services.fleet_cruise
            if service is None:
                self._json({"ok": False, "reason": "巡航服务未启用", "state": "idle", "vehicles": []},
                           status=503)
                return
            self._json(service.snapshot())
            return
        if parsed.path == "/api/control/state":
            if self.server.services.control_hub is None:
                self._json({"error": "控制服务未启用"}, status=503)
                return
            if requested:
                self._json(self.server.services.control_hub.state(requested))
            else:
                self._json(self.server.services.control_hub.snapshot())
            return
        if parsed.path == "/api/visual-pick/state":
            if self.server.services.visual_pick is None:
                self._json({"error": "视觉夹取服务未启用"}, status=503)
                return
            if requested:
                self._json(self.server.services.visual_pick.snapshot(requested))
            else:
                self._json(self.server.services.visual_pick.snapshot_all())
            return
        if parsed.path == "/api/terminal/state":
            if self.server.services.terminal_hub is None:
                self._json({"error": "终端服务未启用"}, status=503)
                return
            if requested:
                self._json(self.server.services.terminal_hub.state(requested))
            else:
                self._json(self.server.services.terminal_hub.states())
            return
        if parsed.path == "/api/sandbox/state":
            if self.server.services.sandbox_service is None:
                self._json({"error": "沙盘生态服务未启用"}, status=503)
                return
            self._json(self.server.services.sandbox_service.snapshot())
            return
        if parsed.path == "/api/sandbox/map":
            try:
                payload = load_dashboard_map(self.server.services.repository.paths.saved_maps / OVERVIEW_PROJECT)
            except (OSError, ValueError, KeyError) as exc:
                self._json({"error": str(exc)}, status=503)
                return
            self._json(payload)
            return
        if parsed.path == "/api/terminal/events":
            self._terminal_events(requested)
            return
        if parsed.path in ("/api/terminal/files", "/api/terminal/file"):
            if self.server.services.terminal_hub is None:
                self._json({"error": "终端服务未启用"}, status=503)
                return
            vehicle_id = requested or ""
            path = (query.get("path") or ["~"])[0]
            scope = (query.get("scope") or ["host"])[0]
            try:
                if parsed.path.endswith("/files"):
                    result = self.server.services.terminal_hub.list_directory(
                        vehicle_id,
                        path,
                        scope,
                    )
                else:
                    result = self.server.services.terminal_hub.read_file(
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
            self._camera_stream(requested)
            return
        if parsed.path == "/api/camera":
            self._camera_snapshot(requested)
            return
        if parsed.path == "/api/logs":
            run_log = getattr(self.server, "run_log", None)
            if run_log is None:
                self._json({"ok": False, "reason": "日志缓冲未启用", "latest": 0, "entries": []},
                           status=503)
                return
            try:
                since = int((query.get("since") or ["0"])[0])
                limit = int((query.get("limit") or ["500"])[0])
            except (TypeError, ValueError):
                self._json({"ok": False, "reason": "since/limit 参数无效"}, status=400)
                return
            payload = run_log.query(since=since, limit=limit)
            payload["ok"] = True
            self._json(payload)
            return
        if parsed.path == "/api/health":
            self._json({"ok": True, "service": "app_1_2", "offline": self.server.offline})
            return
        self._json({"error": "接口不存在"}, status=404)

    def do_POST(self):
        origin = self.headers.get("Origin")
        if origin is not None and origin not in self.server.web_origins:
            self._json({"ok": False, "reason": "未授权的大屏来源"}, status=403)
            return
        parsed = urlparse(self.path)
        if parsed.path == "/api/fleet/cruise/start":
            try:
                payload = self._read_payload()
                request_id = payload.get("request_id")
                if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 80:
                    raise ValueError("缺少有效的 request_id")
                speed = payload.get("speed")
                if speed is not None and (isinstance(speed, bool) or not isinstance(speed, (int, float))):
                    raise ValueError("巡航速度无效")
            except (ValueError, TypeError) as exc:
                self._json({"ok": False, "reason": str(exc)}, status=400)
                return
            service = self.server.services.fleet_cruise
            if service is None:
                result = start_fleet_cruise(self.server.services.repository, request_id)
            else:
                try:
                    result = service.start(request_id, speed)
                except ValueError as exc:
                    self._json({"ok": False, "reason": str(exc)}, status=400)
                    return
            self._json(result, status=202 if result["ok"] else 409)
            return
        if parsed.path == "/api/fleet/cruise/stop":
            # 停止不依赖请求体；有请求体时必须读完，否则连接关闭时的 RST 会让客户端读不到响应。
            try:
                if int(self.headers.get("Content-Length") or 0) > 0:
                    self._read_payload()
            except (ValueError, TypeError):
                pass
            service = self.server.services.fleet_cruise
            if service is None:
                self._json({"ok": False, "reason": "巡航服务未启用"}, status=503)
                return
            result = service.stop()
            self._json(result, status=200 if result.get("ok") else 409)
            return
        if parsed.path == "/api/vehicle/shutdown":
            self._vehicle_shutdown()
            return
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
        if is_visual and self.server.services.visual_pick is None:
            self._json({"error": "视觉夹取服务未启用"}, status=503)
            return
        if is_terminal and self.server.services.terminal_hub is None:
            self._json({"error": "终端服务未启用"}, status=503)
            return
        if not is_visual and not is_terminal and self.server.services.control_hub is None:
            self._json({"error": "控制服务未启用"}, status=503)
            return
        try:
            payload = self._read_payload()
            vehicle_id = str(payload.get("vehicle_id") or "")
            if not vehicle_id:
                raise ValueError("缺少 vehicle_id")
            if vehicle_id not in self.server.services.repository.configured_ids():
                self._json({"ok": False, "reason": "车辆未配置"}, status=404)
                return
            if is_terminal:
                try:
                    if parsed.path.endswith("/connect"):
                        state = self.server.services.terminal_hub.connect(
                            vehicle_id,
                            payload.get("username"),
                            payload.get("password"),
                            payload.get("port"),
                        )
                        result = {"ok": True, "state": state}
                    elif parsed.path.endswith("/disconnect"):
                        result = {
                            "ok": True,
                            "state": self.server.services.terminal_hub.disconnect(vehicle_id),
                        }
                    elif parsed.path.endswith("/input"):
                        result = {
                            "ok": self.server.services.terminal_hub.send(
                                vehicle_id,
                                payload.get("text", ""),
                            )
                        }
                    elif parsed.path.endswith("/resize"):
                        result = {
                            "ok": self.server.services.terminal_hub.resize(
                                vehicle_id,
                                payload.get("columns", 100),
                                payload.get("rows", 30),
                            )
                        }
                    elif parsed.path.endswith("/clear"):
                        result = {
                            "ok": self.server.services.terminal_hub.clear(vehicle_id)
                        }
                    else:
                        result = {
                            "ok": self.server.services.terminal_hub.enter_container(vehicle_id)
                        }
                except Exception as exc:
                    result = {"ok": False, "reason": str(exc)}
                status = 200 if result.get("ok") else 409
                self._json(result, status=status)
                return
            if is_visual:
                if parsed.path.endswith("/analysis"):
                    result = self.server.services.visual_pick.set_analysis_enabled(
                        vehicle_id,
                        bool(payload.get("enabled")),
                    )
                elif parsed.path.endswith("/color"):
                    result = self.server.services.visual_pick.set_color(
                        vehicle_id,
                        payload.get("color"),
                    )
                elif parsed.path.endswith("/prepare"):
                    result = self.server.services.visual_pick.prepare(vehicle_id)
                elif parsed.path.endswith("/calibrate"):
                    result = self.server.services.visual_pick.calibrate(vehicle_id)
                elif parsed.path.endswith("/start"):
                    result = self.server.services.visual_pick.start(
                        vehicle_id,
                        payload.get("distance"),
                    )
                else:
                    result = self.server.services.visual_pick.cancel(vehicle_id)
                status = 200 if result.get("ok") else 409
                self._json(result, status=status)
                return
            sequence = payload.get("sequence")
            if parsed.path.endswith("/servo"):
                result = self.server.services.control_hub.servo_action(
                    vehicle_id,
                    str(payload.get("action") or ""),
                )
            elif parsed.path.endswith("/press"):
                if "keys" in payload:
                    result = self.server.services.control_hub.press_keys(
                        vehicle_id,
                        payload.get("keys"),
                        payload.get("speed", 0.06),
                        sequence=sequence,
                    )
                else:
                    result = self.server.services.control_hub.press(
                        vehicle_id,
                        str(payload.get("action") or ""),
                        payload.get("speed", 0.06),
                        sequence=sequence,
                    )
            else:
                result = self.server.services.control_hub.release(
                    vehicle_id,
                    sequence=sequence,
                )
        except (ValueError, TypeError) as exc:
            self._json({"ok": False, "reason": str(exc)}, status=400)
            return
        status = 200 if result.get("ok") else 409
        self._json(result, status=status)

    def _read_payload(self):
        length = int(self.headers.get("Content-Length") or 0)
        if not 0 < length <= 16 * 1024:
            raise ValueError("请求体大小无效")
        payload = json.loads(self.rfile.read(length).decode("utf-8"))
        if not isinstance(payload, dict):
            raise ValueError("请求体必须是对象")
        return payload

    def _vehicle_shutdown(self) -> None:
        """关闭 1、2 号车：先停车端程序，再执行系统关机。"""
        service = self.server.services.power
        if service is None:
            self._json({"ok": False, "reason": "关机服务未启用"}, status=503)
            return
        try:
            payload = self._read_payload()
        except (ValueError, TypeError) as exc:
            self._json({"ok": False, "reason": str(exc)}, status=400)
            return
        vehicle_id = str(payload.get("vehicle_id") or "").strip()
        if not vehicle_id:
            self._json({"ok": False, "reason": "缺少 vehicle_id"}, status=400)
            return
        repository = self.server.services.repository
        if vehicle_id not in repository.configured_ids():
            self._json({"ok": False, "reason": "车辆未配置"}, status=404)
            return
        try:
            target = repository.control_target(vehicle_id)
        except ValueError as exc:
            self._json({"ok": False, "reason": str(exc)}, status=400)
            return
        terminal = target.get("config", {}).get("terminal") or {}
        try:
            port = int(terminal.get("port") or 22)
        except (TypeError, ValueError):
            port = 22
        host = str(target.get("host") or "")
        name = str(target.get("name") or vehicle_id)
        ok, detail = service.shutdown(
            host,
            str(terminal.get("username") or "pi"),
            local_password(),
            port,
        )
        if ok:
            print(f"[关机] {name}（{host}）：{detail}", flush=True)
            self._json({"ok": True, "vehicle_id": vehicle_id, "detail": detail})
        else:
            print(f"[关机失败] {name}（{host}）：{detail}", flush=True)
            self._json({"ok": False, "vehicle_id": vehicle_id, "reason": detail}, status=409)

    def end_headers(self):
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cache-Control", "no-store")
        origin = self.headers.get("Origin")
        self.send_header("Vary", "Origin")
        if origin in self.server.web_origins:
            self.send_header("Access-Control-Allow-Origin", origin)
        super().end_headers()

    def _json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _augment_control_state(self, payload: dict) -> None:
        if self.server.services.control_hub is None:
            return
        states = self.server.services.control_hub.snapshot()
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
        if self.server.services.terminal_hub is None:
            self._json({"error": "终端服务未启用"}, status=503)
            return
        if not requested_vehicle:
            self._json({"error": "缺少 vehicle_id"}, status=400)
            return
        try:
            subscriber = self.server.services.terminal_hub.subscribe(requested_vehicle)
        except KeyError as exc:
            self._json({"error": str(exc)}, status=404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Connection", "close")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        try:
            while not self.server.services.terminal_hub.stopped:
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
            self.server.services.terminal_hub.unsubscribe(requested_vehicle, subscriber)

    def _camera_snapshot(self, requested_vehicle: str | None) -> None:
        try:
            target = self.server.services.repository.camera_target(requested_vehicle)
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
        self.end_headers()
        self.wfile.write(payload)

    def _camera_stream(self, requested_vehicle: str | None) -> None:
        if self.server.services.camera_hub is None:
            self._json({"error": "视频流服务未启用"}, status=503)
            return
        if not requested_vehicle:
            self._json({"error": "缺少 vehicle_id"}, status=400)
            return
        try:
            subscriber = self.server.services.camera_hub.subscribe(requested_vehicle)
            first_frame = subscriber.get(timeout=3.5)
        except KeyError as exc:
            self._json({"error": str(exc)}, status=404)
            return
        except queue.Empty:
            try:
                self.server.services.camera_hub.unsubscribe(requested_vehicle, subscriber)
            except Exception:
                pass
            state = self.server.services.camera_hub.state(requested_vehicle)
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
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        self.close_connection = True
        try:
            self._write_stream_frame(boundary, first_frame)
            while not self.server.services.camera_hub.stopped:
                try:
                    item = subscriber.get(timeout=7.0)
                except queue.Empty:
                    break
                self._write_stream_frame(boundary, item)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.server.services.camera_hub.unsubscribe(requested_vehicle, subscriber)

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
