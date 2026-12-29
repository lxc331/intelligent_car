"""Run the local HTTP backend for the two ClawPi vehicles."""

from __future__ import annotations

import argparse
import sys
from contextlib import ExitStack
from dataclasses import dataclass
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from app_1_2.core.camera_hub import CameraHub
from app_1_2.core.control_hub import ControlHub
from app_1_2.core.fleet import FleetRepository
from app_1_2.core.fleet_cruise import FleetCruiseService
from app_1_2.core.probe import EndpointProbe
from app_1_2.core.run_log import RunLog
from app_1_2.core.sandbox_service import SandboxService
from app_1_2.core.terminal_hub import TerminalHub
from app_1_2.core.vehicle_power import VehiclePower
from app_1_2.core.visual_pick_service import VisualPickService
from app_1_2.http_api import VehicleHandler
from app_1_2.local_data import KNOWN_HOSTS_PATH, MAPS_PATH, SETTINGS_PATH, seed_local_data
from app_1_2.violation_api import (
    DEFAULT_VIOLATION_PORT,
    running_violation_server,
)

DEFAULT_PORT = 8766
DEFAULT_WEB_ORIGINS = ("http://127.0.0.1:8765", "http://localhost:8765")


@dataclass
class VehicleServices:
    repository: FleetRepository
    camera_hub: CameraHub | None = None
    control_hub: ControlHub | None = None
    visual_pick: VisualPickService | None = None
    terminal_hub: TerminalHub | None = None
    sandbox_service: SandboxService | None = None
    power: VehiclePower | None = None
    fleet_cruise: FleetCruiseService | None = None
    run_log: RunLog | None = None


def _log_sink(run_log):
    """把模块里的单参数 ``log(text)`` 接入 RunLog（同时进控制台与环形缓冲）。"""
    def emit(text):
        value = str(text or "")
        level = "INFO"
        if "[错误]" in value or value.startswith("错误"):
            level = "ERROR"
        elif "[警告]" in value or value.startswith("警告"):
            level = "WARN"
        run_log.emit(value, level)
    return emit


class VehicleServer(ThreadingHTTPServer):
    def __init__(self, port: int, web_origins=DEFAULT_WEB_ORIGINS):
        self.resources = ExitStack()
        self.web_origins = frozenset(web_origins)
        super().__init__(("127.0.0.1", port), VehicleHandler)

    def server_close(self):
        try:
            self.resources.close()
        finally:
            super().server_close()


def _start(server, service):
    server.resources.callback(service.stop)
    service.start()
    return service


def build_server(
    port: int = DEFAULT_PORT,
    *,
    settings_path: Path | None = None,
    maps_path: Path | None = None,
    offline: bool = False,
    enable_probe: bool = True,
    enable_control: bool = True,
    web_origins=DEFAULT_WEB_ORIGINS,
) -> VehicleServer:
    # Bind before opening vehicle sessions, so a second backend instance
    # failing on the same port cannot briefly acquire its own vehicle links.
    server = VehicleServer(port, web_origins)
    try:
        if settings_path is None or maps_path is None or (enable_control and not offline):
            seed_local_data(
                settings=settings_path is None,
                maps=maps_path is None,
                known_hosts=enable_control and not offline,
            )
        repository = FleetRepository(
            settings_path if settings_path is not None else SETTINGS_PATH,
            maps_path if maps_path is not None else MAPS_PATH,
        )
        services = VehicleServices(repository)
        run_log = RunLog()
        services.run_log = run_log
        server.run_log = run_log
        server.services = services
        server.offline = offline
        sink = _log_sink(run_log)
        run_log.info("后端进程启动：监听 127.0.0.1:%d offline=%s" % (port, offline))
        if offline:
            return server

        services.power = VehiclePower(log=sink)
        targets = [repository.control_target(vehicle_id) for vehicle_id in repository.configured_ids()]
        if targets:
            if enable_probe:
                repository.set_probe(_start(server, EndpointProbe([
                    {
                        "id": target["vehicle_id"],
                        "host": target["host"],
                        "ws_port": target["ws_port"],
                        "http_port": target["http_port"],
                    }
                    for target in targets
                ])))
            camera_sources = [repository.camera_target(target["vehicle_id"]) for target in targets]
            services.camera_hub = _start(server, CameraHub(camera_sources, log=sink))
            if enable_control:
                services.control_hub = _start(server, ControlHub(targets, log=sink))
                services.visual_pick = VisualPickService(targets, services.camera_hub, services.control_hub)
                server.resources.callback(services.visual_pick.stop)

                terminal_cfg = (targets[0]["config"].get("terminal") or {})
                terminal_targets = [
                    {
                        "vehicle_id": target["vehicle_id"],
                        "host": target["host"],
                        "port": int(terminal_cfg.get("port") or 22),
                        "username": str(terminal_cfg.get("username") or "pi"),
                    }
                    for target in targets
                ]
                services.terminal_hub = _start(server, TerminalHub(terminal_targets, known_hosts=KNOWN_HOSTS_PATH))
        # 先启动红绿灯 UDP 广播接收（供界面展示与巡航检查点共用），再装配巡航联锁。
        services.sandbox_service = _start(server, SandboxService(repository.sandbox_settings()))
        if enable_control and not offline:
            services.fleet_cruise = FleetCruiseService(
                repository,
                log=sink,
                camera_hub=services.camera_hub,
                signal_snapshot=services.sandbox_service.signal_snapshot,
                signal_receiver=services.sandbox_service.signal_receiver,
                control_hub=getattr(services, "control_hub", None),
                visual_pick=getattr(services, "visual_pick", None),
            )
            server.resources.callback(services.fleet_cruise.shutdown)
        run_log.info("后端服务装配完成：相机流/控制会话/沙盘广播已启动，巡航服务=%s"
                     % ("已启用" if services.fleet_cruise is not None else "未启用"))
        return server
    except BaseException:
        server.server_close()
        raise


def _web_origin(value: str) -> str:
    try:
        url = urlsplit(value)
        port = url.port
    except ValueError as exc:
        raise argparse.ArgumentTypeError("大屏来源地址无效") from exc
    if (url.scheme not in ("http", "https") or not url.hostname or port == 0
            or url.username is not None or url.password is not None
            or url.path not in ("", "/") or url.query or url.fragment):
        raise argparse.ArgumentTypeError("请指定大屏的 HTTP 或 HTTPS 来源，含端口且无路径")
    return f"{url.scheme}://{url.netloc}"


def run() -> int:
    parser = argparse.ArgumentParser(description="ClawPi backend for vehicles 1 and 2")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--settings", type=Path)
    parser.add_argument("--maps", type=Path)
    parser.add_argument("--offline", action="store_true", help="read local data without vehicle or signal connections")
    parser.add_argument("--no-probe", action="store_true")
    parser.add_argument("--no-control", action="store_true")
    parser.add_argument("--web-origin", type=_web_origin, action="append", default=[])
    parser.add_argument("--violation-port", type=int, default=DEFAULT_VIOLATION_PORT,
                        help="LAN port receiving violation snapshots from the sandbox host")
    parser.add_argument("--no-violation", action="store_true",
                        help="do not start the violation snapshot receiver")
    args = parser.parse_args()

    web_origins = (*DEFAULT_WEB_ORIGINS, *args.web_origin)
    with ExitStack() as stack:
        server = stack.enter_context(build_server(
            args.port,
            settings_path=args.settings,
            maps_path=args.maps,
            offline=args.offline,
            enable_probe=not args.no_probe,
            enable_control=not args.no_control,
            web_origins=web_origins,
        ))
        if not args.no_violation:
            try:
                stack.enter_context(running_violation_server(
                    args.violation_port,
                    web_origins=web_origins,
                ))
            except OSError as exc:
                print(
                    f"违章抓拍接收未启动（端口 {args.violation_port}）: {exc}",
                    file=sys.stderr,
                    flush=True,
                )
        print(f"ClawPi backend: http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever(poll_interval=0.35)
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
