#!/usr/bin/env python3
"""Main entry point for WHEELTEC 开发控制台.

Runs on Ubuntu Linux and Windows 10/11 using Python 3 standard library only.
Uses local HTTP bridges by default. Pass vehicle URLs for a private LAN.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import signal
import sys
import threading
import time
import webbrowser

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from adapter.wheeltec_adapter import WheeltecAdapter  # noqa: E402
from api.http_server import build_http_server  # noqa: E402
from api.service import ConsoleBusinessService  # noqa: E402


def _open_browser_soon(url: str) -> None:
    time.sleep(0.6)
    try:
        webbrowser.open(url)
    except Exception:
        pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="WHEELTEC 开发控制台")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8780, help="Bind port (default: 8780)")
    parser.add_argument("--plan-only", action="store_true", help="本机离线规划，不启动双车连接，仅允许预览请求写入")
    parser.add_argument("--network", choices=("current", "previous", "legacy"), default="current",
                        help="须与车端一致，默认 dc2be242，previous 为 10dee651，legacy 为 88e73312")
    parser.add_argument("--ssh-forwards", action="store_true",
                        help="使用 connect_car.py 在工位建立的本机转发，显式指定的单车地址优先")
    parser.add_argument("--xinput", action="store_true", help="经现有 SSH 跳板按需复核笔电手柄输入")
    for sticker in (1, 2):
        parser.add_argument(f"--sticker{sticker}-camera", metavar="PORT", type=int,
                            help="本机回环 HTTP /snapshot.jpg 服务端口")
    parser.add_argument("--car3-url", "--sticker2-url", help="车贴 2 号（大屏 4 号，默认 http://127.0.0.1:8791）")
    parser.add_argument("--car4-url", "--sticker1-url", help="车贴 1 号（大屏 3 号，默认 http://127.0.0.1:8792）")
    parser.add_argument("--open", action="store_true", dest="open_browser", help="Auto-open browser")
    parser.add_argument(
        "--approved-collector-dir", metavar="CAR1_REMOTE_DIR",
        help="当前已授权的 wheeltec-02 静止窗口和既有采集器目录",
    )
    parser.add_argument(
        "--web-origin",
        action="append",
        default=[],
        metavar="ORIGIN",
        help="允许跨域访问的沙盘大屏来源（默认已包含 http://127.0.0.1:8765 与 http://localhost:8765）",
    )
    args = parser.parse_args(argv)
    cameras = {f"wheeltec-0{i}": port for i, port in
               enumerate((args.sticker1_camera, args.sticker2_camera), 1) if port is not None}
    if cameras and (args.host not in ("127.0.0.1", "localhost") or
                    any(not 1 <= p <= 65535 or p == args.port for p in cameras.values())
                    or len(set(cameras.values())) != len(cameras)):
        parser.error("图传须使用回环服务和独立端口")

    if args.plan_only and (args.host not in ("127.0.0.1", "localhost") or cameras or args.xinput or args.ssh_forwards
                           or args.car3_url or args.car4_url or args.approved_collector_dir):
        parser.error("离线规划仅允许本机，不能指定车辆、转发、采集、图传或手柄")
    if args.xinput and (args.host not in ("127.0.0.1", "localhost") or sys.platform != "linux"):
        parser.error("--xinput 仅供 Linux 工位回环服务使用")
    if args.ssh_forwards:
        args.car3_url = args.car3_url or "http://127.0.0.1:18791"
        args.car4_url = args.car4_url or "http://127.0.0.1:18792"
    if args.approved_collector_dir and args.host not in ("127.0.0.1", "localhost"):
        parser.error("授权实车采集时仅可监听本机回环")
    try:
        adapter = WheeltecAdapter(approved_collector_dir=args.approved_collector_dir,
                                  network=args.network, plan_only=args.plan_only,
                                  control_urls={"wheeltec-02": args.car3_url, "wheeltec-01": args.car4_url})
    except ValueError as exc:
        parser.error(str(exc))
    service = ConsoleBusinessService(adapter)
    if not args.plan_only:
        try:
            service.configure_traffic_signal("udp_passive", {"port": 8765})
        except Exception:
            pass
    server = build_http_server(
        service,
        HERE / "web",
        host=args.host,
        port=args.port,
        web_origins=args.web_origin,
    )
    server.cameras = cameras

    server.plan_only = args.plan_only
    server.connections = {}
    if args.ssh_forwards and args.host in ("localhost", "127.0.0.1") and sys.platform == "linux":
        from adapter.car_connection import CarConnection, PORTS
        for vid, url in (("wheeltec-01", args.car4_url), ("wheeltec-02", args.car3_url)):
            if url == f"http://127.0.0.1:{PORTS[vid]}":
                server.connections[vid] = CarConnection(service, vid, args.network)
    if args.xinput:
        from adapter.xinput import XInput
        server.xinput = XInput()
    display_host = "127.0.0.1" if args.host in ("0.0.0.0", "::") else args.host
    url = f"http://{display_host}:{server.server_address[1]}"
    print(f"WHEELTEC 开发控制台 -> {url}")
    print("离线规划 · 不连接车辆" if args.plan_only else "控制网关 · 仅限可信网络 · 请在大屏确认车贴、连接状态和模拟标记")
    print("Press Ctrl+C to stop cleanly.")

    if args.open_browser:
        threading.Thread(
            target=_open_browser_soon,
            args=(url,),
            name="open-web-console",
            daemon=True,
        ).start()

    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        server.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        print("\nShutting down WHEELTEC 开发控制台...")
    finally:
        for connection in server.connections.values():
            connection.close()
        if args.xinput:
            server.xinput.close()
        service.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
