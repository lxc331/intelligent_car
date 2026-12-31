"""Run the local HTTP backend for the sandbox (violations, map and signal state)."""

from __future__ import annotations

import argparse
from urllib.parse import urlsplit

from app_sandbox.http_api import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    DEFAULT_WEB_ORIGINS,
    build_server,
    local_ipv4_addresses,
)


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
    parser = argparse.ArgumentParser(
        description="Sandbox backend: violation snapshots, sandbox map and signal state"
    )
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--maps", help="savedMap directory (default: synced from app/savedMap)")
    parser.add_argument("--store-dir", help="violation snapshot directory")
    parser.add_argument("--settings", help="settings.json providing signal receiver port")
    parser.add_argument(
        "--offline", action="store_true",
        help="serve map and violation snapshots without opening the UDP signal receiver",
    )
    parser.add_argument("--web-origin", type=_web_origin, action="append", default=[])
    args = parser.parse_args()

    origins = (*DEFAULT_WEB_ORIGINS, *args.web_origin)
    with build_server(
        args.port,
        host=args.host,
        maps_path=args.maps,
        store_dir=args.store_dir,
        settings_path=args.settings,
        offline=args.offline,
        web_origins=origins,
    ) as server:
        port = server.server_port
        print(
            f"app_sandbox: http://127.0.0.1:{port} "
            "(/api/sandbox/map, /api/sandbox/state, /api/violations)",
            flush=True,
        )
        if args.host in ("0.0.0.0", ""):
            lan = [f"http://{address}:{port}/api/violations" for address in local_ipv4_addresses()]
            if lan:
                print("违章抓拍接收（局域网）: " + ", ".join(lan), flush=True)
        try:
            server.serve_forever(poll_interval=0.35)
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
