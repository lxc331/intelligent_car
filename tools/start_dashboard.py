"""Start the local static dashboard and its independent ClawPi backend."""

import argparse
import json
import os
import subprocess
import sys
import threading
import time
import webbrowser
from contextlib import contextmanager
from functools import partial
from http.client import HTTPConnection, HTTPException
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = ROOT / "app_web" / "web"
HOST = "127.0.0.1"
WEB_PORT = 8765
BACKEND_PORT = 8766


class StaticServer(ThreadingHTTPServer):
    allow_reuse_address = os.name != "nt"


class DashboardFileHandler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()


def probe(port, path):
    connection = HTTPConnection(HOST, port, timeout=0.5)
    try:
        try:
            connection.connect()
        except (ConnectionRefusedError, TimeoutError):
            return None
        connection.sock.settimeout(1)
        connection.request("GET", path)
        with connection.getresponse() as response:
            return response.status, response.read(1024 * 1024)
    finally:
        connection.close()


def backend_health():
    response = probe(BACKEND_PORT, "/api/health")
    if response is None:
        return None
    status, body = response
    if status == 200:
        try:
            health = json.loads(body)
            if isinstance(health, dict) and health.get("ok") and health.get("service") == "app_1_2":
                return health
        except ValueError:
            pass
    raise RuntimeError(f"端口 {BACKEND_PORT} 已被其他服务占用。")


@contextmanager
def frontend():
    handler = partial(DashboardFileHandler, directory=str(WEB_DIR))
    try:
        server = StaticServer((HOST, WEB_PORT), handler)
    except OSError as exc:
        response = probe(WEB_PORT, "/")
        if response != (200, (WEB_DIR / "index.html").read_bytes()):
            raise RuntimeError(f"端口 {WEB_PORT} 已被占用。请退出旧大屏再启动。") from exc
        print("已使用运行中的静态大屏。")
        yield None
        return
    with server:
        yield server


def serve_backend(offline):
    sys.path.insert(0, str(ROOT))
    from app_1_2.main import build_server

    with build_server(BACKEND_PORT, offline=offline) as server:
        def wait_for_launcher():
            os.read(sys.stdin.fileno(), 1)
            server.shutdown()

        threading.Thread(target=wait_for_launcher, daemon=True).start()
        server.serve_forever(poll_interval=0.2)


@contextmanager
def backend(offline):
    health = backend_health()
    if health is not None:
        if bool(health.get("offline")) != offline:
            raise RuntimeError("现有 1、2 号车后端的运行模式与本次启动不同。")
        print("已使用运行中的 1、2 号车后端。")
        yield None
        return

    command = [sys.executable, "-B", str(Path(__file__).resolve()), "--backend-worker"]
    if offline:
        command.append("--offline")
    process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.PIPE)
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("1、2 号车后端启动失败，请查看上方输出。")
            try:
                health = backend_health()
            except TimeoutError:
                # The port can be bound before service initialization completes.
                continue
            if health is not None:
                if bool(health.get("offline")) != offline:
                    raise RuntimeError("1、2 号车后端的运行模式与本次启动不同。")
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("1、2 号车后端尚未就绪。")
        yield process
    finally:
        process.stdin.close()
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait()


def run():
    parser = argparse.ArgumentParser(description="Start the ClawPi dashboard")
    parser.add_argument("--offline", action="store_true", help="start without vehicle connections")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--backend-worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.backend_worker:
            serve_backend(args.offline)
            return 0
        with frontend() as web, backend(args.offline) as vehicle_process:
            url = f"http://{HOST}:{WEB_PORT}/?launch={time.time_ns()}"
            print(f"大屏地址 {url}", flush=True)
            if not args.no_browser:
                webbrowser.open(url)
            if web is not None:
                web.serve_forever(poll_interval=0.2)
            elif vehicle_process is not None:
                return vehicle_process.wait()
    except KeyboardInterrupt:
        return 0
    except (OSError, HTTPException, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
