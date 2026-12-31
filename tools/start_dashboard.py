"""Start the local static dashboard and the sandbox backend (app_sandbox)."""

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
SANDBOX_PORT = 8767


class StaticServer(ThreadingHTTPServer):
    allow_reuse_address = os.name != "nt"


class DashboardFileHandler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def log_message(self, fmt, *args):
        # 只在静态资源出错（4xx/5xx）时打印，避免页面加载请求刷屏。
        code = args[1] if len(args) > 1 else 0
        try:
            if int(code) < 400:
                return
        except (TypeError, ValueError):
            pass
        super().log_message(fmt, *args)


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


def sandbox_health():
    response = probe(SANDBOX_PORT, "/api/health")
    if response is None:
        return None
    status, body = response
    if status == 200:
        try:
            health = json.loads(body)
            if isinstance(health, dict) and health.get("ok") and health.get("service") == "app_sandbox":
                return health
        except ValueError:
            pass
    raise RuntimeError(f"端口 {SANDBOX_PORT} 已被其他服务占用。")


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


def serve_sandbox(offline):
    sys.path.insert(0, str(ROOT))
    from app_sandbox.main import build_server

    with build_server(SANDBOX_PORT, offline=offline) as server:
        def wait_for_launcher():
            os.read(sys.stdin.fileno(), 1)
            server.shutdown()

        threading.Thread(target=wait_for_launcher, daemon=True).start()
        server.serve_forever(poll_interval=0.2)


@contextmanager
def sandbox(offline):
    health = sandbox_health()
    if health is not None:
        if bool(health.get("offline")) != offline:
            raise RuntimeError("现有沙盘后端的运行模式与本次启动不同。")
        print("已使用运行中的沙盘后端。")
        yield None
        return

    command = [sys.executable, "-B", str(Path(__file__).resolve()), "--sandbox-worker"]
    if offline:
        command.append("--offline")
    process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.PIPE)
    try:
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("沙盘后端启动失败，请查看上方输出。")
            try:
                health = sandbox_health()
            except TimeoutError:
                # The port can be bound before service initialization completes.
                continue
            if health is not None:
                if bool(health.get("offline")) != offline:
                    raise RuntimeError("沙盘后端的运行模式与本次启动不同。")
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("沙盘后端尚未就绪。")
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
    parser.add_argument("--offline", action="store_true",
                        help="start the sandbox backend without opening the UDP signal receiver")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--sandbox-worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.sandbox_worker:
            serve_sandbox(args.offline)
            return 0
        with frontend() as web, sandbox(args.offline) as sandbox_process:
            url = f"http://{HOST}:{WEB_PORT}/?launch={time.time_ns()}"
            print(f"大屏地址 {url}", flush=True)
            if sandbox_process is None:
                print("说明：已复用运行中的沙盘后端（端口 %d）。" % SANDBOX_PORT, flush=True)
            else:
                print("说明：本窗口托管沙盘后端（端口 %d），运行日志将实时打印在下方。" % SANDBOX_PORT,
                      flush=True)
            print("1、2 号车后端（app/）与 3、4 号车后端（wheeltec/）请分别启动；"
                  "连接地址在 app_web/web/backend-config.js 中配置。", flush=True)
            if not args.no_browser:
                webbrowser.open(url)
            try:
                if web is not None:
                    web.serve_forever(poll_interval=0.2)
                elif sandbox_process is not None:
                    return sandbox_process.wait()
                else:
                    threading.Event().wait()
            finally:
                pass
    except KeyboardInterrupt:
        return 0
    except (OSError, HTTPException, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
