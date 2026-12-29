"""Start the local static dashboard and its independent ClawPi backend."""

import argparse
import json
import os
import subprocess
import sys
import threading
import time
import webbrowser
from contextlib import ExitStack, contextmanager
from functools import partial
from http.client import HTTPConnection, HTTPException
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = ROOT / "app_web" / "web"
HOST = "127.0.0.1"
WEB_PORT = 8765
BACKEND_PORT = 8766
VIOLATION_PORT = 8767


class StaticServer(ThreadingHTTPServer):
    allow_reuse_address = os.name != "nt"


class DashboardFileHandler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def log_message(self, fmt, *args):
        # 只在静态资源出错（4xx/5xx）时打印，避免页面加载请求刷屏掩盖巡航日志。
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


def violation_receiver():
    sys.path.insert(0, str(ROOT))
    from app_1_2.violation_api import running_violation_server

    return running_violation_server(VIOLATION_PORT)


def _http_json(port, path, timeout=2.0):
    import json as _json
    from http.client import HTTPConnection
    connection = HTTPConnection(HOST, port, timeout=timeout)
    try:
        connection.request("GET", path)
        with connection.getresponse() as response:
            raw = response.read(4 * 1024 * 1024)
            if response.status != 200:
                return None
            value = _json.loads(raw.decode("utf-8"))
            return value if isinstance(value, dict) else None
    except (OSError, HTTPException, ValueError):
        return None
    finally:
        connection.close()


def format_log_entry(entry):
    tag = {"INFO": "", "WARN": "[警告] ", "ERROR": "[错误] "}.get(
        entry.get("level"), "[%s] " % entry.get("level"))
    return "[%s] %s%s" % (entry.get("time", ""), tag, entry.get("text", ""))


def print_vehicle_summary(port=BACKEND_PORT):
    """把当前四车状态快照直接打印到启动器窗口，打开窗口就能看到各车状态。"""
    state = _http_json(port, "/api/fleet/cruise/state")
    if not state:
        print("（暂未读取到巡航状态接口，稍后将由实时日志显示车辆状态）", flush=True)
        return
    print("============ 当前各小车状态 ============", flush=True)
    print(f"巡航总状态：{state.get('state')}  路线：{(state.get('route') or {}).get('name', '-')}  "
          f"速度：{state.get('speed')} m/s", flush=True)
    for item in state.get("vehicles") or ():
        loop = item.get("loop") or {}
        loop_text = ""
        if loop.get("current") is not None:
            loop_text = f" | 圈次：第{loop.get('current')}圈/已完成{loop.get('completed')}圈"
        print(f"  {item.get('name', item.get('number'))}：{item.get('state_label', item.get('state'))} "
              f"({item.get('state')}) | {item.get('reason')}{loop_text}", flush=True)
    print("========================================", flush=True)


def run_log_forwarder(port=BACKEND_PORT, stop_event=None, poll_interval=0.5, tail=30, limit=500):
    """从运行中的后端增量拉取日志并打印到当前命令行窗口（复用旧后端时用）。

    - 首次拉取最近 ``tail`` 条并定位到最新 ``seq``；
    - 每次按已打印最后一条的 ``seq`` 续拉，避免分页截断时丢行；
    - 后端重启导致 ``latest`` 回退时自动重新同步。
    """
    stop_event = stop_event or threading.Event()
    since = None
    outage_reported = False
    while not stop_event.is_set():
        query_seq = -tail if since is None else since
        payload = _http_json(port, f"/api/logs?since={query_seq}&limit={limit}")
        if payload is None or "entries" not in payload:
            outage_reported = True
            stop_event.wait(max(poll_interval, 1.5))
            continue
        if outage_reported:
            outage_reported = False
            print("[日志] 已重新连上后端日志流", flush=True)
        latest = int(payload.get("latest") or 0)
        entries = payload.get("entries") or []
        if since is not None and latest < since:
            print("[日志] 检测到后端已重启，重新同步实时日志…", flush=True)
            since = None
            stop_event.wait(0.05)
            continue
        if entries:
            for entry in entries:
                print(format_log_entry(entry), flush=True)
            since = int(entries[-1]["seq"])
        else:
            since = latest
        stop_event.wait(poll_interval)


def enter_violation_receiver(receiver_stack):
    """复用已在运行的违章抓拍服务，避免 8767 端口重复绑定刷 WinError 10048。"""
    health = _http_json(VIOLATION_PORT, "/api/health")
    if isinstance(health, dict) and health.get("service") == "violation_receiver":
        print(f"违章抓拍接收已在运行（端口 {VIOLATION_PORT}），复用现有服务。", flush=True)
        return None
    try:
        return receiver_stack.enter_context(violation_receiver())
    except OSError as exc:
        print(f"违章抓拍接收未启动（端口 {VIOLATION_PORT}）：{exc}", file=sys.stderr, flush=True)
        return None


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
            with ExitStack() as receiver_stack:
                enter_violation_receiver(receiver_stack)
                url = f"http://{HOST}:{WEB_PORT}/?launch={time.time_ns()}"
                print(f"大屏地址 {url}", flush=True)
                stop_forwarder = threading.Event()
                if vehicle_process is None:
                    # 后端在别的进程里运行：把它的运行/报错/车辆状态日志实时拉到本窗口打印。
                    print("说明：后端运行中（非本窗口子进程），已开启实时日志转发到本命令行窗口。", flush=True)
                    print("（关闭本窗口只停止查看日志，不影响后台后端运行。）", flush=True)
                    threading.Thread(
                        target=run_log_forwarder, args=(BACKEND_PORT, stop_forwarder),
                        name="dashboard-log-forwarder", daemon=True,
                    ).start()
                else:
                    print("说明：本窗口直接托管后端进程，后端运行日志、报错与车辆状态将实时打印在下方。", flush=True)
                    print("（按 Ctrl+C 或关闭本窗口会停止大屏后端并触发车端租约保护。）", flush=True)
                print_vehicle_summary()
                if not args.no_browser:
                    webbrowser.open(url)
                try:
                    if web is not None:
                        web.serve_forever(poll_interval=0.2)
                    elif vehicle_process is not None:
                        return vehicle_process.wait()
                    else:
                        # Both static site and backend already run elsewhere; keep this
                        # window alive to display forwarded backend logs.
                        threading.Event().wait()
                finally:
                    stop_forwarder.set()
    except KeyboardInterrupt:
        return 0
    except (OSError, HTTPException, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
