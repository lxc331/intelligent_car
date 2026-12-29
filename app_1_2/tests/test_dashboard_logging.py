# -*- coding: utf-8 -*-
"""后端日志缓冲、/api/logs 接口、命令行窗口日志转发与原生进程关闭测试。"""
import io
import json
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from app_1_2.core.run_log import RunLog  # noqa: E402
from app_1_2.main import build_server  # noqa: E402


class RunLogTests(unittest.TestCase):
    def test_run_log_formats_console_and_supports_incremental_and_tail_query(self):
        out, err = io.StringIO(), io.StringIO()
        log = RunLog(capacity=5, stream=out, err_stream=err)
        for i in range(6):
            log.emit("消息 %d" % i)
        log.emit("严重故障", "ERROR")

        # capacity=5 只保留最后 5 条（消息2..消息5、严重故障）
        payload = log.query(since=0)
        self.assertTrue(payload["truncated"])
        self.assertEqual(len(payload["entries"]), 5)
        self.assertEqual(payload["latest"], 7)
        self.assertIn("[错误] 严重故障", err.getvalue())
        self.assertIn("消息 5", out.getvalue())

        inc = log.query(since=payload["entries"][2]["seq"])
        self.assertFalse(inc["truncated"])
        self.assertEqual([e["seq"] for e in inc["entries"]], [6, 7])

        tail = log.query(since=-2)
        self.assertEqual(len(tail["entries"]), 2)
        self.assertEqual(tail["entries"][-1]["text"], "严重故障")


class BackendLogHttpTests(unittest.TestCase):
    def test_api_logs_serves_incremental_entries(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "settings.json").write_text("{}", encoding="utf-8")
            server = build_server(0, settings_path=root / "settings.json", maps_path=root,
                                  offline=True, enable_probe=False, enable_control=False)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                server.run_log.emit("测试后端日志一条")
                from urllib.request import urlopen
                port = server.server_address[1]
                with urlopen("http://127.0.0.1:%d/api/logs?since=-5" % port, timeout=3) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(data["ok"])
                texts = [item["text"] for item in data["entries"]]
                self.assertIn("测试后端日志一条", texts)
                seq = data["entries"][-1]["seq"]
                server.run_log.info("第二条日志")
                with urlopen("http://127.0.0.1:%d/api/logs?since=%d" % (port, seq), timeout=3) as resp:
                    inc = json.loads(resp.read().decode("utf-8"))
                self.assertEqual([e["text"] for e in inc["entries"]], ["第二条日志"])
            finally:
                server.shutdown()
                server.server_close()
                thread.join(timeout=3)


class NativeVisionStopTests(unittest.TestCase):
    def test_running_process_stopped_and_verified_even_when_channel_closes(self):
        from app_1_2.core.cruise_native_vision import ensure_native_vision_stopped
        from carapp.core.vehicle_process import STATUS_SCRIPT, STOP_SCRIPT

        status_cmd = STATUS_SCRIPT
        stop_cmd = STOP_SCRIPT

        class FakeConn:
            def __init__(self, state):
                self.state = state
                self.closed = False

            def run(self, script, timeout=15):
                if script == status_cmd:
                    return "RUNNING=101,102\n" if self.state["running"] else "STOPPED\n"
                assert script == stop_cmd, script
                # STOP_SCRIPT：进程被杀时 SSH 通道直接断开抛异常（与现场一致）
                self.state["running"] = False
                raise RuntimeError("ChannelException(2, 'Connect failed')")

            def close(self):
                self.closed = True

        state = {"running": True}
        logs = []
        res = ensure_native_vision_stopped(
            "192.0.2.1", log=logs.append, connection_factory=lambda: FakeConn(state))
        self.assertTrue(res["was_running"])
        self.assertFalse(res["running"])
        self.assertFalse(state["running"])
        self.assertTrue(any("已关闭并复核确认" in line for line in logs))

    def test_already_stopped_process_is_not_toggled_on(self):
        from app_1_2.core.cruise_native_vision import ensure_native_vision_stopped

        scripts = []

        class FakeConn:
            def run(self, script, timeout=15):
                scripts.append(script)
                return "STOPPED\n"

            def close(self):
                pass

        res = ensure_native_vision_stopped("192.0.2.1", connection_factory=FakeConn)
        self.assertFalse(res["was_running"])
        self.assertEqual(len(scripts), 1, "已关闭时绝不能发送 STOP/START 脚本去 toggle")


class CameraFrameClockTests(unittest.TestCase):
    def test_camera_frame_queue_uses_monotonic_last_frame_at(self):
        from app_1_2.core.camera import CameraStream
        import queue
        import time

        q = queue.Queue(maxsize=1)
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", q)
        # 构造一张最小合法 JPEG 头尾供 parse_size 跳过异常
        stream._deliver(b"\xff\xd8\xff\xd9")
        stamp, _ = q.get_nowait()
        self.assertAlmostEqual(stamp, time.monotonic(), delta=2.0)
        self.assertLess(stamp, 1e7, "时间戳必须是 monotonic 时钟，不能是 Unix time.time()")


class LauncherForwarderTests(unittest.TestCase):
    def test_forwarder_prints_remote_logs_and_stops(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location("start_dashboard", ROOT / "tools" / "start_dashboard.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        seq = {"n": 0}

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                seq["n"] += 1
                entries = [
                    {"seq": 10, "time": "12:00:01", "level": "INFO", "text": "1号车 已启动巡航"},
                    {"seq": 11, "time": "12:00:02", "level": "WARN", "text": "网络不稳定"},
                ] if seq["n"] == 1 else []
                body = json.dumps({"ok": True, "latest": 11 if seq["n"] >= 1 else 0,
                                   "entries": entries}).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        port = server.server_address[1]

        out = io.StringIO()
        stop = threading.Event()
        old_stdout = sys.stdout
        sys.stdout = out
        try:
            t = threading.Thread(
                target=mod.run_log_forwarder,
                args=(port, stop), kwargs={"poll_interval": 0.05, "tail": 10}, daemon=True)
            t.start()
            deadline = time.monotonic() + 2.0
            while "网络不稳定" not in out.getvalue() and time.monotonic() < deadline:
                time.sleep(0.05)
        finally:
            stop.set()
            sys.stdout = old_stdout
            server.shutdown()
            server.server_close()
        text = out.getvalue()
        self.assertIn("[12:00:01] 1号车 已启动巡航", text)
        self.assertIn("[警告] 网络不稳定", text)


if __name__ == "__main__":
    unittest.main()
