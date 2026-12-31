"""Own one local connect_car process per physical vehicle, never an external tunnel."""
from pathlib import Path
import os
import signal
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "robot/wheeltec_sandbox_trial_20261223/connect_car.py"
PORTS = {"wheeltec-01": 18792, "wheeltec-02": 18791}


class CarConnection:
    def __init__(self, service, vid, network):
        self.service, self.vid = service, vid
        self.network = network
        self.command = [sys.executable, "-B", str(SCRIPT), vid[-1], "--network", network]
        pins = ROOT / ".work/known_hosts_sticker1"
        if vid == "wheeltec-01" and pins.is_file():
            self.command.extend(["--known-hosts", str(pins)])
        self.lock = threading.RLock()
        self.worker = None
        self.closed = False
        self.cancel = threading.Event()
        self.stop_confirmed = False
        self.phase, self.detail = "idle", "尚未检测"
        self.mode = None
        self.start_node = None

    def status(self):
        with self.lock:
            car = self.service.get_control_state(self.vid)
            return dict(phase=self.phase, detail=self.detail, mode=self.mode,
                        active=self.worker is not None, connected=car["connected"],
                        start_node=car.get("start_node") if car["connected"] else self.start_node,
                        estop=car.get("estop"), vehicle_id=self.vid, supports_rear_verified=True)

    def request(self, action, node, rear_verified=False):
        if type(rear_verified) is not bool or (rear_verified and action != "connect"):
            raise ValueError("后向验证仅适用于本次驾驶连接")
        with self.lock:
            if self.closed:
                raise ValueError("上位机正在退出")
            if action == "disconnect":
                if not self.worker:
                    raise ValueError("没有本机托管的连接")
                if self.cancel.is_set():
                    return
                self.phase, self.detail = "stopping", "正在结束当前任务，请等待车端释放设备…"
                self.cancel.set()
                return
            if action not in ("check", "connect", "monitor"):
                raise ValueError("未知连接操作")
            if type(node) is not int or node not in ((1, 278) if self.vid == "wheeltec-01" else (1,)):
                raise ValueError("定位起点无效")
            if self.worker:
                raise ValueError("当前车辆已有任务，请先断开")
            if action != "check":
                if self.status()["connected"]:
                    raise ValueError("已有外部连接，请在原终端断开")
                with socket.socket() as probe:
                    try:
                        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                        probe.bind(("127.0.0.1", PORTS[self.vid]))
                    except OSError:
                        raise ValueError(f"本机转发端口 {PORTS[self.vid]} 被占用") from None
            self.mode = action
            self.start_node = node
            self.phase, self.detail = "checking", "正在核验 SSH、板卡、串口和车端端口…"
            self.cancel.clear()
            self.stop_confirmed = False
            self.worker = threading.Thread(target=self._run, args=(action, node, rear_verified), daemon=True)
            self.worker.start()

    def _run(self, action, node, rear_verified=False):
        phase, detail = "error", "启动连接脚本失败，请检查本机环境"
        launched = False
        try:
            ok, detail = self._execute(["--check"], checking=True)
            if ok and action == "check":
                phase = "checked"
            elif ok and not self.cancel.is_set():
                with self.lock:
                    self.phase, self.detail = "starting", "检查通过，正在上传并启动 ROS 2 和转发…"
                launched = True
                args = ["--start-node", str(node)]
                if action == "monitor":
                    args.insert(0, "--monitor-only")
                if action == "connect" and self.network != "legacy":
                    args.append("--bend-assist")
                if action == "connect":
                    args.append("--rear-verified")
                _, detail = self._execute(args, checking=False)
                if self.cancel.is_set() and not self.closed:
                    warning = self._stop_warning()
                    with self.lock:
                        self.phase, self.detail = "verifying", warning + "正在复核三个串口和车端端口…"
                    released, report = self._execute(["--check"], checking=True, verifying=True)
                    phase = "idle" if released else "error"
                    detail = warning + ("已断开，三个串口已释放。" if released
                                        else "断开后未确认设备释放，请重新检测。\n" + report)
        except OSError as exc:
            detail = f"本机启动失败：{exc.strerror}"
        finally:
            with self.lock:
                if self.cancel.is_set() and not launched:
                    phase = "idle"
                    detail = "任务已取消。"
                self.phase, self.detail = phase, detail
                self.start_node = None
                self.worker = None

    def _stop_warning(self):
        if not self.stop_confirmed:
            return "急停回执未确认，请现场确认停车。"
        return "只读监测不控制底盘，请现场确认停车。" if self.mode == "monitor" else ""

    def _execute(self, options, *, checking, verifying=False):
        proc = subprocess.Popen(self.command + options, cwd=ROOT, start_new_session=True,
                                stdin=subprocess.DEVNULL if checking else subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, encoding="utf-8", errors="replace")
        messages = []

        def drain():
            with proc.stdout:
                for line in proc.stdout:
                    line = line.strip()
                    if "dual_hop_host_key_pin_missing" in line:
                        line = "未找到已核实的 SSH 主机公钥记录，请检查工位权限与配置"
                    elif not checking and not any(s in line for s in (
                            "未启动驱动", "板卡", "缺少", "超时", "不可达", "Permission denied",
                            "Host key verification failed", "Address already in use", "未确认上传")):
                        continue
                    elif checking and not (line.startswith(("/dev/", "车端", "车贴")) or
                                            any("\u4e00" <= c <= "\u9fff" for c in line)):
                        continue
                    messages.append(line[:240])
                    del messages[:-10]

        reader = threading.Thread(target=drain, daemon=True)
        reader.start()
        deadline = time.monotonic() + (15 if verifying else 50 if checking else 100)
        online = False
        try:
            while proc.poll() is None:
                if verifying:
                    time.sleep(0.2)
                elif self.cancel.wait(0.2):
                    if not checking:
                        result = self.service.submit_control("estop", {}, self.vid)
                        self.stop_confirmed = bool(result.get("ok") and result.get("estop"))
                        warning = self._stop_warning()
                        if online:
                            # connect_car execs ssh -tt. Deliver Ctrl+C to the remote
                            # foreground shell and keep the PTY alive through its EXIT trap.
                            with self.lock:
                                self.phase, self.detail = "stopping", warning + "正在关闭车端驱动…"
                            try:
                                proc.stdin.write("\x03")
                                proc.stdin.flush()
                                proc.wait(timeout=22)
                            except (OSError, subprocess.TimeoutExpired):
                                return False, warning + "车端退出未确认，请重新检测。"
                            return False, warning
                        return False, warning
                    return False, ""
                if not checking:
                    car = self.service.get_control_state(self.vid)
                    if car["connected"] and not car.get("simulated"):
                        online = True
                        with self.lock:
                            self.phase, self.detail = "online", "已核验车端身份，SSH 转发正常"
                    elif online:
                        with self.lock:
                            self.phase, self.detail = "interrupted", "车端响应中断：" + car["reason"]
                if not online and time.monotonic() > deadline:
                    return False, "SSH 检测超时" if checking else "车端服务启动超时，已关闭转发"
            reader.join(timeout=1)
            if checking and proc.returncode == 0:
                return True, "\n".join(messages)
            fallback = "SSH 转发已中断，请重新检测并连接" if online else "检查或启动失败，请检查 SSH 和 ROS 2 环境"
            return False, "\n".join(messages) or fallback
        finally:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait()
            if proc.stdin:
                try:
                    proc.stdin.close()
                except BrokenPipeError:
                    pass

    def close(self):
        with self.lock:
            self.closed = True
            self.cancel.set()
            worker = self.worker
        if worker:
            worker.join()
