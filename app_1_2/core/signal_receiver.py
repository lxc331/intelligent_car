# -*- coding: utf-8 -*-
"""路侧红绿灯广播接收（UDP + JSON），不依赖 Tk，可离线测试。

发送端按 JSON 数据报广播 ``{"type": "traffic_signal", "seq": ..., "h": ..., "v": ...,
"mask_hex": ..., "phase": ...}``，默认 UDP 8765。本模块只做三件事：收包、校验、
保留最近一次合法报文；控制与界面侧用 ``snapshot()`` 取快照，或在构造时用
``on_update`` 注册纯数据回调（回调在接收线程执行，不得访问 Tk 控件）。

断线、切车、退出时先 ``stop()`` 再 ``reset()``（或直接丢弃实例），避免上一会话的
报文继续被当成新会话的状态。
"""
import json
import math
import socket
import threading
import time

DEFAULT_PORT = 8765
RECV_TIMEOUT = .4
ALIASES = {"red": "red", "r": "red", "红灯": "red",
           "yellow": "yellow", "amber": "yellow", "y": "yellow", "黄灯": "yellow",
           "green": "green", "g": "green", "绿灯": "green"}


def lamp_state(value):
    """Broadcast colour field to red/yellow/green; unknown values return ''."""
    return ALIASES.get(str(value or "").strip().lower(), "")


def corrected_lamp_message(message):
    """Swap red/green in the app view while preserving yellow and raw packets."""
    message = dict(message or {})
    result = dict(message)
    for key in ("h", "v"):
        color = lamp_state(message.get(key))
        if color == "red":
            result[key] = "green"
        elif color == "green":
            result[key] = "red"
        elif color == "yellow":
            result[key] = "yellow"
    if "phase" in result and result["phase"] is not None:
        phase = str(result["phase"])
        phase = phase.replace("红", "__RED__").replace("绿", "__GREEN__")
        phase = phase.replace("__RED__", "绿").replace("__GREEN__", "红")
        result["phase"] = phase
    return result


def travel_axis(yaw):
    """Map a world heading to the sandbox broadcast's horizontal/vertical axis.

    Map coordinates use positive y above the x-axis and negative y below it.
    First/third quadrants use vertical traffic; second/fourth use horizontal.
    Multi-turn headings are normalized to the equivalent signed angle.
    """
    try:
        value = float(yaw)
    except (TypeError, ValueError, OverflowError):
        return "v"
    if not math.isfinite(value):
        return "v"
    angle = math.atan2(math.sin(value), math.cos(value))
    half_pi = math.pi / 2.
    if abs(angle) < 1e-9 or abs(abs(angle) - math.pi) < 1e-9:
        return "v"
    if abs(abs(angle) - half_pi) < 1e-9:
        return "h"
    if angle >= 0.:
        return "v" if angle < half_pi else "h"
    return "h" if angle >= -half_pi else "v"


class SignalReceiver:
    """后台线程收 UDP 包并维护最新灯态；调用方用 ``snapshot()`` 取快照。"""

    def __init__(self, port=DEFAULT_PORT, bind_addr='', timeout=3.0,
                 clock=time.monotonic, socket_factory=socket.socket, on_update=None):
        self.port = port
        self.bind_addr = bind_addr
        self.timeout = timeout
        self.clock = clock
        self.socket_factory = socket_factory
        self.on_update = on_update
        self._lock = threading.Lock()
        self._sock = None
        self._thread = None
        self._stop = threading.Event()

        self.state = None          # 最近一次合法报文（dict）
        self.peer = None           # 发送方 IP
        self.last_rx = 0.0         # 最后收包时间（clock 时基）
        self.seq = 0
        self.packets = 0
        self.bad_packets = 0
        self.last_error = None

    # ---------- 生命周期 ----------
    def start(self):
        """绑定端口并启动接收线程；绑定失败返回 False，原因见 ``last_error``。"""
        thread = self._thread
        if thread is not None and thread.is_alive():
            return True
        sock = None
        try:
            sock = self.socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            else:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
            sock.settimeout(RECV_TIMEOUT)
            sock.bind((self.bind_addr, self.port))
        except (OSError, OverflowError) as exc:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
            self.last_error = "绑定端口 %s 失败：%s" % (self.port, exc)
            return False
        self._sock = sock
        self.last_error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, args=(sock,),
                                        name="signal-receiver", daemon=True)
        self._thread.start()
        return True

    def stop(self):
        """停止接收线程并关闭套接字；可重复调用。"""
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=1.2)
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def reset(self):
        """清空会话数据（灯态、对端、计数）；不改变绑定状态和 ``last_error``。"""
        with self._lock:
            self.state = None
            self.peer = None
            self.last_rx = 0.0
            self.seq = 0
            self.packets = 0
            self.bad_packets = 0

    # ---------- 内部 ----------
    @staticmethod
    def _parse(data):
        """合法报文返回 dict，其余（非法 JSON、非 dict、非本类型）返回 None。"""
        try:
            message = json.loads(data.decode('utf-8'))
        except (UnicodeDecodeError, ValueError):
            return None
        if not isinstance(message, dict) or message.get('type') != 'traffic_signal':
            return None
        return message

    def _loop(self, sock):
        error = None
        try:
            while not self._stop.is_set():
                try:
                    data, peer = sock.recvfrom(4096)
                except socket.timeout:
                    continue
                except ConnectionResetError:
                    # Windows can surface an ICMP unreachable as a reset on a
                    # later UDP recv; the long-lived listener must survive it.
                    continue
                except OSError as exc:
                    if not self._stop.is_set():
                        error = "UDP 接收线程退出：%s" % exc
                    break
                message = self._parse(data)
                if message is None:
                    with self._lock:
                        self.bad_packets += 1
                    continue
                with self._lock:
                    self.state = message
                    self.peer = peer[0]
                    self.last_rx = self.clock()
                    self.seq = message.get('seq', 0)
                    self.packets += 1
                    snapshot = self._snapshot_locked()
                if self.on_update is not None:
                    try:
                        # 纯数据回调：异常不能打断收包线程。
                        self.on_update(snapshot)
                    except Exception:
                        pass
        finally:
            if error is not None:
                with self._lock:
                    self.last_error = error
            try:
                sock.close()
            except OSError:
                pass
            if self._sock is sock:
                self._sock = None

    # ---------- 对外 ----------
    @property
    def running(self):
        """接收线程是否仍在运行；绑定失败或已停止时为 False。"""
        thread = self._thread
        return thread is not None and thread.is_alive()

    def snapshot(self):
        with self._lock:
            return self._snapshot_locked()

    def _snapshot_locked(self):
        age = self.clock() - self.last_rx if self.last_rx else None
        return {
            'state': dict(self.state) if self.state else None,
            'peer': self.peer,
            'age': age,
            'seq': self.seq,
            'packets': self.packets,
            'bad': self.bad_packets,
            'stale': (age is None) or (age > self.timeout),
            'error': self.last_error,
        }
