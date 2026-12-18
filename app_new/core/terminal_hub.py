"""Per-vehicle SSH terminals and read-only remote file browsing for the web UI."""

from __future__ import annotations

import base64
import json
import queue
import sys
import threading
import time
from pathlib import Path


APP_DIR = Path(__file__).resolve().parents[2] / "app"
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.core.ssh_session import SSHSession  # noqa: E402
from carapp.core.credentials import local_password  # noqa: E402


CONTAINER_COMMAND = (
    "sudo -n docker exec -it -u ubuntu -w /home/ubuntu ClawPi bash -lc "
    "'source /opt/ros/humble/setup.bash; "
    "source /home/ubuntu/ros2_ws/install/setup.bash; exec bash -i'\r"
)


class TerminalChannel:
    def __init__(self, target, known_hosts):
        self.target = dict(target)
        self.vehicle_id = str(target["vehicle_id"])
        self.session = SSHSession(str(known_hosts))
        self.connected = False
        self.phase = "SSH 未连接"
        self.last_error = ""
        self.username = str(target.get("username") or "")
        self.history = ""
        self._connecting = False
        self._auto_enabled = False
        self._auto_password = ""
        self._auto_username = self.username
        self._auto_port = int(target.get("port") or 22)
        self._lock = threading.RLock()
        self._subscribers = set()
        self._pending = {}
        self._request_id = 0
        self._stop = threading.Event()
        self._pump = threading.Thread(
            target=self._pump_events,
            name="terminal-pump:%s" % self.vehicle_id,
            daemon=True,
        )
        self._pump.start()
        self._auto_thread = threading.Thread(
            target=self._auto_connect_loop,
            name="terminal-auto:%s" % self.vehicle_id,
            daemon=True,
        )
        self._auto_thread.start()

    def connect(self, username, password, port=None):
        username = str(username or self.target.get("username") or "").strip()
        if not username:
            raise ValueError("缺少 SSH 用户名")
        self.session.disconnect()
        with self._lock:
            self.connected = False
            self._connecting = True
            self.phase = "SSH 连接中"
            self.last_error = ""
            self.username = username
            self.history = ""
        self._broadcast({"kind": "reset"})
        self._broadcast({"kind": "status", "state": self.snapshot()})
        self.session.connect(
            self.target["host"],
            username,
            str(password or ""),
            port=int(port or self.target.get("port") or 22),
            profile_id=self.vehicle_id,
        )

    def disconnect(self):
        with self._lock:
            self._auto_enabled = False
            self._auto_password = ""
            self._connecting = False
        self.session.disconnect()
        with self._lock:
            self.connected = False
            self.phase = "SSH 未连接"
        self._broadcast({"kind": "status", "state": self.snapshot()})

    def subscribe(self):
        subscriber = queue.Queue(maxsize=256)
        with self._lock:
            self._subscribers.add(subscriber)
            history = self.history
            state = self.snapshot()
        if history:
            subscriber.put({"kind": "history", "data": history})
        subscriber.put({"kind": "status", "state": state})
        return subscriber

    def unsubscribe(self, subscriber):
        with self._lock:
            self._subscribers.discard(subscriber)

    def send(self, text):
        text = str(text)
        if len(text.encode("utf-8")) > 32 * 1024:
            raise ValueError("单次终端输入过长")
        if not self.session.send(text):
            raise ValueError("SSH 未连接或发送队列繁忙")
        return True

    def resize(self, columns, rows):
        self.session.resize(int(columns), int(rows))
        return True

    def enable_auto(self, username, password, port=None):
        password = str(password or "")
        if not password:
            return False
        with self._lock:
            self._auto_enabled = True
            self._auto_username = str(username or self.target.get("username") or "")
            self._auto_password = password
            self._auto_port = int(port or self.target.get("port") or 22)
            auto_username = self._auto_username
            auto_port = self._auto_port
        try:
            self.connect(auto_username, password, auto_port)
        except Exception:
            with self._lock:
                self._connecting = False
                self.phase = "SSH 自动连接失败"
        return True

    def clear(self):
        with self._lock:
            self.history = ""
        self._broadcast({"kind": "reset"})
        if self.connected:
            self.session.send("\x0c")
        return True

    def enter_container(self):
        if not self.connected:
            raise ValueError("SSH 未连接")
        return self.send(CONTAINER_COMMAND)

    def list_directory(self, path="~", scope="host"):
        result = self._request("directory", path, scope)
        return {
            "path": result.get("path") or path,
            "home": result.get("home") or "",
            "scope": result.get("scope") or scope,
            "truncated": bool(result.get("truncated")),
            "entries": list(result.get("entries") or ()),
        }

    def read_file(self, path, scope="host"):
        result = self._request("file", path, scope)
        raw = base64.b64decode(result.get("data") or "")
        binary = b"\x00" in raw[:8192] and not raw.startswith(
            (b"\xff\xfe", b"\xfe\xff")
        )
        text = ""
        if not binary:
            encoding = (
                "utf-16"
                if raw.startswith((b"\xff\xfe", b"\xfe\xff"))
                else "utf-8-sig"
            )
            text = raw.decode(encoding, "replace")
        return {
            "path": result.get("path") or path,
            "scope": result.get("scope") or scope,
            "size": int(result.get("size") or len(raw)),
            "truncated": bool(result.get("truncated")),
            "binary": binary,
            "text": text,
        }

    def snapshot(self):
        with self._lock:
            return {
                "vehicle_id": self.vehicle_id,
                "host": self.target.get("host", ""),
                "port": int(self.target.get("port") or 22),
                "username": self.username,
                "connected": bool(self.connected),
                "phase": self.phase,
                "last_error": self.last_error,
                "auto_connect": bool(self._auto_enabled),
                "password_available": bool(self._auto_password),
            }

    def stop(self):
        self._stop.set()
        self.session.close()
        with self._lock:
            subscribers = tuple(self._subscribers)
            self._subscribers.clear()
        for subscriber in subscribers:
            self._put(subscriber, {"kind": "stop"})

    def _request(self, operation, path, scope):
        if scope not in ("host", "container"):
            raise ValueError("未知文件系统视图")
        if not self.connected:
            raise ValueError("SSH 未连接")
        waiter = queue.Queue(maxsize=1)
        with self._lock:
            self._request_id += 1
            request_id = self._request_id
            self._pending[request_id] = waiter
        if operation == "directory":
            self.session.list_directory(path, scope, request_id)
        else:
            self.session.read_file(path, scope, request_id)
        try:
            result = waiter.get(timeout=11.0)
        except queue.Empty:
            raise TimeoutError("远端文件请求超时") from None
        finally:
            with self._lock:
                self._pending.pop(request_id, None)
        if result.get("error"):
            raise ValueError(result["error"])
        return result

    def _pump_events(self):
        while not self._stop.is_set():
            try:
                _generation, kind, payload = self.session.events.get(timeout=0.2)
            except queue.Empty:
                continue
            except Exception:
                break
            if kind == "data":
                with self._lock:
                    self.history = (self.history + str(payload))[-131072:]
                self._broadcast({"kind": "data", "data": str(payload)})
            elif kind == "connected":
                with self._lock:
                    self.connected = True
                    self._connecting = False
                    self.phase = "SSH 已连接"
                    self.last_error = ""
                self._broadcast({"kind": "status", "state": self.snapshot()})
            elif kind == "notice":
                self._broadcast({"kind": "notice", "data": str(payload)})
            elif kind in ("error", "disconnected"):
                with self._lock:
                    self.connected = False
                    self._connecting = False
                    self.phase = "SSH 未连接"
                    self.last_error = str(payload)
                self._broadcast({"kind": "status", "state": self.snapshot()})
                self._broadcast({"kind": "notice", "data": str(payload)})
                self._fail_pending(str(payload))
            elif kind in ("directory", "file"):
                request_id = payload.get("request_id")
                with self._lock:
                    waiter = self._pending.get(request_id)
                if waiter is not None:
                    try:
                        waiter.put_nowait(dict(payload))
                    except queue.Full:
                        pass
            elif kind == "operation_error":
                request_id = payload.get("request_id")
                with self._lock:
                    waiter = self._pending.get(request_id)
                if waiter is not None:
                    try:
                        waiter.put_nowait({"error": payload.get("error") or "远端读取失败"})
                    except queue.Full:
                        pass

    def _fail_pending(self, error):
        with self._lock:
            waiters = tuple(self._pending.values())
            self._pending.clear()
        for waiter in waiters:
            try:
                waiter.put_nowait({"error": error})
            except queue.Full:
                pass

    def _auto_connect_loop(self):
        while not self._stop.is_set():
            attempted = False
            with self._lock:
                eligible = (
                    self._auto_enabled
                    and not self.connected
                    and not self._connecting
                )
                username = self._auto_username if eligible else ""
                password = self._auto_password if eligible else ""
                port = self._auto_port
            if username and password:
                attempted = True
                try:
                    self.connect(username, password, port)
                except Exception:
                    with self._lock:
                        self._connecting = False
                        self.phase = "SSH 自动连接失败"
            self._stop.wait(1.0 if attempted else 1.5)

    def _broadcast(self, event):
        with self._lock:
            subscribers = tuple(self._subscribers)
        for subscriber in subscribers:
            self._put(subscriber, event)

    @staticmethod
    def _put(subscriber, event):
        try:
            if subscriber.full():
                subscriber.get_nowait()
        except queue.Empty:
            pass
        try:
            subscriber.put_nowait(event)
        except queue.Full:
            pass


class TerminalHub:
    def __init__(
        self,
        targets,
        *,
        known_hosts,
        password_provider=local_password,
    ):
        self._channels = {
            str(item["vehicle_id"]): TerminalChannel(item, known_hosts)
            for item in targets
        }
        self._password_provider = password_provider
        self._stopped = threading.Event()

    @property
    def stopped(self):
        return self._stopped.is_set()

    def state(self, vehicle_id):
        return self._channel(vehicle_id).snapshot()

    def states(self):
        return {vehicle_id: channel.snapshot() for vehicle_id, channel in self._channels.items()}

    def start(self):
        try:
            password = str(self._password_provider() or "")
        except Exception:
            password = ""
        for channel in self._channels.values():
            target = channel.target
            channel.enable_auto(
                target.get("username"),
                password,
                target.get("port"),
            )

    def connect(self, vehicle_id, username, password, port=None):
        if not password:
            try:
                password = self._password_provider()
            except Exception:
                password = ""
        self._channel(vehicle_id).connect(username, password, port)
        return self.state(vehicle_id)

    def disconnect(self, vehicle_id):
        self._channel(vehicle_id).disconnect()
        return self.state(vehicle_id)

    def subscribe(self, vehicle_id):
        return self._channel(vehicle_id).subscribe()

    def unsubscribe(self, vehicle_id, subscriber):
        self._channel(vehicle_id).unsubscribe(subscriber)

    def send(self, vehicle_id, text):
        return self._channel(vehicle_id).send(text)

    def resize(self, vehicle_id, columns, rows):
        return self._channel(vehicle_id).resize(columns, rows)

    def clear(self, vehicle_id):
        return self._channel(vehicle_id).clear()

    def enter_container(self, vehicle_id):
        return self._channel(vehicle_id).enter_container()

    def list_directory(self, vehicle_id, path="~", scope="host"):
        return self._channel(vehicle_id).list_directory(path, scope)

    def read_file(self, vehicle_id, path, scope="host"):
        return self._channel(vehicle_id).read_file(path, scope)

    def stop(self):
        self._stopped.set()
        for channel in self._channels.values():
            with channel._lock:
                channel._auto_enabled = False
                channel._auto_password = ""
            channel.stop()

    def _channel(self, vehicle_id):
        vehicle_id = str(vehicle_id)
        channel = self._channels.get(vehicle_id)
        if channel is None:
            raise KeyError("未知车辆：%s" % vehicle_id)
        return channel
