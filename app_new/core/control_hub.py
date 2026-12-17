"""Web-side vehicle control and battery telemetry using the original app session."""

from __future__ import annotations

import math
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable


APP_DIR = Path(__file__).resolve().parents[2] / "app"
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.core.vehicle_session import VehicleSession  # noqa: E402


ACTION_VECTORS = {
    "forward": (1.0, 0.0),
    "backward": (-1.0, 0.0),
    "turn_left": (0.0, 1.0),
    "turn_right": (0.0, -1.0),
    "strafe_left": (0.0, 1.0),
    "strafe_right": (0.0, -1.0),
}

KEY_VECTORS = {
    "w": (1.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0),
    "q": (0.0, 1.0, 0.0),
    "e": (0.0, -1.0, 0.0),
    "a": (0.0, 0.0, 1.0),
    "d": (0.0, 0.0, -1.0),
}

SERVO_ACTIONS = {
    "close": ("gripper", "close", 0.8),
    "open": ("gripper", "open", 0.8),
    "half_open": ("gripper", "half_open", 0.8),
    "arm_up": ("arm", "arm_up", 1.0),
    "arm_down": ("arm", "arm_down", 1.0),
    "look_down": ("pitch", "look_down", 1.0),
    "look_forward": ("pitch", "look_forward", 1.0),
}


@dataclass(frozen=True)
class ControlTarget:
    vehicle_id: str
    name: str
    host: str
    transport: str
    ws_port: int
    http_port: int
    base_topic: str
    config: dict
    turn_speed: float = 0.4


@dataclass
class HoldCommand:
    action: str
    speed: float
    updated_at: float
    twist: tuple[float, float, float]


class ControlHub:
    """Own one VehicleSession per car and serialize hold-to-run web commands."""

    def __init__(
        self,
        targets: Iterable[dict],
        *,
        session_factory: Callable = VehicleSession,
        tick_seconds: float = 0.1,
        deadman_seconds: float = 1.2,
        log: Callable[[str], None] | None = None,
    ) -> None:
        self._targets = {
            target.vehicle_id: target
            for target in (self._normalize_target(item) for item in targets)
        }
        self._session_factory = session_factory
        self._tick_seconds = max(0.05, float(tick_seconds))
        self._deadman_seconds = max(0.4, float(deadman_seconds))
        self._log = log or (lambda text: None)
        self._lock = threading.RLock()
        self._holds: dict[str, HoldCommand] = {}
        self._sequences: dict[str, int] = {}
        self._sessions: dict[str, VehicleSession] = {}
        self._last_log: dict[str, str] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @staticmethod
    def _normalize_target(item: dict) -> ControlTarget:
        vehicle_id = str(item.get("vehicle_id") or "").strip()
        host = str(item.get("host") or "").strip()
        if not vehicle_id or not host:
            raise ValueError("Control target requires vehicle_id and host")
        return ControlTarget(
            vehicle_id=vehicle_id,
            name=str(item.get("name") or vehicle_id),
            host=host,
            transport=str(item.get("transport") or "sta"),
            ws_port=int(item.get("ws_port") or 9090),
            http_port=int(item.get("http_port") or 8080),
            base_topic=str(item.get("base_topic") or "/controller/cmd_vel"),
            config=dict(item.get("config") or {}),
            turn_speed=min(0.4, max(0.0, float(item.get("turn_speed", 0.4)))),
        )

    @property
    def stopped(self) -> bool:
        return self._stop.is_set()

    def start(self) -> None:
        if self._sessions:
            return
        for vehicle_id, target in self._targets.items():
            session = self._session_factory(
                target.vehicle_id,
                target.host,
                name=target.name,
                transport=target.transport,
                ws_port=target.ws_port,
                http_port=target.http_port,
                base_topic=target.base_topic,
                config=target.config,
                log=lambda text, vid=vehicle_id: self._session_log(vid, text),
                max_speed=0.15,
                max_turn=0.4,
            )
            self._sessions[vehicle_id] = session
            session.start()
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="app-new-control-hub",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.5)
        with self._lock:
            self._holds.clear()
        for session in self._sessions.values():
            try:
                session.stop()
            except Exception:
                pass
        self._sessions.clear()

    def state(self, vehicle_id: str) -> dict:
        vehicle_id = str(vehicle_id)
        session = self._sessions.get(vehicle_id)
        if session is None:
            return {
                "vehicle_id": vehicle_id,
                "connected": False,
                "battery_mv": None,
                "battery_voltage": None,
                "hold": None,
                "last_error": "控制会话未启动",
            }
        snapshot = session.snapshot()
        with self._lock:
            hold = self._holds.get(vehicle_id)
        return {
            "vehicle_id": vehicle_id,
            "connected": bool(snapshot.get("ws_connected")),
            "battery_mv": snapshot.get("battery_mv"),
            "battery_voltage": self._battery_voltage(snapshot.get("battery_mv")),
            "hold": hold.action if hold else None,
            "last_error": snapshot.get("reason") or "",
        }

    def snapshot(self) -> dict:
        return {
            vehicle_id: self.state(vehicle_id)
            for vehicle_id in self._targets
        }

    def press(self, vehicle_id: str, action: str, speed: float, sequence=None) -> dict:
        vehicle_id = str(vehicle_id)
        action = str(action)
        if not self._claim_sequence(vehicle_id, sequence):
            return {"ok": True, "vehicle_id": vehicle_id, "stale": True}
        session = self._sessions.get(vehicle_id)
        target = self._targets.get(vehicle_id)
        if session is None or target is None:
            return {"ok": False, "reason": "未知车辆"}
        if action not in ACTION_VECTORS:
            return {"ok": False, "reason": "未知控制方向"}
        if not session.snapshot().get("ws_connected"):
            return {"ok": False, "reason": "ROS 未连接"}
        try:
            speed = float(speed)
        except (TypeError, ValueError, OverflowError):
            return {"ok": False, "reason": "速度无效"}
        if not math.isfinite(speed):
            return {"ok": False, "reason": "速度无效"}
        speed = min(0.15, max(0.02, speed))
        x_sign, y_sign = ACTION_VECTORS[action]
        if action in ("turn_left", "turn_right"):
            twist = (0.0, 0.0, y_sign * target.turn_speed)
        else:
            twist = (x_sign * speed, y_sign * speed, 0.0)
        now = time.monotonic()
        with self._lock:
            self._holds[vehicle_id] = HoldCommand(action, speed, now, twist)
        if not self._publish(session, twist):
            with self._lock:
                self._holds.pop(vehicle_id, None)
            return {"ok": False, "reason": "底盘指令发送失败"}
        return {"ok": True, "vehicle_id": vehicle_id, "action": action, "speed": speed}

    def press_keys(self, vehicle_id: str, keys, speed: float, sequence=None) -> dict:
        vehicle_id = str(vehicle_id)
        if not self._claim_sequence(vehicle_id, sequence):
            return {"ok": True, "vehicle_id": vehicle_id, "stale": True}
        if isinstance(keys, str):
            keys = [keys]
        if not isinstance(keys, (list, tuple, set, frozenset)):
            return {"ok": False, "reason": "按键集合无效"}
        pressed = {str(key).lower() for key in keys if str(key)}
        if not pressed or not pressed.issubset(KEY_VECTORS):
            return {"ok": False, "reason": "存在未知按键"}
        session = self._sessions.get(vehicle_id)
        target = self._targets.get(vehicle_id)
        if session is None or target is None:
            return {"ok": False, "reason": "未知车辆"}
        if not session.snapshot().get("ws_connected"):
            return {"ok": False, "reason": "ROS 未连接"}
        try:
            speed = float(speed)
        except (TypeError, ValueError, OverflowError):
            return {"ok": False, "reason": "速度无效"}
        if not math.isfinite(speed):
            return {"ok": False, "reason": "速度无效"}
        speed = min(0.15, max(0.02, speed))
        x = sum(KEY_VECTORS[key][0] for key in pressed)
        y = sum(KEY_VECTORS[key][1] for key in pressed)
        turn = sum(KEY_VECTORS[key][2] for key in pressed)
        scale = max(1.0, math.hypot(x, y))
        twist = (
            x * speed / scale,
            y * speed / scale,
            max(-1.0, min(1.0, turn)) * target.turn_speed,
        )
        action = "+".join(sorted(pressed))
        now = time.monotonic()
        with self._lock:
            self._holds[vehicle_id] = HoldCommand(action, speed, now, twist)
        if not self._publish(session, twist):
            with self._lock:
                self._holds.pop(vehicle_id, None)
            return {"ok": False, "reason": "底盘指令发送失败"}
        return {
            "ok": True,
            "vehicle_id": vehicle_id,
            "action": action,
            "keys": sorted(pressed),
            "speed": speed,
        }

    def release(self, vehicle_id: str, sequence=None) -> dict:
        vehicle_id = str(vehicle_id)
        if not self._claim_sequence(vehicle_id, sequence):
            return {"ok": True, "vehicle_id": vehicle_id, "stale": True}
        with self._lock:
            self._holds.pop(vehicle_id, None)
        session = self._sessions.get(vehicle_id)
        if session is None:
            return {"ok": False, "reason": "未知车辆"}
        session.stop_base()
        return {"ok": True, "vehicle_id": vehicle_id, "stopped": True}

    def is_connected(self, vehicle_id: str) -> bool:
        session = self._sessions.get(str(vehicle_id))
        return bool(session and session.snapshot().get("ws_connected"))

    def publish_servo_targets(
        self,
        vehicle_id: str,
        targets: dict,
        duration: float,
    ) -> bool:
        vehicle_id = str(vehicle_id)
        session = self._sessions.get(vehicle_id)
        target = self._targets.get(vehicle_id)
        if session is None or target is None or not self.is_connected(vehicle_id):
            return False
        servo = target.config.get("servo") or {}
        ids = servo.get("ids") or {}
        limits = servo.get("limits") or {}
        state = []
        for joint, value in dict(targets or {}).items():
            if joint not in ids:
                continue
            try:
                position = int(value)
                if joint in limits:
                    low, high = limits[joint]
                    position = min(int(high), max(int(low), position))
            except (TypeError, ValueError, IndexError):
                return False
            state.append(
                {
                    "id": [int(ids[joint])],
                    "position": [position],
                    "offset": [0],
                }
            )
        if not state:
            return False
        bridge = getattr(session, "bridge", None)
        if bridge is None:
            return False
        return bool(
            bridge.publish(
                "/ros_robot_controller/pwm_servo/set_state",
                {
                    "duration": float(duration),
                    "state": state,
                },
            )
        )

    def drive_visual(self, vehicle_id: str, vx: float, wz: float) -> bool:
        session = self._sessions.get(str(vehicle_id))
        if session is None or not self.is_connected(vehicle_id):
            return False
        return bool(session.publish_twist(float(vx), 0.0, float(wz), quiet=True))

    def stop_vehicle(self, vehicle_id: str) -> None:
        self.release(vehicle_id)

    def odometry(self, vehicle_id: str) -> dict | None:
        session = self._sessions.get(str(vehicle_id))
        if session is None:
            return None
        pose = session.state.get("pose")
        if not pose:
            return None
        return {
            "pose": tuple(pose),
            "seen_at": float(session.state.get("pose_seen_at", 0.0)),
            "now_seen_at": time.monotonic(),
        }

    def servo_action(self, vehicle_id: str, action: str) -> dict:
        vehicle_id = str(vehicle_id)
        action = str(action)
        session = self._sessions.get(vehicle_id)
        target = self._targets.get(vehicle_id)
        if session is None or target is None:
            return {"ok": False, "reason": "未知车辆"}
        if action not in SERVO_ACTIONS:
            return {"ok": False, "reason": "未知夹取动作"}
        if not session.snapshot().get("ws_connected"):
            return {"ok": False, "reason": "ROS 未连接"}
        joint, action_key, duration = SERVO_ACTIONS[action]
        servo = target.config.get("servo") or {}
        servo_id = (servo.get("ids") or {}).get(joint)
        position = (servo.get("actions") or {}).get(action_key)
        if servo_id is None or position is None:
            return {"ok": False, "reason": "舵机配置不完整"}
        limits = (servo.get("limits") or {}).get(joint)
        try:
            position = int(position)
            if limits:
                position = min(int(limits[1]), max(int(limits[0]), position))
        except (TypeError, ValueError, IndexError):
            return {"ok": False, "reason": "舵机目标配置无效"}
        _ = servo_id
        if not self.publish_servo_targets(
            vehicle_id,
            {joint: position},
            duration,
        ):
            return {"ok": False, "reason": "夹取指令发送失败"}
        return {
            "ok": True,
            "vehicle_id": vehicle_id,
            "action": action,
            "joint": joint,
            "position": position,
        }

    def tick_once(self, now: float | None = None) -> None:
        now = time.monotonic() if now is None else float(now)
        expired = []
        with self._lock:
            holds = list(self._holds.items())
        for vehicle_id, hold in holds:
            session = self._sessions.get(vehicle_id)
            if session is None:
                continue
            if now - hold.updated_at > self._deadman_seconds:
                expired.append(vehicle_id)
                continue
            if not self._publish(session, hold.twist):
                expired.append(vehicle_id)
        for vehicle_id in expired:
            self.release(vehicle_id)

    def _run(self) -> None:
        while not self._stop.wait(self._tick_seconds):
            try:
                self.tick_once()
            except Exception as exc:
                self._log("控制循环异常：%s" % exc)
                with self._lock:
                    vehicle_ids = tuple(self._holds)
                for vehicle_id in vehicle_ids:
                    self.release(vehicle_id)

    @staticmethod
    def _publish(session, twist: tuple[float, float, float]) -> bool:
        vx, vy, wz = twist
        return bool(session.publish_twist(vx, vy, wz, quiet=True))

    def _claim_sequence(self, vehicle_id: str, sequence) -> bool:
        if sequence is None:
            return True
        try:
            value = int(sequence)
        except (TypeError, ValueError, OverflowError):
            return False
        with self._lock:
            if value <= self._sequences.get(vehicle_id, -1):
                return False
            self._sequences[vehicle_id] = value
            return True

    @staticmethod
    def _battery_voltage(raw) -> float | None:
        try:
            value = float(raw)
        except (TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(value):
            return None
        return round(value / 1000.0 if value > 100 else value, 2)

    def _session_log(self, vehicle_id: str, text: str) -> None:
        with self._lock:
            if self._last_log.get(vehicle_id) == text:
                return
            self._last_log[vehicle_id] = text
        self._log("[control:%s] %s" % (vehicle_id, text))
