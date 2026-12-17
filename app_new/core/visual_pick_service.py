"""Web orchestration for the original app's color tracking and visual pick."""

from __future__ import annotations

import importlib.util
import json
import queue
import sys
import threading
import time
from pathlib import Path


APP_DIR = Path(__file__).resolve().parents[2] / "app"
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.core.color_tracker import COLORS, ColorTracker  # noqa: E402
from carapp.core.pick_approach import approach_config  # noqa: E402
from carapp.core.pick_reference import (  # noqa: E402
    car_identity,
    find_calibration,
    preparation_pose,
)
from carapp.core.visual_pick import (  # noqa: E402
    VisualPickRunner,
    calibration_problem,
    validate_calibration,
    validate_pick_reference,
)


DEFAULT_CALIBRATION_PATH = (
    Path(__file__).resolve().parents[1] / "data" / "visual_pick_calibrations.json"
)


class VisualPickService:
    """Per-vehicle visual preparation, calibration and one-click pick tasks."""

    def __init__(
        self,
        targets,
        camera_hub,
        control_hub,
        *,
        calibration_path=DEFAULT_CALIBRATION_PATH,
        tracker_factory=ColorTracker,
        runner_factory=VisualPickRunner,
    ):
        self._targets = {str(item["vehicle_id"]): dict(item) for item in targets}
        self._camera_hub = camera_hub
        self._control_hub = control_hub
        self._calibration_path = Path(calibration_path)
        self._tracker_factory = tracker_factory
        self._runner_factory = runner_factory
        self._available = importlib.util.find_spec("PIL") is not None
        self._lock = threading.RLock()
        self._trackers = {}
        self._subscribers = {}
        self._reader_stops = {}
        self._runners = {}
        self._prepared_at = {}
        self._states = {}
        self._local_calibrations = self._load_local_calibrations()
        for vehicle_id, target in self._targets.items():
            tracking = self._tracking_cfg(target)
            color = str(tracking.get("color") or "red")
            if color not in COLORS.values():
                color = "red"
            self._states[vehicle_id] = {
                "enabled": False,
                "color": color,
                "phase": "颜色分析已关闭",
                "running": False,
                "result": "",
                "trace": [],
            }

    @property
    def calibration_path(self):
        return self._calibration_path

    def vehicle_ids(self):
        return tuple(self._targets)

    def set_analysis_enabled(self, vehicle_id, enabled):
        vehicle_id = str(vehicle_id)
        target = self._targets.get(vehicle_id)
        state = self._states.get(vehicle_id)
        if target is None or state is None:
            return {"ok": False, "reason": "未知车辆"}
        enabled = bool(enabled)
        with self._lock:
            if enabled == state["enabled"]:
                return {"ok": True, "state": self.snapshot(vehicle_id)}
            if enabled:
                if not self._available:
                    return {"ok": False, "reason": "颜色分析需要 Pillow"}
                if self._camera_hub is None:
                    return {"ok": False, "reason": "摄像头服务未启动"}
                try:
                    tracker = self._tracker_factory(state["color"])
                    subscriber = self._camera_hub.subscribe(vehicle_id)
                except Exception as exc:
                    return {"ok": False, "reason": str(exc)}
                stop_event = threading.Event()
                tracker.start()
                self._trackers[vehicle_id] = tracker
                self._subscribers[vehicle_id] = subscriber
                self._reader_stops[vehicle_id] = stop_event
                state["enabled"] = True
                state["phase"] = "颜色分析已开启，等待画面"
                threading.Thread(
                    target=self._frame_reader,
                    args=(vehicle_id, subscriber, tracker, stop_event),
                    name="visual-pick-frames:%s" % vehicle_id,
                    daemon=True,
                ).start()
            else:
                self._cancel(vehicle_id)
                self._stop_analysis(vehicle_id)
                state["enabled"] = False
                state["phase"] = "颜色分析已关闭"
                state["result"] = ""
            return {"ok": True, "state": self.snapshot(vehicle_id)}

    def set_color(self, vehicle_id, color):
        vehicle_id = str(vehicle_id)
        color = self._normalize_color(color)
        state = self._states.get(vehicle_id)
        if state is None:
            return {"ok": False, "reason": "未知车辆"}
        if not color:
            return {"ok": False, "reason": "不支持的目标颜色"}
        if state["running"]:
            return {"ok": False, "reason": "夹取执行中，请先中止再换颜色"}
        with self._lock:
            state["color"] = color
            state["phase"] = "颜色已切换为%s" % self._color_label(color)
            state["result"] = ""
            self._prepared_at[vehicle_id] = 0.0
            tracker = self._trackers.get(vehicle_id)
            if tracker is not None:
                tracker.reset(color)
        return {"ok": True, "state": self.snapshot(vehicle_id)}

    def prepare(self, vehicle_id):
        vehicle_id = str(vehicle_id)
        try:
            self._require_analysis(vehicle_id)
            self._require_control(vehicle_id)
            if self._states[vehicle_id]["running"]:
                raise ValueError("夹取任务正在执行")
            self._control_hub.stop_vehicle(vehicle_id)
            target = self._targets[vehicle_id]
            pose = self._preparation_pose(vehicle_id)
            actions = self._tracking_cfg(target)
            _ = actions
            servo_actions = (target.get("config", {}).get("servo") or {}).get(
                "actions", {}
            )
            targets = dict(pose)
            targets["gripper"] = servo_actions["open"]
            if not self._control_hub.publish_servo_targets(
                vehicle_id,
                targets,
                1.0,
            ):
                raise ValueError("视觉准备姿态指令发送失败")
            self._trackers[vehicle_id].reset(self._states[vehicle_id]["color"])
            self._prepared_at[vehicle_id] = time.monotonic()
            self._phase(
                vehicle_id,
                "视觉准备完成：把目标推到两爪根部，稳定后做两爪间标定",
            )
            return {"ok": True, "state": self.snapshot(vehicle_id)}
        except Exception as exc:
            return {"ok": False, "reason": str(exc)}

    def calibrate(self, vehicle_id):
        vehicle_id = str(vehicle_id)
        try:
            self._require_analysis(vehicle_id)
            self._require_control(vehicle_id)
            if self._states[vehicle_id]["running"]:
                raise ValueError("夹取任务正在执行")
            prepared = self._prepared_at.get(vehicle_id, 0.0)
            if not prepared or time.monotonic() - prepared < 1.2:
                raise ValueError("请先完成视觉准备，再标定两爪间位置")
            observation = self._trackers[vehicle_id].snapshot()
            tracking = self._tracking_cfg(self._targets[vehicle_id])
            if (
                time.monotonic() - observation.get("seen_at", 0.0)
                > tracking.get("frame_timeout", 0.6)
                or observation.get("stable", 0) < tracking.get("stable_frames", 3)
                or not observation.get("target")
            ):
                raise ValueError("目标未稳定识别，请检查颜色、光照和目标位置")
            target = observation["target"]
            validate_pick_reference(target)
            pose = self._preparation_pose(vehicle_id)
            vehicle = self._vehicle(vehicle_id)
            calibration = {
                "x": float(target["x"]),
                "y": float(target["y"]),
                "width": float(target["width"]),
                "host": car_identity(vehicle),
                "color": self._states[vehicle_id]["color"],
                "pose": pose,
                "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                "version": 2,
                "contact_confirmed": True,
            }
            self._save_calibration(vehicle_id, calibration)
            self._phase(
                vehicle_id,
                "两爪间标定已保存；将目标放远后可直接一键夹取",
            )
            return {
                "ok": True,
                "state": self.snapshot(vehicle_id),
                "calibration": calibration,
            }
        except Exception as exc:
            return {"ok": False, "reason": str(exc)}

    def start(self, vehicle_id, distance=None):
        vehicle_id = str(vehicle_id)
        try:
            self._require_analysis(vehicle_id)
            self._require_control(vehicle_id)
            if self._states[vehicle_id]["running"]:
                raise ValueError("夹取任务正在执行")
            self._control_hub.stop_vehicle(vehicle_id)
            self._states[vehicle_id].update(
                running=True,
                result="",
                trace=[],
                phase="一键夹取：视觉准备",
            )
            thread = threading.Thread(
                target=self._one_click_worker,
                args=(vehicle_id, distance),
                name="visual-pick:%s" % vehicle_id,
                daemon=True,
            )
            self._runners[vehicle_id] = {"cancel": threading.Event(), "thread": thread}
            thread.start()
            return {"ok": True, "state": self.snapshot(vehicle_id)}
        except Exception as exc:
            self._states[vehicle_id]["running"] = False
            return {"ok": False, "reason": str(exc)}

    def cancel(self, vehicle_id):
        vehicle_id = str(vehicle_id)
        if vehicle_id not in self._states:
            return {"ok": False, "reason": "未知车辆"}
        self._cancel(vehicle_id)
        self._phase(vehicle_id, "已中止视觉夹取")
        return {"ok": True, "state": self.snapshot(vehicle_id)}

    def snapshot(self, vehicle_id):
        vehicle_id = str(vehicle_id)
        target = self._targets.get(vehicle_id)
        state = self._states.get(vehicle_id)
        if target is None or state is None:
            return {"vehicle_id": vehicle_id, "error": "未知车辆"}
        tracker = self._trackers.get(vehicle_id)
        observation = tracker.snapshot() if tracker else {
            "frame_id": 0,
            "seen_at": 0.0,
            "target": None,
            "stable": 0,
        }
        tracking = self._tracking_cfg(target)
        fresh = (
            observation.get("seen_at", 0.0)
            and time.monotonic() - observation["seen_at"]
            <= tracking.get("frame_timeout", 0.6)
        )
        calibration = self._calibration(vehicle_id)
        problem = calibration_problem(
            calibration,
            car_identity(self._vehicle(vehicle_id)),
            state["color"],
            self._preparation_pose(vehicle_id),
        )
        return {
            "vehicle_id": vehicle_id,
            "available": self._available,
            "enabled": bool(state["enabled"]),
            "color": state["color"],
            "color_label": self._color_label(state["color"]),
            "phase": state["phase"],
            "running": bool(state["running"]),
            "result": state["result"],
            "target": observation.get("target") if fresh else None,
            "stable": int(observation.get("stable", 0)) if fresh else 0,
            "calibration_ready": not bool(problem),
            "calibration_problem": problem,
            "calibration": calibration if not problem else None,
            "trace_count": len(state["trace"]),
        }

    def snapshot_all(self):
        return {vehicle_id: self.snapshot(vehicle_id) for vehicle_id in self._targets}

    def stop(self):
        for vehicle_id in list(self._targets):
            self._cancel(vehicle_id)
            self._stop_analysis(vehicle_id)
        self._states.clear()

    def _frame_reader(self, vehicle_id, subscriber, tracker, stop_event):
        while not stop_event.is_set():
            try:
                _timestamp, payload, _mode = subscriber.get(timeout=0.25)
            except queue.Empty:
                continue
            except Exception:
                break
            if stop_event.is_set():
                break
            tracker.submit(payload)

    def _one_click_worker(self, vehicle_id, distance=None):
        runner = None
        try:
            target = self._targets[vehicle_id]
            config = target.get("config") or {}
            tracking = self._tracking_cfg(target)
            actions = (config.get("servo") or {}).get("actions", {})
            pose = self._preparation_pose(vehicle_id)
            tracker = self._trackers[vehicle_id]
            self._phase(vehicle_id, "① 视觉准备：调整相机、升降臂并张开夹爪")
            targets = dict(pose, gripper=actions["open"])
            if not self._control_hub.publish_servo_targets(
                vehicle_id,
                targets,
                1.0,
            ):
                raise RuntimeError("视觉准备姿态指令发送失败")
            tracker.reset(self._states[vehicle_id]["color"])
            if self._wait_cancel(vehicle_id, 1.35):
                return

            vehicle = self._vehicle(vehicle_id)
            self._phase(
                vehicle_id,
                "② 两爪间标定：检查目标是否位于两爪根部",
            )
            calibration = self._calibration_from_observation(
                vehicle_id,
                pose,
                tracker.snapshot(),
            )
            if calibration is not None:
                self._save_calibration(vehicle_id, calibration)
                self._phase(
                    vehicle_id,
                    "② 两爪间标定完成：已更新本车该颜色标定",
                )
            else:
                calibration = self._calibration(vehicle_id)
                try:
                    validate_calibration(
                        calibration,
                        car_identity(vehicle),
                        self._states[vehicle_id]["color"],
                        pose,
                    )
                except ValueError:
                    self._phase(
                        vehicle_id,
                        "② 两爪间标定：等待目标在两爪根部稳定",
                    )
                    calibration = self._wait_for_calibration(
                        vehicle_id,
                        pose,
                        tracker,
                        timeout=8.0,
                    )
                    self._save_calibration(vehicle_id, calibration)
                    self._phase(
                        vehicle_id,
                        "② 两爪间标定完成：已保存本车该颜色标定",
                    )
                else:
                    self._phase(
                        vehicle_id,
                        "② 两爪间标定完成：使用本车已保存标定",
                    )

            run_cfg = approach_config(
                tracking,
                tracking.get("approach_distance", 1.5)
                if distance is None
                else distance,
            )

            def odometry():
                value = self._control_hub.odometry(vehicle_id)
                if not value:
                    return None
                return {
                    "pose": value["pose"],
                    "seen_at": value["seen_at"],
                }

            runner = self._runner_factory(
                run_cfg,
                calibration,
                actions,
                tracker.snapshot,
                odometry,
                lambda vx, wz: self._control_hub.drive_visual(
                    vehicle_id,
                    vx,
                    wz,
                ),
                lambda targets, duration: self._control_hub.publish_servo_targets(
                    vehicle_id,
                    targets,
                    duration,
                ),
                lambda text: self._phase(vehicle_id, text),
                lambda: self._control_hub.is_connected(vehicle_id),
                self._states[vehicle_id]["trace"].append,
            )
            self._runners[vehicle_id]["runner"] = runner
            self._phase(vehicle_id, "③ 已进入视觉夹取，开始驱动小车")
            runner.run()
            self._states[vehicle_id]["result"] = runner.result or "已结束"
            self._phase(vehicle_id, runner.result or "已结束")
        except Exception as exc:
            message = "停止：" + str(exc)
            self._states[vehicle_id]["result"] = message
            self._phase(vehicle_id, message)
        finally:
            if runner is not None:
                try:
                    runner.cancel()
                except Exception:
                    pass
            self._control_hub.stop_vehicle(vehicle_id)
            self._states[vehicle_id]["running"] = False

    def _wait_for_calibration(self, vehicle_id, pose, tracker, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._wait_cancel(vehicle_id, 0.1):
                raise RuntimeError("已中止")
            calibration = self._calibration_from_observation(
                vehicle_id,
                pose,
                tracker.snapshot(),
            )
            if calibration is not None:
                return calibration
        raise RuntimeError("未得到稳定的两爪间目标，无法自动标定")

    def _calibration_from_observation(self, vehicle_id, pose, observation):
        tracking = self._tracking_cfg(self._targets[vehicle_id])
        if (
            not observation.get("target")
            or observation.get("stable", 0) < tracking.get("stable_frames", 3)
            or time.monotonic() - observation.get("seen_at", 0.0)
            > tracking.get("frame_timeout", 0.6)
        ):
            return None
        target = observation["target"]
        try:
            validate_pick_reference(target)
        except ValueError:
            return None
        return {
            "x": float(target["x"]),
            "y": float(target["y"]),
            "width": float(target["width"]),
            "host": car_identity(self._vehicle(vehicle_id)),
            "color": self._states[vehicle_id]["color"],
            "pose": pose,
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "version": 2,
            "contact_confirmed": True,
        }

    def _wait_cancel(self, vehicle_id, seconds):
        holder = self._runners.get(vehicle_id) or {}
        event = holder.get("cancel")
        if event is None:
            return True
        return event.wait(seconds)

    def _cancel(self, vehicle_id):
        holder = self._runners.get(vehicle_id)
        if holder:
            holder["cancel"].set()
            runner = holder.get("runner")
            if runner is not None:
                try:
                    runner.cancel()
                except Exception:
                    pass
        self._control_hub.stop_vehicle(vehicle_id)

    def _stop_analysis(self, vehicle_id):
        stop_event = self._reader_stops.pop(vehicle_id, None)
        if stop_event is not None:
            stop_event.set()
        subscriber = self._subscribers.pop(vehicle_id, None)
        if subscriber is not None and self._camera_hub is not None:
            try:
                self._camera_hub.unsubscribe(vehicle_id, subscriber)
            except Exception:
                pass
        tracker = self._trackers.pop(vehicle_id, None)
        if tracker is not None:
            try:
                tracker.stop()
            except Exception:
                pass

    def _require_analysis(self, vehicle_id):
        state = self._states.get(vehicle_id)
        if state is None:
            raise ValueError("未知车辆")
        if not self._available:
            raise ValueError("颜色分析需要 Pillow")
        if not state["enabled"]:
            raise ValueError("请先启用颜色分析")
        if vehicle_id not in self._trackers:
            raise ValueError("颜色分析尚未就绪")

    def _require_control(self, vehicle_id):
        if vehicle_id not in self._targets:
            raise ValueError("未知车辆")
        if not self._control_hub.is_connected(vehicle_id):
            raise ValueError("ROS 未连接")

    def _tracking_cfg(self, target):
        return dict((target.get("config") or {}).get("tracking_pick") or {})

    def _vehicle(self, vehicle_id):
        target = self._targets[vehicle_id]
        return {
            "profile_id": vehicle_id,
            "host": target.get("host", ""),
            "transport": target.get("transport", "sta"),
        }

    def _preparation_pose(self, vehicle_id):
        target = self._targets[vehicle_id]
        return preparation_pose(target.get("config") or {}, self._vehicle(vehicle_id))

    def _calibration(self, vehicle_id):
        state = self._states[vehicle_id]
        color = state["color"]
        key = "%s:%s" % (vehicle_id, color)
        local = self._local_calibrations.get(key)
        if local:
            return dict(local)
        target = self._targets[vehicle_id]
        return find_calibration(
            target.get("config") or {},
            self._vehicle(vehicle_id),
            color,
        )

    def _save_calibration(self, vehicle_id, calibration):
        color = self._states[vehicle_id]["color"]
        key = "%s:%s" % (vehicle_id, color)
        self._local_calibrations[key] = dict(calibration)
        self._calibration_path.parent.mkdir(parents=True, exist_ok=True)
        temp = self._calibration_path.with_suffix(".tmp")
        temp.write_text(
            json.dumps(self._local_calibrations, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        temp.replace(self._calibration_path)

    def _load_local_calibrations(self):
        try:
            payload = json.loads(self._calibration_path.read_text(encoding="utf-8"))
            return payload if isinstance(payload, dict) else {}
        except (OSError, ValueError, TypeError):
            return {}

    def _phase(self, vehicle_id, text):
        state = self._states.get(vehicle_id)
        if state is not None:
            state["phase"] = str(text)

    @staticmethod
    def _normalize_color(value):
        value = str(value or "").strip()
        if value in COLORS.values():
            return value
        return COLORS.get(value)

    @staticmethod
    def _color_label(color):
        return next((label for label, code in COLORS.items() if code == color), color)
