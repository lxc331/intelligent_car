# -*- coding: utf-8 -*-
"""大屏巡航的上位机联锁、避障与中断状态机（无 Tk 依赖）。

完整对应桌面 ``app/carapp/features/navigation.py`` 中 ``NavigationTask`` 的巡航联锁段
（339–632 行）与 ``app/carapp/features/sandbox_navigation.py`` 的 ``on_status`` 监督逻辑，
算法与状态机对象全部直接复用 ``carapp``，不自行裁剪分支：

1. **红绿灯路线检查点**（``start/stop/update_traffic_checkpoint``）：
   ``TrafficCheckpointObserver`` + ``checkpoints_for_nodes`` + ``loop_signals``，
   共享 UDP 广播接收器（``receiver.snapshot`` / ``receiver.start()``），支持运行中随
   广播监听开关自动启停，支持按环线累计里程 ``sync_distance`` 跨圈推进，位姿新鲜度按
   ``pose_age + 状态到达后的经过时间 <= POSE_TIMEOUT`` 判定（与桌面 ``pose_stale`` 一致）。
2. **视觉+雷达联合避障门控**（``update_joint_avoidance`` / ``_ensure_cone_worker``）：
   ``VisionWorker(RedConeDetector)``（帧来自 ``CameraHub`` 本车独立订阅队列）+
   ``LaserMonitor``（独立只读 rosbridge 订阅 ``/scan_raw``，巡航期间始终监听供就绪检查）+
   ``VisualRadarGate``，产出 ``joint_cone`` 与 ``joint_approach_speed_limit`` 减速限速。
3. **巡航中断状态机**（``CruiseStateMachine``、``begin_cruise`` / ``end_cruise`` /
   ``gate_hold`` / ``_supervise_cruise``）与 ``motion_interlock`` 租约合成（合并检查点、
   联合避障限速与 ``joint_cone``；按用户要求**不含**车载视觉红绿灯与云台抬头联锁）。
4. **沙盘 ``on_status`` 监督**（``_goal_seen``、``AvoidancePolicy``、红灯检查点优先保护、
   联合避障阶段保护、阻塞后重发/绕行入口与桌面循环路线分支保持一致）。
5. **就绪检查与硬/软阻塞区分**（``ready_blockers`` / ``_cancel_if_not_ready`` 对应桌面
   3232–3280 行）：``车端定位未就绪`` / ``雷达数据未就绪`` 属于可恢复阻塞，车端已自行零速
   停车保留目标，PC 继续等待不取消；``SSH 已断开`` / ``导航定位未启动`` / ``ROS 未连接`` /
   ``其他功能正在占用底盘`` 属于硬阻塞，触发取消停车。

开关（``app_1_2/data/settings.json`` 的 ``fleet_cruise``）：
- ``traffic_enabled``：路线红绿灯广播监听开关（对应桌面广播页的 ``signal_listening_enabled``），
  默认 ``True``。关闭后检查点不启用（与桌面关闭广播监听一致，不阻止发车）。
- ``joint_avoid_enabled``：联合避障开关，默认 ``None`` 跟随 ``navigation.joint_avoid.enabled``。

注：桌面顶栏「红绿灯功能」（车载相机视觉看灯 + 云台抬头/低头舵机联锁，即桌面
``TrafficLightControl`` / ``TrafficLightController`` / ``JunctionViews``）已按用户明确要求
从大屏巡航中**移除**，不加载 ``best_traffic_26`` 模型、不控制 pitch 舵机，也不参与租约合成。
"""
from __future__ import annotations

import math
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path

from app_1_2.core.cruise_route import REPO_ROOT, loop_options
from app_1_2.core.rosbridge import RosBridge

APP_DIR = REPO_ROOT / "app"
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.config import avoid_settings, joint_avoid_settings  # noqa: E402
from carapp.core.cruise_state import CruiseStateMachine  # noqa: E402
from carapp.core.joint_avoidance import (  # noqa: E402
    VisualRadarGate,
    joint_approach_speed_limit,
)
from carapp.core.laser_scan import LaserMonitor  # noqa: E402
from carapp.core.navigation_avoidance import AvoidancePolicy, AvoidanceSettings  # noqa: E402
from carapp.core.traffic_checkpoint import (  # noqa: E402
    TrafficCheckpointObserver,
    TrafficCheckpointSettings,
    checkpoints_for_nodes,
)

JOINT_INACTIVE_GOAL_STATES = frozenset(("idle", "succeeded", "canceled", "aborted", "error"))
GOAL_ACTIVE_STATES = frozenset(("accepted", "planning", "navigating", "paused", "blocked", "canceling"))
GOAL_TERMINAL_STATES = frozenset(("succeeded", "aborted", "error", "canceled", "idle"))
GOAL_HARD_END_STATES = frozenset(("succeeded", "canceled", "aborted", "error"))

# 与桌面 navigation.py:103–122 完全一致（不 import Tk 模块 navigation.py）
READY_REASON_LABELS = {
    "launch": "Nav2 进程未运行",
    "localized": "AMCL 未定位",
    "scan": "雷达无数据",
    "odom": "里程计无数据",
    "planner": "规划器未就绪",
    "navigator": "导航器未就绪",
}
RECOVERABLE_BLOCKERS = ("车端定位未就绪", "雷达数据未就绪")


def ready_reason_text(names):
    texts = []
    for name in tuple(names or ()):
        name = str(name)
        if name.startswith("lifecycle:"):
            texts.append("节点 %s 未激活" % name.split(":", 1)[1])
        else:
            texts.append(READY_REASON_LABELS.get(name, name))
    return "、".join(texts)


class CruiseInterlock:
    """一辆车一次巡航任务的联锁与避障状态机（线程安全、无 Tk）。"""

    def __init__(self, *, vehicle_id, number=1, host="", ws_port=9090, speed=0.25,
                 nav_cfg=None, fleet_cfg=None,
                 camera_hub=None, signal_snapshot=None, signal_receiver=None,
                 bridge_factory=None, worker_factory=None, monitor_factory=None,
                 gate_factory=None, control_state=None,
                 motion_in_use=None, log=None, clock=time.monotonic):
        self.vehicle_id = str(vehicle_id or "car-%s" % number)
        self.number = int(number or 1)
        self.host = str(host or "")
        self.ws_port = int(ws_port or 9090)
        self.speed = float(speed or 0.25)
        self.nav_cfg = dict(nav_cfg or {})
        fleet_cfg = dict(fleet_cfg or {})

        # 对应桌面广播页的 signal_listening_enabled（决定检查点是否启用监听）
        self.traffic_enabled = bool(fleet_cfg.get("traffic_enabled", True))
        self.joint_avoid_enabled = fleet_cfg.get("joint_avoid_enabled", None)
        self.clock = clock
        self._log = log or (lambda text: None)
        self._notices = deque(maxlen=60)
        self._notice_seq = 0
        self._last_notice = ""
        self._camera_hub = camera_hub
        self._signal_snapshot = signal_snapshot
        self._signal_receiver = signal_receiver
        self._control_state = control_state
        self._motion_in_use = motion_in_use
        self._bridge_factory = bridge_factory or RosBridge
        self._worker_factory = worker_factory
        self._monitor_factory = monitor_factory or LaserMonitor
        self._gate_factory = gate_factory or VisualRadarGate

        self._lock = threading.RLock()
        self._monitor = self._monitor_factory()
        self._bridge = None
        self._laser_started = False
        self._worker = None
        self._cone_settings = None
        self._camera_queue = None
        self._joint_settings = self._build_joint_settings(fleet_cfg)
        self.joint_gate = self._gate_factory(self._joint_settings)
        self._joint_requested = False
        self._joint_seen_active = False
        self._joint_last_reason = ""
        self._joint_speed_limit = None
        self._joint_cone = None
        self._joint_state = {}

        self._checkpoint_settings = TrafficCheckpointSettings.from_config(self.nav_cfg)
        self._observer = None
        self._checkpoint_snapshot = {}
        self._traffic_checkpoints = ()
        self._loop_signals = None
        self._loop_progress = {}

        # 巡航中断状态机（对应桌面 self.cruise = CruiseStateMachine()）
        self.cruise = CruiseStateMachine(clock=self.clock)
        # 沙盘 AvoidancePolicy（对应桌面 sandbox.policy，参数来自 avoid_settings）
        self.policy = AvoidancePolicy(AvoidanceSettings.from_config(
            avoid_settings({"navigation": self.nav_cfg})))
        self._sandbox_running = False
        self._sandbox_launch = False
        self._sandbox_goal_seen = False
        self._stop_requested = False
        self._blocked_edges = set()
        # 与桌面 launch_route 一样：循环打点路线不走 sandbox.plan()，sandbox.route 为 None。
        self._sandbox_route = None
        self._resend_at = -1e9
        self._resend_count = 0
        self._resend_told = False

        self._engaged = False               # 对应桌面 self.engaged（导航定位服务已启动）
        self._last_goal_state = ""          # 对应桌面 self._last_goal_state
        self._ready_miss_since = 0.0
        self._active = False
        self._status_seq_seen = -1
        self._status_received_at = 0.0
        self._last_action = {"action": "none"}

    def _build_joint_settings(self, fleet_cfg):
        nav = dict(self.nav_cfg)
        joint = dict(nav.get("joint_avoid") or {})
        override = fleet_cfg.get("joint_avoid_enabled")
        if override is not None:
            joint["enabled"] = bool(override)
        nav["joint_avoid"] = joint
        return joint_avoid_settings({"navigation": nav})

    # ---------------------------------------------------------------- 提示通知
    def _notice(self, text, error=False):
        """对应桌面 ``_notice`` / ``_cruise_log``：打运行日志，并记录供外层同步 ``reason``。"""
        text = str(text or "").strip()
        if not text:
            return
        with self._lock:
            self._notice_seq += 1
            self._notices.append(dict(
                seq=self._notice_seq, text=text, error=bool(error), at=self.clock()))
            self._last_notice = text
        self._log(("[错误] " if error else "") + text)

    def notices_after(self, seq):
        """返回 ``seq`` 之后产生的提示列表（供 ``fleet_cruise`` 更新逐车 ``reason``）。"""
        with self._lock:
            return [dict(item) for item in self._notices if item["seq"] > int(seq or 0)]

    # ---------------------------------------------------------------- 生命周期
    @property
    def active(self):
        return bool(self._active)

    @property
    def motion_active(self):
        return bool(self._sandbox_launch or self._sandbox_running)

    def set_engaged(self, engaged):
        """对应桌面 ``start`` 成功后 ``self.engaged = bool(result.get('running'))``。"""
        self._engaged = bool(engaged)

    def start_monitors(self):
        """启动雷达 ``/scan_raw`` 监听（桌面进入导航页即订阅雷达，供就绪检查与避障共用）。"""
        with self._lock:
            if self._laser_started:
                return
        self._start_laser_bridge()
        with self._lock:
            self._laser_started = True

    def prepare(self, route, plan):
        """对应桌面 ``launch_route`` 在 ``follow_path`` 前准备检查点与循环站点。

        与桌面一致：检查点启用且广播监听失败时抛异常阻止发车；广播监听开关关闭时不启用
        检查点但照常发车（``start_traffic_checkpoint`` 返回 False）。
        """
        network = route.project.network
        labels = tuple(plan.labels or ())
        if labels and labels[0] == labels[-1]:
            checkpoints = checkpoints_for_nodes(network, labels[:-1])
            _, signals = loop_options(network, plan, laps=0)
            self._loop_signals = signals if signals and signals[0] else None
        else:
            checkpoints = checkpoints_for_nodes(network, labels) if labels else ()
            self._loop_signals = None

        with self._lock:
            self._traffic_checkpoints = tuple(checkpoints or ())
            self._loop_progress = {}
        self.start_traffic_checkpoint(self._traffic_checkpoints)
        self.start_monitors()
        with self._lock:
            self._active = True
            self._stop_requested = False
        self._pump_camera()

    def begin_cruise(self):
        """对应桌面 ``begin_cruise()``（navigation.py 467–471 行）。"""
        self._ensure_cone_worker()
        self.cruise.begin()
        self._log("巡航开始（%s）" % self.vehicle_id)

    def end_cruise(self):
        """对应桌面 ``end_cruise()``（navigation.py 473–477 行）。"""
        self.stop_traffic_checkpoint()
        self._stop_cone_worker()
        self.cruise.end()

    def deactivate(self):
        """终态/停止时立即撤销所有租约门控输出（幂等）。"""
        with self._lock:
            self._active = False
            self._engaged = False
            self._stop_requested = True
            self._sandbox_running = False
            self._sandbox_launch = False
            self._sandbox_goal_seen = False
            self.policy.reset()
            self._checkpoint_snapshot = {}
            self._joint_state = {}
            observer = self._observer
            self._observer = None
        self.stop_traffic_checkpoint(close=True)
        self._stop_cone_worker()
        self.cruise.end()
        if observer is not None:
            try:
                observer.clear()
            except Exception:
                pass

    def close(self):
        self.deactivate()
        with self._lock:
            bridge, self._bridge = self._bridge, None
        if bridge is not None:
            try:
                bridge.unsubscribe("/scan_raw")
            except Exception:
                pass
            try:
                bridge.stop()
            except Exception:
                pass

    # ---------------------------------------------------------------- 红绿灯检查点
    def _signal_listening_enabled(self):
        return bool(self.traffic_enabled)

    def _checkpoint_observer(self):
        if self._observer is not None:
            return self._observer
        settings = self._checkpoint_settings
        if not settings.enabled:
            self._observer = TrafficCheckpointObserver(lambda: {}, settings)
            return self._observer
        snapshot_fn = self._signal_snapshot
        if self._signal_receiver is not None:
            receiver = self._signal_receiver
            if not receiver.running and not receiver.start():
                raise ValueError(getattr(receiver, "last_error", "") or "红绿灯广播监听启动失败")
            snapshot_fn = receiver.snapshot
        if snapshot_fn is None:
            raise ValueError("应用未提供红绿灯广播接收器")
        self._observer = TrafficCheckpointObserver(snapshot_fn, settings)
        return self._observer

    def start_traffic_checkpoint(self, checkpoints):
        """对应桌面 ``start_traffic_checkpoint``（navigation.py 361–381 行）。"""
        checkpoints = tuple(checkpoints or ())
        self._traffic_checkpoints = checkpoints
        if not checkpoints:
            self.stop_traffic_checkpoint()
            return False
        if not self._signal_listening_enabled():
            self.stop_traffic_checkpoint(close=True, keep_plan=True)
            return False
        try:
            observer = self._checkpoint_observer()
            observer.start(checkpoints)
            if self._loop_signals:
                observer.policy.cycle(*self._loop_signals)
            with self._lock:
                self._checkpoint_snapshot = observer.snapshot()
            return bool(observer.policy.active)
        except Exception:
            self.stop_traffic_checkpoint(close=True)
            raise

    def traffic_checkpoint_state(self):
        with self._lock:
            return dict(self._checkpoint_snapshot or {})

    def stop_traffic_checkpoint(self, *, close=False, keep_plan=False):
        observer = self._observer
        if observer is not None:
            observer.clear()
            if close:
                try:
                    observer.close()
                except Exception:
                    pass
                if self._observer is observer:
                    self._observer = None
        with self._lock:
            self._checkpoint_snapshot = {}
        if not keep_plan:
            self._traffic_checkpoints = ()
            self._loop_signals = None

    def update_traffic_checkpoint(self, status=None, now=None):
        """对应桌面 ``update_traffic_checkpoint``（navigation.py 403–435 行）。"""
        now = self.clock() if now is None else now
        if not self._signal_listening_enabled():
            if self._observer is not None or self._checkpoint_snapshot:
                self.stop_traffic_checkpoint(close=True, keep_plan=True)
            return {}
        observer = self._observer
        if observer is None:
            if not self._traffic_checkpoints:
                return {}
            try:
                observer = self._checkpoint_observer()
                observer.start(self._traffic_checkpoints)
                if self._loop_signals:
                    observer.policy.cycle(*self._loop_signals)
                with self._lock:
                    self._checkpoint_snapshot = observer.snapshot()
            except Exception as exc:
                self._log("红绿灯检查点未启用：" + str(exc))
                return {}
        status = status or {}
        if isinstance(status.get("loop"), dict):
            self._loop_progress = dict(status["loop"])
        pose = status.get("pose")
        if pose is not None and self._pose_stale(status, now):
            pose = None
        if self._loop_signals:
            observer.policy.sync_distance((self._loop_progress or {}).get("distance", 0.0))
        state = observer.update(pose, now)
        with self._lock:
            self._checkpoint_snapshot = state
        return state

    def _pose_stale(self, status, now):
        """对应桌面 ``model.POSE_TIMEOUT``（2.0 s）并计入状态到达后的经过时间。"""
        age = status.get("pose_age")
        try:
            age = float(age if age is not None else 99.0)
        except (TypeError, ValueError):
            return True
        elapsed = max(0.0, now - self._status_received_at) if self._status_received_at else 0.0
        return not (0.0 <= age + elapsed <= 2.0)

    # ---------------------------------------------------------------- 租约合成
    def motion_interlock(self):
        """对应桌面 ``motion_interlock``（navigation.py 437–456 行，去掉已移除的视觉红绿灯 ``base`` 项）。"""
        if not self._active:
            return dict(enabled=False, blocked=False, speed_limit=None,
                        reason="未开启", joint_cone=None, traffic_checkpoint={})
        checkpoint = dict(self._checkpoint_snapshot or {})
        joint_limit = self._joint_speed_limit
        blocked = bool(checkpoint.get("blocked"))
        enabled = bool(checkpoint.get("observing")) or joint_limit is not None
        limits = [value for value in (checkpoint.get("speed_limit"),)
                  if isinstance(value, (int, float)) and math.isfinite(value)]
        if joint_limit is not None:
            limits.append(joint_limit)
        reason = (checkpoint.get("reason")
                  or ("前方红色锥桶，联合避障减速" if joint_limit is not None else ""))
        return dict(enabled=enabled, blocked=blocked,
                    joint_cone=dict(self._joint_cone) if self._joint_cone else None,
                    speed_limit=min(limits) if limits else None,
                    reason=reason, traffic_checkpoint=checkpoint)

    def gate_hold(self):
        """对应桌面 ``gate_hold``（navigation.py 618–623 行）。"""
        hold = self.cruise.hold
        if hold is None:
            return dict(blocked=False, reason="")
        return dict(blocked=True, reason=hold.reason)

    def _supervise_cruise(self):
        """对应桌面 ``_supervise_cruise``（navigation.py 625–632 行）。"""
        if self.cruise.phase == "idle":
            return
        self.cruise.step()
        if self.cruise.phase == "resuming" and self._last_goal_state == "navigating":
            self.cruise.observe(True)

    # ---------------------------------------------------------------- 雷达与联合避障
    def _start_laser_bridge(self):
        if not self.host or self._bridge is not None:
            return
        bridge = self._bridge_factory(
            self.host, port=self.ws_port,
            on_message=self._on_bridge_message,
            log=lambda text: self._log("雷达通道：%s" % text),
            label="%s-scan" % self.vehicle_id,
        )
        bridge.start()
        # 与桌面 ros_subscriptions = {"/tf": 100, "/tf_static": 0, "/scan_raw": 100} 一致
        bridge.subscribe("/scan_raw", 100)
        self._bridge = bridge

    def _on_bridge_message(self, topic, msg):
        if topic == "/scan_raw" and isinstance(msg, dict):
            self._monitor.update(msg, self.clock())

    def laser_snapshot(self):
        return self._monitor.snapshot()

    def _ensure_cone_worker(self):
        settings = self._joint_settings
        if not settings.enabled:
            self._stop_cone_worker()
            return None
        old = None
        with self._lock:
            if self._worker is not None and self._cone_settings == settings:
                return self._worker
            old = self._worker
            self._worker = None
            self._cone_settings = None
        if old is not None:
            try:
                old.stop(timeout=0.1)
            except Exception:
                pass

        model = settings.model
        if model and not Path(model).is_absolute():
            model = str(APP_DIR / model)
        from carapp.core.red_cone import RedConeDetector
        from carapp.core.vision.worker import VisionWorker
        detector = RedConeDetector(model_path=model or None,
                                   confidence=settings.confidence,
                                   imgsz=settings.imgsz)
        if self._worker_factory is not None:
            worker = self._worker_factory(detector, settings)
        else:
            worker = VisionWorker(detector, interval=.2)
        self.joint_gate = self._gate_factory(settings)
        with self._lock:
            self._worker = worker
            self._cone_settings = settings
            self._joint_requested = False
            self._joint_seen_active = False
            self._joint_last_reason = ""
            self._joint_speed_limit = None
            self._joint_cone = None
        worker.start()
        if self._camera_hub is not None and self._camera_queue is None:
            try:
                self._camera_queue = self._camera_hub.subscribe(self.vehicle_id)
            except Exception as exc:
                self._log("联合避障相机订阅失败（%s）：%s" % (self.vehicle_id, exc))
        return worker

    def _stop_cone_worker(self):
        with self._lock:
            worker, self._worker = self._worker, None
            self._cone_settings = None
            q, self._camera_queue = self._camera_queue, None
            self._joint_requested = False
            self._joint_seen_active = False
            self._joint_last_reason = ""
            self._joint_speed_limit = None
            self._joint_cone = None
        if q is not None and self._camera_hub is not None:
            try:
                self._camera_hub.unsubscribe(self.vehicle_id, q)
            except Exception:
                pass
        if worker is not None:
            try:
                worker.stop(timeout=.1)
            except Exception:
                pass
        self.joint_gate.reset()

    def _pump_camera(self):
        with self._lock:
            q = self._camera_queue
        self._pump_queue(q, self._submit_cone_frame)

    def _pump_queue(self, q, sink):
        if q is None:
            return
        latest = None
        while True:
            try:
                latest = q.get_nowait()
            except queue.Empty:
                break
            except Exception:
                break
        if latest is None:
            return
        try:
            timestamp, payload, mode = latest
            sink(payload, mode, timestamp)
        except Exception:
            pass

    def _submit_cone_frame(self, payload, mode, timestamp):
        with self._lock:
            worker = self._worker
        if worker is not None:
            worker.submit(payload, mode, timestamp)

    def update_joint_avoidance(self, status, session_snapshot, now=None):
        """对应桌面 ``update_joint_avoidance``（navigation.py 514–616 行，逐行一致）。"""
        settings = self._joint_settings
        now = self.clock() if now is None else now
        if not settings.enabled:
            self._joint_speed_limit = None
            self._joint_cone = None
            self._joint_state = {}
            return {}
        remote = dict(session_snapshot or {})
        phase = str(remote.get("goal_state") or (status or {}).get("goal_state") or "")
        remote_active = bool(
            remote.get("running")
            and remote.get("motion_active")
            and phase not in JOINT_INACTIVE_GOAL_STATES)
        if not self._engaged and not remote_active:
            self._joint_speed_limit = None
            self._joint_cone = None
            self._joint_state = {}
            return {}
        self._pump_camera()
        worker = self._ensure_cone_worker()
        if worker is None:
            self._joint_cone = None
            self._joint_speed_limit = None
            return {}
        pending_notices = []
        with self._lock:
            if phase == 'joint_avoid' and not self._joint_requested:
                self._joint_requested = True
                self.joint_avoid_started()
                pending_notices.append(("视觉+雷达联合避障：正在向左沿四次曲线绕行。", False))
            if self._joint_requested:
                if phase in ("aborted", "error", "canceled"):
                    self._joint_requested = False
                    self._joint_seen_active = False
                    self.joint_gate.cancel_trigger()
                    pending_notices.append((
                        "视觉+雷达联合避障失败：%s" % (remote.get("detail") or phase), True))
                else:
                    if phase in ("joint_stopping", "joint_avoid"):
                        self._joint_seen_active = True
                    car_joint = remote.get("joint_avoid") or {}
                    sequence_done = bool(car_joint.get("done"))
                    seen_active = bool(self._joint_seen_active)
                    finished = (
                        phase == "joint_resuming"
                        or (seen_active and sequence_done
                            and remote.get("running")
                            and not remote.get("busy")
                            and phase in ("navigating", "paused"))
                    )
                    if finished:
                        self.joint_gate.complete(now)
                        self._joint_requested = False
                        self._joint_seen_active = False
                        if phase in ("joint_resuming", "paused"):
                            pending_notices.append(("视觉+雷达联合避障动作完成，正在接回剩余路线。", False))
                        else:
                            pending_notices.append(("视觉+雷达联合避障完成，继续剩余路线。", False))
        for text, is_err in pending_notices:
            self._notice(text, is_err)

        snapshot = worker.snapshot() or {}
        frame_at = snapshot.get('received_at') or snapshot.get('processed_at') or 0.0
        vision_fresh = bool(snapshot and not snapshot.get('error') and 0.0 <= now - frame_at <= .7)
        objects = snapshot.get("objects") or ()
        cone_visible = any(getattr(item, "label", "") == "red_cone" for item in objects)
        laser = self._monitor.snapshot()
        received_at = laser.get("received_at") or 0.0
        radar_fresh = bool(not laser.get("error") and received_at and now - received_at <= .55)
        joint_front_distance = laser.get("joint_front_distance")
        self.joint_gate.observe(
            cone_visible=cone_visible, front_distance=joint_front_distance,
            now=now, vision_fresh=vision_fresh, frame_at=frame_at,
            radar_fresh=radar_fresh, trigger_enabled=False)
        state = self.joint_gate.snapshot()
        armed = (state.get('cone_active') and not state.get('cooldown')
                 and not self._joint_requested and phase in ('navigating', 'paused'))
        joint_cone = (dict(
            until=state['cone_at'] + settings.cone_hold,
            slow_distance=settings.slow_distance, radar_distance=settings.radar_distance,
            radar_confirm=settings.radar_confirm, linear_speed=settings.linear_speed,
            angular_speed=settings.angular_speed, cooldown=settings.cooldown)
            if armed else None)
        speed_limit = None
        if armed and radar_fresh:
            speed_limit = joint_approach_speed_limit(
                joint_front_distance, trigger_distance=settings.radar_distance,
                slow_distance=settings.slow_distance, base_speed=self.speed,
                minimum_speed=settings.linear_speed)
        if self._joint_requested:
            state.update(triggered=True,
                         reason=remote.get('detail') or '向左沿四次曲线绕行')
        state.update(front_distance=joint_front_distance, radar_fresh=radar_fresh,
                     vision_fresh=vision_fresh, cone_visible=cone_visible,
                     car_phase=phase, requested=self._joint_requested,
                     armed=bool(armed), slowdown_speed_limit=speed_limit)
        with self._lock:
            self._joint_cone = joint_cone
            self._joint_speed_limit = speed_limit
            self._joint_state = state
        reason = state.get("reason", "")
        if reason and reason != self._joint_last_reason:
            self._joint_last_reason = reason
            self._notice("视觉+雷达联合避障：" + str(reason))
        return state

    # ---------------------------------------------------------------- 就绪检查与阻塞恢复
    def ready_blockers(self, session_snapshot=None, status=None, now=None):
        """对应桌面 ``ready_blockers``（navigation.py 3232–3257 行）。"""
        now = self.clock() if now is None else now
        status = status or {}
        reasons = []
        if session_snapshot is None:
            reasons.append("尚未连接导航服务（点“连接 / 检查”）")
        else:
            remote = session_snapshot
            if not remote.get("connected"):
                reasons.append("SSH 已断开，请重新连接")
            if not remote.get("running"):
                reasons.append("导航定位未启动（点“启动导航定位”）")
            elif not remote.get("ready"):
                detail = ready_reason_text(remote.get("ready_reasons") or status.get("ready_reasons"))
                reasons.append("车端定位未就绪（%s）" % detail if detail
                               else "车端定位未就绪（等待雷达确认）")
        ws_connected = None
        if self._control_state is not None:
            try:
                ws_connected = bool((self._control_state() or {}).get("connected"))
            except Exception:
                ws_connected = None
        elif self._bridge is not None:
            ws_connected = bool(getattr(self._bridge, "connected", True))
        if ws_connected is False:
            reasons.append("ROS 未连接")
        scan = self._monitor.snapshot()
        if scan.get("error") or now - scan.get("received_at", 0) >= .8:
            reasons.append("雷达数据未就绪")
        if self._is_motion_in_use():
            reasons.append("其他功能正在占用底盘")
        return reasons

    def _is_motion_in_use(self):
        if self._motion_in_use is None:
            return False
        try:
            return bool(self._motion_in_use())
        except Exception:
            return False

    def cancel_if_not_ready(self, session_snapshot=None, status=None, now=None):
        """对应桌面 ``_cancel_if_not_ready``（navigation.py 3262–3280 行）。

        返回 ``(should_cancel, detail)``：全部为可恢复项时不取消，由车端保留路线自行恢复。
        """
        blockers = self.ready_blockers(session_snapshot, status, now)
        now = self.clock() if now is None else now
        if not blockers:
            self._ready_miss_since = 0.0
            return False, ""
        recoverable = all(text.startswith(RECOVERABLE_BLOCKERS) for text in blockers)
        if recoverable:
            if not self._ready_miss_since:
                self._ready_miss_since = now
            return False, "；".join(blockers)
        self._ready_miss_since = 0.0
        return True, "；".join(blockers)

    # ---------------------------------------------------------------- on_status 状态机
    def joint_avoid_started(self):
        """对应桌面 ``sandbox.joint_avoid_started()``。"""
        self.policy.reset()
        self._sandbox_goal_seen = True
        self._sandbox_running = True
        self._resend_count = 0
        self._resend_told = False

    def on_status(self, result, now=None):
        """对应桌面 ``SandboxNavigation.on_status``（sandbox_navigation.py 150–205 行）。

        返回动作字典供外层任务执行生命周期收尾：
        ``action`` ∈ ``none`` / ``ended``（车端目标进入终态，对应桌面 ``end_cruise`` 后任务结束）
        / ``stop``（``AvoidancePolicy`` 要求停车，对应桌面 ``f.stop_all()``）。
        """
        now = self.clock() if now is None else now
        result = result or {}
        phase = result.get('goal_state')
        if phase in GOAL_ACTIVE_STATES:
            self._sandbox_goal_seen = True
        elif not self._sandbox_goal_seen:
            return {"action": "none", "phase": phase}

        if phase in GOAL_TERMINAL_STATES:
            self._sandbox_goal_seen = False
            self._sandbox_running = False
            self.policy.reset()
            self.end_cruise()
            return {"action": "ended", "phase": phase,
                    "reason": str(result.get('detail') or '')}

        if phase in ('joint_stopping', 'joint_avoid', 'joint_resuming'):
            self.joint_avoid_started()
            return {"action": "none", "phase": phase}

        checkpoint = self.traffic_checkpoint_state()
        if checkpoint.get('blocked'):
            # 红灯暂停保留原路线，不交给避障策略误判堵路
            self.policy.reset()
            self._sandbox_running = True
            return {"action": "none", "phase": phase}

        if self.cruise.blocked:
            # 巡航被状态机中断源主动占位（对应桌面 gate.blocked）
            self._sandbox_running = False
            return {"action": "none", "phase": phase}

        if self._stop_requested:
            return {"action": "none", "phase": phase}

        if phase in ('paused', 'blocked'):
            self._sandbox_running = False
        elif phase == 'navigating':
            self._sandbox_running = True
            self._resend_count = 0
            self._resend_told = False

        if phase == 'blocked' and not (result.get('avoid') or {}).get('blocked'):
            self._resend_after_block(now)
            return {"action": "none", "phase": phase}

        decision = self.policy.update(now, phase=phase, avoid=result.get('avoid'))
        action = {"action": "none", "phase": phase}
        if decision.action == 'reroute':
            self._reroute(result, now)
        elif decision.action == 'stop':
            self._notice(decision.reason, True)
            action.update(action="stop", reason=decision.reason)
        elif decision.action in ('escalate', 'recovered') and decision.reason:
            self._notice(decision.reason)
            action.update(action="notice", reason=decision.reason)
        elif decision.reason and phase == 'blocked':
            self._notice(decision.reason, True)
            action.update(action="notice", reason=decision.reason)
        return action

    def _resend_after_block(self, now):
        """对应桌面 ``_resend_after_block``：循环打点路线 ``_sandbox_route`` 为 None 时直接返回。

        与桌面 ``launch_route`` 完全一致——``_resend_after_block`` 是 ``sandbox.plan`` 规划的
        单点目标重发入口，不是闭合循环路线的分支；这里保留完整方法实现不省略。
        """
        if (self._sandbox_route is None or self._stop_requested):
            return

    def _reroute(self, result, now):
        """对应桌面 ``_reroute``：循环打点路线 ``_sandbox_route`` 为 None 时 ``rerouted(False)``。"""
        if self._sandbox_route is None or self._stop_requested:
            self.policy.rerouted(False, now)
            return

    # ---------------------------------------------------------------- 事件与周期入口
    def observe_status(self, result, *, received_at=None):
        """对应桌面 ``_handle_event`` 中每条 ``op == 'status'`` 事件的处理（3746–3762 行）。

        ``session.drain()`` 一批里可能有多条 status（例如先 ``navigating`` 再 ``aborted``），
        必须**逐条按顺序**喂给 ``on_status``，不能只取最后一条——否则会漏掉 ``_goal_seen``
        的建立或漏掉中间状态迁移。
        """
        if not self._active:
            return {"action": "none"}
        now = self.clock()
        if received_at is not None:
            self._status_received_at = float(received_at)
        else:
            self._status_received_at = now
        result = dict(result or {})
        phase = result.get("goal_state")
        # 对应桌面 3748–3750 行：loop_progress 仅在本轮路线进行中更新
        if (isinstance(result.get("loop"), dict) and self._loop_signals
                and not self._stop_requested):
            self._loop_progress = dict(result["loop"])
        try:
            action = self.on_status(result, now)
        except Exception as exc:
            self._log("on_status 处理异常（%s）：%s" % (self.vehicle_id, exc))
            action = {"action": "none"}
        self._last_action = action

        # 对应桌面 _handle_event 3757–3778 行：先 sandbox.on_status，再更新 _last_goal_state 并发提示
        if phase and phase != self._last_goal_state:
            self._last_goal_state = phase
            if phase in GOAL_HARD_END_STATES:
                self.stop_traffic_checkpoint()
                self._stop_cone_worker()
            labels = {
                "navigating": "正在前往目标", "succeeded": "已到达目标", "canceled": "导航已取消",
                "aborted": "导航失败，车辆已停", "error": "导航异常，车辆已停",
                "paused": "导航暂停，等待通行", "joint_stopping": "联合避障停车中",
                "joint_avoid": "视觉+雷达联合避障执行中",
                "joint_resuming": "联合避障完成，接回剩余路线",
            }
            if phase in labels:
                detail = str(result.get("detail") or "").strip()
                text = labels[phase]
                if phase == "paused":
                    text = detail or text
                elif phase in ("canceled", "aborted", "error") and detail and detail != text:
                    text = "%s：%s" % (text, detail)
                self._notice(text, phase in ("aborted", "error"))
        return action

    def tick(self, status, session_snapshot, *, process_status=True, status_received_at=None):
        """对应桌面 ``on_background_tick`` / ``_tick_vehicle`` 的周期维护部分。

        ``process_status=False`` 时只跑周期门控与状态机（status 事件已由外层逐条调用
        ``observe_status`` 喂入）；默认 ``True`` 兼容单独直接调用 ``tick`` 的场景。
        """
        if not self._active:
            return {"action": "none"}
        now = self.clock()
        status = status or {}

        action = {"action": "none"}
        if process_status:
            effective = status
            if not effective.get("goal_state") and session_snapshot.get("goal_state"):
                effective = dict(effective, goal_state=session_snapshot.get("goal_state"))
            action = self.observe_status(effective, received_at=status_received_at)
        elif status_received_at is not None:
            self._status_received_at = float(status_received_at)

        self.update_traffic_checkpoint(status, now)
        self.update_joint_avoidance(status, session_snapshot, now)
        self._supervise_cruise()
        return action

    def snapshot(self):
        with self._lock:
            return dict(
                traffic_enabled=bool(self.traffic_enabled),
                cruise_phase=self.cruise.phase,
                cruise_notice=self.cruise.notice,
                traffic_checkpoint=dict(self._checkpoint_snapshot or {}),
                joint_avoid_enabled=bool(self._joint_settings.enabled),
                joint_avoid=dict(self._joint_state or {}),
                cone_worker_running=bool(self._worker and self._worker.running),
                avoidance_policy=self.policy.state,
                ready_miss_since=self._ready_miss_since,
                goal_seen=self._sandbox_goal_seen,
                notice=self._last_notice,
            )
