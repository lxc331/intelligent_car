"""Import a saved map, localize, preview a path and explicitly navigate to a goal."""
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, simpledialog, ttk

from carapp.config import APP_DIR, DEFAULTS, avoid_settings, joint_avoid_settings, save_preferences
from carapp.core.autonomous_planner import (PLANNER_KEYS, PLANNER_LABELS,
                                            plan_network_candidates, route_from_nodes)
from carapp.core.credentials import local_password
from carapp.core.cruise_state import CruiseStateMachine
from carapp.core.drawn_route import (clean_stroke, fit_stroke,
                                     stroke_length, validate_stroke)
from carapp.core.drive_speed import (MAX_DRIVE_SPEED, MIN_DRIVE_SPEED,
                                     drive_presets, navigation_speed)
from carapp.core.laser_scan import LaserMonitor
from carapp.core.loop_route import LoopRoute, MAX_LAPS
from carapp.core.route_closure import closure_path, loop_signals, preview_closure
from carapp.core.joint_avoidance import (VisualRadarGate,
                                         joint_approach_speed_limit)
from carapp.core.map_data import MapModel
from carapp.core.navigation_path import checked_path, interpolate
from carapp.core.network_editor import NetworkEditor
from carapp.core.navigation_map import load_navigation_map, valid_target
from carapp.core.navigation_record import NavigationRecord
from carapp.core.navigation_remote import NavigationRemote
from carapp.core.navigation_session import NavigationSession
from carapp.core.road_network import find_road_network, load_road_network
from carapp.core.road_smoothing import check_centerline, fixed_junctions, smooth_road_path
from carapp.core.route_chain import RouteChain, dotted_path_on_network
from carapp.core.route_turns import turn_profile
from carapp.core.traffic_checkpoint import (TrafficCheckpointObserver,
                                            TrafficCheckpointSettings,
                                            checkpoints_for_nodes)
from carapp.core.motion_target import capture_target
from carapp.core.vehicle_tasks import VehicleTask
from carapp.features.base import Feature
from carapp.features.sandbox_navigation import SandboxNavigation
from carapp.ui import theme
from carapp.ui.loop_bar import LoopBar, confirm_closure
from carapp.ui.mapping_camera import MappingCamera
from carapp.ui.videoscreen import VehicleVideo
from carapp.ui.navigation_map import NavigationMapPanel
from carapp.ui.network_toolbar import NetworkToolbar
from carapp.ui.speedpicker import SpeedPicker

ROAD_SNAP = .5   # metres: click-to-node tolerance when picking road nodes
JOINT_INACTIVE_GOAL_STATES = frozenset((
    "idle", "succeeded", "canceled", "cancelled", "aborted",
    "failed", "rejected", "stopped", "error", "blocked",
))

# 一台车一套导航工作台：这些字段全部属于某个 NavigationTask，页面通过代理
# 访问「当前正在操作的那台车」的副本。清单之外的属性仍挂在页面上（UI 控件、
# 速度/用户名等输入框）。
_NAV_FIELDS = frozenset((
    "model", "monitor", "session", "_retired_sessions", "bundle", "goal", "engaged",
    "_motion_target", "_was_connected", "_loads", "_load_generation", "_loading",
    "_navigate_after_plan", "_planned_goal", "network", "network_path", "start_pose",
    "start_node", "goal_node", "route", "_record", "_last_frame", "_last_goal_state",
    "_reported_paths", "_stop_requested", "_map_label_text", "_status_text",
    "_status_error", "sandbox", "editor", "_edit_selected", "_edit_edge_mode",
    "_edit_edge_first", "_identity",
    "drawn_line", "fitted_path", "snapped_path", "snapped_nodes", "_initial_from_route",
    "dot_chain", "route_kind", "route_labels", "route_checkpoints", "_loaded_stroke",
    "_traffic_checkpoint", "_traffic_checkpoint_snapshot", "_traffic_checkpoints",
    "start_traffic_checkpoint",
    "stop_traffic_checkpoint", "update_traffic_checkpoint",
    "cone_worker", "_cone_settings", "joint_gate", "_joint_requested",
    "_joint_seen_active", "_joint_last_reason", "_joint_speed_limit", "_joint_cone", "update_joint_avoidance",
    "motion_interlock",
    "_auto",
    "auto_start", "auto_goal", "auto_start_node", "auto_goal_node",
    "auto_candidates", "auto_routes", "auto_lengths", "auto_failures",
    "auto_selected", "_auto_plan_pending", "_auto_plan_token", "_auto_plan_queue",
    # 沿路线巡航的中断状态机（红绿灯、避障、会车共用「暂停—执行—继续」）。
    "cruise", "begin_cruise", "end_cruise", "gate_hold", "_supervise_cruise",
    "_ready_miss_since", "_launched_at",
))

# 三种路线规划方式：拖拽手绘、逐点打点、两次点选的自主规划。
# 打点法只接受离路网节点这么近的点击；超出就说明没点在节点上。
DOT_NODE_RADIUS = .35
STYLE_LABELS = {"stroke": "手绘路线", "dots": "打点路线", "auto": "自主规划路线"}
STYLE_KEYS = dict((label, key) for key, label in STYLE_LABELS.items())
SIGNAL_NAMES = {"red": "红灯", "yellow": "黄灯", "green": "绿灯"}
SIGNAL_COLORS = {"red": theme.ERR, "yellow": theme.WARN, "green": theme.OK}


def _wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


# 车端 ready_reasons 的短名 → 现场能读懂的说明。lifecycle:<name> 单独处理。
READY_REASON_LABELS = {
    "launch": "Nav2 进程未运行",
    "localized": "AMCL 未定位",
    "scan": "雷达无数据",
    "odom": "里程计无数据",
    "planner": "规划器未就绪",
    "navigator": "导航器未就绪",
}


def ready_reason_text(names):
    """把车端的 ready_reasons 列表拼成中文，用于「车端定位未就绪」的括号。"""
    texts = []
    for name in tuple(names or ()):
        name = str(name)
        if name.startswith("lifecycle:"):
            texts.append("节点 %s 未激活" % name.split(":", 1)[1])
        else:
            texts.append(READY_REASON_LABELS.get(name, name))
    return "、".join(texts)
class _PanelProxy:
    """任务对地图面板的绘制请求；只有正在显示这台车时才真正落笔。"""

    def __init__(self, task):
        self._task = task

    def __getattr__(self, name):
        def paint(*args, **kwargs):
            return self._task.feature.paint(self._task, name, *args, **kwargs)
        return paint


class NavigationTask(VehicleTask):
    """一台车的一套导航实例：地图、定位会话、路网、目标、录像、沙盘工程。

    两台车的实例平行存活：各自的 Nav2/AMCL、各自的地图与目标、各自的录像。
    切车只是让页面把另一套状态贴到界面上，不会断开、也不会互相覆盖。
    """

    def __init__(self, feature, vehicle_id):
        self.feature = feature
        self.vehicle_id = vehicle_id
        self.model = MapModel()
        self.monitor = LaserMonitor()
        self.session = None
        self.cruise_speed = None
        self._retired_sessions = []
        self.bundle = None
        self.goal = None
        self.engaged = False
        self._identity = self._identity_of(feature, vehicle_id)
        self._motion_target = ""
        self._was_connected = False
        self._loads = queue.Queue()
        self._load_generation = 0
        self._loading = False
        self._navigate_after_plan = None
        self._planned_goal = None
        self.network = None
        self.network_path = None
        self.start_pose = None
        self.start_node = self.goal_node = None
        self.route = ()
        # 视图恢复：切回这台车时把地图上这些覆盖层重新贴回去。
        self.plan_points = []
        self.initial_pose = None
        self.localized = False
        self.localization_detail = "请启动导航定位，并标定实际位置与朝向"
        self._record = None
        self._last_frame = None
        self._last_goal_state = ""
        self._reported_paths = set()
        self._stop_requested = False
        self._map_label_text = "未导入地图"
        self._status_text = "导入地图后在地图上绘制一条路线，首尾自动作为起点与目标，即可开始导航。"
        self._status_error = False
        self.sandbox = SandboxNavigation(self)
        self.editor = None
        self._edit_selected = None
        self._edit_edge_mode = False
        self._edit_edge_first = None
        # 路线：原始点列、可下发线；贴路网吸附已移除，三层字段保留兼容。
        self.drawn_line = ()
        self.fitted_path = ()
        self.snapped_path = ()
        self.snapped_nodes = ()
        self._initial_from_route = False
        # 打点法：每台车一条单链表，第一个点是起始点，之后逐段相接。
        self.dot_chain = RouteChain()
        # 手绘存档与新手绘保持相同显示方式，但存档按已规划路线复查。
        self.route_kind = "stroke"
        self._loaded_stroke = False
        self.route_labels = ()
        self.route_checkpoints = ()
        self.loop_mode = "once"
        self.loop_count = "3"
        self.loop_length = None
        self.loop_progress = {}
        self.loop_signals = None
        self._traffic_checkpoint = None
        self._traffic_checkpoint_snapshot = {}
        self._traffic_checkpoints = ()
        self.cone_worker = None
        self._cone_settings = None
        self.joint_gate = VisualRadarGate(joint_avoid_settings(self.config()))
        self._joint_cone = None
        self._joint_requested = False
        self._joint_seen_active = False
        self._joint_last_reason = ""
        self._joint_speed_limit = None
        # 自主规划：两次点击产生三条候选线，后台线程只回传不可变结果。
        self.auto_start = None
        self.auto_goal = None
        self.auto_start_node = None
        self.auto_goal_node = None
        self.auto_candidates = {}
        self.auto_routes = {}
        self.auto_lengths = {}
        self.auto_failures = {}
        self.auto_selected = None
        self._auto_plan_pending = False
        self._auto_plan_token = 0
        self._auto_plan_queue = queue.Queue()
        # 「启用导航」的自动链路按车存放：两台车可以同时各自在启动途中。
        self._auto = dict(stage="idle", vehicle_id=vehicle_id, since=0.)
        # 沿路线巡航的中断状态机：红绿灯、避障、会车借它「暂停—执行—继续」。
        self.cruise = CruiseStateMachine()
        # 就绪去抖：连续未就绪的起点，以及本次发车时间（发车后有一段宽限）。
        self._ready_miss_since = 0.
        self._launched_at = 0.

    @staticmethod
    def _identity_of(feature, vehicle_id):
        """构造期自己算身份：这时任务还没进注册表，不能回调页面代理。"""
        ctx = feature.ctx
        getter = getattr(ctx, "config_for", None)
        cfg = getter(vehicle_id) if callable(getter) else ctx.cfg
        car = cfg.get("car") or {}
        return car.get("profile_id"), car.get("host"), car.get("transport")

    # ---- VehicleTask 协议 ----
    def active(self):
        remote = self.session.snapshot() if self.session else {}
        return bool(self._navigate_after_plan is not None
                    or self.sandbox.motion_active
                    or remote.get("motion_active")
                    or any(session.snapshot().get("motion_active")
                           for session in self._retired_sessions))

    @property
    def motion_active(self):
        return self.active()

    def stop(self):
        self.feature._run(self, self.feature._stop_vehicle)

    def stop_all(self):
        """沙盘用它停本车；页面上的「停止全部」走 Feature.stop_all。"""
        self.stop()

    def close(self):
        self.feature._run(self, self.feature._close_vehicle)
        self.sandbox.close()

    def tick(self, st):
        self.feature._run(self, self.feature._tick_vehicle, st)

    # ---- 页面/沙盘需要的按车接口 ----
    @property
    def ctx(self):
        return self.feature.ctx

    @property
    def closed(self):
        return self.feature.closed

    @property
    def page_active(self):
        return bool(self.feature.active and self.feature.shows(self))

    @property
    def map_panel(self):
        return _PanelProxy(self)

    def config(self):
        getter = getattr(self.ctx, "config_for", None)
        return getter(self.vehicle_id) if callable(getter) else self.ctx.cfg

    def task_config(self):
        return self.config()

    def task_state(self):
        getter = getattr(self.ctx, "state_for", None)
        return getter(self.vehicle_id) if callable(getter) else self.ctx.state

    def task_camera(self):
        getter = getattr(self.ctx, "camera_for", None)
        if callable(getter):
            return getter(self.vehicle_id)
        return getattr(self.ctx.app, "camera", None)

    def car_config(self):
        return self.config().get("car") or {}

    def motion_in_use_here(self, exclude=None):
        query = getattr(self.ctx, "motion_in_use", None)
        if not callable(query):
            return False
        try:
            return query(exclude=exclude or self.feature, vehicle_id=self.vehicle_id)
        except TypeError:
            return query(exclude=exclude or self.feature)

    # ---- 实时数据：在会话接收线程里执行，只碰数据容器 ----
    def accept_scan(self, msg, received_at):
        if not self.feature.closed:
            self.monitor.update(msg, received_at)

    def accept_tf(self, msg, received_at):
        if self.engaged:
            self.model.accept_tf(msg, received_at)

    def accept_tf_static(self, msg, received_at):
        if self.engaged:
            self.model.accept_tf(msg, received_at, static=True)

    def reset_realtime_ros(self):
        self.monitor.reset()

    def accept_frame(self, timestamp, payload, mode):
        self._last_frame = timestamp, payload, mode
        worker = self.cone_worker
        if worker is not None:
            worker.submit(payload, mode, timestamp)

    # ---- 沿路线巡航：红绿灯/避障等中断源借状态机「暂停—执行—继续」 ----
    def _checkpoint_observer(self):
        if self._traffic_checkpoint is not None:
            return self._traffic_checkpoint
        traffic = self.config().get("traffic_light") or {}
        settings = TrafficCheckpointSettings.from_config(
            self.config().get("navigation") or {}, traffic)
        if not settings.enabled:
            self._traffic_checkpoint = TrafficCheckpointObserver(lambda: {}, settings)
            return self._traffic_checkpoint
        getter = getattr(self.ctx, "signal_receiver", None)
        if not callable(getter):
            raise ValueError("应用未提供红绿灯广播接收器")
        receiver = getter()
        if not receiver.running and not receiver.start():
            raise ValueError(receiver.last_error or "红绿灯广播监听启动失败")
        self._traffic_checkpoint = TrafficCheckpointObserver(receiver.snapshot, settings)
        return self._traffic_checkpoint

    def _signal_listening_enabled(self):
        getter = getattr(self.ctx, "signal_listening_enabled", None)
        return bool(getter()) if callable(getter) else True

    def start_traffic_checkpoint(self, checkpoints):
        """Arm the ordered route checkpoints before submitting follow_path."""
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
            if getattr(self, "loop_signals", None):
                observer.policy.cycle(*self.loop_signals)
            self._traffic_checkpoint_snapshot = observer.snapshot()
            return bool(observer.policy.active)
        except Exception:
            # A missing detector/model must fail before follow_path is sent.
            self.stop_traffic_checkpoint(close=True)
            raise

    def traffic_checkpoint_state(self):
        """Public snapshot used by the sandbox supervisor to avoid rerouting."""
        return dict(self._traffic_checkpoint_snapshot or {})

    def stop_traffic_checkpoint(self, *, close=False, keep_plan=False):
        observer = self._traffic_checkpoint
        if observer is not None:
            observer.clear()
            if close:
                observer.close()
                self._traffic_checkpoint = None
        self._traffic_checkpoint_snapshot = {}
        state = self.task_state()
        update = getattr(state, "update", None)
        if callable(update):
            update(traffic_checkpoint={})
        if not keep_plan:
            self._traffic_checkpoints = ()
            self.loop_signals = None

    def update_traffic_checkpoint(self):
        """Advance the route checkpoint state without touching the camera gimbal."""
        if not self._signal_listening_enabled():
            if self._traffic_checkpoint is not None or self._traffic_checkpoint_snapshot:
                self.stop_traffic_checkpoint(close=True, keep_plan=True)
            return {}
        observer = self._traffic_checkpoint
        if observer is None:
            if not self._traffic_checkpoints:
                return {}
            try:
                observer = self._checkpoint_observer()
                observer.start(self._traffic_checkpoints)
                if getattr(self, "loop_signals", None):
                    observer.policy.cycle(*self.loop_signals)
                self._traffic_checkpoint_snapshot = observer.snapshot()
            except Exception as exc:
                self.ctx.log("红绿灯检查点未启用：" + str(exc))
                return {}
        snapshot = self.model.snapshot()
        pose = snapshot.get("pose")
        if pose is not None and snapshot.get("pose_stale"):
            pose = None
        if getattr(self, "loop_signals", None):
            observer.policy.sync_distance(self.loop_progress.get("distance", 0.))
        state = observer.update(pose, time.monotonic())
        self._traffic_checkpoint_snapshot = state
        # Always publish the current snapshot. When the final checkpoint
        # passes, TrafficCheckpointPolicy returns an empty state with no
        # reason; skipping that update left the previous "observing/passed"
        # text stuck in CarState and on the navigation status label.
        self.task_state().update(traffic_checkpoint=state)
        return state

    def motion_interlock(self):
        """Combine traffic, route checkpoints and joint-avoidance slow-down."""
        getter = getattr(self.ctx, "motion_interlock", None)
        base = getter() if callable(getter) else {}
        checkpoint = self._traffic_checkpoint_snapshot or {}
        joint_limit = getattr(self, "_joint_speed_limit", None)
        blocked = bool(base.get("blocked")) or bool(checkpoint.get("blocked"))
        enabled = (bool(base.get("enabled")) or bool(checkpoint.get("observing"))
                   or joint_limit is not None)
        limits = [value for value in (base.get("speed_limit"), checkpoint.get("speed_limit"))
                  if isinstance(value, (int, float)) and math.isfinite(value)]
        if joint_limit is not None:
            limits.append(joint_limit)
        reason = (checkpoint.get("reason") if checkpoint.get("blocked")
                  else base.get("reason") if base.get("blocked")
                  else checkpoint.get("reason") or base.get("reason")
                  or ("前方红色锥桶，联合避障减速" if joint_limit is not None else ""))
        return dict(enabled=enabled, blocked=blocked, joint_cone=getattr(self, '_joint_cone', None),
                    speed_limit=min(limits) if limits else None,
                    reason=reason, traffic_checkpoint=dict(checkpoint))

    def _cruise_log(self, text):
        """巡航态的生命周期日志；日志出口不可用时静默跳过。"""
        log = getattr(self.ctx, "log", None)
        if callable(log):
            try:
                log(text)
            except Exception:
                pass

    def begin_cruise(self):
        """路线已下发：进入巡航态。"""
        self._ensure_cone_worker()
        self.cruise.begin()
        self._cruise_log("巡航开始")

    def end_cruise(self):
        """巡航结束（到达/取消/停止）：撤销红绿灯检查点并结束状态机。"""
        self.stop_traffic_checkpoint()
        self._stop_cone_worker()
        self.cruise.end()

    def _ensure_cone_worker(self):
        settings = joint_avoid_settings(self.config())
        if not settings.enabled:
            self._stop_cone_worker()
            return None
        if self.cone_worker is not None and self._cone_settings != settings:
            self._stop_cone_worker()
        if self.cone_worker is None:
            from carapp.core.red_cone import RedConeDetector
            from carapp.core.vision.worker import VisionWorker
            model = settings.model
            if model and not os.path.isabs(model):
                model = os.path.join(APP_DIR, model)
            self.cone_worker = VisionWorker(
                RedConeDetector(model_path=model or None,
                                confidence=settings.confidence,
                                imgsz=settings.imgsz),
                interval=.2)
            self._cone_settings = settings
            self.joint_gate = VisualRadarGate(settings)
        self.cone_worker.start()
        return self.cone_worker

    def _stop_cone_worker(self):
        worker, self.cone_worker = self.cone_worker, None
        self._cone_settings = None
        if worker is not None:
            worker.stop(timeout=.1)
        self._joint_requested = False
        self._joint_seen_active = False
        self._joint_last_reason = ""
        self._joint_speed_limit = None
        self._joint_cone = None
        self.joint_gate.reset()

    def update_joint_avoidance(self):
        """App-side cone gate plus car-side joint motion orchestration."""
        settings = joint_avoid_settings(self.config())
        if not settings.enabled or self.session is None:
            self._joint_speed_limit = None
            self._joint_cone = None
            return {}
        remote = self.session.snapshot()
        phase = str(remote.get("goal_state") or "")
        remote_active = bool(
            remote.get("running")
            and remote.get("motion_active")
            and phase not in JOINT_INACTIVE_GOAL_STATES)
        if not self.engaged and not remote_active:
            self._joint_speed_limit = None
            self._joint_cone = None
            return {}
        worker = self._ensure_cone_worker()
        if worker is None:
            self._joint_cone = None
            self._joint_speed_limit = None
            return {}
        now = time.monotonic()
        if phase == 'joint_avoid' and not self._joint_requested:
            self._joint_requested = True
            self.sandbox.joint_avoid_started()
            self._notice('视觉+雷达联合避障：正在向左沿四次曲线绕行。')
        if self._joint_requested:
            if phase in ("aborted", "error", "canceled"):
                self._joint_requested = False
                self._joint_seen_active = False
                self.joint_gate.cancel_trigger()
                self._notice("视觉+雷达联合避障失败：%s" %
                             (remote.get("detail") or phase), True)
            else:
                if phase in ("joint_stopping", "joint_avoid"):
                    self._joint_seen_active = True
                car_joint = remote.get("joint_avoid") or {}
                sequence_done = bool(car_joint.get("done"))
                # A stale navigation snapshot is not a completion acknowledgement.
                seen_active = bool(getattr(self, "_joint_seen_active", False))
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
                        self._notice("视觉+雷达联合避障动作完成，正在接回剩余路线。")
                    else:
                        self._notice("视觉+雷达联合避障完成，继续剩余路线。")
        snapshot = worker.snapshot()
        frame_at = (snapshot or {}).get('received_at') or (snapshot or {}).get('processed_at') or 0.
        vision_fresh = bool(snapshot and not snapshot.get('error') and 0. <= now - frame_at <= .7)
        objects = (snapshot or {}).get("objects") or ()
        cone_visible = any(getattr(item, "label", "") == "red_cone"
                           for item in objects)
        laser = self.monitor.snapshot()
        received_at = laser.get("received_at") or 0.
        radar_fresh = bool(not laser.get("error") and received_at
                           and now - received_at <= .55)
        joint_front_distance = laser.get("joint_front_distance")
        # Desktop confirmation is carried on the existing heartbeat. Only the
        # owner may latch the trigger, against its current, distinct laser scans.
        self.joint_gate.observe(
            cone_visible=cone_visible, front_distance=joint_front_distance,
            now=now, vision_fresh=vision_fresh, frame_at=frame_at,
            radar_fresh=radar_fresh, trigger_enabled=False)
        state = self.joint_gate.snapshot()
        armed = (state.get('cone_active') and not state.get('cooldown')
                 and not self._joint_requested and phase in ('navigating', 'paused'))
        self._joint_cone = (dict(
            until=state['cone_at'] + settings.cone_hold,
            slow_distance=settings.slow_distance, radar_distance=settings.radar_distance,
            radar_confirm=settings.radar_confirm, linear_speed=settings.linear_speed,
            angular_speed=settings.angular_speed, cooldown=settings.cooldown)
            if armed else None)
        self._joint_speed_limit = None
        if armed and radar_fresh:
            # The per-vehicle connection config predates live speed changes.
            base_speed = getattr(self, 'cruise_speed', None)
            if base_speed is None:
                base_speed = (self.config().get('navigation') or {}).get('speed', .1)
            self._joint_speed_limit = joint_approach_speed_limit(
                joint_front_distance, trigger_distance=settings.radar_distance,
                slow_distance=settings.slow_distance, base_speed=base_speed,
                minimum_speed=settings.linear_speed)
        if self._joint_requested:
            state.update(triggered=True, reason=remote.get('detail') or '向左沿四次曲线绕行')
        state.update(front_distance=joint_front_distance, radar_fresh=radar_fresh,
                     vision_fresh=vision_fresh, car_phase=phase, requested=self._joint_requested,
                     slowdown_speed_limit=self._joint_speed_limit)
        self.task_state().update(joint_avoid=state)
        reason = state.get("reason", "")
        if reason and reason != self._joint_last_reason:
            self._joint_last_reason = reason
            self._cruise_log("视觉+雷达联合避障：" + reason)
        return state

    def gate_hold(self):
        """给车端租约看的占位视图：红绿灯等中断期间让导航停在原地。"""
        hold = self.cruise.hold
        if hold is None:
            return dict(blocked=False, reason="")
        return dict(blocked=True, reason=hold.reason)

    def _supervise_cruise(self):
        """巡航心跳：推进中断状态机，解除后在控制数据就绪时自动恢复。"""
        if self.cruise.phase == "idle":
            return
        self.cruise.step()
        if self.cruise.phase == "resuming" and self._last_goal_state == "navigating":
            # 车端已从当前位姿接上剩余路径继续跑，状态机也回到 running。
            self.cruise.observe(True)

    # ---- 沙盘工程要的页面方法（都按本车上下文执行） ----
    def _notice(self, text, error=False):
        self.feature._run(self, self.feature._notice, text, error)

    def _ready(self):
        return self.feature._run(self, self.feature._ready)

    def _route_goal_pose(self, ids):
        return self.feature._run(self, self.feature._route_goal_pose, ids)

    def _install_map(self, bundle, model):
        return self.feature._run(self, self.feature._install_map, bundle, model)

    def _install_network(self, network, path=None):
        return self.feature._run(self, self.feature._install_network, network, path)

    def _update_edit_bar(self):
        return self.feature._run(self, self.feature._update_edit_bar)

    def finish(self):
        return self.feature._run(self, self.feature.finish)


class NavigationFeature(Feature):
    key = "navigation"
    title = "沙盘导航 + 实时展示"
    stop_on_focus_loss = False
    # 一个连接一套导航实例：切车只是换界面显示，另一台车的导航照常跑。
    keep_task_on_vehicle_change = True

    def __init__(self, ctx):
        super().__init__(ctx)
        self.active = self.closed = False
        # 一车一套导航实例；页面逻辑通过代理访问「正在操作的那台车」。
        self._nav = self.tasks("navigation", lambda vid: NavigationTask(self, vid))
        self._selected_route_files = {}
        self._shown = None          # 地图面板当前贴着哪台车
        self._operating = None      # _run() 期间正在被操作的车
        self._frame_hooks = {}      # vehicle_id -> 按车帧回调
        self._signal_start_error = ""
        self._signal_signature = None
        self._signal_retry_at = 0.

    # ---------- 按车代理 ----------
    def _task(self, vehicle_id=None):
        """当前正在操作/显示的车任务；_run() 期间临时切到被操作那台。"""
        if vehicle_id is None:
            operating = self.__dict__.get("_operating")
            if operating is not None:
                return operating
            vehicle_id = self.ctx.active_vehicle_id
        registry = self.__dict__.get("_nav")
        if registry is None:
            raise AttributeError("navigation registry 未初始化")
        return registry.get(vehicle_id)

    def _run(self, task, callback, *args, **kwargs):
        """在「这台车」的上下文里执行页面逻辑（只在界面线程使用）。"""
        previous = self.__dict__.get("_operating")
        self.__dict__["_operating"] = task
        try:
            return callback(*args, **kwargs)
        finally:
            self.__dict__["_operating"] = previous

    def shows(self, task):
        """地图面板此刻显示的是不是这台车。"""
        return task is self.__dict__.get("_shown")

    def paint(self, task, name, *args, **kwargs):
        """刷新地图面板：只画正在显示那台车，别的车只更新自己的状态。"""
        panel = self.__dict__.get("map_panel")
        if name == "set_plan":
            task.plan_points = list(args[0] or ()) if args else []
        elif name == "set_initial":
            task.initial_pose = args[0] if args else None
        elif name == "set_localization":
            task.localized = bool(args[0]) if args else False
            task.localization_detail = args[1] if len(args) > 1 else ""
        if panel is None or not self.shows(task):
            return None
        return getattr(panel, name)(*args, **kwargs)

    def _paint(self, name, *args, **kwargs):
        """页面逻辑里的绘制请求：落到当前操作那台车。"""
        return self.paint(self._task(), name, *args, **kwargs)

    def __getattr__(self, name):
        if name in _NAV_FIELDS:
            return getattr(self._task(), name)
        raise AttributeError(name)

    def __setattr__(self, name, value):
        if name in _NAV_FIELDS:
            setattr(self._task(), name, value)
            return
        object.__setattr__(self, name, value)

    @property
    def task_vehicle_id(self):
        """这个页面当前操作的那台车；后台 tick 期间是被 tick 的那台。"""
        return self._task().vehicle_id

    def task_config(self):
        getter = getattr(self.ctx, "config_for", None)
        return getter(self.task_vehicle_id) if callable(getter) else self.ctx.cfg

    def task_state(self):
        getter = getattr(self.ctx, "state_for", None)
        return getter(self.task_vehicle_id) if callable(getter) else self.ctx.state

    def task_camera(self):
        getter = getattr(self.ctx, "camera_for", None)
        if callable(getter):
            return getter(self.task_vehicle_id)
        return getattr(self.ctx.app, "camera", None)

    def motion_in_use_here(self, exclude=None):
        return self.motion_in_use_for(self.task_vehicle_id or None, exclude=exclude)

    def _busy(self):
        """当前操作那台车是否正在导航（不是「有没有任何一台车在导航」）。"""
        return self._task().motion_active

    @property
    def motion_vehicle_id(self):
        """导航启动时锁定的车，供按车互斥与后台画面租约使用。"""
        return self._motion_target or None

    def _bind_task(self, task):
        """切车只换视图：把这台车的地图/路网/目标/定位状态贴回面板。"""
        if self.__dict__.get("_shown") is not task and self.__dict__.get("_speed_ready"):
            self._speed_ready = False
            try:
                if self._speed_job:
                    self.ctx.root.after_cancel(self._speed_job)
                    self._speed_job = None
                if "startup_speed" in task._auto:
                    self.speed.set(task._auto["startup_speed"])
                else:
                    self.speed_picker.set_value(
                        task.cruise_speed or self.ctx.cfg.get("navigation", {}).get("speed", .06))
            finally:
                self._speed_ready = True
        self.__dict__["_shown"] = task
        if "loop_bar" in self.__dict__:
            self.loop_bar.show(task)
        panel = self.__dict__.get("map_panel")
        if panel is None:
            return
        panel.set_model(task.model)
        panel.set_network(task.network)
        panel.set_goal(task.goal)
        panel.set_route(task.route)
        panel.set_plan(list(task.plan_points or ()))
        panel.set_drawn_line(() if task.route_kind in ("dots", "auto")
                             else task.drawn_line)
        panel.set_fitted(() if task.route_kind == "auto" else task.fitted_path)
        panel.set_auto_candidates(task.auto_candidates, task.auto_selected)
        panel.set_snapped(task.snapped_path)
        dots = task.dot_chain.labelled_points()
        if not dots and task.route_kind == "dots":
            dots = tuple(
                (point[0], point[1],
                 task.route_labels[index] if index < len(task.route_labels) else None)
                for index, point in enumerate(task.drawn_line))
        panel.set_dots(dots, final=not task.dot_chain and task.route_kind == "dots")
        panel.set_start(task.start_pose,
                        task.start_node.id if task.start_node is not None else None)
        panel.set_initial(task.initial_pose)
        panel.set_selection(None)
        panel.set_localization(task.localized, task.localization_detail)
        choice = self.__dict__.get("auto_choice")
        if choice is not None:
            choice.set(task.auto_selected or "")
        route_file_var = self.__dict__.get("route_file_var")
        if route_file_var is not None:
            route_file_var.set(self._selected_route_display(task.vehicle_id))
        for key in PLANNER_KEYS:
            name = "auto_" + key
            button = self.__dict__.get(name)
            if button is not None:
                button.config(state="normal" if task.auto_candidates.get(key) else "disabled")
        if hasattr(self, "mode"):
            panel.set_mode(self.mode.get())
        if task.editor is not None:
            # 未保存的手工改动不跨车保留，避免把一台车的路网存到另一台的工程。
            task.editor = None
            task._edit_selected = None
        self._update_edit_bar()
        self._update_style_ui()

    def _car_identity(self):
        """当前操作那台车的身份；地址/接入方式变了就重建它自己的会话。"""
        car = self.car_config()
        return car.get("profile_id"), car.get("host"), car.get("transport")

    def build(self, parent):
        self.parent = parent
        startup = self._startup_config()
        panel = tk.Frame(parent, bg=theme.PANEL, padx=8, pady=4)
        panel.pack(fill="x", padx=6, pady=4)
        self.main_panel = panel
        # 主界面只留运行控件：配置 / 连接 / 工程工具全部收进「修改配置」弹框。
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        self.btn_config = self._button(row, "修改配置", self._open_config_dialog, theme.ACCENT)
        self.btn_enable = self._button(row, "启用导航", self._restart_auto_start, theme.OK)
        self.map_label = tk.Label(row, text="未导入地图", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                  anchor="w", font=theme.FONT_SMALL)
        self.map_label.pack(side="left", fill="x", expand=True, padx=6)
        self.sandbox_label = tk.Label(row, text=self.sandbox.text, bg=theme.PANEL,
                                      fg=theme.TEXT_DIM, font=theme.FONT_SMALL, anchor="w")
        self.sandbox_label.pack(side="left", fill="x", expand=True, padx=6)
        self.peer = tk.Label(row, text="当前车：%s" % self.car_config()["host"],
                             bg=theme.PANEL, fg=theme.ACCENT, font=theme.FONT_SMALL)
        self.peer.pack(side="left", padx=4)
        self.mode = tk.StringVar(value="draw")
        # 路线规划方式下拉：手绘（拖拽） / 打点（单链表逐段连接）。
        saved_style = (self.ctx.cfg.get("navigation") or {}).get("route_style", "stroke")
        self.route_style = tk.StringVar(
            value=STYLE_LABELS.get(saved_style, STYLE_LABELS["stroke"]))
        # 运动相关控件单独一行：绘制按钮再多，也不会把「开始导航」挤出窗口。
        actions = tk.Frame(panel, bg=theme.PANEL)
        actions.pack(fill="x", pady=(2, 0))
        self.speed_picker = SpeedPicker(actions, label="速度（m/s）",
                                        low=MIN_DRIVE_SPEED, high=MAX_DRIVE_SPEED,
                                        value=float(self.ctx.cfg.get("navigation", {}).get("speed", .06)),
                                        presets=drive_presets((.03, .06, .10, .15)))
        self.speed_picker.pack(side="left", padx=(0, 6))
        self.speed = self.speed_picker.var
        self.btn_navigate = self._button(actions, "▶ 开始导航", self.launch_route, theme.OK)
        self._button(actions, "■ 停止导航", self.stop_all, theme.ERR)
        # 路线存档：手绘和加载存档走同一条校验链路，见 _apply_stroke。
        self.btn_save_route = self._button(actions, "保存路线", self.save_route)
        self.btn_load_route = self._button(actions, "加载路线…", self._choose_route)
        route_file_row = tk.Frame(panel, bg=theme.PANEL)
        route_file_row.pack(fill="x", pady=(2, 0))
        # 路网工具与路线选择同排，给速度档和开始/停止按钮留出宽度。
        self.btn_net_edit = self._button(route_file_row, "人工路网编辑", self.toggle_network_edit)
        self._button(route_file_row, "路网标注器…", self.open_road_editor)
        tk.Label(route_file_row, text="已规划路线：", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(6, 2))
        self.route_file_var = tk.StringVar(value="未选择")
        tk.Label(route_file_row, textvariable=self.route_file_var, bg=theme.PANEL, width=1,
                 fg=theme.TEXT, anchor="w", font=theme.FONT_SMALL).pack(
                     side="left", fill="x", expand=True, padx=(0, 6))
        self.btn_select_route = self._button(
            route_file_row, "选择已规划路线…", self.select_planned_route)
        self.btn_apply_route = self._button(
            route_file_row, "应用路线", self.apply_selected_route, theme.ACCENT)
        self.loop_bar = LoopBar(panel, self.close_route)
        self.loop_bar.pack(fill="x", pady=(2, 0))
        style_row = tk.Frame(panel, bg=theme.PANEL)
        style_row.pack(fill="x", pady=(2, 0))
        tk.Label(style_row, text="路线规划方式：", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(6, 2))
        self.style_menu = tk.OptionMenu(style_row, self.route_style,
                                        *STYLE_LABELS.values(), command=self._on_style_changed)
        self.style_menu.config(bg=theme.PANEL_2, fg=theme.TEXT, highlightthickness=0,
                               font=theme.FONT_SMALL, anchor="w", width=10)
        self.style_menu.pack(side="left")
        self.dots_bar = tk.Frame(style_row, bg=theme.PANEL)
        self._button(self.dots_bar, "完成打点", self.finish_dots, theme.OK)
        self._button(self.dots_bar, "撤销上一点", self.undo_dot)
        self._button(self.dots_bar, "清空路线", self.clear_route_via_config)
        self.dot_label = tk.Label(style_row, text="", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                  font=theme.FONT_SMALL)
        self.dot_label.pack(side="left", padx=8)
        self.auto_bar = tk.Frame(style_row, bg=theme.PANEL)
        self.auto_choice = tk.StringVar(value="")
        for index, key in enumerate(PLANNER_KEYS):
            button = tk.Radiobutton(
                self.auto_bar, text=PLANNER_LABELS[key], variable=self.auto_choice,
                value=key, command=self._on_auto_choice, bg=theme.PANEL,
                fg=theme.TEXT, selectcolor=theme.PANEL_2, activebackground=theme.PANEL,
                activeforeground=theme.TEXT, highlightthickness=0,
                font=theme.FONT_SMALL)
            button.pack(side="left", padx=(2 if index == 0 else 0, 0))
            self.__dict__["auto_" + key] = button
        self._button(self.auto_bar, "重新选择", self.reset_auto_plan)
        self.auto_label = tk.Label(self.auto_bar, text="", bg=theme.PANEL,
                                   fg=theme.TEXT_DIM, font=theme.FONT_SMALL)
        self.auto_label.pack(side="left", padx=8)
        self.status = tk.Label(panel, text=self._status_text, anchor="w", justify="left",
                               bg=theme.PANEL, fg=theme.ACCENT, font=theme.FONT_SMALL)
        self.status.pack(fill="x", pady=(3, 0))
        self.ready_label = tk.Label(panel, text="", anchor="w", justify="left",
                                    bg=theme.PANEL, fg=theme.WARN, font=theme.FONT_SMALL)
        self.ready_label.pack(fill="x")
        # 状态栏是单槽，错误会被随后的 cancel/status 提示冲掉；这里单独留一条，
        # 点击可清除，重新绘制/成功发车也会清。
        self._last_error = ""
        self.error_label = tk.Label(panel, text="", anchor="w", justify="left",
                                    bg=theme.PANEL, fg=theme.ERR, font=theme.FONT_SMALL,
                                    wraplength=1100, cursor="hand2")
        self.error_label.pack(fill="x")
        self.error_label.bind("<Button-1>", lambda _event: self._clear_error())
        # 配置初值在 build 时就填好；弹框常驻（隐藏而非销毁），输入框内容不丢。
        self.username = tk.StringVar(value=startup.get("username") or "pi")
        self.password = tk.StringVar(value=local_password())
        self.project_path = tk.StringVar(value=startup.get("project_path") or "")
        self.map_path = tk.StringVar(value=startup.get("map_path") or "")
        self.auto_start_enabled = tk.BooleanVar(value=bool(startup.get("enabled", False)))
        self._pending_after_stop = None
        # 连续的状态轮询超时计数；单次超时只提示，不判定定位失效。
        self._status_failures = 0
        self._speed_ready = False
        self._speed_job = None
        self.speed.trace_add("write", self._on_speed_changed)
        self._speed_ready = True
        self._build_config_dialog()
        # 人工路网的编辑工具条：进「人工路网编辑」时出现在地图上方（与最初版本一致）。
        self.edit_bar = NetworkToolbar(
            parent, save=self.save_edit_network, undo_edge=self.undo_edit_edge,
            remove_edge=self.begin_delete_edit_edge, delete_node=self.delete_edit_node,
            clear_selection=self.clear_edit_selection, traffic_light=self.toggle_edit_traffic_light,
            pickup=self.toggle_edit_pickup_point, dropoff=self.toggle_edit_dropoff_point)
        self.edit_label = self.edit_bar.summary
        self.edit_curve = self.edit_bar.curve_mode
        self.edit_curve_menu = self.edit_bar.curve_menu
        split = ttk.Panedwindow(parent, orient="horizontal")
        split.pack(fill="both", expand=True, padx=6, pady=(0, 4))
        self._map_split = split
        self.map_panel = NavigationMapPanel(split, self.model, on_pose=self.select_pose,
                                            on_draw=self.on_draw, can_draw=self._can_draw,
                                            on_point=self.on_point,
                                            on_auto_point=self.on_auto_point)
        self.map_panel.enable_node_drag(self._move_editor, self._node_moved, self._notice)
        self._paint("set_localization", False, "请启动导航定位，并标定实际位置与朝向")
        self.cam = VehicleVideo(split, self.ctx, panel_factory=MappingCamera)
        self.signal_panel = tk.Frame(split, bg=theme.PANEL, padx=10, pady=8, width=190)
        self.signal_title = tk.Label(
            self.signal_panel, text="当前红绿灯状态", bg=theme.PANEL, fg=theme.TEXT,
            font=theme.FONT_BOLD, anchor="w")
        self.signal_title.pack(fill="x")
        # 按车各一行：多车并行时两台的检查点状态要能同时看到，不再只显示当前车。
        self.signal_rows = {}
        for vid, name in self._signal_vehicles():
            row = tk.Label(self.signal_panel, text="", bg=theme.PANEL,
                           fg=theme.TEXT_DIM, font=theme.FONT_BOLD, anchor="w",
                           justify="left", wraplength=170)
            self.signal_rows[vid] = (name, row)
        # 接收实况：是否收到、最后一包多久前、对端与包数。
        # 排查「等待信号」时要能分清「信号没来」和「收到了但检查点条件没满足」。
        self.signal_broadcast = tk.Label(
            self.signal_panel, text="", bg=theme.PANEL, fg=theme.TEXT_DIM,
            font=theme.FONT_SMALL, anchor="w", justify="left", wraplength=170)
        self.signal_broadcast.pack(fill="x", pady=(10, 0))
        split.add(self.map_panel, weight=1)
        split.add(self.cam, weight=1)
        split.add(self.signal_panel, weight=0)
        # 建好面板就贴上当前这台车的地图与覆盖层。
        self._bind_task(self._task())
        self._apply_style(save=False)   # 按配置决定地图初始模式与按钮显隐

    # -- 启动配置与「修改配置」弹框 -----------------------------------------
    @staticmethod
    def _startup_defaults():
        return dict((DEFAULTS.get("navigation") or {}).get("startup") or {})

    def _startup_config(self):
        merged = self._startup_defaults()
        merged.update((self.ctx.cfg.get("navigation") or {}).get("startup") or {})
        return merged

    @staticmethod
    def _resolve_path(value):
        value = (value or "").strip()
        if not value:
            return ""
        path = Path(value)
        return str(path if path.is_absolute() else Path(APP_DIR) / path)

    @staticmethod
    def _startup_path(value):
        """Keep bundled maps portable without relocating a user's external files."""
        value = value.strip()
        path = Path(value)
        if path.is_absolute() and path.is_relative_to(Path(APP_DIR) / "savedMap") and ".." not in path.parts:
            return path.relative_to(APP_DIR).as_posix()
        return value

    # 载入顺序固定：地图是底图，也是「配准 / 新建工程」的实测定位图来源；
    # 工程在它之上带路网与工程底图。两项都配置时按这个顺序依次执行。
    LOAD_LABELS = {"map": "地图 YAML", "project": "沙盘工程"}

    def _config_hint(self, text, error=False):
        """弹框内的即时反馈；弹框挡住主界面状态栏，不能只写 _notice。"""
        label = self.__dict__.get("config_notice")
        if label is not None and label.winfo_exists():
            label.config(text=str(text), fg=theme.ERR if error else theme.OK)

    def _save_startup_config(self, silent=False):
        cfg = self.ctx.cfg
        nav = cfg.setdefault("navigation", {})
        project = self._startup_path(self.project_path.get())
        map_file = self._startup_path(self.map_path.get())
        # 两项都保留、都生效：先地图（底图 + 配准的实测定位图来源），后工程
        # （路网 + 工程底图）。保存不再清空、也不再拒绝——那只会让用户为了
        # 切一次地图丢掉另一项配置。
        nav["startup"] = dict(enabled=bool(self.auto_start_enabled.get()),
                              project_path=project,
                              map_path=map_file,
                              username=self.username.get().strip() or "pi")
        save_preferences(cfg, ("navigation",))
        steps = [self.LOAD_LABELS[name]
                 for name, path in (("map", map_file), ("project", project)) if path]
        message = ("已保存：将依次载入 %s。" % " → ".join(steps)) if steps else "已保存：未指定地图或工程。"
        self._config_hint(message)
        # 保存即生效：直接把队列送进自动链路，不再需要额外的「载入」步骤。
        self._restart_auto_start("配置变更")
        if not silent and not self._busy():
            self._notice("启动配置已保存并立即生效。" + message)
        return nav["startup"]

    def _build_config_dialog(self):
        root = self.ctx.root
        dialog = tk.Toplevel(root, bg=theme.PANEL)
        dialog.title("沙盘导航 · 修改配置")
        dialog.transient(root)
        dialog.withdraw()
        dialog.protocol("WM_DELETE_WINDOW", self._close_config_dialog)
        self.config_dialog = dialog
        body = tk.Frame(dialog, bg=theme.PANEL, padx=10, pady=8)
        body.pack(fill="both", expand=True)

        def section(title):
            box = tk.LabelFrame(body, text=title, bg=theme.PANEL, fg=theme.ACCENT,
                                font=theme.FONT_SMALL, padx=6, pady=4)
            box.pack(fill="x", pady=4)
            return box

        def path_row(box, label, variable, title, filetypes):
            line = tk.Frame(box, bg=theme.PANEL)
            line.pack(fill="x", pady=2)
            tk.Label(line, text=label, width=10, anchor="w", bg=theme.PANEL,
                     fg=theme.TEXT_DIM, font=theme.FONT_SMALL).pack(side="left")
            tk.Entry(line, textvariable=variable, width=42, bg=theme.PANEL_2, fg=theme.TEXT,
                     insertbackground=theme.TEXT, relief="flat").pack(side="left", padx=3)

            def browse():
                chosen = filedialog.askopenfilename(parent=dialog, title=title,
                    initialdir=str(Path(APP_DIR) / "savedMap"), filetypes=filetypes)
                if chosen:
                    variable.set(chosen)
                    self._config_hint("已选择%s；保存后会按「地图 → 工程」的顺序载入。" % label)

            self._button(line, "浏览…", browse)

        cfg_box = section("启动配置（保存后立即生效）")
        path_row(cfg_box, "地图 YAML", self.map_path, "选择已保存的地图 YAML",
                 [("ROS 地图", "*.yaml *.yml")])
        path_row(cfg_box, "沙盘工程", self.project_path, "选择沙盘工程 sandbox.json",
                 [("沙盘工程", "sandbox.json")])
        tk.Label(cfg_box, text="两项可以同时配置，按「先地图、后工程」依次载入：地图是底图，也是"
                              "「配准 / 新建工程」的实测定位图；工程在它之上带路网与工程底图。"
                              "只配一项就只用那一项；工程载入失败时地图仍然保留。",
                 anchor="w", justify="left", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL, wraplength=560).pack(fill="x", pady=(2, 0))
        line = tk.Frame(cfg_box, bg=theme.PANEL)
        line.pack(fill="x", pady=2)
        tk.Label(line, text="SSH 用户", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left")
        tk.Entry(line, textvariable=self.username, width=10, bg=theme.PANEL_2, fg=theme.TEXT,
                 insertbackground=theme.TEXT, relief="flat").pack(side="left", padx=3)
        tk.Label(line, text="密码", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(8, 0))
        tk.Entry(line, textvariable=self.password, width=16, show="●", bg=theme.PANEL_2,
                 fg=theme.TEXT, insertbackground=theme.TEXT, relief="flat").pack(side="left", padx=3)
        line = tk.Frame(cfg_box, bg=theme.PANEL)
        line.pack(fill="x", pady=4)
        self.btn_save_config = self._button(line, "保存配置",
                                            lambda: self._save_startup_config(), theme.OK)
        # 弹框会挡住主界面状态栏，保存结果必须在这儿也说一次。
        self.config_notice = tk.Label(line, text="", anchor="w", justify="left",
                                      bg=theme.PANEL, fg=theme.TEXT_DIM,
                                      font=theme.FONT_SMALL, wraplength=420)
        self.config_notice.pack(side="left", padx=8)
        conn = section("连接 / 服务")
        line = tk.Frame(conn, bg=theme.PANEL)
        line.pack(fill="x", pady=2)
        self.btn_connect = self._button(line, "连接 / 检查", self.connect)
        self._button(line, "断开", self.disconnect)
        self.btn_start = self._button(line, "启动导航定位", self.start, theme.OK)
        self._button(line, "结束导航服务", self.finish)
        tools = section("工程工具")
        line = tk.Frame(tools, bg=theme.PANEL)
        line.pack(fill="x", pady=2)
        # 换地图 / 换工程前先自动结束车端服务，避免被 can_change() 直接拦下。
        self.btn_import = self._button(line, "导入地图（YAML）",
                                       lambda: self._ensure_service_stopped(self.import_map),
                                       theme.ACCENT)
        self._button(line, "导入沙盘工程", lambda: self._ensure_service_stopped(
            lambda: self._task().sandbox.import_project()))
        self._button(line, "配准 / 新建工程", lambda: self._ensure_service_stopped(
            lambda: self._task().sandbox.open_registration()))
        self._button(line, "导入路网（YAML）", self.import_road_network)

    def _open_config_dialog(self):
        dialog = self.__dict__.get("config_dialog")
        if dialog is None or not dialog.winfo_exists():
            self._build_config_dialog()
            dialog = self.config_dialog
        dialog.deiconify()
        dialog.lift()
        # 两项都填时把真正会执行的顺序说清楚：地图先、工程后。
        project = self.project_path.get().strip()
        map_file = self.map_path.get().strip()
        if project and map_file:
            self._config_hint("两项都已配置：保存后先载入地图 YAML，再载入沙盘工程（工程最后生效）。")

    def _close_config_dialog(self):
        dialog = self.__dict__.get("config_dialog")
        if dialog is not None and dialog.winfo_exists():
            dialog.withdraw()

    def _enter_temporary_mode(self, mode, hint):
        """左键默认绘制；标定/路网编辑时临时切回点选，并让开地图视野。"""
        self.mode.set(mode)
        self._mode_changed()
        self._close_config_dialog()
        self._notice(hint)

    def _exit_temporary_mode(self, notice=True):
        self.mode.set(self._default_map_mode())
        self._mode_changed()
        if notice:
            self._notice("已返回路线规划模式。")

    def _ensure_service_stopped(self, callback):
        """换地图/工程前先结束车端服务，等 running=False 再执行原操作。"""
        remote = self.session.snapshot() if self.session else {}
        if not remote.get("running") and not remote.get("busy"):
            return callback()
        self.finish()
        self._pending_after_stop = callback
        self._notice("正在结束导航服务，结束后继续刚才的操作…")

    def _pump_pending_after_stop(self):
        # 后台 tick 可能对未经 build() 的骨架实例调用，属性一律走 __dict__。
        callback = self.__dict__.get("_pending_after_stop")
        if callback is None:
            return
        remote = self.session.snapshot() if self.session else {}
        if remote.get("running") or remote.get("busy"):
            return
        self.__dict__["_pending_after_stop"] = None
        try:
            callback()
        except Exception as exc:
            self._notice("服务结束后操作失败：%s" % exc, True)

    def _on_speed_changed(self, *_args):
        """停止调整 1.2 s 后应用；服务运行中优先实时更新。"""
        if not self.__dict__.get("_speed_ready"):
            return
        if "startup_speed" in self._auto:
            self._auto["startup_speed"] = self.speed.get()
        root = getattr(self.ctx, "root", None)
        if root is None:
            return
        try:
            job = self.__dict__.get("_speed_job")
            if job:
                root.after_cancel(job)
            self.__dict__["_speed_job"] = root.after(1200, self._apply_speed_change, self._task())
        except tk.TclError:
            pass

    def _apply_speed_change(self, owner=None):
        if owner is not None and owner is not self._task():
            return
        self.__dict__["_speed_job"] = None
        try:
            value = navigation_speed(self.speed.get())
        except (TypeError, ValueError):
            return
        # 服务没跑时速度会在下一次 start() 自然生效，不必主动拉起服务。
        remote = self.session.snapshot() if self.session else {}
        if not remote.get("running"):
            return
        self._set_live_speed(value)

    def _speed_is_visible(self):
        return self.shows(self._task()) and self.task_vehicle_id == self.ctx.active_vehicle_id

    def _save_speed(self, value):
        if self._speed_is_visible():
            self.ctx.cfg.setdefault("navigation", {})["speed"] = value
            save_preferences(self.ctx.cfg, ("navigation",))

    def _set_live_speed(self, value):
        adapter = getattr(self.session, "remote", None)
        setter = getattr(adapter, "set_speed", None)
        if callable(setter):
            try:
                setter(value)
                self._task().cruise_speed = value
            except Exception as exc:
                self._notice("巡航速度更新失败，导航保持运行：%s" % exc, True)
                return
            self._save_speed(value)
            self._notice("巡航速度已调整为 %.2f m/s，无需重启导航。" % value)
            return
        if self._speed_is_visible():
            self._restart_auto_start("速度变更")
        else:
            self._notice("当前导航服务不支持后台调速，请切回该车重新启用导航。", True)

    def _finish_startup_speed(self, auto):
        # 上传地图期间用户可能已经改档，此时原调速回调可能早于服务就绪。
        if "startup_speed" not in auto:
            return
        try:
            value = navigation_speed(auto.pop("startup_speed"))
        except (TypeError, ValueError):
            self._notice("调速值无效，导航仍使用启动时的速度。", True)
            return
        if value != self._task().cruise_speed:
            if self._speed_is_visible() and self._speed_job:
                self.ctx.root.after_cancel(self._speed_job)
                self._speed_job = None
            self._set_live_speed(value)

    # -- 首次打开导航页的自动链路 -------------------------------------------
    # 弱网下「建连 + 检查 Nav2/定位/传感器 + 启动」经常要一分钟以上：
    # TCP 12 s + SSH 认证 20 s + preflight 25 s + start 55 s。原来 30 s 会在
    # 车端只是慢一点时直接判超时，用户只能反复点「启用导航」。
    AUTO_TIMEOUT = 120.
    # 状态轮询超时不再等同于定位失效（见 _handle_event）。
    STATUS_RETRY_LIMIT = 3
    # 车端会先零速暂停并保留剩余路线，因此这些恢复项不能由 PC 端反向取消。
    # ROS/SSH 断线、底盘被占等硬故障仍然立即取消。
    RECOVERABLE_BLOCKERS = ("车端定位未就绪", "雷达数据未就绪")

    def _reset_for_fresh_start(self):
        """清掉上一次导航/绘制留下的一切状态，等同首次打开本页。"""
        self._clear_route()
        self._clear_error()
        # 上一次导航的录像在这里收尾：不关掉的话，下一次 start() 会复用它，
        # 把新一次导航写进旧目录。
        self._finish_record()
        # 丢弃未消费的异步结果与延迟操作，避免重启后旧线/旧工程又回来。
        self._load_generation += 1
        self._loading = False
        while True:
            try:
                self._loads.get_nowait()
            except queue.Empty:
                break
        self.__dict__["_pending_after_stop"] = None
        job = self.__dict__.get("_speed_job")
        if job:
            try:
                self.ctx.root.after_cancel(job)
            except (tk.TclError, AttributeError):
                pass
            self.__dict__["_speed_job"] = None
        # 人工路网编辑态与临时点选模式一并退出。
        self.editor = None
        self._edit_selected = None
        if hasattr(self, "mode") and self.mode.get() != self._default_map_mode():
            self.mode.set(self._default_map_mode())
            self._mode_changed()
        # 会话级缓存与定位显示复位；不保留上次的定位种子。
        self.engaged = False
        self._stop_requested = False
        self._motion_target = ""
        self._was_connected = False
        self._navigate_after_plan = None
        self._planned_goal = None
        self._last_goal_state = ""
        self._status_failures = 0
        self._last_frame = None
        self._reported_paths.clear()
        self._reset_pose()          # 同时清掉 model 里的 pose / trajectory
        self.monitor.reset()
        # 沙盘绕行/路线记录与独立配准窗口；工程本身在 load 阶段重新载入。
        sandbox = self.sandbox
        sandbox.route = None
        sandbox._blocked.clear()
        sandbox.policy.reset()
        dialog = getattr(sandbox, "dialog", None)
        if dialog is not None:
            try:
                if dialog.winfo_exists():
                    dialog.destroy()
            except (tk.TclError, AttributeError):
                pass
            sandbox.dialog = None

    def _restart_auto_start(self, reason="启动流程"):
        """「启用导航」：无论服务是否已启用，先回到首次打开页面的干净状态。

        服务已启用时额外执行停止导航与结束导航服务；随后统一走
        加载配置 → 启用导航（状态机 load → wait_load → wait_connect → start）。
        """
        remote = self.session.snapshot() if self.session else {}
        running = bool(remote.get("running") or remote.get("busy"))
        if running:
            # 车正在导航也不拒绝：重启流程自己负责先停运动。
            self._stop_vehicle()
        self._reset_for_fresh_start()
        if running:
            self.finish()
        self._auto = dict(stage="stopping" if running else "load",
                          vehicle_id=self.task_vehicle_id,
                          startup_speed=self.speed.get(),
                          since=time.monotonic())
        self._notice("已重新执行%s：%s" % (
            reason,
            "停止导航 → 清空全部状态 → 结束服务 → 重载配置 → 启动" if running
            else "清空全部状态 → 载入配置并启动"))

    def _auto_start_step(self):
        """推进每台车各自的自动链路。

        链路状态必须按车存放：给 2 号车点「启用导航」时若把 1 号车还在
        排队的 load/connect/start 覆盖掉，1 号车就会停在「导航定位未启动」，
        而且没有任何提示。
        """
        registry = self.__dict__.get("_nav")
        if registry is None:
            return
        for _vid, task in registry.items():
            auto = task.__dict__.get("_auto")
            if not auto or auto.get("stage") in (None, "idle", "done", "failed"):
                continue
            if time.monotonic() - auto["since"] > self.AUTO_TIMEOUT:
                auto["stage"] = "failed"
                blockers = self._run(task, self.ready_blockers) or []
                detail = ("：" + "；".join(blockers)) if blockers else ""
                self._run(task, self._notice,
                          "自动启动超时%s。请检查车端后点「启用导航」重试。" % detail, True)
                continue
            self._run(task, self._auto_step_for_task, auto)

    def _auto_step_for_task(self, auto):
        stage = auto["stage"]
        cfg = self._startup_config()
        if stage == "stopping":
            remote = self.session.snapshot() if self.session else {}
            if remote.get("running") or remote.get("busy"):
                return
            auto["stage"] = "load"
            return
        if stage == "load":
            project = self._resolve_path(cfg.get("project_path"))
            map_path = self._resolve_path(cfg.get("map_path"))
            # 原始流程就是「先导入地图、再导入工程」：地图是底图，也是配准
            # 时的实测定位图；工程在它之上带路网。两项都配了就依次执行，
            # 工程载入失败也还能留下地图，不至于什么都没加载。
            pending = [(name, path) for name, path in
                       (("map", map_path), ("project", project))
                       if path and os.path.exists(path)]
            if not pending:
                auto["stage"] = "failed"
                missing = [path for path in (map_path, project) if path]
                if missing:
                    self._notice("自动启动已跳过：配置的路径不存在（%s）。"
                                 "请在「修改配置」重新选择。" % "；".join(missing), True)
                else:
                    self._notice("自动启动已跳过：没有配置地图 YAML 或沙盘工程，"
                                 "请在「修改配置」里选择。", True)
                return
            auto["pending"] = pending
            auto["loaded"] = []
            auto["skipped"] = []
            auto["stage"] = "wait_load"
            self._auto_load_next(auto)
            return
        if stage == "wait_load":
            waiting = auto.get("waiting")
            if waiting:
                busy = self._loading if waiting == "map" else self.sandbox.busy
                if busy:
                    return
                # 载入成功一定会换成一个新对象；失败则原样不动。用对象身份
                # 判断，既不用额外加标志位，也不会把上一项的残留当成本项成功。
                before = auto.pop("before", None)
                now = self.bundle if waiting == "map" else self.sandbox.project
                if now is not None and now is not before:
                    auto["loaded"].append(waiting)
                else:
                    auto["skipped"].append(waiting)
                auto["waiting"] = None
            if auto.get("pending"):
                self._auto_load_next(auto)
                return
            if not auto.get("loaded"):
                auto["stage"] = "failed"
                self._notice("自动启动已跳过：地图和工程都没有载入成功，请检查路径与文件。", True)
                return
            skipped = auto.get("skipped") or []
            if skipped:
                detail = "、".join(self.LOAD_LABELS[name] for name in skipped)
                tail = "；没有工程时只能查看地图，不能沿路网发车。" if "project" in skipped else "。"
                self._notice("自动启动：%s 未载入成功，已跳过%s" % (detail, tail))
            self.connect()
            auto["stage"] = "wait_connect"
            return
        if stage == "wait_connect":
            remote = self.session.snapshot() if self.session else {}
            st = self.task_state().snapshot()
            if not remote.get("connected"):
                # 连不上就退避重连，而不是干等到整体超时才报错。连接本身在
                # 会话线程里跑，busy 期间不能再起一次，否则会把在途连接踢掉。
                if not remote.get("busy") and self._auto_retry(auto, "connect", 5.):
                    self.connect()
                return
            if not st.get("ws_connected"):
                return
            if remote.get("running"):
                if self._record is None:
                    # 服务在跑但录像没建起来（上一次 start 被并发操作撞掉）：
                    # 补一条，保证这次导航有录像；缺失不再阻挡导航本身。
                    self._start_record()
                auto["stage"] = "done"
                self._notice("启动配置已完成：载入地图 → 载入工程 → 连接 / 检查 → 启动导航定位。")
                self._finish_startup_speed(auto)
                return
            # 有操作在飞（start / connect / initial_pose）时不插队：会话会直接
            # 拒绝，「导航服务正在处理操作」那条报错就是这么来的。
            if remote.get("busy"):
                return
            submitted_at = auto.get("start_at")
            if submitted_at and time.monotonic() - submitted_at < self.START_WAIT:
                return                       # 已提交 start，等事件回报结果
            # 服务还没起来：车端偶尔回「地图与定位服务尚未激活」，重试即可。
            # 底盘被别的功能占用时重试也起不来，先等它释放。
            if self.motion_in_use_here():
                return
            tries = (auto.get("tries") or {}).get("start", 0)
            if tries >= self.START_RETRY_LIMIT:
                # 连续多次失败通常不是抖动（例如车端 TF 没配好），继续重试只会
                # 刷屏和反复建录像目录；这里收尾并把车端原话报出来。
                auto["stage"] = "failed"
                detail = auto.get("start_error") or "车端未返回原因"
                self._notice("启动导航定位连续失败 %d 次：%s" % (tries, detail), True)
                return
            if self._auto_retry(auto, "start", 5.):
                if self.start():
                    auto["start_at"] = time.monotonic()
            return

    def _auto_retry(self, auto, name, interval):
        """按间隔放行一次自动重试，并记录次数供界面显示。"""
        now = time.monotonic()
        ready_at = auto.setdefault("retry_at", {})
        if now < ready_at.get(name, 0.):
            return False
        ready_at[name] = now + interval
        tries = auto.setdefault("tries", {})
        tries[name] = tries.get(name, 0) + 1
        return True

    def _auto_in_progress(self):
        """自动链路是否正处在「正在启动」阶段（用于把报错降级成进度）。"""
        try:
            auto = self._auto or {}
        except AttributeError:
            return False
        return auto.get("stage") in ("stopping", "load", "wait_load", "wait_connect")

    # 自动标定的重试：5 s 一次、上限 12 次（约 60 s）。车端在 Nav2 完全起来
    # 之前会拒绝初始位姿，重试就能收敛，不必让用户重画或重连。
    POSE_RETRY_INTERVAL = 5.
    POSE_RETRY_LIMIT = 12
    # 车端排队的初始位姿 30 s 过期；只要它还在回 queued 就每 5 s 续一次，
    # 但总次数设上限，避免 Nav2 一直起不来时无限重试。
    POSE_QUEUE_LIMIT = 36
    # 提交 start 之后等车端回执的上限；超过就允许重新提交（事件可能丢了）。
    START_WAIT = 30.
    # start 连续失败到这个次数就停下（车端 TF/环境类问题重试不会自愈）。
    START_RETRY_LIMIT = 4

    def _retry_auto_initial_pose(self):
        """补交一次按绘制起点算出的初始位姿；返回是否真的发起。"""
        try:
            auto = self._auto
        except AttributeError:
            return False
        if auto.get("pose_queued", 0) >= self.POSE_QUEUE_LIMIT:
            return False
        if auto.get("pose_tries", 0) >= self.POSE_RETRY_LIMIT:
            return False
        now = time.monotonic()
        if now < auto.get("pose_retry_at", 0.):
            return False
        auto["pose_retry_at"] = now + self.POSE_RETRY_INTERVAL
        auto["pose_tries"] = auto.get("pose_tries", 0) + 1
        return self._try_auto_initial_pose()

    def _auto_load_next(self, auto):
        """按队列起下一项：地图先、工程后；两者都是异步载入。"""
        pending = auto.get("pending") or []
        if not pending:
            return False
        name, path = pending.pop(0)
        auto["waiting"] = name
        auto["before"] = self.bundle if name == "map" else self.sandbox.project
        if name == "map":
            self.import_map(path)
        else:
            self.sandbox.import_project(path)
        return True

    @staticmethod
    def _button(parent, text, command, color=None):
        button = tk.Button(parent, text=text, command=command, bg=theme.PANEL_2,
                           fg=color or theme.TEXT, relief="flat", activebackground=theme.BORDER,
                           font=theme.FONT_SMALL, padx=7, pady=4)
        button.pack(side="left", padx=3, pady=2)
        return button

    # -- hand-built road graph ---------------------------------------------------
    def _mode_changed(self):
        self._paint("set_mode", self.mode.get())
        if self.mode.get() != "network" and self.editor is not None:
            # Unsaved hand edits are dropped; the saved project stays authoritative.
            self.editor = None
            self._edit_selected = None
            self._edit_edge_mode = False
            self._edit_edge_first = None
            self._paint("set_network", self.network)
            self._paint("set_selection", None)
            self._paint("set_route", ())
        self._update_edit_bar()
        self._update_style_ui()

    def _ensure_editor(self):
        project = self.sandbox.project if self.sandbox else None
        if project is None:
            return None
        if self.editor is None or self.editor.project.path != project.path:
            self.editor = NetworkEditor(project)
            self._edit_selected = None
            self._edit_edge_mode = False
            self._edit_edge_first = None
        return self.editor

    def _update_edit_bar(self):
        if not hasattr(self, "edit_bar"):
            return
        editing = self.mode.get() == "network" and self.sandbox and self.sandbox.project
        if editing:
            split = getattr(self, "_map_split", None)
            self.edit_bar.pack(fill="x", padx=6, before=split)
            if self.editor is None:
                self.edit_label.config(
                    text="拖动节点移动 · Esc 取消 · Ctrl+Z 撤销移动")
            else:
                selected = self._edit_selected
                light = ("" if selected is None else
                         "，红绿灯" if self.editor.traffic_light(selected) else "，普通节点")
                if self._edit_edge_mode:
                    edge_hint = ("清除两点连线：请点第一个节点" if self._edit_edge_first is None
                                 else "清除两点连线：已选节点 %d，请点另一个节点"
                                      % self._edit_edge_first)
                    text = edge_hint + "；"
                else:
                    text = "人工路网："
                pickup_points = getattr(self.editor, "pickup_points", ())
                dropoff_points = getattr(self.editor, "dropoff_points", ())
                text += "%d 节点 / %d 边 / 红绿灯 %d 个 / 取货点 %s / 放货点 %s%s%s" % (
                    len(self.editor.nodes), len(self.editor.edges),
                    len(self.editor.traffic_lights),
                    next(iter(pickup_points), "未设置"),
                    next(iter(dropoff_points), "未设置"),
                    "" if selected is None else "，选中 %d" % selected, light)
                self.edit_label.config(text=text)
        else:
            self.edit_bar.pack_forget()
            self._edit_selected = None
            self._edit_edge_mode = False
            self._edit_edge_first = None
        button = getattr(self, "btn_net_edit", None)
        if button is not None:
            button.config(text="返回绘制" if editing else "人工路网编辑")

    def toggle_network_edit(self):
        """主界面「人工路网编辑 / 返回绘制」：与最初版本的网络模式一致。"""
        if self.mode.get() == "network":
            return self._exit_temporary_mode()
        if not (self.sandbox and self.sandbox.project):
            return self._notice("先导入沙盘工程，再编辑人工路网。", True)
        return self._enter_temporary_mode(
            "network", "已进入人工路网编辑：左键拖动节点，松开确认，Esc 取消，Ctrl+Z 撤销移动；"
                       "点空处加节点、依次点两个节点，按点击顺序连单向边；"
                       "需要反向边时按相反顺序再点一次；"
                       "工具栏可选择直线、左弯或右弯，曲线不新增中间节点；"
                       "选中节点后可设置取货点或放货点，两类点各只保留一个，重新设置会替换旧点；"
                       "「清除两点连线」模式点两个已有节点可删除直线或曲线；"
                       "改完点地图上方的「保存路网」写回工程，再点「返回绘制」。")

    def _move_editor(self):
        if self._busy() or self._auto_in_progress() or self._edit_edge_mode:
            return None
        return self._ensure_editor()

    def _node_moved(self, node_id):
        self._edit_selected = node_id
        self._refresh_edit_overlay()

    def _refresh_edit_overlay(self):
        self._paint("set_network", self.editor.network())
        self._paint("set_selection", self._edit_selected)
        self._paint("set_route", ())
        self._paint("set_plan", [])
        self._update_edit_bar()

    def _network_click(self, x, y):
        editor = self._ensure_editor()
        if editor is None:
            return self._notice("请先导入沙盘工程，再人工编辑路网。", True)
        node_id = editor.node_near(x, y)
        if self._edit_edge_mode:
            if node_id is None:
                return self._notice("清除两点连线：请点已有的路网节点，不会在这里新增节点。", True)
            return self._network_delete_edge_click(node_id)
        if node_id is None:
            node_id, error = editor.add_node(x, y)
            if error:
                return self._notice("新增节点失败：" + error, True)
            self._edit_selected = node_id
            self._refresh_edit_overlay()
            return self._notice("新增节点 %d；再点另一个节点按点击顺序连一段。" % node_id)
        if self._edit_selected is None:
            self._edit_selected = node_id
            self._refresh_edit_overlay()
            return self._notice("选中节点 %d；再点另一个节点连成 %d→目标 的单向边，点自己取消。"
                                % (node_id, node_id))
        if self._edit_selected == node_id:
            self._edit_selected = None
            self._refresh_edit_overlay()
            return self._notice("已取消选中。")
        mode = self.edit_curve.get()
        if mode == "左弯":
            ok, message = editor.connect_curve(self._edit_selected, node_id, 1)
        elif mode == "右弯":
            ok, message = editor.connect_curve(self._edit_selected, node_id, -1)
        else:
            ok, message = editor.connect(self._edit_selected, node_id)
        if not ok:
            self._refresh_edit_overlay()
            return self._notice("连线失败：" + message, True)
        self._edit_selected = node_id
        self._refresh_edit_overlay()
        return self._notice(message)

    def begin_delete_edit_edge(self):
        if self._ensure_editor() is None:
            return self._notice("请先导入沙盘工程，再人工编辑路网。", True)
        self._edit_edge_mode = True
        self._edit_edge_first = None
        self._edit_selected = None
        self._refresh_edit_overlay()
        return self._notice("清除两点连线：请依次选择两个已有节点；直线和曲线都会删除。")

    def _network_delete_edge_click(self, node_id):
        if self._edit_edge_first is None:
            self._edit_edge_first = node_id
            self._edit_selected = node_id
            self._refresh_edit_overlay()
            return self._notice("已选节点 %d；请再选另一个节点清除它们之间的连线。" % node_id)
        if node_id == self._edit_edge_first:
            return self._notice("请选择另一个不同节点。", True)
        first = self._edit_edge_first
        error = self.editor.remove_edge(first, node_id)
        if error:
            self._edit_edge_first = None
            self._edit_selected = None
            self._refresh_edit_overlay()
            return self._notice("清除失败：" + error + "；请重新选择两个节点。", True)
        self._edit_edge_mode = False
        self._edit_edge_first = None
        self._edit_selected = None
        self._refresh_edit_overlay()
        return self._notice("已清除节点 %d–%d 之间的连线（含直线或曲线）；改动还没保存。"
                            % (first, node_id))

    def open_road_editor(self):
        """Open the standalone annotation window on the imported sandbox project."""
        project = self.sandbox.project if self.sandbox else None
        if project is None:
            return self._notice("先导入沙盘工程，再打开路网标注器。", True)
        app_dir = Path(__file__).resolve().parents[2]
        try:
            subprocess.Popen([sys.executable, "-m", "carapp.road_editor", str(project.path)],
                             cwd=str(app_dir))
        except OSError as exc:
            return self._notice("打开路网标注器失败：" + str(exc), True)
        return self._notice("已打开独立的「沙盘路网标注」窗口；保存后回到本页点「导入沙盘工程」"
                            "重新载入，就能用新路网规划。")

    def save_edit_network(self):
        if self._busy():
            return self._notice("请先停止导航，再保存路网。", True)
        editor = self.editor
        if editor is None:
            return self._notice("还没有手工改动；先点几个节点再连线。", True)
        try:
            project = editor.save()
        except (OSError, ValueError) as exc:
            return self._notice("保存失败：" + str(exc), True)
        outdated = self._discard_moved_route(project.network)
        self.sandbox.project = project
        self.network = project.network
        self.network_path = project.path
        self.route = ()
        self.goal = self.goal_node = None
        self._paint("set_network", self.network)
        self._paint("set_route", ())
        self._paint("set_plan", [])
        self._paint("set_selection", None)
        self.editor = None
        self._edit_selected = None
        self._edit_edge_mode = False
        self._edit_edge_first = None
        self._update_edit_bar()
        message = "路网已保存到工程：%d 节点 / %d 条边（含反向） / 红绿灯 %d 个 / 取货点 %s / 放货点 %s。" % (
            len(self.network), len(project.metadata.get("edge_widths") or {}),
            len(self.network.traffic_light_nodes()),
            next((node.id for node in self.network
                  if getattr(node, "pickup_point", False)), "未设置"),
            next((node.id for node in self.network
                  if getattr(node, "dropoff_point", False)), "未设置"))
        return self._notice(message + ("所用节点已移动，请重新规划路线。" if outdated else ""))

    def _discard_moved_route(self, network):
        """A cached path must not launch from an old node position after a save/reload."""
        if not self.network or not network:
            return False
        used = set(self.route_labels)
        used.update(node_id for _, _, node_id in self.dot_chain.labelled_points())
        used.update((self.auto_start_node, self.auto_goal_node))
        for route in self.auto_routes.values():
            used.update(route.node_ids)
        moved = {node.id for node in network if node.id in self.network.nodes
                 and node.pose[:2] != self.network.node(node.id).pose[:2]}
        if moved and (self._auto_plan_pending or moved.intersection(used)):
            self._clear_route()
            self._update_style_ui()
            return True
        return False

    def toggle_edit_traffic_light(self):
        if self.editor is None or self._edit_selected is None:
            return self._notice("先点一个路网节点把它选中，再设置红绿灯检查点。", True)
        node_id = self._edit_selected
        enabled, error = self.editor.toggle_traffic_light(node_id)
        if error:
            return self._notice(error, True)
        self._refresh_edit_overlay()
        return self._notice("节点 %d %s红绿灯检查点；改动还没保存。" % (
            node_id, "已设为" if enabled else "已取消"))

    def toggle_edit_pickup_point(self):
        if self.editor is None or self._edit_selected is None:
            return self._notice("先点一个路网节点把它选中，再设置取货点。", True)
        node_id = self._edit_selected
        old = set(self.editor.pickup_points)
        enabled, error = self.editor.toggle_pickup_point(node_id)
        if error:
            return self._notice(error, True)
        self._refresh_edit_overlay()
        if enabled and old and node_id not in old:
            return self._notice("已将取货点改为节点 %d（原节点 %d 已取消）；改动还没保存。" %
                                (node_id, next(iter(old))))
        return self._notice("节点 %d %s取货点；改动还没保存。" %
                            (node_id, "已设为" if enabled else "已取消"))

    def toggle_edit_dropoff_point(self):
        if self.editor is None or self._edit_selected is None:
            return self._notice("先点一个路网节点把它选中，再设置放货点。", True)
        node_id = self._edit_selected
        old = set(self.editor.dropoff_points)
        enabled, error = self.editor.toggle_dropoff_point(node_id)
        if error:
            return self._notice(error, True)
        self._refresh_edit_overlay()
        if enabled and old and node_id not in old:
            return self._notice("已将放货点改为节点 %d（原节点 %d 已取消）；改动还没保存。" %
                                (node_id, next(iter(old))))
        return self._notice("节点 %d %s放货点；改动还没保存。" %
                            (node_id, "已设为" if enabled else "已取消"))

    def delete_edit_node(self):
        if self.editor is None or self._edit_selected is None:
            return self._notice("先点一个节点把它选中，再删除。", True)
        node_id = self._edit_selected
        error = self.editor.remove_node(node_id)
        if error:
            return self._notice(error, True)
        self._edit_selected = None
        self._edit_edge_mode = False
        self._edit_edge_first = None
        self._refresh_edit_overlay()
        return self._notice("已删除节点 %d 和它相连的边；改动还没保存。" % node_id)

    def undo_edit_edge(self):
        if self.editor is None or not self.editor.edges:
            return self._notice("还没有连线可撤销。", True)
        edge = sorted(self.editor.edges)[-1]
        self.editor.remove_edge(*edge)
        self._edit_edge_mode = False
        self._edit_edge_first = None
        self._edit_selected = None
        self._refresh_edit_overlay()
        return self._notice("已撤销连线 %d–%d；改动还没保存。" % edge)

    def clear_edit_selection(self):
        self._edit_selected = None
        self._edit_edge_mode = False
        self._edit_edge_first = None
        self._refresh_edit_overlay()
        return self._notice("已取消选中。")

    def _remember_error(self, text):
        """错误单独留一条，且落盘，避免界面里一闪而过无从排查。"""
        self._last_error = text
        label = self.__dict__.get("error_label")
        if label is not None and label.winfo_exists():
            label.config(text="最近错误（点击清除）：" + text)
        path = os.environ.get("CARAPP_LOG_FILE") or os.path.join(
            os.path.dirname(APP_DIR), ".work", "navigation_errors.log")
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "a", encoding="utf-8") as fh:
                fh.write("%s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), text))
        except OSError:
            pass

    def _clear_error(self):
        self._last_error = ""
        label = self.__dict__.get("error_label")
        if label is not None and label.winfo_exists():
            label.config(text="")

    def _notice(self, text, error=False):
        self._status_text, self._status_error = str(text), bool(error)
        self.ctx.log(("沙盘导航[错误]：" if error else "沙盘导航：") + str(text))
        if error:
            self._remember_error(str(text))
        if self._record:
            try:
                self._record.event(str(text))
            except OSError as exc:
                self.ctx.log("导航记录写入失败：" + str(exc))
                # 记录写不进去就不再继续开车，但必须把原因留在界面上，
                # 否则表现成“点开始导航后自己取消”，现场无从判断。
                self._status_text, self._status_error = "导航记录写入失败，已停止导航：%s" % exc, True
                self._stop_vehicle()

    def import_map(self, path=None):
        remote = self.session.snapshot() if self.session else {}
        if self._busy() or remote.get("running") or remote.get("busy"):
            self._notice("请先停止导航并结束导航服务，再更换地图。", True)
            return False
        if not path:
            path = filedialog.askopenfilename(parent=self.ctx.root, title="选择已保存的地图 YAML",
                initialdir=str(Path(APP_DIR) / "savedMap"), filetypes=[("ROS 地图", "*.yaml *.yml")])
        if not path:
            return False
        self._load_generation += 1
        generation = self._load_generation
        self._loading = True
        # 线程里不能走按车代理（界面线程可能已经在操作另一台车），
        # 起线程时就把这台车的队列抓出来。
        loads = self._loads
        def work():
            try:
                bundle = load_navigation_map(path)
                model = MapModel()
                if not model.accept_map(bundle.grid_message, time.monotonic()):
                    raise ValueError(model.snapshot().get("error"))
                result, error = (bundle, model), None
            except Exception as exc:
                result, error = None, str(exc)
            loads.put((generation, result, error))
        threading.Thread(target=work, name="navigation-map-import", daemon=True).start()
        self._notice("正在读取地图…")
        return True

    def _install_map(self, bundle, model):
        self.sandbox.reset()
        self.bundle, self.goal = bundle, None
        self._planned_goal = None
        self.start_pose = None
        self.start_node = self.goal_node = None
        self.route = ()
        self.model = model
        self._paint("set_model", model)
        self._paint("set_goal", None)
        self._paint("set_plan", [])
        self._paint("set_initial", None)
        self._paint("set_network", None)
        self._paint("reset_view", )
        self._map_label_text = "%s | %d × %d | %.3f m/格" % (
            bundle.source_path.name, bundle.width, bundle.height, bundle.resolution)
        beside_map = find_road_network(bundle.source_path) if bundle.source_path else None
        if beside_map:
            try:
                self._install_network(load_road_network(beside_map), beside_map)
                return
            except ValueError as exc:
                self.network, self.network_path = None, None
                self._notice("地图已导入；同目录路网无法读取：%s" % exc, True)
                return
        self.network, self.network_path = None, None
        self._notice("地图已导入；连接并启动导航定位后，先标定小车实际位置和朝向。")

    def _install_network(self, network, path=None):
        self._discard_moved_route(network)
        self.network, self.network_path = network, path
        self.start_pose = None
        self.start_node = self.goal_node = None
        self.route = ()
        self._paint("set_network", network)
        self._paint("set_route", ())
        self._paint("set_plan", [])
        if not network:
            return self._notice("已清除路网。")
        grid = getattr(self.bundle, "grid", None) if self.bundle else None
        problems = network.check_map(grid) if grid else ()
        text = "路网已载入：%d 个节点 / %d 条有向边。" % (len(network), len(network.edges()))
        if problems:
            text += " 其中 %d 处与当前地图不一致（节点或边落在障碍/未知区域）。" % len(problems)
        text += "选“标记起点（路网）”后点节点，再点目标节点即可推演路径。"
        self._notice(text, bool(problems))

    def import_road_network(self, path=None):
        if self._loading or self._busy():
            return self._notice("请等待地图导入或停车完成，再载入路网。", True)
        if not self.bundle:
            return self._notice("请先导入地图，再导入路网。", True)
        if path is None:
            path = filedialog.askopenfilename(title="导入路网 YAML",
                initialdir=str(Path(APP_DIR) / "savedMap"),
                filetypes=[("路网 YAML", "*.yaml *.yml"), ("所有文件", "*.*")])
            if not path:
                return False
        try:
            network = load_road_network(path)
        except (ValueError, OSError) as exc:
            return self._notice("路网读取失败：%s" % exc, True)
        self.sandbox.reset()
        self._install_network(network, Path(path))
        return True

    def _road_node(self, x, y, what):
        if self.network is None:
            self._notice("当前地图没有路网：点“导入路网（YAML）”，或把 road_network.yaml 放在地图同目录后重新导入地图。", True)
            return None
        node, metres = self.network.nearest_node(x, y)
        if metres > ROAD_SNAP:
            self._notice("%s离最近节点 %d 有 %.2f m（上限 %.2f m），请点在路网节点上。" % (
                what, node.id, metres, ROAD_SNAP), True)
            return None
        return node

    def _route_goal_pose(self, ids):
        last = self.network.node(ids[-1])
        if last.yaw is not None:
            yaw = last.yaw
        elif len(ids) > 1:
            before = self.network.node(ids[-2])
            yaw = math.atan2(last.y - before.y, last.x - before.x)
        else:
            yaw = 0.
        return float(last.x), float(last.y), float(yaw)

    def _preview_route(self):
        """Pure offline planning: no car, ROS or SSH involved."""
        if self.sandbox.project:
            return self.sandbox.plan(preview_start=self.start_pose)
        if self.network is None:
            return False
        if self.start_node is None or self.goal_node is None:
            self.route = ()
            self._paint("set_route", ())
            self._paint("set_plan", [])
            self._planned_goal = None
            if self.start_node is not None:
                self._notice("起点：节点 %d；再点一个目标节点即可推演路径。" % self.start_node.id)
            elif self.goal_node is not None:
                self._notice("目标：节点 %d；再点一个标记起点节点即可推演路径。" % self.goal_node.id)
            return False
        try:
            ids = self.network.shortest_path(self.start_node.id, self.goal_node.id)
            points = self.network.dense_path(ids)
        except ValueError as exc:
            self.route = ()
            self._paint("set_route", ())
            self._paint("set_plan", [])
            self._notice("路网推演失败：%s" % exc, True)
            return False
        self.route = ids
        self.goal = self._route_goal_pose(ids)
        self.goal_node = self.network.node(ids[-1])
        self._planned_goal = None
        self._paint("set_goal", self.goal)
        self._paint("set_route", ids)
        self._paint("set_plan", points)
        self._notice("路网路径：%s；%.2f m / %d 个插值点。%s" % (
            " → ".join(str(node_id) for node_id in ids), self.network.path_length(ids), len(points),
            "旧路网仅作预览；实车沿道路行驶请先配准并导入沙盘工程。"))
        return True

    def _session_transport_dead(self):
        """会话还在，但适配器的 SSH 已经不可用（_closed 或 transport 失效）。"""
        session = self.session
        remote = getattr(session, "remote", None)
        return remote is not None and not getattr(remote, "connected", True)

    def connect(self):
        remote = self.session.snapshot() if self.session else {}
        # 已断开的会话不构成「正在导航」：如果它还挡着重连，「启用导航」会
        # 一直停在等待连接直到超时，用户再也回不到可用状态。除了「状态说断开」，
        # 还要看适配器本身——会话可能仍报 connected，而 SSH 传输层已经死了。
        alive = bool(remote.get("connected")) and not self._session_transport_dead()
        if self._loading or (self._busy() and alive) or self.motion_in_use_here():
            self._notice("请等待地图导入或停车完成，并停止其他运动后再连接。", True)
            return
        self.disconnect()
        car = self.car_config()
        guard = None
        if car.get("transport") == "wifi":
            from carapp.core.connection import require_wifi
            profile = next((p for p in self.ctx.cfg.get("cars", []) if p.get("id") == car.get("profile_id")), {})
            guard = lambda: require_wifi(profile.get("ssid"))
        try:
            remote = NavigationRemote(car["host"], self.username.get().strip(), self.password.get(),
                port=int(self.ctx.cfg.get("terminal", {}).get("port", 22)), profile_id=car.get("profile_id", ""),
                known_hosts=os.path.join(APP_DIR, "config", "ssh_known_hosts"), connection_guard=guard,
                motion_interlock=self._task().motion_interlock,
                motion_hold=self._task().gate_hold)
            self.session = NavigationSession(remote)
            self._motion_target = capture_target(self.ctx)
            self.session.submit("connect")
            self._notice("正在检查车端 Nav2、定位和传感器…")
        except Exception as exc:
            self._notice(str(exc), True)

    def _reset_pose(self, detail="请启动导航定位，并标定实际位置与朝向"):
        self.model.reset(keep_map=True)
        if hasattr(self, "map_panel"):
            self._paint("set_localization", False, detail)

    def disconnect(self):
        self._stop_vehicle()
        self._task().stop_traffic_checkpoint(close=True)
        if self.session:
            retired = self.session
            # 旧会话不能只关连接：Nav2 目标仍在车端跑，必须显式撤销并停车，
            # 否则从本页再也停不掉那台车。
            retired.request_cancel(stop=True)
            retired.close_async()
            self._retired_sessions.append(retired)
            self.session = None
        self.engaged = False
        self._motion_target = ""
        self._last_frame = None
        self._reset_pose()
        self.monitor.reset()
        if not self._busy():
            self._finish_record()

    def start(self):
        """启动导航定位；返回是否真的提交给了会话。

        设计前提是「一次导航只调一次」：它会在提交前建一条录像记录，失败时
        再把这条记录关掉。自动链路重试、或用户重复点击时，第二次调用必须先
        判断记录是不是自己建的，否则会把在飞那次的录像关掉，服务起来了却
        没有录像。
        """
        remote = self.session.snapshot() if self.session else {}
        st = self.task_state().snapshot()
        if not self.bundle or self._loading:
            self._notice("请先导入地图。", True)
            return False
        if self._session_transport_dead():
            self._notice("与车端的 SSH 连接已断开，请点「启用导航」重新连接。", True)
            return False
        if not remote.get("connected") or not st.get("ws_connected"):
            self._notice("请先连接 ROS 和导航服务。", True)
            return False
        if remote.get("running") or self._busy() or self.motion_in_use_here():
            self._notice("请先停止其他运动；导航服务已启动时请先结束服务。", True)
            return False
        owner = False
        try:
            # 切车后输入框属于前台车辆，后台启动和重试只能读取本车的快照。
            speed = navigation_speed(self.speed.get() if self._speed_is_visible()
                                     else self._auto["startup_speed"])
            self._save_speed(speed)
            upload = self.sandbox.project.upload() if self.sandbox.project else self.bundle.as_upload()
            owner = self._start_record()
            if not self.session.submit("start", upload, speed=speed,
                                       avoid=avoid_settings(self.task_config())):
                if owner:
                    self._finish_record()
                if self._auto_in_progress():
                    self._notice("导航服务正在处理上一步操作，稍后自动重试…")
                    return False
                self._notice("导航服务正在处理操作，请稍后重试。", True)
                return False
            self._task().cruise_speed = speed
            self._reset_pose()
            self._notice("正在上传地图并启动定位；此步骤不会驱动车轮。")
            return True
        except Exception as exc:
            if owner:
                self._finish_record()
            self._notice(str(exc), True)
            return False

    def finish(self):
        # 没连过导航服务时也按这台车发零速，绝不能落到当前选中的另一台车。
        target = self._motion_target or self.task_vehicle_id
        self._task().stop_traffic_checkpoint(close=True)
        self.engaged = False
        self._navigate_after_plan = None
        if self.session:
            self.session.request_cancel(stop=True)
        self.ctx.stop_base(target)
        self._motion_target = ""
        self._notice("已请求结束导航服务，等待车端确认停止。")

    # -- 路线：绘制/打点 → 下发 → 发车 ---------------------------------------
    def _route_ready(self):
        """有规划线路就允许发车，不再要求用户额外标记目标。"""
        if self._auto_plan_pending:
            return False
        return bool(self.snapped_path or self.fitted_path)

    def _try_auto_initial_pose(self, notice=True):
        """按绘制线起点自动标定 AMCL；起点/朝向都由线段本身给出。"""
        if not self.start_pose or self._initial_from_route:
            return False
        remote = self.session.snapshot() if self.session else {}
        if not self.engaged or not remote.get("running") or self.motion_in_use_here():
            return False
        try:
            accepted = self.session.submit("initial_pose", *self.start_pose)
        except Exception:
            return False
        if not accepted:
            return False
        self._initial_from_route = True
        # 旧位姿与旧轨迹属于标定前的坐标系；留着会和新的起点之间拉出一条
        # 横穿地图的直线。清空后等雷达按新位姿重新确认。
        self._reset_pose("已按绘制起点重新标定，等待雷达确认位置")
        self._paint("set_initial", self.start_pose)
        if notice:
            self._notice("已按绘制路线起点自动标定当前位置（%.0f°），等待雷达定位确认。"
                         % math.degrees(self.start_pose[2]))
        return True

    # -- 路线规划方式：拖拽手绘 / 逐点打点 / 自主规划 ------------------------
    def _default_map_mode(self):
        """退出「人工路网编辑」后回到的模式，取决于当前选的规划方式。"""
        style = STYLE_KEYS.get(self.route_style.get(), "stroke")
        return style if style in ("dots", "auto") else "draw"

    def _on_style_changed(self, _label=None):
        return self._apply_style()

    def _apply_style(self, save=True):
        style = STYLE_KEYS.get(self.route_style.get(), "stroke")
        if save:
            navigation = self.ctx.cfg.setdefault("navigation", {})
            navigation["route_style"] = style
            save_preferences(self.ctx.cfg, ("navigation",))
        self.mode.set(self._default_map_mode())
        self._mode_changed()
        if style != "dots":
            # 换回手绘就丢弃没完成的链，避免地图上留着橙色虚线却不能点。
            self.clear_dots(notice=False)
        if style != "auto" and (self.route_kind == "auto" or self.auto_start is not None
                                or self.auto_candidates or self._auto_plan_pending):
            self._cancel_auto_plan(clear_route=self.route_kind == "auto", notice=False)
        self._update_style_ui()

    def _update_style_ui(self):
        style = STYLE_KEYS.get(self.route_style.get(), "stroke")
        # 路网编辑 / 标定等临时模式占用左键，这时不该露出打点按钮。
        temporary = self.mode.get() not in ("draw", "dots", "auto")
        bar = self.__dict__.get("dots_bar")
        if bar is not None:
            if style == "dots" and not temporary:
                bar.pack(side="left", padx=8)
            else:
                bar.pack_forget()
        label = self.__dict__.get("dot_label")
        if label is not None:
            if style == "dots":
                text = "已打点 %d 个（首个为起点，逐段相连）" % len(self.dot_chain)
                label.config(text=text)
            else:
                label.config(text="")
        auto_bar = self.__dict__.get("auto_bar")
        if auto_bar is not None:
            if style == "auto" and not temporary:
                auto_bar.pack(side="left", padx=8)
            else:
                auto_bar.pack_forget()
        auto_label = self.__dict__.get("auto_label")
        if auto_label is not None:
            if style != "auto":
                auto_label.config(text="")
            elif self._auto_plan_pending:
                auto_label.config(text="正在计算三条候选路线…")
            elif self.auto_candidates:
                failed = [PLANNER_LABELS[key] for key in PLANNER_KEYS
                          if key not in self.auto_candidates]
                text = "已生成 %d 条" % len(self.auto_candidates)
                if failed:
                    text += "；失败：" + "、".join(failed)
                auto_label.config(text=text)
            elif self.auto_failures:
                auto_label.config(text="三条路线均失败，请重新选择终点")
            elif self.network is None:
                auto_label.config(text="请先导入有向路网")
            elif self.auto_start is not None:
                auto_label.config(text="起点节点已选，请点终点节点")
            else:
                auto_label.config(text="依次点路网起点、终点")
    def _dots_blocked(self):
        if self._auto_in_progress():
            self._notice("正在启用导航，请等流程完成后再规划路线。")
            return True
        if self._busy():
            self._notice("导航正在运行，请先停止再规划路线。", True)
            return True
        return False

    def on_point(self, point, node=None, distance=None):
        """打点法：选中最近的路网节点，只接到单链表的当前尾节点。"""
        if self._dots_blocked():
            return False
        if self.network is None:
            return self._notice("打点路线需要路网：请先导入沙盘工程或路网 YAML。", True)
        if node is None or distance is None or distance > DOT_NODE_RADIUS:
            hint = ("最近节点 %.2f m，超出 %.2f m" % (distance, DOT_NODE_RADIUS)
                    if distance is not None else "没找到路网节点")
            return self._notice("请点在路网节点上（%s）。" % hint, True)
        # 保留选点顺序，完成打点后再检查圆角和直线的中心线。
        self.dot_chain.append(node.x, node.y, node_id=node.id)
        count = len(self.dot_chain)
        self._paint("set_dots", self.dot_chain.labelled_points())
        self._update_style_ui()
        self._notice("标号 %d → 路网节点 #%s（%.2f, %.2f）m；点「完成打点」生成路线。"
                     % (count, node.id, node.x, node.y))
        return True

    def finish_dots(self):
        """保留选点顺序，生成带圆角的打点路线。"""
        if self._dots_blocked():
            return False
        points = self.dot_chain.points()
        if len(points) < 2:
            return self._notice("至少需要两个标号点才能连成路线，请继续打点。", True)
        labels = tuple(node.node_id for node in self._dot_nodes())
        ok = self._apply_dotted(points, labels=labels)
        if ok:
            self.dot_chain.clear()
            self._paint("set_dots", self._route_dot_display(), final=True)
            self._update_style_ui()
        return ok

    def _dot_nodes(self):
        result, node = [], self.dot_chain.head
        while node is not None:
            result.append(node)
            node = node.next
        return tuple(result)

    def _route_dot_display(self):
        if self.route_kind != "dots":
            return ()
        result = []
        for index, point in enumerate(self.drawn_line):
            label = self.route_labels[index] if index < len(self.route_labels) else None
            result.append((point[0], point[1], label))
        return tuple(result)

    def undo_dot(self):
        removed = self.dot_chain.undo()
        if removed is None:
            return self._notice("没有可撤销的点。")
        self._paint("set_dots", self.dot_chain.labelled_points())
        self._update_style_ui()
        return self._notice("已撤销上一个标号点（%.2f, %.2f）m。" % removed)

    def clear_route_via_config(self):
        """「清空路线」= 直接按一次「修改配置」里的「保存配置」按钮。

        保存配置会保存启动参数并重新执行启用导航链路，
        _restart_auto_start → _reset_for_fresh_start → _clear_route() 会清掉
        路线、规划、贴图层、录像与未完成的打点链，回到首次打开页面的状态。
        两个入口走同一段代码，避免再维护一套「清空」逻辑。
        """
        button = self.__dict__.get("btn_save_config")
        if button is not None and button.winfo_exists():
            return button.invoke()
        return self._save_startup_config()

    def clear_dots(self, notice=True):
        self.dot_chain.clear()
        self._paint("set_dots", ())
        self._update_style_ui()
        return self._notice("已清空打点。") if notice else None

    def _route_grid(self):
        grid = getattr(self.bundle, 'grid', None)
        if grid is None:
            raise ValueError('当前地图没有可用于检查路线中心线的底图栅格')
        return grid

    def _auto_plan_blocked(self):
        if self._auto_in_progress():
            self._notice("正在启用导航，请等流程完成后再规划路线。")
            return True
        if self._busy():
            self._notice("导航正在运行，请先停止再规划路线。", True)
            return True
        return False

    def on_auto_point(self, point):
        """自主规划两次点选都必须落在有向路网节点上。"""
        if self._auto_plan_blocked():
            return False
        if not self.bundle:
            return self._notice("请先导入地图，再自主规划路线。", True)
        if self.network is None:
            return self._notice("自主规划需要先导入有向路网。", True)
        try:
            x, y = float(point[0]), float(point[1])
        except (TypeError, ValueError, IndexError, OverflowError):
            return self._notice("所选规划点无效。", True)
        node, distance = self.network.nearest_node(x, y)
        if distance > DOT_NODE_RADIUS:
            return self._notice(
                "请点在路网节点上：最近节点 #%s 距离 %.2f m，超过 %.2f m。"
                % (node.id, distance, DOT_NODE_RADIUS), True)
        try:
            check_centerline(((node.x, node.y),), self._route_grid())
        except ValueError as exc:
            return self._notice("路网节点 #%s 无法作为规划端点：%s" % (node.id, exc), True)
        if self.auto_start is None:
            # 新一次规划开始时才替换旧路线；无效点击不会毁掉原路线。
            self._clear_route()
            self.auto_start = (node.x, node.y)
            self.auto_goal = None
            self.auto_start_node = node.id
            self.auto_goal_node = None
            self.auto_choice.set("")
            for key in PLANNER_KEYS:
                self.__dict__["auto_" + key].config(state="disabled")
            self._paint("set_start", (node.x, node.y,
                                     0. if node.yaw is None else node.yaw), node.id)
            self._paint("set_goal", None)
            self._paint("set_auto_candidates", {}, None)
            self._update_style_ui()
            self._notice("自主规划起点：路网节点 #%s（%.2f, %.2f）m；请再点终点节点。"
                         % (node.id, node.x, node.y))
            return True
        if node.id == self.auto_start_node:
            return self._notice("起点和终点不能是同一个路网节点。", True)
        self.auto_goal = (node.x, node.y)
        self.auto_goal_node = node.id
        start_node = self.network.node(self.auto_start_node)
        heading = math.atan2(node.y - start_node.y, node.x - start_node.x)
        self._paint("set_start", (
            start_node.x, start_node.y,
            heading if start_node.yaw is None else start_node.yaw), start_node.id)
        self._paint("set_goal", (
            node.x, node.y, 0. if node.yaw is None else node.yaw))
        return self._start_autonomous_plan()

    def _start_autonomous_plan(self):
        if self.auto_start is None or self.auto_goal is None:
            return self._notice("请先依次选择起点和终点。", True)
        if self.auto_start_node is None or self.auto_goal_node is None:
            return self._notice("起点或终点没有对应的路网节点。", True)
        try:
            grid = self._route_grid()
        except ValueError as exc:
            return self._notice(str(exc), True)
        if self.network is None:
            return self._notice("当前没有有向路网，无法自主规划。", True)
        start_node_id, goal_node_id = self.auto_start_node, self.auto_goal_node
        network = self.network
        self._auto_plan_token += 1
        token = self._auto_plan_token
        self._auto_plan_pending = True
        self.auto_candidates = {}
        self.auto_routes = {}
        self.auto_lengths = {}
        self.auto_failures = {}
        self.auto_selected = None
        self._paint("set_auto_candidates", {}, None)
        self.auto_choice.set("")
        for key in PLANNER_KEYS:
            self.__dict__["auto_" + key].config(state="disabled")
        self._update_style_ui()
        events = self._auto_plan_queue

        def work():
            try:
                results = plan_network_candidates(network, start_node_id, goal_node_id, grid=grid)
                events.put((token, start_node_id, goal_node_id, results, None))
            except Exception as exc:
                events.put((token, start_node_id, goal_node_id, None, str(exc)))

        threading.Thread(target=work, name="navigation-auto-plan", daemon=True).start()
        self._notice("正在有向路网中分别运行 Hybrid A*、BFS 与 A*，请稍候…")
        return True

    def _drain_auto_plan_results(self):
        """在界面线程消费后台候选路线，每次 tick 最多处理最新一轮。"""
        latest = None
        while True:
            try:
                latest = self._auto_plan_queue.get_nowait()
            except queue.Empty:
                break
        if latest is None:
            return False
        token, start_node_id, goal_node_id, results, error = latest
        if token != self._auto_plan_token or not self._auto_plan_pending:
            return False
        if (start_node_id != self.auto_start_node
                or goal_node_id != self.auto_goal_node):
            return False
        self._auto_plan_pending = False
        if error:
            self.auto_failures = {key: error for key in PLANNER_KEYS}
            if self.shows(self._task()):
                self._update_style_ui()
            return self._notice("自主规划失败：%s" % error, True)

        candidates, routes, lengths, failures = {}, {}, {}, {}
        for key in PLANNER_KEYS:
            result = results.get(key)
            if result is not None and result.route is not None:
                candidates[key] = result.route.path
                routes[key] = result.route
                lengths[key] = result.route.length
            else:
                failures[key] = (result.error if result is not None
                                 else "规划器未返回结果")
        self.auto_candidates = candidates
        self.auto_routes = routes
        self.auto_lengths = lengths
        self.auto_failures = failures
        if not candidates:
            self.auto_selected = None
            self._paint("set_auto_candidates", {}, None)
            if self.shows(self._task()):
                self._update_style_ui()
            detail = "；".join("%s：%s" % (PLANNER_LABELS[key], value)
                               for key, value in failures.items())
            return self._notice("三条自主路线都规划失败：%s" % detail, True)
        preferred = next(key for key in PLANNER_KEYS if key in candidates)
        return self._select_auto_candidate(preferred, planning_finished=True)

    def _on_auto_choice(self):
        key = self.auto_choice.get()
        if key:
            return self._select_auto_candidate(key)
        return False

    def _select_auto_candidate(self, key, planning_finished=False):
        route = self.auto_routes.get(key)
        if route is None or not route.path:
            return self._notice("%s 没有可用候选路线。" % PLANNER_LABELS.get(key, key), True)
        if not route.node_ids or self.network is None:
            return self._notice("候选路线没有对应的有向路网节点序列。", True)
        try:
            path = checked_path(route.path)
        except ValueError as exc:
            return self._notice("候选路线无效：%s" % exc, True)
        shown = self.shows(self._task())
        self.auto_selected = key
        if shown:
            self.auto_choice.set(key)
        self.route_kind = "auto"
        self.route_labels = tuple(route.node_ids)
        node_lookup = getattr(self.network, "node", None)
        self.route_checkpoints = (
            checkpoints_for_nodes(self.network, self.route_labels)
            if callable(node_lookup) else ())
        self.route = self.route_labels
        self.drawn_line = tuple((self.network.node(node_id).x,
                                 self.network.node(node_id).y)
                                for node_id in self.route_labels)
        self.fitted_path = path
        self.snapped_path = ()
        self.snapped_nodes = ()
        self.start_node = self.network.node(self.route_labels[0])
        self.goal_node = self.network.node(self.route_labels[-1])
        self.start_pose = path[0]
        self.goal = path[-1]
        self._initial_from_route = False
        self._paint("set_auto_candidates", self.auto_candidates, key)
        self._paint("set_route", self.route)
        self._paint("set_drawn_line", ())
        self._paint("set_fitted", ())
        self._paint("set_snapped", ())
        self._paint("set_start", self.start_pose, self.start_node.id)
        self._paint("set_goal", self.goal)
        self._paint("set_initial", self.start_pose)
        if shown:
            for candidate_key in PLANNER_KEYS:
                self.__dict__["auto_" + candidate_key].config(
                    state="normal" if self.auto_candidates.get(candidate_key)
                    else "disabled")
        auto_initial = self._try_auto_initial_pose(notice=False)
        if shown:
            self._update_style_ui()
        tail = ("；已按起点自动标定，等雷达确认定位后点「▶ 开始导航」"
                if auto_initial else
                "；启动定位后会自动按起点标定，再点「▶ 开始导航」")
        prefix = "自主规划完成，已选择" if planning_finished else "已切换为"
        self._notice(
            "%s %s：%d 个路网节点，%.2f m，下发 %d 点%s。" % (
                prefix, PLANNER_LABELS[key], len(self.route_labels),
                self.auto_lengths.get(key, 0.), len(path), tail))
        return True

    def reset_auto_plan(self):
        active = (self.route_kind == "auto" or self.auto_start is not None
                  or bool(self.auto_candidates) or self._auto_plan_pending)
        if not active:
            return self._notice("当前没有待处理的自主规划。")
        self._cancel_auto_plan(clear_route=True, notice=False)
        self._update_style_ui()
        self._notice("已清除自主规划，请重新点起点和终点。")
        return True

    def _cancel_auto_plan(self, clear_route=False, notice=True):
        """作废后台结果并清空两次点选；切换规划方式时也会调用。"""
        self._auto_plan_token += 1
        self._auto_plan_pending = False
        self.auto_start = None
        self.auto_goal = None
        self.auto_start_node = None
        self.auto_goal_node = None
        self.auto_candidates = {}
        self.auto_routes = {}
        self.auto_lengths = {}
        self.auto_failures = {}
        self.auto_selected = None
        choice = self.__dict__.get("auto_choice")
        if choice is not None:
            choice.set("")
        for key in PLANNER_KEYS:
            name = "auto_" + key
            button = self.__dict__.get(name)
            if button is not None:
                button.config(state="disabled")
        self._paint("set_auto_candidates", {}, None)
        if clear_route:
            self._clear_route()
        elif not self._busy():
            self._paint("set_start", None)
            self._paint("set_goal", None)
        if notice:
            return self._notice("已取消本次自主规划。")
        return None

    def _can_draw(self):
        """「启用导航」整条链路跑完之前不允许绘制。

        画线会立刻提交初始位姿；如果 start 还没完成，车端只能把它排进 30 秒
        过期的队列，画得越早越容易在「已排队」和「未就绪」之间反复。等链路
        走完（连接 + 启动定位就绪）再画，种子能直接生效。
        """
        if not self._auto_in_progress():
            return True
        self._notice("正在启用导航（载入 / 连接 / 启动中），等流程完成后再绘制路线。")
        return False

    def on_draw(self, points):
        """抬笔即完成拟合与规划：无需起点/目标/确认按钮。

        再画一条即替换旧路线；过短/无效的绘制只提示，不毁掉已有路线。
        """
        if self._auto_in_progress():
            self._notice("正在启用导航，请等流程完成后再绘制路线。")
            return False
        if self._busy():
            return self._notice("导航正在运行，请先停止再绘制路线。", True)
        try:
            stroke = clean_stroke(points)
        except ValueError as exc:
            return self._notice("绘制线路无效：%s" % exc, True)
        return self._apply_stroke(stroke)

    def _apply_dotted(self, points, label="已打点", labels=()):
        """打点路线只检查中心线；圆角和直线均不做车身扫掠。"""
        ok, reason = validate_stroke(points)
        if not ok:
            return self._notice(reason, True)
        if not self.bundle:
            return self._notice("请先导入地图，再打点规划路线。", True)
        try:
            labels = tuple(labels or ())
            if labels and len(labels) != len(points):
                raise ValueError("打点标号与坐标数量不一致")
            checkpoints = (checkpoints_for_nodes(self.network, (i for i in labels if i is not None))
                           if callable(getattr(self.network, "node", None)) else ())
            nav_cfg = (self.task_config() or {}).get("navigation") or {}
            path = smooth_road_path(dotted_path_on_network(points, labels, self.network),
                                    points, fixed=fixed_junctions(self.network, labels),
                                    corner_radius=nav_cfg.get("corner_radius", .05),
                                    centerline_only=True, grid=self._route_grid())
        except (ValueError, TypeError) as exc:
            return self._notice("打点线路无法下发：%s" % exc, True)
        self._clear_route()
        self._clear_error()
        self.route_kind = "dots"
        self.route_labels = labels
        self.route_checkpoints = checkpoints
        self.drawn_line = tuple((float(x), float(y)) for x, y in points)
        self.fitted_path = path
        if labels and labels[0] is not None and labels[0] == labels[-1]:
            self._task().loop_length = sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))
        self.snapped_path = ()
        self.snapped_nodes = ()
        xg, yg = points[-1]
        self.start_pose = path[0]
        self.goal = path[-1]
        self._initial_from_route = False
        # 打点路线已经由路网曲线路径表达；原始相邻点折线只是数据来源，
        # 不能再显示成灰色直线，否则会穿过曲线看起来像多出一条直弦。
        self._paint("set_drawn_line", ())
        self._paint("set_fitted", path)
        self._paint("set_snapped", ())
        self._paint("set_start", self.start_pose)
        self._paint("set_goal", self.goal)
        self._paint("set_initial", self.start_pose)
        self._paint("set_dots", self._route_dot_display(), final=True)
        auto_initial = self._try_auto_initial_pose(notice=False)
        chain = " → ".join(
            "%d·%s" % (index + 1, "#%s" % node if node is not None else "?")
            for index, node in enumerate(labels)) or "按标号顺序"
        tail = ("；已按起点自动标定，等雷达确认定位后点「▶ 开始导航」" if auto_initial
                else "；启动定位后会自动按起点标定，再点「▶ 开始导航」")
        path_length = sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))
        self._notice("%s %.2f m：%s，沿线网下发 %d 点（不重规划），目标 %.2f, %.2f m%s。"
                     % (label, path_length, chain, len(path), xg, yg, tail))
        return True

    def _apply_stroke(self, stroke, label="已绘制", *, from_archive=False):
        """手绘 / 加载存档共用：校验 → 曲线平滑 → 标定。

        贴合路网的吸附已移除：路线按实际点列下发，不再用最短路重规划。
        """
        ok, reason = validate_stroke(stroke)
        if not ok:
            return self._notice(reason, True)
        if not self.bundle:
            return self._notice("请先导入地图，再绘制路线。", True)
        if not from_archive and any(not valid_target(self.bundle, x, y) for x, y in stroke):
            return self._notice("绘制线路经过障碍或未知区域，请沿空闲区域重画。", True)
        try:
            fitted = fit_stroke(stroke)
            if from_archive:
                check_centerline(fitted, self._route_grid())
        except (ValueError, OverflowError) as exc:
            return self._notice("绘制线路无法下发：%s" % exc, True)
        # 新路线确认可用后才丢弃上一轮：避免误触短线条把已画好的路线清掉。
        self._clear_route()
        self._clear_error()
        self.route_kind = "stroke"
        self._loaded_stroke = from_archive
        self.drawn_line = stroke
        self.fitted_path = fitted
        self.snapped_path = ()
        self.snapped_nodes = ()
        # 线段首尾即导航起点与目标；起始朝向取起始线段方向，不再让用户手动标定。
        (x0, y0), (x1, y1) = stroke[0], stroke[1]
        (xg, yg), (xp, yp) = stroke[-1], stroke[-2]
        self.start_pose = (float(x0), float(y0), math.atan2(y1 - y0, x1 - x0))
        self.goal = (float(xg), float(yg), math.atan2(yg - yp, xg - xp))
        self._initial_from_route = False
        self._paint("set_drawn_line", stroke)
        self._paint("set_fitted", fitted)
        self._paint("set_snapped", ())
        self._paint("set_start", self.start_pose)
        self._paint("set_goal", self.goal)
        self._paint("set_initial", self.start_pose)
        auto_initial = self._try_auto_initial_pose(notice=False)
        tail = ("；已按起点自动标定，等雷达确认定位后点「▶ 开始导航」" if auto_initial
                else "；启动定位后会自动按起点标定，再点「▶ 开始导航」")
        self._notice("%s %.2f m：下发 %d 点（按实际绘制线，不再贴合路网），目标 %.2f, %.2f m%s。"
                     % (label, stroke_length(stroke), len(fitted), xg, yg, tail))
        return True

    # -- 路线存档 ---------------------------------------------------------------
    ROUTE_VERSION = 1

    def close_route(self):
        if self._busy() or self._auto_in_progress() or self._auto_plan_pending:
            return self._notice("请在规划完成、停止导航后再闭合路线。", True)
        task, network = self._task(), self.network
        source = self.fitted_path
        try:
            closure = preview_closure(network, self.route_labels, self.drawn_line)
            grid = self._route_grid()
            radius = self.task_config().get("navigation", {}).get("corner_radius", .05)
            preferred = closure.preferred_gate(network)
            labels = confirm_closure(
                self.ctx.root, closure, preferred,
                lambda seq: closure_path(network, seq, grid, radius))
            if not labels:
                return False
            if (self._task() is not task or network is not self.network
                    or source is not self.fitted_path or self._busy() or self._auto_in_progress()):
                raise ValueError("预览期间车辆或路线已变化，请重新预览")
            points = tuple(network.node(i).pose[:2] for i in labels)
            return self._apply_dotted(points, label="已闭合", labels=labels)
        except ValueError as exc:
            return self._notice("无法闭合路线：%s" % exc, True)

    def _routes_dir(self):
        return self.ctx.save_dir("导航路线")

    def _route_map_key(self):
        """存档按地图区分：换图后不会把另一张图的线套上来。"""
        path = str(getattr(self.bundle, "source_path", "") or "")
        return os.path.abspath(path) if path else ""

    def _route_map_matches(self, saved_map, current):
        if not saved_map or not current:
            return True
        if not isinstance(saved_map, str):
            return False
        return Path(self._resolve_path(saved_map)) == Path(current)

    def _selected_route_path(self, vehicle_id=None):
        vid = vehicle_id or self._task().vehicle_id
        files = self.__dict__.get("_selected_route_files") or {}
        return str(files.get(vid) or "")

    def _selected_route_display(self, vehicle_id=None):
        path = self._selected_route_path(vehicle_id)
        return os.path.basename(path) if path else "未选择"

    def select_planned_route(self, path=None):
        """只选择本地路线文件；点击「应用路线」前不改动当前路线。"""
        if self._auto_in_progress():
            return self._notice("正在启用导航，等流程完成后再选择路线。", True)
        if self._busy():
            return self._notice("导航正在运行，请先停止再选择路线。", True)
        vehicle_id = self._task().vehicle_id
        if path is None:
            selected = self._selected_route_path(vehicle_id)
            folder = (os.path.dirname(selected)
                      if selected and os.path.isdir(os.path.dirname(selected))
                      else self._routes_dir())
            if not os.path.isdir(folder):
                folder = os.path.join(APP_DIR, "savedMap")
            try:
                path = filedialog.askopenfilename(
                    parent=self.ctx.root,
                    title="选择已规划路线",
                    initialdir=folder,
                    filetypes=[("路线文件", "*.json"), ("所有文件", "*.*")],
                )
            except Exception as exc:
                return self._notice("选择路线失败：%s" % exc, True)
        if not path:
            return False
        path = os.path.abspath(os.fspath(path))
        files = self.__dict__.get("_selected_route_files")
        if files is None:
            files = self._selected_route_files = {}
        files[vehicle_id] = path
        variable = self.__dict__.get("route_file_var")
        if variable is not None:
            variable.set(os.path.basename(path))
        self.ctx.log("选择已规划路线：%s" % path)
        self._notice("已选择已规划路线：%s；点击「应用路线」载入到当前地图。"
                     % os.path.basename(path))
        return True

    def apply_selected_route(self):
        """应用已选择文件并停在待发车状态；真正行驶仍由开始导航触发。"""
        path = self._selected_route_path()
        if not path:
            return self._notice("请先点「选择已规划路线…」选择一份路线文件。", True)
        if not self.load_route(path):
            return False
        self.ctx.log("应用已规划路线：%s" % path)
        self._notice("已应用已规划路线：%s；确认定位就绪后点击「▶ 开始导航」。"
                     % os.path.basename(path))
        return True

    def save_route(self, name=None):
        """把当前路线存成一份可复用的档案（点 + 起点/目标，按地图区分）。"""
        if not self._route_ready():
            return self._notice("还没有路线，先画一条再保存。", True)
        if name is None:
            default = "路线 %s" % datetime.now().strftime("%m%d_%H%M")
            try:
                name = simpledialog.askstring("保存路线", "路线名称：", initialvalue=default,
                                              parent=self.ctx.root)
            except Exception:
                name = default
        name = str(name or "").strip()
        if not name:
            return self._notice("已取消保存路线。")
        auto_route = self.route_kind == "auto" and bool(self.fitted_path)
        source = self.fitted_path if auto_route else self.drawn_line
        if auto_route:
            source = tuple((point[0], point[1]) for point in self.fitted_path)
            length = sum(math.dist(a[:2], b[:2])
                         for a, b in zip(self.fitted_path, self.fitted_path[1:]))
        else:
            length = stroke_length(self.drawn_line)
        payload = dict(
            version=self.ROUTE_VERSION, name=name, map=self._startup_path(self._route_map_key()),
            vehicle=self.task_vehicle_id,
            created_at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            length=round(length, 3),
            kind=self.route_kind,
            snap=False,
            stroke=[[round(float(x), 4), round(float(y), 4)] for x, y in source])
        if self.route_kind in ("dots", "auto"):
            payload["labels"] = [None if value is None else int(value)
                                 for value in self.route_labels]
        if auto_route:
            payload["algorithm"] = self.auto_selected
        safe = "".join(ch if ch not in '\\/:*?"<>|' else "_" for ch in name).strip() or "route"
        path = os.path.join(self._routes_dir(), safe + ".json")
        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, ensure_ascii=False, indent=1)
        except OSError as exc:
            return self._notice("保存路线失败：%s" % exc, True)
        self.ctx.log("路线已存档：%s" % path)
        self._notice("路线已保存：%s（%.2f m）。" % (name, payload["length"]))
        return True

    def saved_routes(self):
        """列出与当前地图匹配的存档；换图后旧图的线不会出现在菜单里。"""
        folder = self._routes_dir()
        current = self._route_map_key()
        routes = []
        try:
            names = sorted(os.listdir(folder))
        except OSError:
            return routes
        for filename in names:
            if not filename.endswith(".json"):
                continue
            path = os.path.join(folder, filename)
            try:
                with open(path, encoding="utf-8") as handle:
                    data = json.load(handle)
            except (OSError, ValueError):
                continue
            if not isinstance(data, dict) or len(data.get("stroke") or []) < 2:
                continue
            if not self._route_map_matches(data.get("map"), current):
                continue
            routes.append(dict(path=path, name=str(data.get("name") or filename[:-5]),
                               when=str(data.get("created_at") or ""),
                               length=float(data.get("length") or 0.)))
        routes.sort(key=lambda item: item["when"], reverse=True)
        return routes

    def _choose_route(self):
        """弹出存档菜单；选中即按当前地图重新校验并还原原来的规划方式。"""
        routes = self.saved_routes()
        if not routes:
            return self._notice("还没有可选路线：先画一条并点「保存路线」。", True)
        menu = tk.Menu(self.btn_load_route, tearoff=False, bg=theme.PANEL_2, fg=theme.TEXT,
                       activebackground=theme.BORDER, activeforeground=theme.TEXT,
                       font=theme.FONT_SMALL)
        for item in routes:
            label = item["name"]
            if item["length"]:
                label += "  %.2f m" % item["length"]
            if item["when"]:
                label += "  %s" % item["when"][5:16]
            menu.add_command(label=label, command=lambda p=item["path"]: self.load_route(p))
        try:
            menu.tk_popup(self.btn_load_route.winfo_rootx(),
                          self.btn_load_route.winfo_rooty() + self.btn_load_route.winfo_height())
        finally:
            menu.grab_release()

    def load_route(self, path):
        """加载存档；打点与自主路线按当前工程重新构建、校验圆角。"""
        if self._auto_in_progress():
            return self._notice("正在启用导航，等流程完成后再加载路线。", True)
        if self._busy():
            return self._notice("导航正在运行，请先停止再加载路线。", True)
        try:
            with open(path, encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError) as exc:
            return self._notice("读取路线失败：%s" % exc, True)
        if not isinstance(data, dict) or len(data.get("stroke") or []) < 2:
            return self._notice("这条路线没有有效的绘制点。", True)
        saved_map = str(data.get("map") or "")
        current = self._route_map_key()
        if not self._route_map_matches(saved_map, current):
            return self._notice("这条路线是在另一张地图上画的（%s），请先载入那张地图。"
                                % os.path.basename(saved_map), True)
        try:
            stroke = tuple((float(point[0]), float(point[1])) for point in data["stroke"])
        except (TypeError, ValueError, IndexError):
            return self._notice("路线文件格式不正确。", True)
        self.ctx.log("加载路线：%s" % path)
        if str(data.get("kind") or "stroke") == "dots":
            # 从标号点重新构建，不对上一次的圆角重复平滑。
            labels = tuple(data.get("labels") or ())
            return self._apply_dotted(stroke, label="已加载", labels=labels)
        if str(data.get("kind") or "stroke") == "auto":
            labels = tuple(data.get("labels") or ())
            return self._apply_loaded_auto(
                labels, str(data.get("algorithm") or "hybrid"))
        return self._apply_stroke(stroke, label="已加载", from_archive=True)

    def _apply_loaded_auto(self, labels, algorithm):
        """还原沿有向路网生成的自主路线，并重新校验所有方向边。"""
        if self.network is None:
            return self._notice("这条自主路线依赖有向路网，请先导入对应路网。", True)
        try:
            labels = tuple(int(node_id) for node_id in labels)
        except (TypeError, ValueError, OverflowError):
            return self._notice("自主路线存档的节点编号无效。", True)
        if len(labels) < 2:
            return self._notice("自主路线存档缺少起终点节点。", True)
        algorithm = algorithm if algorithm in PLANNER_LABELS else "hybrid"
        try:
            route = route_from_nodes(self.network, labels, algorithm, grid=self._route_grid())
        except (ValueError, TypeError) as exc:
            return self._notice("自主路线无法还原：%s" % exc, True)
        self._clear_route()
        start_node, goal_node = self.network.node(labels[0]), self.network.node(labels[-1])
        self.auto_start = (start_node.x, start_node.y)
        self.auto_goal = (goal_node.x, goal_node.y)
        self.auto_start_node = start_node.id
        self.auto_goal_node = goal_node.id
        self.auto_candidates = {algorithm: route.path}
        self.auto_routes = {algorithm: route}
        self.auto_lengths = {algorithm: route.length}
        self.auto_failures = {}
        return self._select_auto_candidate(algorithm, planning_finished=True)

    def _clear_route(self):
        """短线条重画/换工程/重置共用：清掉本车全部线路与旧规划状态。"""
        # 作废沙盘那条可能还没回来的规划：迟到结果不得再把旧路线贴回地图。
        self.sandbox.invalidate_plan()
        self._task().loop_length = None
        self._task().loop_progress = {}
        self._loaded_stroke = False
        self.drawn_line = ()
        self.fitted_path = ()
        self.snapped_path = ()
        self.snapped_nodes = ()
        self.route_labels = ()
        self.route_checkpoints = ()
        self._task().stop_traffic_checkpoint()
        # 未完成的打点链也属于「路线状态」：换工程/重置/保存配置时一并清掉。
        self.dot_chain.clear()
        self._auto_plan_token += 1
        self._auto_plan_pending = False
        self.auto_start = None
        self.auto_goal = None
        self.auto_start_node = None
        self.auto_goal_node = None
        self.auto_candidates = {}
        self.auto_routes = {}
        self.auto_lengths = {}
        self.auto_failures = {}
        self.auto_selected = None
        if self.shows(self._task()):
            choice = self.__dict__.get("auto_choice")
            if choice is not None:
                choice.set("")
            for key in PLANNER_KEYS:
                name = "auto_" + key
                button = self.__dict__.get(name)
                if button is not None:
                    button.config(state="disabled")
        self.goal = None
        self._planned_goal = None
        self._navigate_after_plan = None
        self.route = ()
        self.start_pose = None
        self.start_node = self.goal_node = None
        self._initial_from_route = False
        for name, value in (("set_drawn_line", ()), ("set_fitted", ()),
                            ("set_snapped", ()), ("set_plan", []),
                            ("set_route", ()), ("set_goal", None),
                            ("set_initial", None), ("set_dots", ())):
            self._paint(name, value)
        self._paint("set_auto_candidates", {}, None)
        self._paint("set_start", None)
        # 立即删掉画布上的旧线，不等下一帧重绘。
        panel = self.__dict__.get("map_panel")
        if panel is not None:
            panel.clear_route_overlays()

    def _launch_points(self, points):
        """把规划线接入车端当前定位，满足 _check_road 的首点校验。

        车端 RoadRuntime._check_road 要求 path[0] 与当前位姿 ≤ 6 cm、朝向差
        ≤ 1.4 rad。打点/绘制的首点可能与 AMCL 收敛后的定位有偏差，
        也会偏离绘制起点；直接下发必然报「路径起点与当前定位不一致」。
        """
        snapshot = self.model.snapshot()
        pose = snapshot.get("pose")
        current = None
        if pose and not snapshot.get("pose_stale") and len(pose) >= 3 \
                and all(math.isfinite(v) for v in pose[:3]):
            current = (float(pose[0]), float(pose[1]), float(pose[2]))
        elif self.start_pose:
            current = self.start_pose
        if current is None:
            return points, "无可用当前定位，按原规划线"
        gap = math.dist(current[:2], points[0][:2])
        heading = math.atan2(math.sin(current[2] - points[0][2]),
                             math.cos(current[2] - points[0][2]))
        if gap <= .02 and abs(heading) <= .05:
            return points, "首点已对齐当前定位"
        # 接入段首点严格等于当前位姿（含朝向），再按 2.5 cm 插值接到规划线。
        connector = interpolate((current, (points[0][0], points[0][1], current[2])),
                                step=.025)
        merged = tuple(connector[:-1]) + tuple(points)
        note = "已从当前定位接入 %.2f m（朝向差 %.0f°）" % (gap, math.degrees(abs(heading)))
        try:
            return checked_path(merged), note
        except ValueError:
            return points, "接入段校验失败，按原规划线"

    def _loop_options(self, points):
        task = self._task()
        if task.loop_mode == "once" and not task.loop_length:
            return {}, None
        if task.route_kind not in ("dots", "auto") or not task.loop_length:
            raise ValueError("请先对带编号的路线执行「闭合路线」")
        laps = 1
        if task.loop_mode == "forever":
            laps = 0
        elif task.loop_mode == "count":
            raw = task.loop_count.strip()
            if not raw.isdecimal() or len(raw) > 4 or not 1 <= int(raw) <= MAX_LAPS:
                raise ValueError("指定圈数须为 1 到 %d 的整数" % MAX_LAPS)
            laps = int(raw)
        closure = preview_closure(self.network, self.route_labels, self.drawn_line)
        if closure.changes or self.route_labels[0] not in closure.gates:
            raise ValueError("请重新点「闭合路线」确认计圈节点和方向边")
        if math.dist(points[0][:2], self.fitted_path[0][:2]) > .15:
            raise ValueError("请将小车放在计圈节点附近，并确认定位与朝向")
        loop = LoopRoute(self.fitted_path, None, laps)
        signals = loop_signals(self.network, self.route_labels, self.drawn_line, self.fitted_path, loop)
        return dict(laps=laps, loop_start=len(points)-len(self.fitted_path)), signals

    def launch_route(self):
        """「▶ 开始导航」：复核当前定位接入段，直接下发预览的路线。"""
        points = self.fitted_path
        if not points:
            return self._notice("请先在地图上绘制一条路线，再点开始导航。", True)
        try:
            points = checked_path(points)
        except ValueError as exc:
            return self._notice("规划线路无法下发：%s，请重新绘制。" % exc, True)
        blockers = self.ready_blockers()
        if blockers or self._busy():
            return self._notice("导航尚未就绪：" + "；".join(blockers or ["请停止当前导航"]), True)
        points, connect_note = self._launch_points(points)
        try:
            options, cycle = self._loop_options(points)
        except ValueError as exc:
            return self._notice(str(exc), True)
        project = self.sandbox.project
        # 发车前把关键参数记进日志，现场「一闪而过」时仍可事后定位。
        self.ctx.log("沙盘导航：发车诊断 points=%d 首点=%s 末点=%s project=%r blockers=%r 接入=%s"
                     % (len(points), tuple(round(v, 3) for v in points[0]),
                        tuple(round(v, 3) for v in points[-1]),
                        (project.metadata.get("id") if project else None),
                        blockers, connect_note))
        if project is None:
            return self._notice("请先导入沙盘工程，才能沿绘制路线行驶。", True)
        centerline_only = self.route_kind in ("dots", "auto") or self._loaded_stroke
        if centerline_only:
            # 接入段在预览时尚不存在，与最终线路一起复查底图障碍物。
            try:
                check_centerline(points, self._route_grid())
            except ValueError as exc:
                return self._notice("发车前检查失败：%s" % exc, True)
        nav_cfg = self.task_config().get("navigation", {})
        cost = max(253, min(254, int(nav_cfg.get("sandbox_pass_cost", 254))))
        # verify_path 是可选的整车扫掠预检，不是行驶中的动态避障。
        verify = not centerline_only and bool(nav_cfg.get("sandbox_verify_path", False))
        self._stop_requested = False
        checkpoints = self.route_checkpoints if self.route_kind in ("dots", "auto") else ()
        profile = None
        if self.route_kind in ("dots", "auto"):
            profile = turn_profile(self.network, self.route_labels, self.drawn_line, self.fitted_path)
            if profile:
                # _launch_points only prepends the live localization connector.
                profile = "?" * (len(points) - len(self.fitted_path)) + profile
        checkpoint_active = False
        task = self._task()
        task.loop_progress = {}
        task.loop_signals = cycle if cycle and cycle[0] else None
        if options:
            checkpoints = checkpoints_for_nodes(self.network, self.route_labels[:-1])
        if checkpoints:
            try:
                checkpoint_active = self.start_traffic_checkpoint(checkpoints)
            except Exception as exc:
                return self._notice("红绿灯检查点识别无法启动，已取消发车：%s" % exc, True)
        if not self.session.submit("follow_path", points, turn_profile=profile,
                                   project_id=project.metadata.get("id"),
                                   pass_cost=cost, verify_path=verify, **options):
            if checkpoint_active:
                self.stop_traffic_checkpoint()
            return self._notice("导航请求未提交，服务正忙；请重试。", True)
        if not checkpoint_active and not (options and checkpoints):
            self.stop_traffic_checkpoint()
        self.begin_cruise()
        self._clear_error()
        self._notice("已下发绘制路线（%d 点），车辆开始沿规划线行驶。" % len(points))
        return True

    def select_pose(self, mode, x, y, yaw):
        if self._busy():
            return self._notice("请先停止当前导航，再修改目标或定位。", True)
        if mode == "network":
            return self._network_click(float(x), float(y))
        if not self.bundle or not valid_target(self.bundle, x, y) or not math.isfinite(yaw):
            return self._notice("请选择地图内的空闲区域；障碍物和未知区域不能作为位置。", True)
        pose = float(x), float(y), float(yaw)
        if mode == "start":
            node = self._road_node(x, y, "起点")
            if node is None:
                return
            pose = (float(node.x), float(node.y), 0. if node.yaw is None else float(node.yaw))
            self.start_pose, self.start_node = pose, node
            self._paint("set_start", pose, node.id)
            self._preview_route()
            return
        if mode == "initial":
            remote = self.session.snapshot() if self.session else {}
            if not self.engaged or not remote.get("running") or self.motion_in_use_here():
                return self._notice("先启动导航定位，并停止其他运动，再标定当前位置。", True)
            if self.session.submit("initial_pose", *pose):
                self._reset_pose()
                # 手动标定过的位置就是车的真实位置，点「开始导航」时不能再被
                # 路线起点覆盖：起点是「路线该从哪开始」，不是「车现在在哪」。
                # 覆盖会把 AMCL 拽到错误坐标，再慢慢漂回真实位置，期间 Nav2
                # 按错位姿算接入段，现场表现就是「雷达定位在动、车一步不走」。
                self._initial_from_route = True
                self._paint("set_initial", pose)
                self._paint("set_plan", [])
                self._notice("已发送当前位置和朝向，等待雷达定位确认；已回到路线绘制。")
                if self.mode.get() == "initial":
                    self._exit_temporary_mode(notice=False)
        else:
            if self.network is not None:
                node = self._road_node(x, y, "目标")
                if node is None:
                    return
                self.goal_node = node
                if self.start_node is None:
                    self._paint("set_goal", (node.x, node.y,
                                             0. if node.yaw is None else float(node.yaw)))
                    if self.sandbox.project:
                        self.sandbox.plan()
                        return
                    self._notice("目标：节点 %d；再点一个标记起点节点即可推演路网路径。" % node.id)
                    return
                self.route = ()
                self._paint("set_plan", [])
                self._preview_route()
                return
            self.goal_node = None
            self.goal = pose
            self._planned_goal = None
            self._paint("set_goal", pose)
            self._paint("set_plan", [])
            self._notice("目标：%.2f, %.2f m / %.0f°；可预览路径或点击开始导航。" %
                         (pose[0], pose[1], math.degrees(pose[2])))
            if self._ready():
                self.plan()

    def ready_blockers(self):
        """Return the human-readable reasons the start button cannot run yet."""
        reasons = []
        remote = self.session.snapshot() if self.session else {}
        scan, now = self.monitor.snapshot(), time.monotonic()
        state = self.task_state().snapshot()
        if not self.session:
            reasons.append("尚未连接导航服务（点“连接 / 检查”）")
        elif not remote.get("connected"):
            reasons.append("SSH 已断开，请重新连接")
        if not remote.get("running"):
            reasons.append("导航定位未启动（点“启动导航定位”）")
        elif not remote.get("ready"):
            # 车端已经给了具体项：直接报出来，避免只有一句笼统的「未就绪」。
            detail = ready_reason_text(remote.get("ready_reasons"))
            reasons.append("车端定位未就绪（%s）" % detail if detail
                           else "车端定位未就绪（等待按绘制路线起点自动标定后的雷达确认）")
        if not state.get("ws_connected"):
            reasons.append("ROS 未连接")
        # 画面与录像不再是导航前置条件：车端 Nav2 自己跑，PC 画面只用于录像和
        # 显示。相机断流时继续导航，只影响录像内容，避免把显示故障变成停车。
        if scan.get("error") or now - scan.get("received_at", 0) >= .8:
            reasons.append("雷达数据未就绪")
        if self.motion_in_use_here():
            reasons.append("其他功能正在占用底盘")
        return reasons

    def _ready(self):
        return not self.ready_blockers()

    def _cancel_if_not_ready(self):
        blockers = self.ready_blockers()
        if not blockers:
            self._ready_miss_since = 0.
            return False
        now = time.monotonic()
        # 定位、里程计映射出的车端 readiness 和 PC 雷达流都可能只是短暂抖动。
        # 车端运行时已经零速停车并保留路线，PC 端必须继续等待恢复，不能用
        # stop/cancel 把车端刚保留下来的目标作废。
        recoverable = all(text.startswith(self.RECOVERABLE_BLOCKERS) for text in blockers)
        if recoverable:
            if not self._ready_miss_since:
                self._ready_miss_since = now
            return False
        self._ready_miss_since = 0.
        detail = "；".join(blockers)
        self._stop_vehicle()
        self._notice("导航已取消：" + detail, True)
        return True

    def plan(self):
        if self.sandbox.project is not None:
            return self.sandbox.plan(preview_start=self.start_pose)
        if not self.goal or not self._ready() or self._busy():
            self._notice("规划未就绪：请先导入地图、启动服务、确认定位并标记空闲目标。", True)
            return False
        if self.route:
            # Preview the planner's own path from the chosen road node: plan only
            # computes a path and never grants motion.
            accepted = self.session.submit("plan", *self.goal, start=self.start_pose)
        else:
            accepted = self.session.submit("plan", *self.goal)
        if accepted:
            self._notice("正在计算可通行路径…")
        return accepted

    def navigate(self):
        if self.network is not None:
            return self.sandbox.plan(launch=True)
        if not self.plan():
            return False
        self._stop_requested = False
        self._navigate_after_plan = self.goal
        return True

    def _stop_vehicle(self):
        """只停「当前操作那台车」的导航；别的车的导航继续。"""
        session = self.session
        if session is not None and not session.snapshot().get("connected"):
            # 连接已断时再发 cancel 只会立刻失败一次，然后回到 _handle_event
            # 又发一次（见 _abandon_navigation）；直接退役，等 2 秒运动租约。
            return self._abandon_navigation("车端连接已断开", notice=False)
        self.sandbox.stop()
        self.end_cruise()
        self._navigate_after_plan = None
        self._stop_requested = True
        if session:
            session.request_cancel()
        self.ctx.stop_base(self._motion_target or self.task_vehicle_id)

    def _abandon_navigation(self, detail, *, notice=True):
        """车端不可达时退役会话，不再重试停止。

        停止/取消失败后如果继续走 ``_stop_vehicle``，会立刻再发一次 cancel；
        失败后事件又回到 ``_handle_event``，再次调用 ``_stop_vehicle``，形成
        每秒数次的死循环：会话里始终有 cancel 在飞，``submit()`` 拒绝所有后
        续动作，固定错误提示刚被点掉又会被下一条同样的错误写回来。

        车端运动许可是 2 秒租约，撤销失败后到期也会自行停车；这里退役会话、
        发零速，让「启用导航」能用全新会话重连。
        """
        target = self._motion_target or self.task_vehicle_id
        self.sandbox.stop()
        self.end_cruise()
        self._navigate_after_plan = None
        self._stop_requested = True
        self.engaged = False
        self.ctx.stop_base(target)
        session, self.session = self.session, None
        if session is not None:
            session.close_async()
            self._retired_sessions.append(session)
        self._motion_target = ""
        self._reset_pose("车端连接已断开；点「启用导航」重新连接后再标定位置")
        if notice:
            self._notice("无法结束导航（%s）。车端运动租约 2 秒后自动停车；"
                         "点「启用导航」重新连接。" % detail, True)

    def stop_all(self):
        """停所有车的导航（顶部「停止全部」、关闭程序）。"""
        super().stop_all()

    def ros_subscriptions(self):
        return {"/tf": 100, "/tf_static": 0, "/scan_raw": 100}

    def realtime_ros_handlers_for(self, vehicle_id):
        """每台车自己的实时回调：雷达与 TF 都必须进各自的实例。"""
        task = self.__dict__["_nav"].get(vehicle_id)
        return {"/scan_raw": task.accept_scan,
                "/tf": task.accept_tf,
                "/tf_static": task.accept_tf_static}

    def reset_realtime_ros_for(self, vehicle_id):
        task = self.__dict__["_nav"].get(vehicle_id)
        return task.reset_realtime_ros

    def realtime_ros_handlers(self):
        # active 会话已由 realtime_ros_handlers_for 覆盖，避免同一帧处理两次。
        return {}

    def reset_realtime_ros(self):
        return None

    def on_ros_message(self, topic, msg, received_at):
        if self.closed or not self.engaged:
            return
        if topic in ("/tf", "/tf_static"):
            self.model.accept_tf(msg, received_at, static=topic == "/tf_static")
        elif topic == "/odom":
            self.model.accept_odom(msg, received_at)

    def on_activate(self):
        # 进入本页不再自动连接/启动定位；由主界面「启用导航」手动触发。
        self.active = True
        self._start_signal_receiver()

    def on_deactivate(self):
        self.active = False

    def on_vehicle_change(self):
        """切车只换界面：另一台车的导航实例继续跑，不在这里断开。"""
        self._bind_task(self._task())

    def _start_signal_receiver(self):
        enabled = getattr(self.ctx, "signal_listening_enabled", None)
        if callable(enabled) and not enabled():
            self._signal_start_error = ""
            return None
        factory = getattr(self.ctx, "signal_receiver", None)
        if not callable(factory):
            self._signal_start_error = "应用未提供广播接收器"
            return None
        try:
            receiver = factory()
            self.__dict__["_broadcast_receiver"] = receiver
            if not receiver.running and not receiver.start():
                self._signal_start_error = receiver.last_error or "广播监听启动失败"
                self.ctx.log("沙盘导航红绿灯广播：" + self._signal_start_error)
                return receiver
        except Exception as exc:
            self._signal_start_error = str(exc)
            self.ctx.log("沙盘导航红绿灯广播启动失败：" + str(exc))
            return None
        self._signal_start_error = ""
        return receiver

    def _signal_vehicles(self):
        """面板要显示的车：配置里的车按顺序，再补已连接但不在配置里的会话。"""
        rows, seen = [], set()
        for car in (self.ctx.cfg.get("cars") or []):
            vid = str(car.get("id") or "").strip()
            if vid and vid not in seen:
                seen.add(vid)
                rows.append((vid, car.get("name") or vid))
        registry = getattr(self.ctx.app, "registry", None)
        if registry is not None:
            for session in registry.all():
                if session.id not in seen:
                    seen.add(session.id)
                    rows.append((session.id, session.name or session.id))
        return rows

    @staticmethod
    def _signal_row_text(name, state):
        """一台车的检查点状态：红灯/绿灯/等待信号/未检测到红绿灯。

        ``state`` 为空表示当前既不在检查点、也没有可保留的最近灯态；
        只要拿到状态就按它自己的行驶方向显示（signal_color 已按轴取色）。
        """
        state = state or {}
        if not state:
            return "%s：未检测到红绿灯" % name, theme.TEXT_DIM
        color = state.get("signal_color")
        if color not in SIGNAL_NAMES:
            color = "red" if state.get("red") else (
                "green" if state.get("green") else None)
        if color in SIGNAL_NAMES:
            return "%s：%s" % (name, SIGNAL_NAMES[color]), SIGNAL_COLORS[color]
        if not state.get("signal_ready"):
            return "%s：等待信号" % name, theme.TEXT_DIM
        return "%s：未知" % name, theme.WARN

    def _signal_broadcast_text(self, receiver):
        """接收实况：未启动 / 未收到 / 最后一包时间 · 对端 · 包数。

        只描述接收侧的事实，不重复横向/纵向灯色（灯的判断在每台车那两行里）。
        """
        reason = self.__dict__.get("_signal_start_error") or ""
        if receiver is None:
            return ("信号：监听未启动" + ("（%s）" % reason if reason else ""), True)
        snap = receiver.snapshot()
        error = snap.get("error") or ""
        if error and not receiver.running:
            return ("信号：监听中断（%s）" % error, True)
        port = getattr(receiver, "port", 8765)
        packets = int(snap.get("packets") or 0)
        bad = int(snap.get("bad") or 0)
        age = snap.get("age")
        if not packets or age is None:
            return ("信号：未收到报文（UDP %s）" % port, True)
        peer = snap.get("peer") or "?"
        suffix = (" · 坏包 %d" % bad) if bad else ""
        if snap.get("stale"):
            return ("信号：已超时 %.1fs · %d 包%s\n%s"
                    % (age, packets, suffix, peer), True)
        return ("信号：%.1fs 前 · %d 包%s\n%s"
                % (age, packets, suffix, peer), False)

    def _render_signal_broadcast(self):
        if not hasattr(self, "signal_rows") or not hasattr(self, "signal_broadcast"):
            return
        receiver = self.__dict__.get("_broadcast_receiver")
        now = time.monotonic()
        listening = getattr(self.ctx, "signal_listening_enabled", None)
        listening = listening() if callable(listening) else True
        if (self.active and listening and now >= self._signal_retry_at
                and (receiver is None or not receiver.running)):
            receiver = self._start_signal_receiver() or receiver
            self._signal_retry_at = now + 3.
        rows = []
        for vid, (name, label) in self.signal_rows.items():
            state = self._task(vid).traffic_checkpoint_state() or {}
            shown = state if state.get("observing") else {}
            if shown:
                text, color = self._signal_row_text(name, shown)
                if not label.winfo_manager():
                    label.pack(fill="x", pady=(8, 0), before=self.signal_broadcast)
            else:
                text, color = "", theme.TEXT_DIM
                if label.winfo_manager():
                    label.pack_forget()
            rows.append((text, color))
            if label.cget("text") != text or label.cget("fg") != color:
                label.config(text=text, fg=color)
        broadcast_text, broadcast_warn = self._signal_broadcast_text(receiver)
        signature = (tuple(rows), broadcast_text, broadcast_warn)
        if signature == self._signal_signature:
            return
        self._signal_signature = signature
        self.signal_broadcast.config(
            text=broadcast_text,
            fg=theme.WARN if broadcast_warn else theme.TEXT_DIM)

    def on_background_tick(self, st):
        """每台车按自己的状态各 tick 一次；界面只显示当前那台。"""
        if self.closed:
            return
        self._ensure_frames()
        for _vid, task in list(self.__dict__["_nav"].items()):
            task.tick(self.ctx.state_for(task.vehicle_id).snapshot())
            # Hidden vehicles must keep their route checkpoint alive too.
            task.update_traffic_checkpoint()
            task.update_joint_avoidance()
        # 异步结果（地图/工程载入、会话事件）刚在上面消费完，再推进自动链路。
        self._pump_pending_after_stop()
        self._auto_start_step()

    def _tick_vehicle(self, st):
        """一台车的导航心跳：只在 _run() 的上下文里执行。"""
        if self.closed:
            return
        self._retired_sessions = [session for session in self._retired_sessions
                                  if session.snapshot().get("busy") or session.snapshot().get("motion_active")]
        if self._identity != self._car_identity():
            self._vehicle_replaced()
        connected = bool(st.get("ws_connected"))
        if self._was_connected and not connected:
            self.disconnect()
            self._notice("ROS 已断开，导航已取消；恢复连接后需重新手动启动。", True)
        self._was_connected = connected
        while True:
            try:
                generation, bundle, error = self._loads.get_nowait()
            except queue.Empty:
                break
            if generation != self._load_generation:
                continue
            self._loading = False
            if error:
                self._notice("地图导入失败：" + error, True)
            else:
                self._install_map(*bundle)
        if self.session:
            for event in self.session.drain():
                self._handle_event(event)
        self._drain_auto_plan_results()
        self.sandbox.on_background_tick()
        self._supervise_cruise()
        # 服务已起来但定位还没按绘制起点标定：车端偶尔回「地图与定位服务
        # 尚未激活」，隔几秒补一次，别让它变成一条一次性红字。
        if self.engaged and not self._initial_from_route and self.start_pose:
            self._retry_auto_initial_pose()
        if self._record and self._record.camera is not self.task_camera():
            self.finish()
            self._finish_record()
            self._notice("摄像头连接已更换，已结束本次导航；请等待新画面后重新启动定位。", True)
        if self._busy() and not self._stop_requested:
            self._cancel_if_not_ready()
        remote = self.session.snapshot() if self.session else {}
        status = dict(navigation_running=self._busy(),
                      navigation_status=remote.get("goal_state", "未启动") if self.engaged else "未启动")
        st.update(status)
        self.task_state().update(**status)
        if self._record and (not self.engaged and not remote.get("busy") and not remote.get("running")):
            self._finish_record()

    def _vehicle_replaced(self):
        """这台车的地址/接入方式变了：只结束它自己的导航会话。"""
        self._identity = self._car_identity()
        self.disconnect()
        self.goal = None
        self._paint("set_goal", None)
        self._paint("set_plan", [])
        self._paint("set_initial", None)
        self._notice("车辆连接已更换，这台车的导航已断开；请重新连接。", True)

    def _close_vehicle(self):
        """关闭一台车的导航：撤销车端目标并收尾录像。"""
        self.disconnect()
        self._finish_record()

    def _show_ready_hint(self):
        """Explain why the start button is grey, so the page never fails silently."""
        label = getattr(self, "ready_label", None)
        if label is None:
            return
        if self._busy():
            text = ""
        elif not self._route_ready():
            text = "开始导航不可用：请先在地图上绘制一条路线。"
        elif self._auto_in_progress():
            # 正在自动重试时不要再把「未连接/未启动」当结论摆在界面上：
            # 那是过程，不是最终错误，否则看起来像一直在报错。
            tries = sum((self._auto.get("tries") or {}).values())
            text = ("正在启用导航：" + ("已自动重试 %d 次，" % tries if tries else "")
                    + "载入地图 / 工程 → 连接 → 启动定位…")
        else:
            reasons = self.ready_blockers()
            text = ("开始导航暂不可用：" + "；".join(reasons) + "。") if reasons else ""
        if label.cget("text") != text:
            label.config(text=text)

    def _handle_event(self, event):
        if event.get("stale") or event.get("canceled"):
            return
        op, result, error = event["operation"], event.get("result") or {}, event.get("error")
        if error:
            if op == "initial_pose":
                self._initial_from_route = False
                if self.engaged and self.start_pose:
                    # 后面还有自动重试兜底：别把「还没激活」写成一次性结论。
                    self._notice("自动标定位置未提交（%s），稍后自动重试…" % error)
                    return
                # A rejected initial pose never justifies cancelling a healthy
                # session: the user only needs to click again once AMCL is up.
                self._notice("自动标定位置未提交：%s；可重新绘制路线或点「启用导航」重试。" % error, True)
                return
            if op in ("cancel", "stop"):
                # 停止/取消失败不能再走 _stop_vehicle：那会立刻再发一次 cancel，
                # 失败后回到这里，形成每秒数次的死循环（现场日志 381 条
                # 「cancel 失败：ChannelException(2, 'Connect failed')」）。
                self._abandon_navigation("%s：%s" % (op, error))
                return
            if op == "status":
                # 弱网下单次状态查询超时是常态：车端 docker exec 要排队，Wi-Fi
                # 也会丢包。原实现在这里直接 _stop_vehicle 并把整页置为未启用，
                # 一次抖动就等于一次「全面失效」。连续失败到上限才按断线处理，
                # 期间车端 2 s 租约仍由心跳独立维持。
                self._status_failures += 1
                if self._status_failures < self.STATUS_RETRY_LIMIT:
                    if self._status_failures > 1:
                        self._notice("网络不稳定，正在重试状态查询（%d/%d）"
                                     % (self._status_failures, self.STATUS_RETRY_LIMIT))
                    return
                self._status_failures = 0
            if op == "connect" and self._auto_in_progress():
                # 自动链路正在重试：退役这条连不上的会话让下一次 connect 重建，
                # 失败本身只当进度，不再叠红字。
                self._stop_vehicle()
                self._notice("连接车端失败，正在自动重试：%s" % error)
                return
            if op == "start" and self._auto_in_progress():
                # 车端偶尔回「地图与定位服务尚未激活」；重试期间不要走
                # _stop_vehicle（那会再发一次 cancel），也不用红字刷屏。
                self.engaged = False
                try:
                    self._auto.pop("start_at", None)
                    self._auto["start_error"] = error
                except AttributeError:
                    pass
                self._notice("启动导航定位失败，正在自动重试：%s" % error)
                return
            self._stop_vehicle()
            self._notice("%s 失败：%s" % (op, error), True)
            if op in ("start", "connect", "status"):
                self.engaged = False
                self.model.clear_map_pose()
                self._paint("set_localization", False, "定位服务未启动或连接失效，请查看上方状态")
            return
        # 任意一次成功的长连接交互都说明通道还活着：把偶发超时计数清掉。
        self._status_failures = 0
        if self._record:
            paths = result.get("temporary_paths") or result.get("remote_files") or []
            paths = [path for path in paths if path not in self._reported_paths]
            if paths:
                try:
                    self._record.event("车端导航临时文件", remote_paths=paths)
                    self._reported_paths.update(paths)
                    for path in paths:
                        self.ctx.log("车端导航临时文件：" + path)
                except OSError:
                    self._stop_vehicle()
        if op in ("navigate", "follow_path"):
            # 记住这次发车对应的目标：车端后续回报的 path 只属于它，
            # 重画后 _planned_goal 被清空，旧 path 就不会再贴回来。
            self._planned_goal = self.goal
            # 发车瞬间起算宽限期，并清掉上一段遗留的未就绪计时。
            self._launched_at = time.monotonic()
            self._ready_miss_since = 0.
        if op == "start":
            self.engaged = bool(result.get("running"))
            self._stop_requested = False
            # 新一次启动重新给自动标定重试计数。
            try:
                self._auto["pose_tries"] = 0
                self._auto["pose_retry_at"] = 0.
                self._auto.pop("start_at", None)
                self._auto.pop("start_error", None)
            except AttributeError:
                pass
            if not self._try_auto_initial_pose():
                self._notice("导航定位已启动；绘制路线后会自动按起点标定当前位置。")
        elif op == "connect":
            self._notice(result.get("detail", "检查完成，请导入地图并启动导航定位。"))
        elif op == "plan":
            target = event.get("target")
            if target is None or tuple(target) != self.goal:
                return
            path = result.get("path", [])
            self._paint("set_plan", path)
            self._planned_goal = self.goal if path else None
            pending, self._navigate_after_plan = self._navigate_after_plan, None
            self._notice("路径已规划，长度约 %.2f m。" % float(result.get("length", 0)))
            if pending and pending == self.goal and path and self._ready():
                if not self.session.submit("navigate", *pending):
                    self._notice("导航请求未提交，服务正在处理操作；请再次点击开始导航。", True)
        elif op == "initial_pose":
            if result.get("queued"):
                # 车端只是把位姿排进队列（AMCL 还没激活），并不代表已生效：
                # 解锁重试并续命计数，否则队列 30 秒过期后就再没人提交，
                # 界面会一直停在「车端定位未就绪」，等多久都不会好。
                self._initial_from_route = False
                try:
                    self._auto["pose_tries"] = 0
                    self._auto["pose_retry_at"] = 0.
                    self._auto["pose_queued"] = self._auto.get("pose_queued", 0) + 1
                except AttributeError:
                    pass
                self._notice("定位服务还在激活；初始位置已排队，会继续自动补交…")
            else:
                self._notice("当前位置已提交；等待雷达定位确认后即可开始导航。")
        elif op == "stop":
            self.engaged = False
            self._notice("导航服务已结束。")
        elif op == "cancel":
            self._notice("导航已取消；再次移动需点击开始导航。")
        elif op == "status" and not result.get("running", True):
            self.engaged = False
            self._notice("导航服务已停止；需手动重新启动定位。", True)
        if result.get("connected") is False:
            self.engaged = False
            self._stop_vehicle()
        if op in ("start", "status", "initial_pose", "stop"):
            self._accept_navigation_pose(event)
        if op == "status":
            self.sandbox.on_status(result)
            if (result.get("loop") and self._task().loop_length
                    and self._planned_goal == self.goal and not self._stop_requested):
                self._task().loop_progress = result["loop"]
        # goal/_planned_goal 同为 None 时原条件恒真，会把停止导航后的旧车端
        # 路径反复画回地图；只认「本轮确实发过车、目标未变」这一条，单看
        # _busy() 会在重画后把上一次执行的 path 贴到新路线旁边。
        if ("path" in result and op == "status" and self._route_ready()
                and self._planned_goal is not None and self._planned_goal == self.goal):
            self._paint("set_plan", result["path"])
        phase = result.get("goal_state")
        if phase and phase != self._last_goal_state:
            self._last_goal_state = phase
            if phase in ("succeeded", "canceled", "aborted", "error"):
                self._task().stop_traffic_checkpoint()
                self._task()._stop_cone_worker()
            labels = {"navigating": "正在前往目标", "succeeded": "已到达目标", "canceled": "导航已取消",
                      "aborted": "导航失败，车辆已停", "error": "导航异常，车辆已停",
                      "paused": "导航暂停，等待通行",
                      "joint_stopping": "联合避障停车中",
                      "joint_avoid": "视觉+雷达联合避障执行中",
                      "joint_resuming": "联合避障完成，接回剩余路线"}
            if phase in labels:
                detail = str(result.get("detail") or "").strip()
                text = labels[phase]
                if phase == "paused":
                    # 车端的 detail 已经写清是红灯还是障碍、距离多少。
                    text = detail or text
                elif phase in ("canceled", "aborted", "error") and detail and detail != text:
                    text = "%s：%s" % (text, detail)
                self._notice(text, phase in ("aborted", "error"))
                self._keyframe(phase)

    def _accept_navigation_pose(self, event):
        """Show the car-side map localization even if the UI missed a TF edge."""
        result = event.get("result") or {}
        now = time.monotonic()
        try:
            received_at = float(event.get("received_at", now))
            age = float(result.get("pose_age", 0.))
            valid_age = math.isfinite(age) and math.isfinite(received_at) and 0. <= age <= self.model.POSE_TIMEOUT
            valid_age = valid_age and 0. <= now - received_at + age <= self.model.POSE_TIMEOUT
            confirmed = self.engaged and result.get("localized") is True and valid_age
            accepted = confirmed and self.model.accept_map_pose(result.get("pose"), received_at-age,
                frame_id=result.get("pose_frame", "map"))
        except (TypeError, ValueError, OverflowError):
            accepted = False
        if accepted:
            self._paint("set_localization", True)
        else:
            self.model.clear_map_pose()
            detail = "请启动导航定位，并标定实际位置与朝向" if not self.engaged else "等待雷达确认定位；标定点不是实时位置"
            self._paint("set_localization", False, detail)

    def on_tick(self, st):
        if self.closed:
            return
        task = self._task()
        if not self.shows(task):
            self._bind_task(task)
        width = max(300, self.parent.winfo_width() - 30)
        self.status.config(text=self._status_text, fg=theme.ERR if self._status_error else theme.ACCENT,
                           wraplength=width)
        self.map_label.config(text=self._map_label_text)
        self.peer.config(text="当前车：%s" % self.car_config().get("host", ""))
        if hasattr(self, "sandbox_label"):
            joint = st.get("joint_avoid") or {}
            checkpoint = st.get("traffic_checkpoint") or {}
            if joint.get("requested") or joint.get("triggered"):
                self.sandbox_label.config(
                    text=joint.get("reason") or "视觉+雷达联合避障",
                    fg=theme.ERR if joint.get("requested") else theme.WARN)
            elif checkpoint.get("reason"):
                self.sandbox_label.config(
                    text=checkpoint["reason"],
                    fg=theme.ERR if checkpoint.get("blocked") else theme.WARN)
            else:
                self.sandbox_label.config(text=self.sandbox.text, fg=theme.TEXT_DIM)
        remote = self.session.snapshot() if self.session else {}
        # engaged / remote.running 是「定位服务已启动」的长期状态，不能拿来禁用
        # 配置入口。remote.busy 只在车端正处理前台操作时才算忙——后台每 0.5s
        # 一次的 status 轮询也会把 busy 置 True，照单全收按钮就会周期性变灰。
        foreground_busy = bool(remote.get("busy")) and remote.get("operation") != "status"
        config_busy = (self._loading or self._busy()
                       or remote.get("motion_active") or foreground_busy)
        self._set_button_state("btn_config", not config_busy)
        if "loop_bar" in self.__dict__:
            self.loop_bar.refresh(config_busy)
        self._set_button_state("btn_import",
                               not (self._loading or self.engaged or self._busy()))
        self._set_button_state("btn_navigate",
                               self._route_ready() and self._ready() and not self._busy())
        self._show_ready_hint()
        self.map_panel.on_tick(st)
        self.cam.on_tick(st)
        self._render_signal_broadcast()

    def _set_button_state(self, name, enabled):
        """只在状态真正变化时改写按钮：每帧重设 state 在 Windows 上会闪。"""
        button = self.__dict__.get(name)
        if button is None or not button.winfo_exists():
            return
        state = "normal" if enabled else "disabled"
        if str(button.cget("state")) != state:
            button.config(state=state)

    def _ensure_frames(self):
        """每台车一条按车帧通道；导航录像的关键帧必须来自它自己那台车。"""
        app = getattr(self.ctx, "app", None)
        registry = getattr(app, "registry", None)
        adder = getattr(app, "add_session_frame_listener", None)
        if registry is None or not callable(adder):
            return
        for session in registry.all():
            if session.id in self._frame_hooks:
                continue
            task = self.__dict__["_nav"].get(session.id)
            cb = task.accept_frame
            adder(session.id, cb)
            self._frame_hooks[session.id] = cb

    def _start_record(self):
        """开始本次导航的录像；已有录像时复用它并返回 False。

        原来每次都先 _finish_record() 再建新的：自动链路重试 start、或用户
        连点两次时，第二次会把在飞那次的录像关掉，失败分支再关一次——服务
        起来了、录像却没了。
        """
        if self._record is not None:
            return False
        self._reported_paths.clear()
        folder = self.ctx.save_dir("沙盘导航/" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"),
                                   self.task_vehicle_id)
        self._record = NavigationRecord(folder, self.task_camera(), self._identity)
        self._keyframe("导航准备")
        self.ctx.log("导航录像和关键帧直接保存在电脑：" + str(self._record.folder))
        return True

    def _keyframe(self, label):
        if self._record and self._last_frame:
            try:
                self._record.frame(label, self._last_frame)
            except OSError:
                self._stop_vehicle()

    def _finish_record(self):
        record, self._record = self._record, None
        if record:
            try:
                record.frame("导航结束", self._last_frame)
            except OSError as exc:
                self.ctx.log("导航记录写入失败：" + str(exc))
            finally:
                try:
                    record.finish()
                except OSError as exc:
                    self.ctx.log("导航记录写入失败：" + str(exc))

    def on_close(self):
        if getattr(self, "closed", False):
            return
        self.closed = True
        self.__dict__["_pending_after_stop"] = None
        job = self.__dict__.get("_speed_job")
        if job:
            try:
                self.ctx.root.after_cancel(job)
            except (tk.TclError, AttributeError):
                pass
            self.__dict__["_speed_job"] = None
        # 弹框是常驻隐藏的 Toplevel；关闭时必须显式销毁，否则 Tk 变量与窗口
        # 会一直挂到 root 销毁。这里合并了原先重复定义的 on_close。
        dialog = self.__dict__.get("config_dialog")
        if dialog is not None:
            try:
                dialog.destroy()
            except tk.TclError:
                pass
            self.__dict__["config_dialog"] = None
        app = getattr(self.ctx, "app", None)
        remover = getattr(app, "remove_session_frame_listener", None)
        if callable(remover):
            for vehicle_id, callback in list(self._frame_hooks.items()):
                remover(vehicle_id, callback)
        self._frame_hooks.clear()
        for _vid, task in list(self.__dict__["_nav"].items()):
            task.close()
        receiver = self.__dict__.get("_broadcast_receiver")
        if receiver is not None:
            try:
                receiver.stop()
            except Exception:
                pass
        self.map_panel.on_close()
        self.cam.on_close()
