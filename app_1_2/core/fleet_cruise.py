"""四车巡航入口：1、2 号车由本后端控制，3、4 号车转发给旧车后端（预留接口）。

路线来自桌面端导航页保存的闭合打点存档（默认 ``app/捕获/导航路线/小车路线_4版.json``），
还原与校验见 :mod:`app_1_2.core.cruise_route`。每台车在独立后台线程里复用桌面端
的 SSH 导航适配器（``carapp.core.navigation_remote``）：

1. 连接车端（只做只读预检，不启动任何东西）；
2. 上传沙盘工程地图并启动车端临时 Nav2；
3. 以该车的计圈节点位姿**只标定一次** AMCL（若车端返回 queued，由车端在 AMCL 激活后自动发布，
   不在 PC 侧反复重发种子打乱收敛），随后等待定位与导航就绪，且实时位姿在连续稳定窗口内
   位置/朝向变化均小于阈值、且位姿新鲜度满足桌面端 `POSE_TIMEOUT`（2 s）要求；
4. 与桌面端「开始导航」一致：用这一刻的**实时 pose**（不再用种子坐标）计算接入段，
   以请求指定的巡航速度下发 ``laps=0`` 的闭环路线（车端滚动续接，无限绕圈）；
5. 巡航期间持续监视，异常或停止时撤销运动许可并结束车端导航服务。

启动是异步的：``POST /api/fleet/cruise/start`` 受理后立即返回 202，逐车进度由
``GET /api/fleet/cruise/state`` 上报。停止同样立即返回，车端在 2 秒运动租约内停车。
3、4 号车由 ``fleet_cruise.legacy_origin`` 配置的旧车后端负责（见
:mod:`app_1_2.core.cruise_peer`）：配置后同一启动/停止/状态请求会一并转发并合并
逐车结果；未配置时 3、4 号车回报「旧车巡航后端待接入」，不阻塞 1、2 号车。
"""

from __future__ import annotations

import copy
import json
import math
import sys
import threading
import time
import traceback
from dataclasses import dataclass
from pathlib import Path

from app_1_2.core.cruise_peer import (
    LEGACY_REASON,
    STATE_LABELS,
    LegacyCruiseClient,
    LegacyCruiseError,
    legacy_entries,
    legacy_overall,
    legacy_speed,
    legacy_vehicles,
)
from app_1_2.core.cruise_interlock import CruiseInterlock, RECOVERABLE_BLOCKERS
from app_1_2.core.cruise_native_vision import ensure_native_vision_stopped
from app_1_2.core.cruise_route import (
    APP_DIR,
    DEFAULT_ROUTE,
    REPO_ROOT,
    launch_payload,
    load_route,
)
from app_1_2.core.credentials import local_password
from app_1_2.local_data import KNOWN_HOSTS_PATH

# 桌面端导航模块在 app/carapp 下，按 carapp.* 导入需要 app/ 在 sys.path 上。
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.config import avoid_settings  # noqa: E402
from carapp.core.drive_speed import (  # noqa: E402
    MAX_DRIVE_SPEED,
    MIN_DRIVE_SPEED,
    navigation_speed,
)
from carapp.core.navigation_remote import NavigationRemote  # noqa: E402
from carapp.core.navigation_session import NavigationSession  # noqa: E402

MISSING_REASON = "车辆档案待配置"
FLEET_NUMBERS = (1, 2, 3, 4)
LOCAL_NUMBERS = (1, 2)
ACTIVE_STATES = frozenset(("connecting", "starting", "localizing", "launching", "cruising"))
STOPPABLE_STATES = ACTIVE_STATES | {"stopping"}
# 与桌面 sandbox_navigation.py on_status 的巡航结束判定对齐（不含 blocked/paused：
# blocked/paused 属于途中暂停与受阻等待状态，不直接判死）。
TERMINAL_GOAL_STATES = frozenset((
    "succeeded", "canceled", "cancelled", "aborted", "failed",
    "rejected", "stopped", "idle", "error",
))
DEFAULT_SPEED = 0.25
DEFAULT_PASS_COST = 254
REQUEST_MEMORY = 32


class CruiseError(RuntimeError):
    """巡航启动或执行失败；文本直接用作界面提示。"""


class _Stopped(Exception):
    """收到停止请求，后台线程按停止流程收尾。"""


def _reason_text(exc):
    text = str(exc).strip() or type(exc).__name__
    return text[-240:]


def start_fleet_cruise(repository, request_id, reason="巡航服务未启用"):
    """离线或未启用巡航服务时的阻塞报告（与旧行为兼容）。"""
    vehicles = {item["number"]: item for item in repository.snapshot()["vehicles"]}
    results = []
    for number in FLEET_NUMBERS:
        vehicle = vehicles.get(number)
        if number > 2:
            item_reason = LEGACY_REASON
        elif vehicle is None:
            item_reason = MISSING_REASON
        else:
            item_reason = reason
        results.append({
            "number": number,
            "vehicle_id": vehicle["id"] if vehicle else None,
            "ready": False,
            "started": False,
            "reason": item_reason,
        })
    return {
        "ok": False,
        "state": "blocked",
        "request_id": request_id,
        "reason": "四车巡航未启动",
        "vehicles": results,
    }


@dataclass(frozen=True)
class _LaunchContext:
    """一次启动里所有车共用的参数。"""

    route_name: str
    project_id: str
    upload: dict
    speed: float
    avoid: dict
    pass_cost: int
    verify_path: bool
    username: str
    password: str
    port: int
    known_hosts: str
    connect_timeout: float = 45.0
    start_timeout: float = 70.0
    ready_timeout: float = 100.0
    launch_timeout: float = 35.0
    # AMCL 收敛与位姿稳定要求（对齐桌面端等待雷达确认后再点「开始导航」的时机）
    pose_settle_seconds: float = 3.0      # 种子被会话接受后至少等待的最短收敛时间
    pose_stable_seconds: float = 2.0      # 连续位姿稳定窗口时长
    pose_stable_xy: float = 0.01          # 窗口内相对最新位姿的最大平面偏差（m）
    pose_stable_yaw: float = math.radians(3.0)  # 窗口内相对最新位姿的最大航向偏差（rad）
    pose_min_samples: int = 4             # 窗口内至少需要的独立 status 帧数
    pose_max_age: float = 2.0             # 实时定位最大有效年龄（与桌面 model.POSE_TIMEOUT 一致）
    route: object = None                  # 巡航路线对象（含路网与存档标号），供联锁使用
    start_retry_limit: int = 4            # 桌面 START_RETRY_LIMIT=4（start 退避重试次数）
    start_retry_interval: float = 5.0     # 桌面 _auto_retry("start", 5.)
    status_log_interval: float = 10.0     # 巡航中周期状态简报间隔秒（0 关闭）
    disable_native_vision: bool = True    # 流程第 1 步：发车前关闭厂商 color_track_pick 进程


class VehicleCruise:
    """一台车的巡航状态与后台线程。"""

    def __init__(self, number, vehicle_id=None, name=None, host=""):
        self.number = int(number)
        self.vehicle_id = vehicle_id
        self.name = name or ("%d 号车" % number)
        self.host = host or ""
        self.available = self.number <= 2 and bool(self.host)
        if self.available:
            self.reason = "待机"
        else:
            self.reason = LEGACY_REASON if self.number > 2 else MISSING_REASON
        self.state = "idle"
        self.gate = None
        self.start_pose = None
        self.loop = None
        self.remote = None
        self.session = None
        self.thread = None
        self._service = None
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._status = {}
        self._status_at = 0.0
        self._status_seq = 0
        self._status_events = []
        self._session_events = []
        self._events = {}
        self._last_reason_logged = ""
        self._last_brief_at = 0.0
        self._notice_seq = 0
        self._notice_text = ""
        self._notice_until = 0.0
        self._status_failures = 0
        self._follow_acked = False
        self._launched = False
        self._launched_at = 0.0
        self._saw_navigating = False
        self._goal_seen = False
        self._launch_timeout = 35.0
        self.interlock = None
        self.safety = None

    # -- 对外快照 ---------------------------------------------------------
    def entry(self, **overrides):
        with self._lock:
            data = {
                "number": self.number,
                "vehicle_id": self.vehicle_id,
                "name": self.name,
                "state": self.state,
                "state_label": STATE_LABELS.get(self.state, self.state),
                "ready": self.available,
                "started": self.state == "cruising",
                "reason": self.reason,
                "gate": self._gate_view(),
                "loop": dict(self.loop) if isinstance(self.loop, dict) else None,
                "safety": dict(self.safety) if isinstance(self.safety, dict) else None,
            }
        data.update(overrides)
        return data

    def _gate_view(self):
        gate = self.gate
        if gate is None:
            return None
        data = gate.as_dict()
        if self.start_pose is not None:
            data["point"] = [round(float(value), 4) for value in self.start_pose]
        return data

    # -- 启停 -------------------------------------------------------------
    def begin(self, service, context, plan):
        with self._lock:
            if self.state in STOPPABLE_STATES:
                raise CruiseError("巡航任务已在运行")
            self._service = service
            self._stop.clear()
            self._status = {}
            self._status_at = 0.0
            self._status_seq = 0
            self._status_events = []
            self._session_events = []
            self._events = {}
            self._last_reason_logged = "待机"
            self._last_brief_at = 0.0
            self._notice_seq = 0
            self._notice_text = ""
            self._notice_until = 0.0
            self._status_failures = 0
            self._follow_acked = False
            self._launched = False
            self._launched_at = 0.0
            self._saw_navigating = False
            self.loop = None
            self.gate = plan.gate
            self.start_pose = plan.start_pose
            self.interlock = None
            self.safety = None
            self._goal_seen = False
            self._launch_timeout = float(getattr(context, "launch_timeout", 35.0) or 35.0)
            self.state = "connecting"
            self.reason = "正在连接车端导航服务"
            self.thread = threading.Thread(
                target=self._run, args=(context, plan),
                name="fleet-cruise-%d" % self.number, daemon=True,
            )
            self.thread.start()

    def request_stop(self):
        with self._lock:
            if self.state not in STOPPABLE_STATES:
                return False
            already = self.state == "stopping"
            self.state = "stopping"
            self.reason = "正在停止巡航"
            self._stop.set()
            session = self.session
            interlock = self.interlock
        if interlock is not None:
            try:
                interlock.deactivate()
            except Exception:
                pass
        if not already and session is not None:
            try:
                session.request_cancel(stop=True)
            except Exception:
                pass
        return True

    def alive(self):
        thread = self.thread
        return bool(thread and thread.is_alive())

    # -- 后台流程 ---------------------------------------------------------
    def _log(self, text):
        service = self._service
        if service is not None:
            service._log("[{}号车] {}".format(self.number, text))
        else:
            print("[{}号车] {}".format(self.number, text), flush=True)

    def _set(self, state, reason):
        with self._lock:
            old_state, old_reason = self.state, self.reason
            self.state = state
            self.reason = reason
        if state != old_state or reason != old_reason:
            self._log("状态变化：%s → %s（%s）" % (old_state, state, reason))
            self._last_reason_logged = reason

    def _check_stop(self):
        if self._stop.is_set():
            raise _Stopped()

    def _error(self, operation):
        event = self._events.get(operation)
        return event.get("error") if event else None

    def _result(self, operation):
        event = self._events.get(operation)
        return (event or {}).get("result")

    def _drain(self, session):
        try:
            events = session.drain()
        except Exception:
            return
        for event in events:
            operation = event.get("operation")
            if not event.get("stale") and not event.get("canceled") and operation:
                self._session_events.append(event)
            if operation == "status":
                result = event.get("result")
                if isinstance(result, dict) and result and not event.get("stale") and not event.get("canceled"):
                    stamp = float(event.get("received_at") or time.monotonic())
                    self._status = result
                    self._status_at = stamp
                    self._status_seq += 1
                    self._status_events.append((result, stamp))
            elif operation:
                self._events[operation] = event

    def _wait(self, session, predicate, timeout):
        deadline = time.monotonic() + timeout
        while True:
            self._check_stop()
            self._drain(session)
            if predicate():
                return True
            if time.monotonic() >= deadline:
                return False
            self._stop.wait(0.15)

    def _submit(self, session, operation, *args, timeout=3.0, **kwargs):
        """会话刚完成上一步时会短暂处于 busy，提交前等它空出来。"""
        deadline = time.monotonic() + timeout
        while True:
            self._check_stop()
            if session.submit(operation, *args, **kwargs):
                return True
            if time.monotonic() >= deadline:
                return False
            self._stop.wait(0.05)

    def _run(self, context, plan):
        session = None
        self._log("======== 开始一键巡航：路线=%s（%.3f m）速度=%.2f m/s 起步节点=#%s 坐标=(%.4f, %.4f) 航向=%.1f° ========"
                  % (context.route_name, getattr(context.route, "length", 0.0), context.speed,
                     plan.gate.label, plan.start_pose[0], plan.start_pose[1],
                     math.degrees(plan.start_pose[2])))
        self._log("工程=%s（project_id=%s）上传地图+路网工程：laps=0（无限循环），pass_cost=%d"
                  % (getattr(context.route, "project_path", ""), context.project_id, context.pass_cost))
        try:
            self._check_stop()
            interlock = self._service.create_interlock(self, context)
            self.interlock = interlock
            # 与桌面 connect() 一致：始终挂接 motion_interlock 与 motion_hold（gate_hold），
            # 不在启动前按子开关裁剪——开关变化由联锁内部实时反映到租约。
            interlock_cb = interlock.motion_interlock if interlock is not None else None
            hold_cb = interlock.gate_hold if interlock is not None else None
            remote = self._service.create_remote(
                self.host, context, motion_interlock=interlock_cb, motion_hold=hold_cb)
            with self._lock:
                self.remote = remote
            session = self._service.create_session(remote)
            with self._lock:
                self.session = session
            self._step_connect(session, context)
            self._step_disable_native_vision(context)
            self._step_start(session, context)
            if interlock is not None:
                # 桌面 start 成功 -> self.engaged=True；同时提前开启雷达订阅预热数据。
                interlock.set_engaged(True)
                interlock.start_monitors()
            self._step_localize(session, context, plan)
            self._step_launch(session, context, plan)
            self._monitor(session, context)
        except _Stopped:
            self._log("收到停止请求，进入停车收尾流程")
        except Exception as exc:
            if not self._stop.is_set():
                self._log("巡航失败/报错：%s\n%s" % (exc, traceback.format_exc()))
                self._set("failed", _reason_text(exc))
            else:
                self._log("停止过程中退出：%s" % exc)
        finally:
            if self.interlock is not None:
                try:
                    self.interlock.close()
                except Exception as exc:
                    self._log("联锁资源释放提示：%s" % exc)
            self._finish(session)
            self._log("本次巡航后台线程已结束（最终状态：%s / %s）" % (self.state, self.reason))

    def _step_connect(self, session, context):
        self._set("connecting", "正在连接车端导航服务（SSH 只读预检，不驱动车轮）")
        self._events.pop("connect", None)
        if not self._submit(session, "connect"):
            raise CruiseError("导航会话正忙，无法连接车端")
        if not self._wait(session, lambda: session.snapshot().get("connected") or self._error("connect"),
                          context.connect_timeout):
            raise CruiseError("连接车端导航超时，请检查车辆电源与网络")
        error = self._error("connect")
        if error:
            raise CruiseError("连接车端导航失败：%s" % error)
        self._log("SSH 连接与车端 Nav2/雷达/里程计预检通过：%s"
                  % ((self._result("connect") or {}).get("detail") or "检查完成"))

    def _step_disable_native_vision(self, context):
        """用户流程第 1 步：先关闭小车原生态识别+跟踪功能（厂商 color_track_pick）。"""
        if not context.disable_native_vision:
            self._log("按配置跳过关闭原生态识别+跟踪（disable_native_vision=False）")
            return
        stopper = self._service._native_vision_stopper
        try:
            result = stopper(
                self.host, username=context.username, password=context.password,
                port=context.port, known_hosts=context.known_hosts,
                profile_id=self.vehicle_id or "", label="", log=self._log)
        except Exception as exc:
            raise CruiseError("关闭小车原生态识别+跟踪失败：%s" % _reason_text(exc)) from exc
        if isinstance(result, dict) and result.get("running"):
            raise CruiseError("关闭小车原生态识别+跟踪失败：车端进程仍在运行")

    def _wait_ws_connected(self, session, context):
        """桌面 start 前检查 ``ws_connected``（PC 到车端 rosbridge 已连接）。"""
        hub = self._service._control_hub
        if hub is None or not hasattr(hub, "state"):
            return
        vid = self.vehicle_id or "car-%s" % self.number
        deadline = time.monotonic() + min(15.0, max(5.0, float(context.connect_timeout or 15.0)))
        last_log = 0.0
        while True:
            self._check_stop()
            self._drain(session)
            try:
                st = hub.state(vid) or {}
            except Exception:
                st = {}
            if st.get("connected"):
                return
            now = time.monotonic()
            if now >= deadline:
                raise CruiseError("ROS 未连接（车端 rosbridge ws_connected=False），无法启动导航定位：%s"
                                  % (st.get("last_error") or ""))
            if now - last_log >= 2.0:
                last_log = now
                self._log("等待车端 rosbridge 连接就绪（ws_connected）…")
            self._stop.wait(0.2)

    def _step_start(self, session, context):
        self._set("starting", "正在上传地图并启动车端导航")
        self._wait_ws_connected(session, context)
        limit = max(1, int(context.start_retry_limit or 1))
        interval = max(0.0, float(context.start_retry_interval or 0.0))
        last_error = ""
        for attempt in range(1, limit + 1):
            self._events.pop("start", None)
            if not self._submit(session, "start", context.upload, speed=context.speed, avoid=context.avoid):
                last_error = "车端导航服务正忙，无法提交 start"
            elif not self._wait(
                    session,
                    lambda: bool(self._error("start")) or self._result("start") is not None
                    or session.snapshot().get("running"),
                    context.start_timeout):
                last_error = "启动车端导航超时"
            else:
                error = self._error("start")
                result = self._result("start") or {}
                if not error and (result.get("running", True) or session.snapshot().get("running")):
                    self._log("车端导航定位服务已启动（running=True，速度上限 %.2f m/s），定位尚未收敛"
                              % context.speed)
                    return
                last_error = str(error or result.get("detail") or "车端未返回 running")
            if attempt < limit:
                self._log("[警告] 启动导航定位第 %d/%d 次未成功：%s；%.1f 秒后按桌面策略重试（不会驱动车轮）"
                          % (attempt, limit, last_error, interval))
                if self._stop.wait(interval):
                    raise _Stopped()
        raise CruiseError("启动车端导航失败（共尝试 %d 次）：%s" % (limit, last_error))

    def _pose_fresh(self, status, context):
        """定位是否满足桌面端「实时可用」条件（与 model.POSE_TIMEOUT 计算一致）。"""
        pose = status.get("pose")
        if not pose or len(pose) < 3:
            return False
        try:
            if not all(math.isfinite(float(value)) for value in pose[:3]):
                return False
            age = float(status.get("pose_age", 99.0))
        except (TypeError, ValueError):
            return False
        now = time.monotonic()
        received_at = self._status_at or now
        return 0.0 <= age + max(0.0, now - received_at) <= context.pose_max_age

    def _step_localize(self, session, context, plan):
        """只标定一次 AMCL，等实时位姿稳定收敛后才返回。

        - ``session.submit`` 返回 False 只表示会话忙（未发到车端），等空闲后再试；
          一旦返回 True 就被会话接受，之后无论 ``localized`` 是否短暂为 False 都**不再重发种子**
          （车端返回 ``queued=True`` 时会自己在 AMCL 激活后发布该位姿）。
        - 车端 ``localized`` 在收到一帧协方差合格的 AMCL 后即锁存为 True，并不等于收敛；
          这里额外要求 ``ready``、实时位姿新鲜（与桌面 ``POSE_TIMEOUT`` 一致），且最近
          ``pose_stable_seconds`` 内所有新 status 样本相对最新 pose 的平面/航向变化均不超阈值，
          样本数与最短稳定时长都达标。
        """
        start = plan.start_pose
        label = plan.gate.label
        target = "节点 #%s" % label if label is not None else "路线起点"
        self._set("localizing", "正在把车辆定位标定到 %s（仅标定一次）" % target)
        self._log("[AMCL] 唯一初始位姿种子：(%.4f, %.4f, yaw=%.1f°)；queued 交车端自动发布，PC 不重设种子"
                  % (start[0], start[1], math.degrees(start[2])))
        deadline = time.monotonic() + context.ready_timeout
        submitted_at = None
        window = []
        seed_event_seen = False
        last_progress_log = 0.0
        while True:
            self._check_stop()
            self._drain(session)
            snapshot = session.snapshot()
            status = self._status
            if not snapshot.get("connected"):
                raise CruiseError("与车端的导航连接已断开，无法完成定位标定")
            if not snapshot.get("running"):
                detail = self._error("start") or snapshot.get("detail") or "原因未知"
                raise CruiseError("车端导航服务已退出：%s" % detail)
            if submitted_at is None:
                self._events.pop("initial_pose", None)
                if session.submit("initial_pose", float(start[0]), float(start[1]), float(start[2])):
                    submitted_at = time.monotonic()
                    self._set("localizing", "初始位姿已发送，等待 %s 雷达定位稳定收敛" % target)
            else:
                error = self._error("initial_pose")
                if error:
                    raise CruiseError("车辆初始位置标定失败：%s" % error)
                result_init = self._result("initial_pose")
                if result_init is not None and not seed_event_seen:
                    seed_event_seen = True
                    if result_init.get("queued"):
                        self._log("[AMCL] 车端 AMCL 尚在激活，种子已排入车端队列（queued=True），由车端激活后自动发布")
                    else:
                        self._log("[AMCL] 初始位姿已被车端接收（非 queued），后续只等雷达收敛、不再重发")
                now = time.monotonic()
                if (snapshot.get("ready") and status.get("localized")
                        and self._pose_fresh(status, context)):
                    pose = tuple(float(value) for value in status["pose"][:3])
                    stamp = self._status_at or now
                    if not window or stamp > window[-1][0] + 1e-6:
                        window.append((stamp, pose))
                    # 只保留与最新位姿连续一致的后缀：一旦跳变超过阈值，重新起算稳定窗口。
                    kept = []
                    for item in reversed(window):
                        gap = math.dist(item[1][:2], pose[:2])
                        yaw_gap = abs(math.remainder(pose[2] - item[1][2], math.tau))
                        if gap <= context.pose_stable_xy and yaw_gap <= context.pose_stable_yaw:
                            kept.append(item)
                        else:
                            break
                    kept.reverse()
                    window = kept
                    stable_for = kept[-1][0] - kept[0][0] if len(kept) >= 2 else 0.0
                    if (now - submitted_at >= context.pose_settle_seconds
                            and stable_for >= context.pose_stable_seconds
                            and len(kept) >= context.pose_min_samples):
                        self._log("[AMCL] 定位已稳定收敛：实时位姿 (%.4f, %.4f, yaw=%.1f°)，稳定窗口 %.2f s，开始准备发车"
                                  % (pose[0], pose[1], math.degrees(pose[2]), stable_for))
                        return
                else:
                    window = []
                    kept = []
                    stable_for = 0.0
                if now - last_progress_log >= 2.0:
                    last_progress_log = now
                    pose_now = status.get("pose")
                    gap_txt = "未知"
                    if pose_now and len(pose_now) >= 2:
                        gap_txt = "%.3f m" % math.dist(pose_now[:2], start[:2])
                    self._log("定位收敛进度：pose=%s localized=%s ready=%s 距起点=%s 稳定窗口=%.2f/%.2f s（已等 %.1f s）"
                              % (tuple(round(float(v), 3) for v in pose_now[:3]) if pose_now else None,
                                 status.get("localized"), snapshot.get("ready"), gap_txt,
                                 stable_for, context.pose_stable_seconds, now - submitted_at))
            if time.monotonic() >= deadline:
                reasons = status.get("ready_reasons") or []
                extra = status.get("detail") or ""
                detail = "、".join(str(item) for item in reasons) or extra or "定位或位姿未稳定"
                if extra and extra not in detail:
                    detail = "%s（%s）" % (detail, extra)
                raise CruiseError("等待车辆定位稳定收敛超时（%s）" % detail)
            self._stop.wait(0.1)

    def _step_launch(self, session, context, plan):
        # 与桌面 _launch_points 一致：发车前再取一次当前最新实时定位，不用种子坐标。
        deadline = time.monotonic() + min(5.0, context.ready_timeout)
        while True:
            self._check_stop()
            self._drain(session)
            status = self._status
            snapshot = session.snapshot()
            if (snapshot.get("running") and snapshot.get("ready") and status.get("localized")
                    and self._pose_fresh(status, context)):
                break
            if time.monotonic() >= deadline:
                raise CruiseError("发车前车辆实时定位不可用或已过期，已取消下发")
            self._stop.wait(0.1)
        # 与桌面 launch_route 一致：先 ready_blockers 复核（车端 ready、PC 雷达新鲜、无他功能占底盘）。
        self._wait_ready_blockers(session, context)
        grid = (context.route.project.localization.grid
                if context.route is not None else None)
        try:
            launch = launch_payload(plan, status.get("pose"), max_gap=0.15, grid=grid)
        except ValueError as exc:
            raise CruiseError(str(exc)) from None
        # 桌面 launch_route 3121–3125 行发车诊断日志
        prof = launch.profile or ""
        self._log("沙盘导航：发车诊断 points=%d 首点=%s 末点=%s project=%r blockers=%r 接入=%s"
                  % (len(launch.points),
                     tuple(round(v, 3) for v in launch.points[0]),
                     tuple(round(v, 3) for v in launch.points[-1]),
                     context.project_id, [], launch.note))
        self._log("发车参数：laps=0（无限循环） loop_start=%d pass_cost=%d verify_path=%s 转向标注 L=%d R=%d A=%d S=%d ?=%d"
                  % (launch.loop_start, context.pass_cost, context.verify_path,
                     prof.count("L"), prof.count("R"), prof.count("A"), prof.count("S"), prof.count("?")))
        if self.interlock is not None and context.route is not None:
            try:
                self.interlock.prepare(context.route, plan)
            except Exception as exc:
                raise CruiseError("红绿灯检查点识别/联锁初始化失败，已取消发车：%s" % exc) from exc
            il = self.interlock
            cp_state = il.traffic_checkpoint_state() if hasattr(il, "traffic_checkpoint_state") else {}
            self._log("联锁就绪：广播检查点开关 traffic_enabled=%s 检查点状态=%s 联合避障启用=%s"
                      % (getattr(il, "traffic_enabled", None),
                         cp_state.get("reason") or ("启用" if cp_state else "关闭/无检查点"),
                         getattr(il, "_joint_settings", None) and il._joint_settings.enabled))
        self._set("launching", "正在下发无限循环路线（%s）" % launch.note)
        # 从这里开始的事件交给 _monitor 按桌面 _handle_event 逐条处理，发车后不阻塞等待 RPC 回执。
        self._session_events.clear()
        self._events.pop("follow_path", None)
        accepted = self._submit(
            session, "follow_path", launch.points,
            turn_profile=launch.profile or None,
            project_id=context.project_id,
            pass_cost=context.pass_cost,
            verify_path=context.verify_path,
            laps=launch.laps,
            loop_start=launch.loop_start,
            timeout=min(context.launch_timeout, 10.0),
        )
        if not accepted:
            if self.interlock is not None:
                self.interlock.stop_traffic_checkpoint()
            raise CruiseError("导航请求未提交，服务正忙；请重试。")
        # 桌面 launch_route：follow_path 提交成功后立即 begin_cruise() 进入巡航状态机与监控。
        with self._lock:
            self._launched = True
            self._launched_at = time.monotonic()
            self._saw_navigating = False
        if self.interlock is not None:
            self.interlock.begin_cruise()
        self._log("已下发绘制路线（%d 点），车辆开始沿规划线行驶（无限循环，laps=0）。" % len(launch.points))
        # 不在此强行置 _goal_seen：与桌面一致，等 status 真正回报本局 accepted/navigating 等
        # 活跃状态后才认为目标被接取，期间 state.json 残留的 idle/canceled/aborted 不判死。
        self._set("cruising", "巡航中，已按路线无限循环")

    def _wait_ready_blockers(self, session, context, timeout=5.0):
        """等待可恢复的就绪阻塞（雷达首帧/定位就绪）消退；硬阻塞立即拒绝发车。"""
        interlock = self.interlock
        if interlock is None:
            return
        deadline = time.monotonic() + max(0.0, min(timeout, context.ready_timeout))
        last_blockers = []
        while True:
            self._check_stop()
            self._drain(session)
            blockers = list(interlock.ready_blockers(session.snapshot(), self._status) or ())
            last_blockers = blockers
            if not blockers:
                return
            hard = [text for text in blockers
                    if not text.startswith(RECOVERABLE_BLOCKERS)]
            if hard or time.monotonic() >= deadline:
                raise CruiseError("导航尚未就绪：" + "；".join(last_blockers))
            self._stop.wait(0.1)

    def _process_session_events(self, snapshot):
        """对应桌面 ``_handle_event`` 中非 status 事件及 status 错误/服务停止分支。"""
        events = self._session_events
        self._session_events = []
        for event in events:
            op = event.get("operation")
            result = event.get("result") or {}
            error = event.get("error")
            if error:
                if op == "status":
                    # 与桌面一致：弱网下前 2 次 status 查询超时不取消导航，只提示重试
                    self._status_failures += 1
                    if self._status_failures < 3:
                        self._log("[警告] 网络不稳定，正在重试状态查询（%d/3）：%s（租约仍由心跳独立维持）"
                                  % (self._status_failures, error))
                        continue
                    self._status_failures = 0
                # cancel/stop/revoke 失败不反复重发取消（防桌面注释中的 381 条刷屏死循环）
                raise CruiseError("%s 失败：%s" % (op, error))
            self._status_failures = 0
            if op in ("navigate", "follow_path"):
                self._launched_at = time.monotonic()
                result_goal = str(result.get("goal_state") or "")
                if result.get("accepted") is False or result_goal in ("aborted", "error", "rejected"):
                    raise CruiseError("下发循环路线失败：%s" % (
                        result.get("detail") or result_goal or "车端未接受"))
                if not self._follow_acked:
                    self._follow_acked = True
                    self._log("车端已确认路线下发回执：goal_state=%s %s"
                              % (result_goal or "navigating", result.get("detail") or ""))
            elif op == "status" and not result.get("running", True):
                if self.interlock is not None:
                    self.interlock.set_engaged(False)
                raise CruiseError("导航服务已停止（车端 running=False），需重新启动定位")
            if result.get("connected") is False:
                raise CruiseError("车端报告 SSH 连接已断开（connected=False），车辆已按租约停车")

    def _monitor(self, session, context=None):
        interval = float(getattr(context, "status_log_interval", 10.0) or 0.0)
        while not self._stop.is_set():
            self._drain(session)
            snapshot = session.snapshot()
            status = self._status
            if not snapshot.get("connected"):
                raise CruiseError("与车端的导航连接已断开，车辆已按租约停车")
            self._process_session_events(snapshot)
            goal_state = str(status.get("goal_state") or snapshot.get("goal_state") or "")
            loop = status.get("loop")
            if isinstance(loop, dict):
                with self._lock:
                    self.loop = {key: loop.get(key) for key in
                                 ("laps", "completed", "current", "progress", "distance", "length")}

            interlock = self.interlock
            if goal_state in ("accepted", "planning", "navigating", "paused", "blocked", "canceling"):
                self._goal_seen = True
            if interlock is not None:
                # 与桌面 for event in session.drain(): _handle_event(event) 一致：
                # 本批到达的所有 status 逐条按顺序送入状态机，不丢中间迁移。
                pending_events = self._status_events
                self._status_events = []
                action = {"action": "none"}
                for ev_status, ev_at in pending_events:
                    if hasattr(interlock, "observe_status"):
                        ev_action = interlock.observe_status(ev_status, received_at=ev_at) or {}
                    else:
                        ev_action = interlock.tick(ev_status, snapshot) or {}
                    if ev_action.get("action") in ("ended", "stop"):
                        action = ev_action
                        break
                if action.get("action") == "none":
                    tick_res = interlock.tick(
                        status, snapshot, process_status=False,
                        status_received_at=self._status_at) or {}
                    if tick_res.get("action") != "none":
                        action = tick_res

                if hasattr(interlock, "_sandbox_goal_seen"):
                    self._goal_seen = bool(interlock._sandbox_goal_seen)
                kind = action.get("action")
                if kind == "ended":
                    phase = str(action.get("phase") or goal_state)
                    # detail 取触发结束的那条 status 里的 detail（不是最新一条）
                    end_detail = str(action.get("reason") or status.get("detail")
                                     or snapshot.get("detail") or "")
                    try:
                        interlock.deactivate()
                    except Exception:
                        pass
                    if phase == "succeeded":
                        raise CruiseError("巡航已结束：%s" % (end_detail or "路线已走完"))
                    raise CruiseError("巡航中断：%s" % (end_detail or phase))
                if kind == "stop":
                    try:
                        interlock.deactivate()
                    except Exception:
                        pass
                    raise CruiseError("导航已停止：%s" % (action.get("reason") or "避障策略触发停止"))

                # 与桌面 _tick_vehicle -> _cancel_if_not_ready 一致：区分可恢复阻塞与硬阻塞。
                if self._launched:
                    try:
                        cancel, why = interlock.cancel_if_not_ready(snapshot, status)
                    except TypeError:
                        cancel, why = False, ""
                    if cancel:
                        try:
                            interlock.deactivate()
                        except Exception:
                            pass
                        raise CruiseError("导航已取消：" + str(why))

                safety = interlock.snapshot()
                self.safety = safety
                now = time.monotonic()
                if hasattr(interlock, "notices_after"):
                    for item in interlock.notices_after(self._notice_seq):
                        self._notice_seq = max(self._notice_seq, item["seq"])
                        self._notice_text = item["text"]
                        self._notice_until = now + (8.0 if item.get("error") else 4.0)
                elif kind == "notice" and action.get("reason"):
                    self._notice_text = str(action["reason"])
                    self._notice_until = now + 5.0
                    self._log("状态提示：" + self._notice_text)

                cp = safety.get("traffic_checkpoint") or {}
                ja = safety.get("joint_avoid") or {}
                if cp.get("blocked"):
                    self.reason = cp.get("reason") or "红绿灯路口停车等待"
                elif ja.get("triggered") or goal_state in ("joint_stopping", "joint_avoid", "joint_resuming"):
                    self.reason = ja.get("reason") or "视觉+雷达联合避障执行中"
                elif safety.get("cruise_phase") == "interrupted" and safety.get("cruise_notice"):
                    self.reason = str(safety["cruise_notice"])
                elif self._notice_text and now < self._notice_until:
                    self.reason = self._notice_text
                elif goal_state == "paused":
                    # 桌面 phase == 'paused' 直接展示车端 detail（红灯/障碍/恢复原因）
                    self.reason = str(status.get("detail") or "导航暂停，等待通行")
                elif cp.get("observing"):
                    self.reason = cp.get("reason") or "接近红绿灯路口"
                elif self.state == "cruising":
                    self.reason = "巡航中，已按路线无限循环"
                if (self.reason != self._last_reason_logged
                        and self.reason != self._notice_text):
                    self._last_reason_logged = self.reason
                    self._log("状态提示：%s" % self.reason)
                elif self.reason == self._notice_text:
                    self._last_reason_logged = self.reason

                if interval > 0 and now - self._last_brief_at >= interval:
                    self._last_brief_at = now
                    loop_view = self.loop or {}
                    lp = float(loop_view.get("progress") or 0.0) * 100.0
                    laser = interlock.laser_snapshot() if hasattr(interlock, "laser_snapshot") else {}
                    front = laser.get("joint_front_distance")
                    self._log("状态简报：goal_state=%s 圈次=第%s圈(已完成%s圈) 本圈=%.0f%% 累计=%.2f/%s m | "
                              "避障 armed=%s vision_fresh=%s radar_fresh=%s 前距=%s | 检查点=%s"
                              % (goal_state, loop_view.get("current", "-"), loop_view.get("completed", "-"),
                                 lp, float(loop_view.get("distance") or 0.0),
                                 round(float(loop_view.get("length") or 0.0), 2),
                                 ja.get("armed"), ja.get("vision_fresh"), ja.get("radar_fresh"),
                                 round(float(front), 2) if isinstance(front, (int, float)) else front,
                                 cp.get("reason") or ("关闭/未激活" if not cp else "正常")))

            # 兜底：本次目标长时间未被车端接取（不依赖残留 idle 判死，只防无限悬挂）。
            # 同时参考桌面 _goal_seen（on_status 只认 active 状态集合，不含 pending）。
            seen = (bool(interlock._sandbox_goal_seen)
                    if interlock is not None and hasattr(interlock, "_sandbox_goal_seen")
                    else self._goal_seen)
            if self._launched and not seen and time.monotonic() - self._launched_at >= self._launch_timeout:
                raise CruiseError("巡航中断：车端超时未确认接管循环路线")
            self._stop.wait(0.1)

    def _finish(self, session):
        if session is not None:
            stopping = self._stop.is_set()
            self._log("正在撤销运动许可并结束车端导航服务（request_cancel=%s）…" % (not stopping))
            try:
                if not stopping:
                    session.request_cancel(stop=True)
                deadline = time.monotonic() + (25.0 if stopping else 12.0)
                while time.monotonic() < deadline:
                    snapshot = session.snapshot()
                    if not snapshot.get("busy") and not snapshot.get("operation"):
                        break
                    time.sleep(0.15)
                session.close_async()
            except Exception as exc:
                self._log("结束导航会话时出现异常（车端 2 秒租约会兜底停车）：%s" % exc)
        with self._lock:
            self.session = None
            self.remote = None
            if self._stop.is_set():
                self.state = "stopped"
                self.reason = "已停止巡航"


class FleetCruiseService:
    """四车巡航：管理 4 台车的巡航状态与后台线程。"""

    def __init__(self, repository, *, route_path=None, app_dir=None, remote_factory=None,
                 session_factory=None, password_reader=local_password, log=None,
                 legacy_client=None, legacy_origin=None, camera_hub=None, signal_snapshot=None,
                 signal_receiver=None, control_hub=None, visual_pick=None,
                 bridge_factory=None, interlock_factory=None, worker_factory=None,
                 native_vision_stopper=None):
        self._repository = repository
        self._route_path = Path(route_path) if route_path else None
        self._app_dir = Path(app_dir) if app_dir else APP_DIR
        self._remote_factory = remote_factory or NavigationRemote
        self._session_factory = session_factory or NavigationSession
        self._password_reader = password_reader
        self._log = log or (lambda text: print(text, flush=True))
        self._native_vision_stopper = native_vision_stopper or ensure_native_vision_stopped
        self._camera_hub = camera_hub
        self._signal_snapshot = signal_snapshot
        self._signal_receiver = signal_receiver
        self._control_hub = control_hub
        self._visual_pick = visual_pick
        self._bridge_factory = bridge_factory
        self._interlock_factory = interlock_factory or CruiseInterlock
        self._worker_factory = worker_factory
        self._lock = threading.RLock()
        self._requests = {}
        self._route_cache = None
        self._upload_cache = None
        settings = {}
        try:
            settings = repository.cruise_settings()
        except Exception:
            settings = {}
        self._config = settings.get("fleet_cruise") or {}
        self._terminal = settings.get("terminal") or {}
        # 巡航算法参数（联合避障速度/阈值、红绿灯检查点参数、圆角等）与后端同学桌面 app
        # 实际使用的 app/config/settings.json 同步（app_1_2 本地副本可能是旧快照）；
        # 大屏如需单独调参可用 fleet_cruise.navigation_overrides 显式覆盖。
        app_cfg_path = self._app_dir / "config" / "settings.json"
        desktop_cfg = {}
        try:
            if app_cfg_path.is_file():
                loaded = json.loads(app_cfg_path.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    desktop_cfg = loaded
        except Exception as exc:
            self._log("读取桌面 app 配置失败，沿用大屏本地导航配置：%s" % exc)
        navigation = self._deep_merge(settings.get("navigation") or {},
                                      desktop_cfg.get("navigation") or {})
        overrides = self._config.get("navigation_overrides")
        if isinstance(overrides, dict):
            navigation = self._deep_merge(navigation, overrides)
        self._navigation = navigation
        self._speed = self._configured_speed(self._navigation)
        if legacy_client is not None:
            self._legacy = legacy_client
        else:
            origin = legacy_origin if legacy_origin is not None else self._config.get("legacy_origin")
            self._legacy = LegacyCruiseClient(origin, log=self._log)
        self._vehicles = self._build_vehicles(repository)

    # -- 装配 -------------------------------------------------------------
    @staticmethod
    def _build_vehicles(repository):
        try:
            snapshot = repository.snapshot()
            known = {item["number"]: item for item in snapshot.get("vehicles", [])}
        except Exception:
            known = {}
        vehicles = []
        for number in LOCAL_NUMBERS:
            item = known.get(number)
            if item is None:
                vehicles.append(VehicleCruise(number))
            else:
                host = str(item.get("endpoint") or item.get("host") or "").strip()
                vehicles.append(VehicleCruise(
                    number, item.get("id"), item.get("name"), host,
                ))
        return vehicles

    @staticmethod
    def _configured_speed(navigation):
        try:
            return navigation_speed(navigation.get("speed", DEFAULT_SPEED))
        except (TypeError, ValueError):
            return navigation_speed(DEFAULT_SPEED)

    def _resolve_speed(self, speed):
        """校验本次启动速度（m/s）；不传时沿用当前速度（初始为配置里的导航速度）。"""
        if speed is None:
            with self._lock:
                return self._speed
        if isinstance(speed, bool):
            raise ValueError("巡航速度无效")
        try:
            value = float(speed)
        except (TypeError, ValueError):
            raise ValueError("巡航速度无效") from None
        try:
            return navigation_speed(value)
        except ValueError:
            raise ValueError("巡航速度需在 %.2f–%.2f m/s" % (MIN_DRIVE_SPEED, MAX_DRIVE_SPEED)) from None

    @staticmethod
    def _deep_merge(base, extra):
        out = copy.deepcopy(dict(base or {}))
        for key, value in (extra or {}).items():
            if isinstance(value, dict) and isinstance(out.get(key), dict):
                out[key] = FleetCruiseService._deep_merge(out[key], value)
            else:
                out[key] = copy.deepcopy(value)
        return out

    def create_remote(self, host, context, motion_interlock=None, motion_hold=None):
        return self._remote_factory(
            host, context.username, context.password,
            port=context.port, profile_id="", known_hosts=context.known_hosts,
            connection_guard=None, motion_interlock=motion_interlock, motion_hold=motion_hold,
        )

    def create_interlock(self, vehicle, context):
        vid = vehicle.vehicle_id or "car-%s" % vehicle.number

        def control_state():
            if self._control_hub is None:
                return None
            try:
                return self._control_hub.state(vid)
            except Exception:
                return None

        def motion_in_use():
            st = control_state()
            if st and st.get("hold"):
                return True
            if self._visual_pick is not None and hasattr(self._visual_pick, "snapshot"):
                try:
                    if (self._visual_pick.snapshot(vid) or {}).get("running"):
                        return True
                except Exception:
                    pass
            return False

        kwargs = dict(
            vehicle_id=vid,
            number=vehicle.number,
            host=vehicle.host,
            speed=context.speed,
            nav_cfg=self._navigation,
            fleet_cfg=self._config,
            camera_hub=self._camera_hub,
            signal_snapshot=self._signal_snapshot,
            signal_receiver=self._signal_receiver,
            control_state=control_state if self._control_hub is not None else None,
            motion_in_use=motion_in_use,
            log=lambda text, num=vehicle.number: self._log("[{}号车] {}".format(num, text)),
        )
        if self._bridge_factory is not None:
            kwargs["bridge_factory"] = self._bridge_factory
        if self._worker_factory is not None:
            kwargs["worker_factory"] = self._worker_factory
        return self._interlock_factory(**kwargs)

    def create_session(self, remote):
        return self._session_factory(remote)

    # -- 路线与参数 -------------------------------------------------------
    def _route_file(self):
        if self._route_path is not None:
            return self._route_path
        configured = self._config.get("route") if isinstance(self._config, dict) else None
        if not configured:
            return DEFAULT_ROUTE
        value = Path(str(configured))
        if value.is_absolute():
            return value
        if len(value.parts) == 1:
            # 纯路线名：支持写「小车路线_4版」或「小车路线_4版.json」，都到导航路线目录下找。
            name = str(value)
            if value.suffix.lower() != ".json":
                name = name + ".json"
            return self._app_dir / "捕获" / "导航路线" / name
        return REPO_ROOT / value

    def _corner_radius(self):
        try:
            value = float(self._navigation.get("corner_radius", 0.05))
        except (TypeError, ValueError):
            return 0.05
        return value if 0.0 <= value <= 0.5 else 0.05

    def _route(self):
        path = self._route_file()
        try:
            stamp = path.stat().st_mtime_ns
        except OSError:
            raise ValueError("找不到巡航路线文件：%s" % path) from None
        with self._lock:
            cached = self._route_cache
            if cached is not None and cached[0] == stamp and cached[1] == path:
                return cached[2]
        route = load_route(path, app_dir=self._app_dir, maps_dir=self._repository.paths.saved_maps,
                           corner_radius=self._corner_radius())
        with self._lock:
            self._route_cache = (stamp, path, route)
            self._upload_cache = (route, route.project.upload())
        return route

    def _upload(self, route):
        with self._lock:
            cached = self._upload_cache
            if cached is not None and cached[0] is route:
                return cached[1]
        upload = route.project.upload()
        with self._lock:
            self._upload_cache = (route, upload)
        return upload

    def _cruise_float(self, key, default, low, high):
        try:
            value = float(self._config.get(key, default))
        except (TypeError, ValueError):
            return default
        return value if low <= value <= high else default

    def _context(self, route, upload, speed):
        try:
            pass_cost = max(253, min(254, int(self._navigation.get("sandbox_pass_cost", DEFAULT_PASS_COST))))
        except (TypeError, ValueError):
            pass_cost = DEFAULT_PASS_COST
        try:
            port = int(self._terminal.get("port", 22) or 22)
        except (TypeError, ValueError):
            port = 22
        username = str(self._terminal.get("username") or "pi").strip() or "pi"
        try:
            password = self._password_reader() or ""
        except Exception:
            password = ""
        try:
            min_samples = max(2, min(50, int(self._config.get("localize_min_samples", 4))))
        except (TypeError, ValueError):
            min_samples = 4
        return _LaunchContext(
            route_name=route.name,
            project_id=route.project_id,
            upload=upload,
            speed=speed,
            avoid=avoid_settings({"navigation": self._navigation}),
            pass_cost=pass_cost,
            # 桌面 launch_route：打点路线 centerline_only=True 时 verify 固定为 False。
            verify_path=False,
            username=username,
            password=password,
            port=port,
            known_hosts=str(KNOWN_HOSTS_PATH),
            pose_settle_seconds=self._cruise_float("localize_settle_seconds", 3.0, 0.0, 30.0),
            pose_stable_seconds=self._cruise_float("localize_stable_seconds", 2.0, 0.0, 30.0),
            pose_stable_xy=self._cruise_float("localize_stable_xy", 0.01, 0.001, 0.2),
            pose_stable_yaw=math.radians(self._cruise_float("localize_stable_yaw_deg", 3.0, 0.1, 60.0)),
            pose_min_samples=min_samples,
            pose_max_age=self._cruise_float("localize_max_pose_age", 2.0, 0.2, 10.0),
            route=route,
            start_retry_limit=max(1, min(20, int(self._cruise_float("start_retry_limit", 4.0, 1.0, 20.0)))),
            start_retry_interval=self._cruise_float("start_retry_interval", 5.0, 0.0, 60.0),
            status_log_interval=self._cruise_float("status_log_interval", 10.0, 0.0, 3600.0),
            disable_native_vision=bool(self._config.get("disable_native_vision", True)),
        )

    def _gate_for(self, vehicle, route):
        starts = self._config.get("starts") if isinstance(self._config, dict) else None
        raw = None
        if isinstance(starts, dict):
            for key in (str(vehicle.number), vehicle.vehicle_id):
                if key and key in starts:
                    raw = starts[key]
                    break
        if raw is None or (isinstance(raw, str) and raw.strip().lower() in ("", "auto")):
            # 默认严格按存档路线起点（路线_4版 为 #51），1、2 号车一致；
            # 如需错开起点可在 fleet_cruise.starts 中按车号覆盖。
            return route.gate_for(0.0)
        return route.gate_by_label(raw)

    # -- 状态 -------------------------------------------------------------
    def _local_state(self):
        states = [vehicle.state for vehicle in self._vehicles]
        if any(state == "stopping" for state in states):
            return "stopping"
        if any(state in ("connecting", "starting", "localizing", "launching") for state in states):
            return "starting"
        if any(state == "cruising" for state in states):
            return "cruising"
        return "idle"

    @staticmethod
    def _combine_overall(local_state, legacy_state):
        for state in ("stopping", "starting", "cruising"):
            if local_state == state or legacy_state == state:
                return state
        return "idle"

    def _remember(self, request_id, result):
        self._requests[request_id] = result
        while len(self._requests) > REQUEST_MEMORY:
            self._requests.pop(next(iter(self._requests)))

    # -- 旧车后端（3、4 号车）转发 -----------------------------------------
    def _legacy_snapshot(self):
        """返回 (3、4 号车条目, 旧车整体状态, 旧车速度)；未配置或不可用时给出占位原因。"""
        if self._legacy is None or not self._legacy.configured:
            return legacy_entries(LEGACY_REASON), "idle", None
        try:
            payload = self._legacy.state()
        except LegacyCruiseError as exc:
            return legacy_entries(_reason_text(exc)), "idle", None
        entries = legacy_vehicles(payload)
        return entries, legacy_overall(payload, entries), legacy_speed(payload)

    def _legacy_start(self, request_id, speed):
        """把启动请求转发给旧车后端，返回 (3、4 号车启动报告, 本次受理的车号)。"""
        if self._legacy is None or not self._legacy.configured:
            return [dict(item, accepted=False) for item in legacy_entries(LEGACY_REASON)], []
        try:
            payload = self._legacy.start(request_id, speed)
        except LegacyCruiseError as exc:
            return [dict(item, accepted=False) for item in legacy_entries(_reason_text(exc))], []
        entries = legacy_vehicles(payload, start_report=True)
        accepted = [item["number"] for item in entries if item.get("accepted")]
        if not accepted and payload.get("ok") and str(payload.get("state")) == "accepted":
            # 旧车后端未返回 accepted 字段时，按刚进入启动流程的车辆兜底。
            accepted = [item["number"] for item in entries
                        if item["state"] in ("connecting", "starting", "localizing", "launching")]
        return entries, accepted

    def _legacy_stop(self):
        """把停止请求转发给旧车后端，返回 (3、4 号车条目, 旧车整体状态)。"""
        if self._legacy is None or not self._legacy.configured:
            return legacy_entries(LEGACY_REASON), "idle"
        try:
            payload = self._legacy.stop()
        except LegacyCruiseError as exc:
            return legacy_entries(_reason_text(exc)), "idle"
        entries = legacy_vehicles(payload)
        return entries, legacy_overall(payload, entries)

    def snapshot(self):
        route = None
        try:
            route = self._route()
        except ValueError:
            route = None
        legacy_reports, legacy_state, legacy_speed = self._legacy_snapshot()
        with self._lock:
            local_state = self._local_state()
            speed = self._speed
            if local_state == "idle" and legacy_state != "idle" and legacy_speed is not None:
                speed = legacy_speed
            return {
                "ok": True,
                "state": self._combine_overall(local_state, legacy_state),
                "route": ({"name": route.name, "length": round(route.length, 3), "laps": 0}
                          if route is not None else None),
                "speed": round(float(speed), 2),
                "vehicles": [vehicle.entry() for vehicle in self._vehicles] + legacy_reports,
            }

    # -- 启动 -------------------------------------------------------------
    def start(self, request_id, speed=None):
        chosen = self._resolve_speed(speed)
        with self._lock:
            cached = self._requests.get(request_id)
            if cached is not None:
                return copy.deepcopy(cached)
        route = None
        route_error = ""
        try:
            route = self._route()
        except ValueError as exc:
            route_error = str(exc)
        with self._lock:
            cached = self._requests.get(request_id)
            if cached is not None:
                return copy.deepcopy(cached)
            reports, accepted = self._local_start(route, route_error, chosen)
        # 旧车后端转发不持锁：即使旧车后端响应慢，也不阻塞前端的状态轮询。
        legacy_reports, legacy_accepted = self._legacy_start(request_id, chosen)
        reports = reports + legacy_reports
        accepted = sorted(set(accepted) | set(legacy_accepted))
        route_view = ({"name": route.name, "length": round(route.length, 3), "laps": 0}
                      if route is not None else None)
        if accepted:
            result = {
                "ok": True,
                "state": "accepted",
                "request_id": request_id,
                "task_id": request_id,
                "speed": chosen,
                "reason": "%s 号车巡航启动请求已受理（%.2f m/s），正在连接车辆并下发路线"
                          % ("、".join(str(number) for number in accepted), chosen),
                "route": route_view,
                "vehicles": reports,
            }
            with self._lock:
                self._speed = chosen
        else:
            result = {
                "ok": False,
                "state": "blocked",
                "request_id": request_id,
                "speed": chosen,
                "reason": "四车巡航未启动",
                "route": route_view,
                "vehicles": reports,
            }
        with self._lock:
            self._remember(request_id, result)
            self._log("巡航启动 %s：%s" % (request_id[:8], result.get("reason", "")))
        return copy.deepcopy(result)

    def _local_start(self, route, route_error, speed):
        """受理本后端的 1、2 号车，返回 (逐车报告, 本次受理的车号)。"""
        if route is None:
            reports = []
            for vehicle in self._vehicles:
                reason = route_error if vehicle.available else MISSING_REASON
                reports.append(vehicle.entry(ready=False, started=False, accepted=False, reason=reason))
            return reports, []
        upload = self._upload(route)
        context = self._context(route, upload, speed)
        reports = []
        accepted = []
        for vehicle in self._vehicles:
            if not vehicle.available:
                reports.append(vehicle.entry(ready=False, started=False, accepted=False,
                                             reason=MISSING_REASON))
                continue
            if vehicle.state in STOPPABLE_STATES:
                reports.append(vehicle.entry(
                    ready=True, started=vehicle.state == "cruising", accepted=False,
                    reason="巡航任务已在运行（%s）" % STATE_LABELS.get(vehicle.state, vehicle.state),
                ))
                continue
            if vehicle.alive():
                reports.append(vehicle.entry(ready=True, started=False, accepted=False,
                                             reason="上一轮巡航正在收尾，请稍后再试"))
                continue
            try:
                gate = self._gate_for(vehicle, route)
                plan = route.plan(gate)
            except (ValueError, CruiseError) as exc:
                reports.append(vehicle.entry(ready=False, started=False, accepted=False,
                                             reason=_reason_text(exc)))
                continue
            try:
                vehicle.begin(self, context, plan)
            except CruiseError as exc:
                reports.append(vehicle.entry(ready=False, started=False, accepted=False,
                                             reason=_reason_text(exc)))
                continue
            accepted.append(vehicle.number)
            reports.append(vehicle.entry(
                ready=True, started=False, accepted=True,
                reason="已受理，正在启动巡航（计圈节点 #%s）" % gate.label,
            ))
        return reports, accepted

    # -- 停止 -------------------------------------------------------------
    def stop(self):
        with self._lock:
            targets = [vehicle for vehicle in self._vehicles if vehicle.state in STOPPABLE_STATES]
            for vehicle in targets:
                vehicle.request_stop()
            # 停止响应按发起时的目标车辆给出「stopping」；线程收尾很快时也不影响本次应答。
            local_state = "stopping" if targets else self._local_state()
        legacy_reports, legacy_state = self._legacy_stop()
        with self._lock:
            local_entries = [vehicle.entry() for vehicle in self._vehicles]
        stopping = [vehicle.number for vehicle in targets]
        stopping += [item["number"] for item in legacy_reports if item["state"] == "stopping"]
        stopping = sorted(set(stopping))
        if stopping:
            self._log("巡航停止：%s 号车" % "、".join(str(number) for number in stopping))
            reason = ("已下发停止指令，%s 号车正在停车并结束导航"
                      % "、".join(str(number) for number in stopping))
        else:
            reason = "当前没有正在运行的巡航任务"
        return {
            "ok": True,
            "state": self._combine_overall(local_state, legacy_state),
            "reason": reason,
            "vehicles": local_entries + legacy_reports,
        }

    def shutdown(self):
        with self._lock:
            targets = [vehicle for vehicle in self._vehicles
                       if vehicle.state in STOPPABLE_STATES or vehicle.alive()]
            for vehicle in targets:
                vehicle.request_stop()
            threads = [vehicle.thread for vehicle in targets if vehicle.thread]
        for thread in threads:
            thread.join(timeout=4.0)
