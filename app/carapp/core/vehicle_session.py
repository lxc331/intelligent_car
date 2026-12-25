# -*- coding: utf-8 -*-
"""一台车的完整运行时：连接、状态、画面、标定、会话代号。

设计要点（多车并行）
--------------------
· **一个实例 = 一台车**。会话之间不共享任何可变对象，命令只会走自己的
  ``bridge``，所以"发给 A 的指令被 B 收到"在物理上不可能发生。
· **会话代号（generation）属于会话自己**：重连只影响本会话，切车也不再
  需要全局计数器。所有跨线程回调都带 generation，旧会话的数据会被丢弃。
· **状态机代替散落的布尔**：``stopped / connecting / online / degraded``
  加一个原因字符串，界面不需要自己拼 ``ws_connected and cam_connected``。
· **标定属于会话**：``calibration`` 是这台车的有效参数，不写回全局配置，
  两台车并行时不会互相覆盖云台限位。

本模块不依赖 Tk：所有方法都可以在无窗口环境下测试。
"""

import math
import queue
import threading
import time

from carapp.core.camera import DEFAULT_QUALITY, CameraStream, normalize_quality
from carapp.core.drive_speed import MAX_DRIVE_SPEED
from carapp.core.realtime_ros import RealtimeRosDelivery
from carapp.core.rosbridge import RosBridge
from carapp.core.vehicle_runtime import VehicleRuntime
from carapp.model.state import CarState

# 底盘指令上限；接车时由工厂按配置覆盖。超限直接拒绝而不是悄悄截断。
DEFAULT_MAX_SPEED = MAX_DRIVE_SPEED
DEFAULT_MAX_TURN = .80

# 会话状态
STOPPED = "stopped"
CONNECTING = "connecting"
ONLINE = "online"
DEGRADED = "degraded"


def node_graph_summary(nodes):
    """把 /rosapi/nodes 的原始列表解释成（去重后的节点数, 重名条数）。

    共享 DDS 域里两台车的同名节点在列表里各占一条：界面只该显示去重后的
    数量，重名条数用来判定「两车共用一个域」。连接时的一次性检查和周期
    轮询必须用同一套口径，否则同一张图会算出两个数字（现场：刚连上 33，
    6 秒后变 54）。
    """
    values = [str(node) for node in (nodes or ()) if str(node or "").strip()]
    return len(set(values)), len(values) - len(set(values))


def compute_status(*, started, ws_connected, cam_connected, identity_ok=None,
                   camera_expected=True):
    """把若干独立信号收敛成 (状态, 原因)。纯函数，便于离线验证。"""
    if not started:
        return STOPPED, "未连接"
    if identity_ok is False:
        return DEGRADED, "车辆身份不符，已禁止下发指令"
    if not ws_connected:
        return CONNECTING, "等待 ROS 连接"
    if camera_expected and not cam_connected:
        return DEGRADED, "ROS 已连接，画面未就绪"
    return ONLINE, "在线"


def _as_callbacks(value):
    """功能页可能返回单个回调，也可能返回回调列表，这里统一成元组。"""
    if value is None:
        return ()
    if callable(value):
        return (value,)
    return tuple(value)


class VehicleSession:
    """一台车。创建后调用 :meth:`start`，退出时调用 :meth:`stop`。

    参数里的 ``bridge_factory`` / ``camera_factory`` / ``identity_provider``
    都可以注入假实现，测试不需要真车与真网络。
    """

    def __init__(self, profile_id, host, *, name="", transport="sta",
                 ws_port=9090, http_port=8080, camera_topic="/image_raw",
                 camera_mode="jpeg", camera_width=0, camera_quality=DEFAULT_QUALITY,
                 base_topic="/controller/cmd_vel",
                 sta_ssid="", calibration=None, config=None, log=None, on_message=None,
                 max_speed=DEFAULT_MAX_SPEED, max_turn=DEFAULT_MAX_TURN,
                 identity_provider=None, connection_guard=None, frame_handler=None,
                 bridge_factory=RosBridge,
                 camera_factory=CameraStream, delivery_factory=RealtimeRosDelivery,
                 clock=time.monotonic):
        self.id = str(profile_id)
        self.host = str(host)
        self.name = name or self.id
        self.transport = transport
        self.ws_port = int(ws_port)
        self.http_port = int(http_port)
        self.camera_topic = camera_topic
        self.camera_mode = camera_mode
        # 画面宽度（0=原始）；换分辨率只重建视频流，不碰 ROS 连接。
        self.camera_width = max(0, int(camera_width or 0))
        # JPEG 质量（0=用服务端默认）；只在 jpeg 模式拼进拉流地址。
        self.camera_quality = normalize_quality(camera_quality)
        self.base_topic = base_topic
        self.sta_ssid = sta_ssid or ""
        # 该车的有效标定（servo/traffic_light/junction 等），不写回全局 cfg。
        # 运行时以 session.config 为准；此字段仅保留给启动自检与旧测试。
        self.calibration = dict(calibration or {})
        # 该车的完整配置视图：页面按 vehicle_id 取它，而不是读全局 cfg。
        # 工厂没注入时为空，AppContext.config_for() 会回退到全局 cfg 兼容测试。
        self.config = dict(config) if isinstance(config, dict) else None
        # 运行时容器：把这台车的配置/任务/联锁收在一起；由本会话独占。
        self.runtime = VehicleRuntime(self, self.config)

        self.log = log or (lambda text: None)
        self.on_message = on_message      # (session, topic, msg, received_at)
        self.identity_provider = identity_provider
        self.connection_guard = connection_guard
        self.frame_handler = frame_handler
        self._clock = clock
        self._bridge_factory = bridge_factory
        self._camera_factory = camera_factory
        self._delivery_factory = delivery_factory
        self._max_speed = float(max_speed)
        self._max_turn = float(max_turn)

        self.state = CarState()
        self.frames = queue.Queue(maxsize=1)
        self.generation = 0
        self.started = False
        self.identity = ""
        self.identity_ok = None           # None=未核对；False=不符
        self.bridge = None
        self.camera = None
        self.delivery = self._delivery_factory()

        self._lock = threading.Lock()
        self._identity_thread = None
        self._subscribed = False
        self._started_at = 0.0
        # 由功能页订阅的话题（/map、/tf、/scan_raw ...）。会话移除时显式
        # unsubscribe，避免旧 bridge 重连后把孤儿订阅一直补发下去。
        self._feature_topics = set()
        # 画面租约：谁在显示这台车，谁持有租约。没有租约就不建视频连接，
        # 多车时只有"正在看的那台"占带宽，其余车只保持 ROS。
        self._stream_leases = set()
        # 实时话题回调；由功能页通过 set_realtime_handlers 注入，
        # start() 时按当前 generation 生效，重连后由 delivery 自己清空旧数据。
        self._handlers = {}
        self._resets = ()

    # ---------------------------------------------------------------- 生命周期
    def start(self):
        """建立 ROS 连接；只有被显示（持有画面租约）时才同时拉视频流。"""
        with self._lock:
            if self.started:
                return False
            self.started = True
            self.generation += 1
            self._started_at = self._clock()
            self.identity_ok = None
            self.identity = ""
            self._subscribed = False
            self.delivery.begin(self.generation, self._handlers, self._resets)
            self.bridge = self._make_bridge()
            self.camera = self._make_camera(self.camera_topic) if self._stream_leases else None
            camera = self.camera
        self.bridge.start()
        if camera is not None:
            camera.start()
        self.state.update(ws_connected=False, cam_connected=False, cam_size=None,
                          cam_fps=0.0, ws_detail="正在连接",
                          cam_error="等待画面" if camera is not None else "未显示，暂不拉流")
        self.log("会话启动：%s（%s）%s" % (
            self.name, self.host, "" if camera is not None else " · 未拉画面"))
        return True

    def stop(self, quiet=False):
        """断开本会话；其他会话不受影响。"""
        with self._lock:
            if not self.started:
                return False
            self.started = False
            bridge, camera = self.bridge, self.camera
            self.bridge = None
            self.camera = None
        if bridge is not None:
            try:
                self._publish_stop(bridge)
            except Exception:
                pass
            self._feature_topics.clear()
            clear = getattr(bridge, "clear_subscriptions", None)
            if callable(clear):
                clear()          # 重连补订表里不留任何孤儿话题
            try:
                bridge.stop()
            except Exception:
                pass
        if camera is not None:
            try:
                camera.stop()
            except Exception:
                pass
        self.delivery.invalidate()
        self.state.update(ws_connected=False, cam_connected=False,
                          base_cmd=(0.0, 0.0), base_vy=0.0)
        if not quiet:
            self.log("会话已断开：%s" % self.name)
        return True

    def _make_bridge(self):
        kwargs = {"on_message": self._on_message, "on_status": self._on_status,
                  "log": self.log, "label": self.id}
        if self.connection_guard is not None:
            kwargs["connection_guard"] = self.connection_guard
        return self._bridge_factory(self.host, self.ws_port, **kwargs)

    def _make_camera(self, topic):
        kwargs = {"log": self.log, "width": self.camera_width,
                  "quality": self.camera_quality}
        if self.frame_handler is not None:
            kwargs["frame_handler"] = self.frame_handler
        return self._camera_factory(self.host, self.http_port, topic,
                                    self.camera_mode, self.frames, **kwargs)

    def refresh_config(self, config):
        """地址/档案变化后重算配置视图，不重建连接。

        地址变化时 ``change_host`` 会直接重建会话；这里用于只改了 SSID、
        档案名等不影响连接的情况，避免 ``config_for()`` 继续返回旧值。
        """
        self.config = dict(config) if isinstance(config, dict) else None
        self.runtime.refresh_config(self.config)
        return self.config

    def set_frame_handler(self, handler):
        """挂画面帧处理器（红绿灯检测）。

        换处理器≠换视频连接：CameraStream 支持运行中替换，因此切车时给新
        active 换 handler 不会让任何一路画面黑屏重连（“全部车”模式下尤其
        明显）。只有不支持动态替换的旧相机实现才回退到 restart_camera。
        """
        if handler is self.frame_handler:
            return False
        self.frame_handler = handler
        if self.camera is None:
            return True
        setter = getattr(self.camera, "set_frame_handler", None)
        if callable(setter):
            setter(handler)
            return True
        return self.restart_camera()

    # ------------------------------------------------------------ 画面按需拉流
    @property
    def streaming(self):
        """是否正在拉视频流（只表示"有人看"，不代表画面已就绪）。"""
        return self.camera is not None

    def acquire_stream(self, owner="ui"):
        """声明"这台车的画面正在被显示"。

        第一个租约会真正建立视频连接；重复调用同一个 owner 不会重建。
        返回 True 表示本次调用**新开**了视频流。
        """
        owner = str(owner)
        with self._lock:
            if owner in self._stream_leases:
                return False
            first = not self._stream_leases
            self._stream_leases.add(owner)
            if not (first and self.started and self.camera is None):
                return False
            self.camera = self._make_camera(self.camera_topic)
            camera = self.camera
        camera.start()
        self.state.update(cam_connected=False, cam_size=None, cam_fps=0.0,
                          cam_error="等待画面")
        self.log("开始拉取画面：%s（%s）" % (self.name, self.camera_topic))
        return True

    def release_stream(self, owner="ui"):
        """撤销租约；最后一个租约撤销时才断开视频连接，ROS 不动。

        返回 True 表示本次调用**停掉**了视频流。
        """
        owner = str(owner)
        with self._lock:
            if owner not in self._stream_leases:
                return False
            self._stream_leases.discard(owner)
            if self._stream_leases or self.camera is None:
                return False
            camera, self.camera = self.camera, None
        try:
            camera.stop_record()
        except Exception:
            pass
        try:
            camera.stop()
        except Exception:
            pass
        # 丢弃残留帧：下次显示时不会先闪一下旧画面。
        try:
            while True:
                self.frames.get_nowait()
        except queue.Empty:
            pass
        self.state.update(cam_connected=False, cam_size=None, cam_fps=0.0,
                          cam_error="未显示，暂不拉流")
        self.log("停止拉取画面：%s（省带宽，ROS 保持连接）" % self.name)
        return True

    def restart_camera(self, topic=None):
        """切换画面话题：只换视频流，ROS 连接与状态保持。"""
        if topic:
            self.camera_topic = topic
        if not self.started:
            return False
        if not self._stream_leases:
            # 没人看这台车：只记住话题，等真正显示时按新话题建流。
            return True
        with self._lock:
            old = self.camera
            self.camera = self._make_camera(self.camera_topic)
            new = self.camera
        if old is not None:
            try:
                old.stop_record()
            except Exception:
                pass
            try:
                old.stop()
            except Exception:
                pass
        new.start()
        self.state.update(cam_connected=False, cam_size=None, cam_fps=0.0)
        return True

    def restart_bridge(self):
        """强制重建 ROS 连接线程（不动相机、不动后台任务的归属）。

        ``RosBridge`` 自己有无限重试，正常情况不需要这个；它是给两种场景兜底：
        连接线程异常退出/卡死时看门狗自愈，以及用户点车辆条要求"立刻重连"。
        返回是否真的重建（未启动或已连接时不动正在工作的连接）。
        """
        with self._lock:
            bridge = self.bridge
            started = self.started
        if not started or bridge is None:
            return False
        if getattr(bridge, "connected", False):
            return False
        restart = getattr(bridge, "restart", None)
        if not callable(restart):
            return False
        restart()
        self.state.update(ws_connected=False, ws_detail="正在重连")
        self.log("重建 ROS 连接：%s（%s）" % (self.name, self.host))
        return True

    def set_camera_width(self, width):
        """切换画面分辨率：只重建这一路视频流，ROS 连接与导航都不受影响。

        没在拉流时只记下新值，等真正显示时按新分辨率建流。
        """
        width = max(0, int(width or 0))
        if width == self.camera_width:
            return False
        self.camera_width = width
        if self.started:
            self.restart_camera()
        return True

    # ---------------------------------------------------------------- 回调（后台线程）
    def _on_status(self, connected, detail=""):
        session_generation = self.generation
        self.state.update(ws_connected=bool(connected), ws_detail=detail or "")
        self.delivery.set_connected(session_generation, bool(connected))
        if connected:
            # 重连后先补一脚零速：断线期间车可能还在按上一条指令走，
            # 订阅之前先把底盘压住，再恢复状态订阅（不恢复运动）。
            self.stop_base()
            self._subscribe_defaults()
            self._start_identity_check()
        else:
            self._subscribed = False
            # 断线后清空遥测与动作目标，避免界面继续显示上一刻的假状态。
            self.state.update(node_count=None, battery_mv=None, pose=None, pose_seen_at=0.0,
                              servo_targets={}, gripper_target=None,
                              base_cmd=(0.0, 0.0), base_vy=0.0)

    def _subscribe_defaults(self):
        if self._subscribed or self.bridge is None:
            return
        self._subscribed = True
        self.bridge.subscribe("/odom", throttle_ms=100)
        self.bridge.subscribe("/ros_robot_controller/battery", throttle_ms=1000)
        # 连上就问一次图：如果同一台车的图里出现重名节点，说明另一台车也挂在
        # 同一个 ROS 域上——此时任何 cmd_vel 都会同时到达两台车，必须先隔离。
        try:
            self.bridge.call_service("/rosapi/nodes", {}, self._on_nodes_checked)
        except Exception:
            pass

    def _on_nodes_checked(self, values, result):
        if not result or not self.started:
            return
        nodes = (values or {}).get("nodes") or []
        count, duplicates = node_graph_summary(nodes)
        self.state.update(node_count=count, shared_graph=duplicates > 0,
                          duplicate_nodes=duplicates)
        if duplicates <= 0:
            return
        names = sorted({n for n in nodes if nodes.count(n) > 1})[:4]
        self.log("⚠ 检测到共享 ROS 域：本机图里有 %d 个重名节点（如 %s）。"
                 "发往 %s 的指令会同时到达另一台车。"
                 "请在车端设置不同的 ROS_DOMAIN_ID，或 ROS_LOCALHOST_ONLY=1 后重启节点。"
                 % (duplicates, "、".join(names) or "未知", self.name))

    def _on_message(self, topic, msg):
        received_at = self._clock()
        if not isinstance(msg, dict):
            return
        if self.delivery.handles(topic):
            self.delivery.deliver(self.generation, topic, msg, received_at)
            return
        self._absorb(topic, msg, received_at)
        if self.on_message is not None:
            try:
                self.on_message(self, topic, msg, received_at)
            except Exception as exc:
                self.log("会话 %s 的界面回调失败：%s" % (self.name, exc))

    def _absorb(self, topic, msg, received_at):
        """把通用话题写进本会话状态；各功能各自订阅自己的话题。"""
        if topic.endswith("/odom"):
            try:
                pose = msg["pose"]["pose"]
                q = pose["orientation"]
                self.state.update(
                    pose=(float(pose["position"]["x"]), float(pose["position"]["y"]),
                          math.degrees(2 * math.atan2(float(q["z"]), float(q["w"])))),
                    pose_seen_at=received_at)
            except Exception:
                pass
        elif topic.endswith("battery"):
            raw = msg.get("voltage")
            if raw is None:
                raw = msg.get("data")
            try:
                if raw is not None:
                    self.state.update(battery_mv=float(raw))
            except (TypeError, ValueError):
                pass

    # ---------------------------------------------------------------- 身份核对
    def _start_identity_check(self):
        provider = self.identity_provider
        if provider is None or self._identity_thread is not None:
            return
        generation = self.generation

        def worker():
            try:
                result = provider()
            except Exception as exc:
                result = {"ok": False, "identity": "", "detail": str(exc)}
            if not self.started or generation != self.generation:
                return
            identity = result.get("identity") or ""
            self.identity = identity
            if not result.get("ok"):
                # 读不到（没密码/没主机密钥/SSH 不通）不等于连错车：
                # 保持"未核对"，不阻塞下发，也不刷告警。
                self.identity_ok = None
                return
            expected = self.id
            if expected and not expected.startswith("manual:") and identity != expected:
                self.identity_ok = False
                self.state.update(vehicle_identity=identity, vehicle_identity_ok=False)
                self.log("⚠ 车辆身份不符：连到的是 %s，当前档案是 %s；"
                         "已禁止下发指令，请核对车辆与连接地址" % (identity or "未知", expected))
                return
            self.identity_ok = True
            self.state.update(vehicle_identity=identity, vehicle_identity_ok=True)
            self.log("车辆身份核对通过：%s" % identity)

        self._identity_thread = threading.Thread(
            target=worker, name="identity:%s" % self.id, daemon=True)
        self._identity_thread.start()

    # ---------------------------------------------------------------- 指令
    @property
    def connected(self):
        return bool(self.state.get("ws_connected"))

    @property
    def can_command(self):
        """身份不符时禁止下发；未核对（None）不阻塞，避免无密码的现场用不了。"""
        return self.started and self.identity_ok is not False

    def publish_twist(self, vx=0.0, vy=0.0, wz=0.0, quiet=False):
        try:
            vx, vy, wz = float(vx), float(vy), float(wz)
        except (TypeError, ValueError):
            return False
        if not all(math.isfinite(v) for v in (vx, vy, wz)):
            return False
        if math.hypot(vx, vy) > self._max_speed + 1e-9 \
                or abs(wz) > self._max_turn + 1e-9:
            self.log("拒绝超限指令：%s vx=%.2f vy=%.2f wz=%.2f" % (self.name, vx, vy, wz))
            return False
        if not self.can_command:
            self.log("%s 身份不符，已拒绝下发指令" % self.name)
            return False
        bridge = self.bridge
        if bridge is None:
            return False
        ok = bridge.publish(self.base_topic, {
            "linear": {"x": vx, "y": vy, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": wz},
        })
        if ok:
            self.state.update(base_cmd=(vx, wz), base_vy=vy)
            if not quiet and (vx or vy or wz):
                self.state.update(last_action="%s vx=%.2f vy=%.2f wz=%.2f" % (self.name, vx, vy, wz))
        return ok

    def stop_base(self):
        bridge = self.bridge
        if bridge is None:
            return
        self._publish_stop(bridge)
        self.state.update(base_cmd=(0.0, 0.0), base_vy=0.0)

    def _publish_stop(self, bridge):
        for _ in range(3):
            bridge.publish(self.base_topic, {
                "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            })

    def subscribe(self, topic, throttle_ms=0, message_type=None):
        bridge = self.bridge
        if bridge is None:
            return False
        ok = bridge.subscribe(topic, throttle_ms, message_type=message_type)
        if ok:
            self._feature_topics.add(topic)
        return ok

    def clear_feature_subscriptions(self, *, bridge=None):
        """显式退订本会话的功能话题；保留 /odom 等默认遥测订阅。

        只在会话**真正被移除或重建**时调用。普通切车不能退订：阶段一依赖
        旧车保留 /scan_raw 订阅，让后台巡航继续收到雷达帧。
        """
        target = bridge if bridge is not None else self.bridge
        unsub = getattr(target, "unsubscribe", None) if target is not None else None
        for topic in sorted(self._feature_topics):
            try:
                if callable(unsub):
                    unsub(topic)
            except Exception:
                pass
        self._feature_topics.clear()

    def set_realtime_handlers(self, handlers, reset_callbacks=(), *, reset_data=True):
        """注册绕开 UI 队列的实时话题回调（雷达等）。

        回调在本会话的接收线程里执行，**不得访问 Tk 控件**。启动后再调用
        也会立刻生效；会话重启时使用同一份注册表。

        这里只是「换回调」，不是「开始一次新连接」：切车时 App 会对每台会话
        重绑 handlers（且不再清空实时数据），但已连上的会话不会再触发
        _on_status。若用 begin() 把 _connected 清零，deliver() 会一直丢弃
        /scan_raw，切车后雷达就永远不可用。用 rebind 按真实连接状态对齐；
        reset_data=False 让切车保留逐车雷达数据，界面也不闪「雷达不可用」。
        """
        self._handlers = {topic: _as_callbacks(cbs) for topic, cbs in (handlers or {}).items()}
        self._resets = tuple(reset_callbacks or ())
        if self.started:
            self.delivery.rebind(self.generation, self._handlers,
                                 self._resets, self.connected, reset=reset_data)

    # ---------------------------------------------------------------- 读取
    @property
    def status(self):
        return self.snapshot()["status"]

    def camera_connected(self):
        camera = self.camera
        if camera is None:
            return False
        return bool(getattr(camera, "connected", False)
                    and getattr(camera, "last_frame_at", 0.0)
                    and getattr(camera, "size", None))

    def snapshot(self):
        """状态 + 指标的一次性快照，供 UI 每帧读取（不做耗时计算）。"""
        state = self.state.snapshot()
        camera = self.camera
        cam_ok = self.camera_connected()
        wanted = bool(self._stream_leases)
        metrics = self.bridge.stats() if self.bridge is not None else {}
        status, reason = compute_status(
            started=self.started,
            ws_connected=bool(state.get("ws_connected")),
            cam_connected=cam_ok,
            identity_ok=self.identity_ok,
            camera_expected=wanted)
        return {
            "id": self.id,
            "name": self.name,
            "host": self.host,
            "transport": self.transport,
            "status": status,
            "reason": reason,
            "ws_connected": bool(state.get("ws_connected")),
            "cam_connected": cam_ok,
            "shared_graph": bool(state.get("shared_graph")),
            "duplicate_nodes": int(state.get("duplicate_nodes") or 0),
            "streaming": self.camera is not None,
            "stream_expected": wanted,
            "identity": self.identity,
            "identity_ok": self.identity_ok,
            "battery_mv": state.get("battery_mv"),
            "pose": state.get("pose"),
            "cam_size": getattr(camera, "size", None) if cam_ok else None,
            "cam_fps": camera.fps() if (camera and cam_ok) else 0.0,
            "camera_topic": self.camera_topic,
            "last_message_age": metrics.get("last_message_age"),
            "messages": metrics.get("messages", 0),
            "reconnects": metrics.get("reconnects", 0),
            "uptime": (self._clock() - self._started_at) if self.started else 0.0,
        }
