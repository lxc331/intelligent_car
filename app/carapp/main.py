# -*- coding: utf-8 -*-
"""小程序主入口：组装窗口、启动后台连接、驱动 UI 刷新。

对外只暴露一个 main()，双击 run.bat 或 `python -m carapp.main` 都会走到这里。
"""

import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

# 允许 `python carapp/main.py` 与 `python -m carapp.main` 两种启动方式
APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from carapp.config import (effective_calibration, effective_config, load_config,
                           save_config, save_preferences)  # noqa: E402
from carapp.core.discovery import scan as scan_net  # noqa: E402
from carapp.core.connection import (diagnose, nearby_ssids, require_wifi,  # noqa: E402
                                    search_prefixes, wifi_ssid)
from carapp.core.connection_profiles import (apply_connection, get_profile, plan_connection,
                                             TRANSPORT_LABELS)  # noqa: E402
from carapp.core.credentials import local_password  # noqa: E402
from carapp.core.vehicle_identity import verify_vehicle_identity  # noqa: E402
from carapp.core.vehicle_factory import VehicleSessionFactory  # noqa: E402
from carapp.core.vehicle_policy import auto_connect_specs  # noqa: E402
from carapp.core.vehicle_process import NativeVisionProcessManager  # noqa: E402
from carapp.core.vehicle_registry import VehicleRegistry  # noqa: E402
from carapp.core.vehicle_session import node_graph_summary  # noqa: E402
from carapp.core.vision import VisionDetector  # noqa: E402
from carapp.features import FEATURES  # noqa: E402
from carapp.features.base import AppContext  # noqa: E402
from carapp.features.traffic_light import TrafficLightControl  # noqa: E402
from carapp.model.state import CarState  # noqa: E402
from carapp.ui import theme  # noqa: E402
from carapp.ui.focus import window_has_focus  # noqa: E402
from carapp.ui.logpanel import LogPanel  # noqa: E402
from carapp.ui.topbar import TopBar  # noqa: E402
from carapp.ui.videoscreen import MODE_ACTIVE, MODE_ALL, normalize_mode  # noqa: E402

try:
    from PIL import Image  # noqa: F401
    HAS_PIL = True
except Exception:
    HAS_PIL = False


class App:
    def __init__(self, cfg):
        self.cfg = cfg
        self.root = tk.Tk()
        self.root.title("小车控制台  ·  ClawPi")
        self.root.geometry("1240x980")
        self.root.minsize(1000, 720)
        self.root.configure(bg=theme.BG)
        theme.style_ttk(self.root)

        self.ctx = AppContext(self)
        # 多车：所有连接对象都归会话所有；App 只持有注册表。
        self.registry = VehicleRegistry(log=self.log)
        self.factory = VehicleSessionFactory(
            ws_port=int(cfg["car"]["ws_port"]),
            http_port=int(cfg["car"]["http_port"]),
            camera_topic=cfg["camera"].get("default_topic", "/image_raw"),
            camera_mode="jpeg" if HAS_PIL else "png",
            camera_width=cfg["camera"].get("width") or 0,
            camera_quality=cfg["camera"].get("quality", 75),
            base_topic=cfg["base"].get("topic", "/controller/cmd_vel"),
            log=self.log,
            on_message=self._on_session_message,
            identity_provider_factory=self._identity_provider,
            calibration_for=lambda profile_id: effective_calibration(self.cfg, profile_id),
            config_for=lambda profile_id, profile, transport, host: effective_config(
                self.cfg, profile_id, profile=profile, transport=transport, host=host),
            guard_factory=self._guard_for_profile)
        self._null_state = CarState()          # 没有任何会话时的只读占位
        self.cam_topic = None
        self.frame_listeners = []
        # 全局画面显示模式：active=只显示顶栏选中的车，all=所有已连接车辆同屏。
        # 它决定拉几条视频流，所以放在 App 上，任何页面都读同一个值。
        self.video_mode = normalize_mode((cfg.get("camera") or {}).get("show_mode"))
        # 广播灯态页的监听开关。默认关闭，打开后才允许导航启用红绿灯检查点。
        self._signal_listening_enabled = False
        # 按车的帧订阅：多车同屏时每格只收自己那台车的帧。
        self._session_frame_listeners = {}
        self.logpanel = None
        self._log_queue = queue.Queue()
        self._ui_queue = queue.Queue()
        self._scan_running = False
        self._connection_notice = None
        # 长断线解释：session.id -> 首次发现断线的时间 / 是否已解释过
        self._outage_since = {}
        self._outage_hint = {}
        self._nodes_timer = None
        self._recover_timer = None
        self._tick_timer = None
        self._closing = False
        self._active_feature = None
        self._had_window_focus = False
        self._focus_timer = None
        # 已给活跃会话注册过功能订阅/实时回调的标记：(id, generation)
        self._wired_key = None
        self._subscribed_key = None
        # 每台会话各自的功能订阅标记：后台车也要有自己的 /tf、/scan_raw。
        self._subscribed_keys = {}
        self._active_was_connected = False
        # Tk 回调里的异常默认只打到控制台；run.bat 窗口被挡住时看起来就是
        # “点了没反应”。统一转进日志面板，现场才能看到原因。
        self.root.report_callback_exception = self._report_ui_error

        self.vision = self._build_vision(cfg)
        self.traffic_light = TrafficLightControl(self.ctx)
        self.native_vision = NativeVisionProcessManager(
            username=(cfg.get("terminal") or {}).get("username") or "pi",
            password=local_password(),
            port=int((cfg.get("terminal") or {}).get("port") or 22),
            known_hosts=os.path.join(APP_DIR, "config", "ssh_known_hosts"),
            log=self.log,
        )
        self._build_sessions()

        self._build_ui()
        self._ui_ready = True   # 只有界面建好后，切车被拒才弹提示框
        self.root.bind("<FocusIn>", self._window_focus_in, add="+")
        self.root.bind("<FocusOut>", self._window_focus_out, add="+")
        self._start_sessions()
        self._ai_takeover_plugin = None
        try:
            from carapp.plugins.ai_takeover import start_plugin
            self._ai_takeover_plugin = start_plugin(self)
        except Exception as exc:
            self.log("AI 接管插件加载失败：%s" % exc)

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._tick_timer = self.root.after(100, self._tick)
        self._poll_nodes()
        self._recover_timer = self.root.after(5000, self._auto_recover)

    # ---------------- 界面 ----------------
    def _build_vision(self, cfg):
        """Standalone YOLOv8 detector; weights load on the first frame.

        Kept independent of every feature on purpose: the traffic-light
        interlock owns its own OpenVINO detector, so a vision fault can never
        change a stop decision. Features reach this instance through
        ``ctx.app.vision``; nothing is subscribed to it yet.
        """
        try:
            detector = VisionDetector.from_config(cfg.get("vision"))
        except (TypeError, ValueError) as exc:
            self.log("视觉配置无效，改用默认值：%s" % exc)
            detector = VisionDetector()
        self.log("视觉模块：%s" % detector.describe())
        return detector

    def _build_ui(self):
        self.topbar = TopBar(self.root, self)
        self.topbar.pack(fill="x")

        # 日志先占住底部（side=bottom），否则内容一高就被挤没了
        self.logpanel = LogPanel(self.root, lines=self.cfg["status"]["log_lines"])
        self.logpanel.pack(side="bottom", fill="x", pady=(4, 0))

        body = tk.Frame(self.root, bg=theme.BG)
        body.pack(fill="both", expand=True, padx=8, pady=(6, 0))

        self.nb = ttk.Notebook(body)
        self.nb.pack(fill="both", expand=True)

        self.features = []
        for cls in FEATURES:
            frame = tk.Frame(self.nb, bg=theme.BG)
            feat = cls(self.ctx)
            feat.build(frame)
            self.nb.add(frame, text=cls.title)
            self.features.append(feat)

        self.nb.bind("<<NotebookTabChanged>>", self._tab_changed)

        self.log("配置：%s" % os.path.join(APP_DIR, "config", "settings.json"))
        self.log("图像模式：%s" % ("JPEG/Pillow" if HAS_PIL else "PNG/Tk 原生"))
        self.log("车辆档案：%s" % self.vehicle_label())

    def vehicle_label(self):
        """Human-readable identity of the vehicle we are configured to drive."""
        car = self.cfg["car"]
        profile = get_profile(self.cfg, car.get("profile_id"))
        name = ("%s %s" % (profile.get("name"), profile.get("id"))) if profile else "手动地址（未选车辆档案）"
        return "%s · %s · %s" % (name, TRANSPORT_LABELS.get(car.get("transport"), ""), car["host"])

    def native_vision_state(self):
        """Return cached state and request a throttled real process refresh."""
        manager = getattr(self, "native_vision", None)
        session = self.registry.active if hasattr(self, "registry") else None
        if manager is None or session is None:
            return dict(known=False, running=False, busy=False, pids=(),
                        error="尚未连接车辆", updated=0.0)
        state = manager.snapshot(session.id, session.host, session.name)
        manager.refresh(session.id, session.host, session.name)
        return state

    def toggle_native_vision(self):
        """Toggle the current vehicle's vendor color-tracking process."""
        manager = getattr(self, "native_vision", None)
        session = self.registry.active if hasattr(self, "registry") else None
        if manager is None or session is None:
            self.log("原生态识别+跟踪：请先连接一辆小车")
            return False
        accepted = manager.toggle(session.id, session.host, session.name)
        if not accepted:
            self.log("原生态识别+跟踪：进程正在切换或读取，请稍后再试")
        return accepted

    def log(self, msg):
        text = str(msg)
        self._log_queue.put(text)
        # 设了 CARAPP_LOG_FILE 时同时落盘，方便远程/事后排查界面里一闪而过的提示。
        path = os.environ.get("CARAPP_LOG_FILE")
        if path:
            try:
                with open(path, "a", encoding="utf-8") as f:
                    f.write(time.strftime("%H:%M:%S ") + text + "\n")
            except OSError:
                pass

    def _report_ui_error(self, exc_type, exc, tb):
        """把界面回调里未捕获的异常也写进日志面板，避免静默失败。"""
        import traceback

        sys.stderr.write("".join(traceback.format_exception(exc_type, exc, tb)))
        self.log("界面操作出错：%s: %s" % (exc_type.__name__, exc))

    def _post(self, callback, *args):
        if not self._closing:
            self._ui_queue.put((callback, args))

    # ---------------- 会话门面：ctx.state / bridge / camera 指向"当前车" ----------------
    @property
    def state(self):
        active = self.registry.active
        return active.state if active is not None else self._null_state

    @property
    def bridge(self):
        active = self.registry.active
        return active.bridge if active is not None else None

    @property
    def camera(self):
        active = self.registry.active
        return active.camera if active is not None else None

    # ---------------- 画面帧分发 ----------------
    def add_frame_listener(self, cb):
        """接收"当前车"的帧（旧接口，单画面页面继续用）。"""
        if cb not in self.frame_listeners:
            self.frame_listeners.append(cb)

    def remove_frame_listener(self, cb):
        try:
            self.frame_listeners.remove(cb)
        except ValueError:
            pass

    def add_session_frame_listener(self, vehicle_id, cb):
        """只接收指定车辆的帧。多车同屏时每格绑一条，互不串画面。"""
        listeners = self._session_frame_listeners.setdefault(str(vehicle_id), [])
        if cb not in listeners:
            listeners.append(cb)

    def remove_session_frame_listener(self, vehicle_id, cb):
        key = str(vehicle_id)
        listeners = self._session_frame_listeners.get(key)
        if not listeners:
            return
        try:
            listeners.remove(cb)
        except ValueError:
            pass
        if not listeners:
            self._session_frame_listeners.pop(key, None)

    # ---------------- 会话装配 ----------------
    def _build_sessions(self):
        """按配置造会话（先不连接）；非 STA 的第二台会被注册表拒绝。"""
        for spec in auto_connect_specs(self.cfg):
            profile = {"id": spec["id"], "name": spec["name"],
                       "endpoints": spec["endpoints"], "sta_ssid": spec["sta_ssid"]}
            try:
                session = self.factory.create(profile, transport=spec["transport"])
                self.registry.add(session)
            except ValueError as exc:
                self.log("跳过 %s：%s" % (spec["name"], exc))
        # 按 settings.json 记住的「上次选中的车」恢复 active，而不是永远取
        # 档案列表第一台。找不到（该车没配地址 / 被注册表拒绝）时保持默认。
        remembered = (self.cfg.get("car") or {}).get("profile_id") or ""
        if remembered and self.registry.get(remembered) is not None:
            self.registry.set_active(remembered)
        active = self.registry.active
        if active is not None:
            self._sync_active_config(active)
        # 在 start() 之前定好谁拉画面：否则会先建一次流再被停掉。
        self._sync_streams()

    def _start_sessions(self):
        self._bind_interlock()   # 先挂帧处理器，避免启动后再重建一次视频流
        for session in self.registry.all():
            session.start()

    # ---------------- 画面按需拉流 ----------------
    # active 模式：只有当前车拉流；all 模式：所有已连接车辆同屏，全部拉流。
    # 两种模式都只由这里决定，页面不需要自己开流。
    STREAM_OWNER_UI = "ui"

    # 连不上多久之后给一次"为什么"的解释（含 AP 模式判断），只解释一次。
    OUTAGE_HINT_SECONDS = 20

    def _stream_targets(self):
        """当前显示模式下应该拉流的会话 id 集合。

        不按"是否已启动"过滤：租约表达的是"这台车应该被显示"，会话启动时
        再决定建不建流。若在这里过滤，启动前的分配会被当成"不需要"而撤销。

        另外，后台任务正在跑的车必须保留画面：巡航/录像依赖该车画面，切到
        另一台车时若把流撤掉，任务会因「实时画面中断」被误停。
        """
        if self.video_mode == MODE_ALL:
            targets = {s.id for s in self.registry.all()}
        else:
            active = self.registry.active
            targets = {active.id} if active is not None else set()
        for feature in getattr(self, "features", ()):
            if not getattr(feature, "motion_active", False):
                continue
            # 一个页面可能同时跑多台车（每台一个任务实例）；旧页面仍只有单值。
            ids = getattr(feature, "motion_vehicle_ids", None)
            if isinstance(ids, (set, frozenset, list, tuple)):
                for vehicle_id in ids:
                    if vehicle_id and self.registry.get(vehicle_id) is not None:
                        targets.add(vehicle_id)
                continue
            vehicle_id = getattr(feature, "motion_vehicle_id", None)
            if vehicle_id and self.registry.get(vehicle_id) is not None:
                targets.add(vehicle_id)
        return targets

    def _sync_streams(self):
        """按显示模式重新分配画面租约。幂等，可反复调用。"""
        targets = self._stream_targets()
        for session in self.registry.all():
            if session.id in targets:
                session.acquire_stream(self.STREAM_OWNER_UI)
            else:
                session.release_stream(self.STREAM_OWNER_UI)
        active = self.registry.active
        if active is not None:
            self.cam_topic = active.camera_topic

    def set_video_mode(self, mode):
        """切换"当前车 / 全部车"画面显示；会立即调整拉流并记住选择。"""
        mode = normalize_mode(mode)
        if mode == self.video_mode:
            return False
        self.video_mode = mode
        self.cfg.setdefault("camera", {})["show_mode"] = mode
        try:
            save_preferences(self.cfg, ("camera",))
        except Exception as exc:
            self.log("保存画面显示模式失败：%s" % exc)
        self._sync_streams()
        update = getattr(self.topbar, "update_video_button", None)
        if update:
            update()
        self.log("画面显示：%s" % ("全部车辆（按车拉流）" if mode == MODE_ALL
                                   else "仅当前车辆（省带宽）"))
        return True

    def toggle_video_mode(self):
        return self.set_video_mode(MODE_ACTIVE if self.video_mode == MODE_ALL else MODE_ALL)

    @property
    def camera_width(self):
        return max(0, int(self.cfg.get("camera", {}).get("width") or 0))

    def set_camera_width(self, width):
        """所有车同时切换拉流分辨率（0=原始）。

        值存进配置并同步给会话工厂，之后新连上的车也按这个分辨率拉流；
        已经在拉流的车只重建视频流，ROS 连接和导航不受影响。
        """
        try:
            width = max(0, int(width or 0))
        except (TypeError, ValueError):
            return False
        if width > 4096:
            self.log("分辨率上限 4096 像素")
            return False
        if width == self.camera_width:
            return False
        self.cfg.setdefault("camera", {})["width"] = width
        try:
            save_preferences(self.cfg, ("camera",))
        except Exception as exc:
            self.log("保存画面分辨率失败：%s" % exc)
        self.factory.camera_width = width
        applied = 0
        for session in self.registry.all():
            try:
                if session.set_camera_width(width):
                    applied += 1
            except Exception as exc:
                self.log("%s 切换分辨率失败：%s" % (session.name, exc))
        update = getattr(self.topbar, "update_camera_width_button", None)
        if update:
            update()
        self.log("画面分辨率：%s（已应用到 %d 台车，新连接的车同样生效）"
                 % ("原始" if not width else "%d px 宽（高度按比例）" % width, applied))
        return True

    def _guard_for_profile(self, profile):
        """AP 热点模式必须确认连的是这台车的热点；STA/有线不需要。"""
        if (profile or {}).get("transport") == "wifi":
            ssid = (profile or {}).get("ssid")
            return lambda: require_wifi(ssid)
        return None

    def _connection_guard(self):
        """集成终端 / Wi-Fi 配置按「当前选中的车」取接入守卫。

        优先用 active 会话自己的 config 视图（逐车 transport / 档案），
        假会话没注入 config 时回退全局 cfg，兼容离线测试与单车模式。
        """
        active = self.registry.active
        car = (active.config or {}).get("car") if active is not None else None
        car = car or (self.cfg.get("car") or {})
        profile = get_profile(self.cfg, car.get("profile_id"))
        if profile is None:
            return None
        return self._guard_for_profile({**profile, "transport": car.get("transport")})

    def _identity_provider(self, host, profile_id):
        """SSH 读取 CPU 序列号，用于确认"这台 IP 确实是这台车"。"""
        terminal = self.cfg.get("terminal") or {}
        username = terminal.get("username") or "pi"
        port = int(terminal.get("port") or 22)
        password = local_password()
        known_hosts = os.path.join(APP_DIR, "config", "ssh_known_hosts")
        return lambda: verify_vehicle_identity(host, username, password,
                                               port=port, known_hosts=known_hosts)

    def _sync_active_config(self, session):
        """把当前车写回 cfg["car"]，供顶栏显示与旧配置读取路径使用。"""
        car = self.cfg.setdefault("car", {})
        car.update({"host": session.host, "profile_id": session.id,
                    "transport": session.transport, "sta_ssid": session.sta_ssid})

    # ---------------- 连接由会话自己维护 ----------------
    # 建链/重连/心跳/订阅都在 VehicleSession 内部完成；App 不再持有唯一连接，
    # 也不再需要全局 generation：每条消息都带着所属会话，天然不会串车。

    # ---------------- 消息路由（按会话分派） ----------------
    def _on_session_message(self, session, topic, msg, received_at):
        # 只有当前车把消息转发给功能页；其它车的状态由会话自己维护。
        if self._closing or session is not self.registry.active:
            return
        self._post(self._on_ros_message, topic, msg, received_at)

    def _subscribed_keys_marker(self):
        """每台会话的功能订阅标记；App.__new__ 骨架也要能跑 tick。"""
        keys = getattr(self, "_subscribed_keys", None)
        if keys is None:
            keys = self._subscribed_keys = {}
        return keys

    def _wire_active(self):
        """把所有会话的实时回调绑定到各自的数据容器。

        active 会话额外注册单例回调（界面显示）；每台会话都注册逐车回调，
        后台任务在自己的车上继续收雷达帧，切车不再把旧车数据断掉。
        会话增减也要重绑，所以 key 里带会话 id 集合。
        """
        sessions = self.registry.all()
        active = self.registry.active
        if active is None:
            self._wired_key = None
            return
        key = (active.id, active.generation, tuple(sorted(s.id for s in sessions)))
        if key == self._wired_key:
            return
        features = getattr(self, "features", [])
        for session in sessions:
            handlers, resets = {}, []
            for feature in features:
                per_car = getattr(feature, "realtime_ros_handlers_for",
                                  lambda vid: {})(session.id) or {}
                for topic, callback in per_car.items():
                    handlers.setdefault(topic, []).append(callback)
                per_reset = getattr(feature, "reset_realtime_ros_for",
                                    lambda vid: None)(session.id)
                if per_reset:
                    resets.append(per_reset)
                if session is active:
                    for topic, callback in getattr(feature, "realtime_ros_handlers",
                                                   lambda: {})().items():
                        handlers.setdefault(topic, []).append(callback)
                    reset = getattr(feature, "reset_realtime_ros", None)
                    if reset:
                        resets.append(reset)
            session.set_realtime_handlers(handlers, resets, reset_data=False)
        self._wired_key = key

    def _apply_feature_subscriptions(self, session):
        types = {}
        for feature in getattr(self, "features", []):
            types.update(getattr(feature, "ros_subscription_types", lambda: {})())
        for feature in getattr(self, "features", []):
            for topic, throttle in getattr(feature, "ros_subscriptions", lambda: {})().items():
                session.subscribe(topic, throttle, message_type=types.get(topic))

    def _invalidate_ros_data(self):
        for session in self.registry.all():
            try:
                session.delivery.invalidate()
            except Exception:
                pass

    def _on_ros_message(self, topic, msg, received_at=None):
        if not isinstance(msg, dict):
            return
        received_at = time.monotonic() if received_at is None else received_at
        for feature in getattr(self, "features", []):
            callback = getattr(feature, "on_ros_message", None)
            if callback:
                callback(topic, msg, received_at)

    def _poll_nodes(self):
        """单条自循环的定时链：init 时启动一次，之后自己续期。"""
        # 每台车各查一次：只查当前车会让后台车的数字停在旧值，切过去看到的
        # 是上一次的结果。单台失败不影响其他车，也不能打断这条定时链。
        for session in self.registry.all():
            try:
                self._request_nodes(session)
            except Exception as exc:
                self.log("查询节点数失败：%s" % exc)
        self._nodes_timer = self.root.after(
            int(self.cfg["status"]["nodes_interval"] * 1000), self._poll_nodes)

    def _request_nodes(self, session=None):
        # 查询时就把「问的是哪台车」带进回调：原来回调写的是回调时刻的
        # registry.active，切车瞬间会把 1 号车的节点数写进 2 号车。
        session = self.registry.active if session is None else session
        bridge = session.bridge if session is not None else None
        if not (bridge and bridge.connected):
            return False
        bridge.call_service("/rosapi/nodes", {},
            lambda values, result: self._post(self._on_nodes, session, values, result))
        return True

    def _on_nodes(self, session, values, result):
        if session is None:
            return
        if not result:
            session.state.update(node_count=None)
            return
        nodes = (values or {}).get("nodes") or []
        # 与连接时的一次性检查同一套口径：去重后的数量才是「节点数」，
        # 重名条数单独记，运行中也能发现两车共用一个 DDS 域。
        count, duplicates = node_graph_summary(nodes)
        session.state.update(node_count=count, shared_graph=duplicates > 0,
                             duplicate_nodes=duplicates)

    # ---------------- 摄像头（始终作用于当前车） ----------------
    def start_camera(self, topic):
        self.cam_topic = topic
        control = getattr(self, "traffic_light", None)
        if control:
            control.reset()
        active = self.registry.active
        if active is None:
            self.log("还没有连接任何车辆，已记录画面话题：%s" % topic)
            return False
        streaming = active.streaming
        if active.camera is not None and active.camera_topic == topic:
            return True
        ok = active.restart_camera(topic)
        if ok and streaming:
            self.log("切换 %s 的画面话题：%s" % (active.name, topic))
        elif ok:
            self.log("%s 当前未显示，已记住画面话题：%s（显示时生效）"
                     % (active.name, topic))
        return ok

    def stop_camera(self):
        control = getattr(self, "traffic_light", None)
        if control:
            control.reset()

    def _bind_interlock(self):
        """红绿灯联锁只盯当前车的画面，避免两车帧混进同一个检测器。

        换 handler 走 CameraStream.set_frame_handler，不重建视频连接；否则每次
        切车都会让显示中的画面黑屏重连，哪怕处于「全部车」模式。
        """
        self.traffic_light.reset()
        active = self.registry.active
        handler = self.traffic_light.frame_handler()
        for session in self.registry.all():
            if session is active:
                session.set_frame_handler(handler)
            elif session.frame_handler is not None:
                # 非当前车的帧不再送进检测器：省 CPU，也避免旧车误触发联锁。
                session.set_frame_handler(None)

    # ---------------- 主机切换 / 自动发现 ----------------
    def motion_holders(self):
        """哪些页面还在占用底盘（用于切车被拒时告诉用户具体原因）。"""
        names = []
        for feature in getattr(self, "features", []):
            try:
                if feature.motion_active:
                    names.append(getattr(feature, "title", "") or getattr(feature, "key", "未知页面"))
            except Exception:
                pass
        return names

    def _refuse_switch(self, reason):
        """切车被拒绝时明确说明是谁占着底盘，不只写一行日志。"""
        holders = self.motion_holders()
        detail = "、".join(holders) if holders else "未知页面"
        message = ("切换车辆未执行：%s（%s 仍占用底盘）。"
                   "请先点「■ 停止全部」，或等动作结束后再切。" % (reason, detail))
        self.log(message)
        if getattr(self, "_ui_ready", False):
            try:
                from tkinter import messagebox
                messagebox.showwarning("无法切换车辆", message, parent=self.root)
            except Exception:
                pass

    def change_host(self, host, profile_id=None, transport=None, sta_ssid=None):
        try:
            plan = plan_connection(self.cfg, host, profile_id, transport, sta_ssid)
        except ValueError as exc:
            self.log("连接设置未应用：%s" % exc)
            return False
        # 切车不再终止其它车正在跑的后台任务：它们启动时已锁定 vehicle_id，
        # 会继续把指令发回原车。这里只收尾「必须跟随界面焦点」的手动动作
        # （遥控按键、SSH 终端等），由页面用 keep_task_on_vehicle_change 声明。
        # 全局 motion_in_use 等待也一并去掉——旧车任务仍占用底盘是正常状态，
        # 不该阻塞或拒绝切换。
        for feature in self.features:
            if getattr(feature, "keep_task_on_vehicle_change", False) is True:
                continue
            if hasattr(feature, "stop_all"):
                feature.stop_all()
            tracking = getattr(feature, "tracking", None)
            if tracking:
                tracking.reset()
        # 不再 _invalidate_ros_data()：切车只重绑回调、不清实时数据。旧车的
        # 逐车数据要留给后台任务；界面 monitor 保留最后一帧直到新车首帧到达，
        # 避免「雷达不可用」闪一帧。真正断线仍由 set_connected(False) 清空。
        for feature in self.features:
            if getattr(feature, "keep_task_on_vehicle_change", False) is True:
                continue
            on_change = getattr(feature, "on_vehicle_change", None)
            if callable(on_change):
                on_change()

        session_id = plan["profile_id"] or ("manual:%s" % plan["host"])
        profile = {"id": session_id,
                   "name": (get_profile(self.cfg, plan["profile_id"]) or {}).get("name") or plan["host"],
                   "endpoints": {plan["transport"]: plan["host"]},
                   "sta_ssid": plan["sta_ssid"]}
        session = self.registry.get(session_id)
        if session is not None and (session.transport != plan["transport"]
                                    or session.host != str(plan["host"])):
            # 换接入方式或换地址：旧会话的 bridge/camera 都绑死在老地址上，
            # 复用只会让界面显示新地址、实际仍连旧车。先拆掉再按新参数重建。
            self.registry.remove(session_id, stop=True)
            session = None
        if session is None:
            try:
                session = self.factory.create(profile, transport=plan["transport"])
                self.registry.add(session)
            except ValueError as exc:
                self.log("无法加入这台车：%s" % exc)
                self.topbar.sync_selection()
                return False
        else:
            # 同车同地址：轻量刷新配置视图（SSID/档案名等不影响连接的变化）。
            session.refresh_config(self.factory.build_config(
                session_id, profile, session.transport, session.host))

        # 只持久化"上次选中的车/接入方式"（下次启动按它恢复 active）。
        # 逐车标定**不再写回全局 cfg**：每台会话在工厂里已持有自己的 config
        # 视图，舵机限位、SSH 目标、身份校验都按 vehicle_id 取，切车不串参数。
        apply_connection(self.cfg, plan)
        save_preferences(self.cfg, ("car", "cars"))
        self.registry.set_active(session.id)
        # 给所有会话注册逐车实时回调（不只 active），并清掉幂等键强制重绑：
        # 点当前车重复切换时 key 不变会跳过 _wire_active。切车不清实时数据，
        # 旧车 /scan_raw 继续投给它自己的 monitor，界面 monitor 保留最后一帧，
        # 不闪「雷达不可用」。真正断线仍由 set_connected(False) 清空。
        self._wired_key = None
        self._subscribed_key = None
        self._subscribed_keys_marker().clear()
        self._wire_active()
        self._sync_active_config(session)
        self._connection_notice = None
        self.topbar.sync_selection()
        self.log("切换小车：%s" % self.vehicle_label())
        self.log("控制目标：%s %s（%s）—— 之后的方向与云台指令只发给这台车"
                 % (session.name, session.id, session.host))
        if not session.started:
            session.start()
        else:
            # 已经在跑但没连上：点这台车应当立刻重试一次，而不是什么都不做
            # （重建会等旧线程退出，放后台，别卡住界面）。
            snap = session.snapshot()
            if not snap["ws_connected"]:
                threading.Thread(target=session.restart_bridge,
                                 name="retry-bridge:%s" % session.id, daemon=True).start()
        self._bind_interlock()
        # 画面按 _stream_targets() 的租约集合拉流：active 之外，后台任务仍在跑的
        # 旧车会保留租约，任务结束后自动释放。话题用各车自己的，不沿用旧车选过的。
        self._sync_streams()
        return True

    def discover_car(self, callback):
        if self._scan_running:
            return
        self._scan_running = True
        # 记下发起搜索时的当前车；搜索期间切了车就丢弃结果。
        active_id = self.registry.active_id
        import copy
        car, profiles = copy.deepcopy(self.cfg["car"]), copy.deepcopy(self.cfg["cars"])

        def worker():
            try:
                prefixes = search_prefixes(car, profiles)
                if not prefixes:
                    raise ValueError("无法确定搜索网段，请先填写小车的局域网 IPv4 地址")
                found = scan_net(prefixes, http_port=int(car["http_port"]),
                                 ws_port=int(car["ws_port"]),
                                 cancel=lambda: self._closing)
            except Exception as exc:
                self.log("搜索失败：%s" % exc)
                found = []
            self._post(done, found)
        def done(found):
            self._scan_running = False
            if active_id != self.registry.active_id:
                self.topbar.btn_scan.config(state="normal", text="自动搜索")
                self.log("搜索期间已切换车辆，已忽略旧搜索结果")
                return
            callback(found)
        threading.Thread(target=worker, daemon=True).start()

    def _auto_recover(self):
        """显示当前车的连接状态；断线由会话自己重试，不自动换车。

        除了报状态，这里还兜底「重试线程已经不在了」的情况：会话级重试是
        无限循环，但如果那根线程异常退出（或卡在不返回的调用里），界面就会
        永远停在"连接中"，点车辆条也没有任何反应。发现超过 12 秒没有发起过
        新尝试就重建连接，让启动顺序不再影响能不能连上。
        """
        if self._closing:
            return
        active = self.registry.active
        if active is None:
            ready = (False, False)
            detail = ""
        else:
            snap = active.snapshot()
            ready = (snap["ws_connected"], snap["cam_connected"])
            detail = str(active.state.get("ws_detail") or "")
        self._heal_stalled_sessions()
        self._explain_long_outage()
        if ready != self._connection_notice:
            self._connection_notice = ready
            if ready == (True, True):
                self.log("ROS 与画面均已就绪")
            else:
                hint = ("；ROS：%s" % detail[:40]) if (detail and not ready[0]) else ""
                self.log("正在等待当前车辆的%s%s，连接会持续重试；可点「连接诊断」查看网段和服务状态" %
                         ("ROS 和画面" if not any(ready) else ("画面" if ready[0] else "ROS"), hint))
        self._recover_timer = self.root.after(5000, self._auto_recover)

    def _explain_long_outage(self):
        """长时间连不上时给一次可执行的解释，而不是一直刷 timeout。

        车没接入局域网时会退回自己的热点（SSID 与车辆 ID 同名）；这时配置里的
        STA 地址必然超时，用户看到"连接失败"却不知道该去连热点。每段断线只解释
        一次，连上后重置。
        """
        now = time.monotonic()
        # 旧测试会绕过 __init__ 造 App，这里按需补建，别让诊断影响主循环。
        outage_since = getattr(self, "_outage_since", None)
        if outage_since is None:
            outage_since = self._outage_since = {}
        outage_hint = getattr(self, "_outage_hint", None)
        if outage_hint is None:
            outage_hint = self._outage_hint = {}
        for session in self.registry.all():
            if not session.started or session.snapshot()["ws_connected"]:
                outage_since.pop(session.id, None)
                outage_hint.pop(session.id, None)
                continue
            since = outage_since.setdefault(session.id, now)
            if now - since < self.OUTAGE_HINT_SECONDS or session.id in outage_hint:
                continue
            outage_hint[session.id] = True
            threading.Thread(target=self._explain_unreachable,
                             args=(session.id, session.name, session.transport),
                             name="explain:%s" % session.id, daemon=True).start()

    def _car_ap_ssid(self, vehicle_id):
        """这台车自己的热点名；旧配置里叫 ssid，和局域网 SSID 不是一个东西。"""
        for profile in (self.cfg.get("cars") or []):
            if str(profile.get("id") or "") == str(vehicle_id):
                return str(profile.get("ssid") or "")
        return ""

    def _explain_unreachable(self, vehicle_id, name, transport):
        try:
            ssids = nearby_ssids()
        except Exception:
            ssids = []
        ap_ssid = self._car_ap_ssid(vehicle_id) if transport == "sta" else ""
        if ap_ssid and ap_ssid in ssids:
            try:
                current = wifi_ssid()
            except Exception:
                current = ""
            if current == ap_ssid:
                self.log("%s 处于热点模式，电脑已经连在它的热点上了：把顶部接入方式切到"
                         "「AP 热点」即可（地址 192.168.149.1），不用改地址。" % name)
            else:
                self.log("%s 没有接入局域网：检测到它的热点 %s 正在广播（车处于热点模式）。"
                         "请把电脑连到该热点，再改用「AP 热点」方式连接 192.168.149.1。"
                         % (name, ap_ssid))
        elif transport == "sta":
            self.log("%s 仍不可达：当前网段没有它的服务。刚开机时车端服务约需 60~90 秒就绪；"
                     "长期不通请点「自动搜索」查找它此刻的地址。" % name)

    def _heal_stalled_sessions(self):
        """所有已启动但没连上的会话：重试线程卡死就重建，不等用户手动点。"""
        healing = getattr(self, "_healing_sessions", None)
        if healing is None:
            healing = self._healing_sessions = set()
        for session in self.registry.all():
            if not session.started or session.id in healing:
                continue
            bridge = session.bridge
            if bridge is None or getattr(bridge, "connected", False):
                continue
            stalled = getattr(bridge, "stalled", None)
            if not callable(stalled) or not stalled():
                continue
            self.log("%s 的连接重试已停滞，正在重建连接" % session.name)
            healing.add(session.id)

            def _run(session=session):
                try:
                    session.restart_bridge()
                finally:
                    healing.discard(session.id)

            threading.Thread(target=_run, name="heal-bridge:%s" % session.id,
                             daemon=True).start()

    def diagnose_connection(self, callback):
        import copy
        car, profiles = copy.deepcopy(self.cfg["car"]), copy.deepcopy(self.cfg["cars"])
        def worker():
            try:
                report = diagnose(car, profiles)
            except Exception as exc:
                report = "诊断失败：%s" % exc
            self._post(callback, report)
        threading.Thread(target=worker, name="connection-diagnostics", daemon=True).start()

    # ---------------- 主循环 ----------------
    def _tick(self):
        if self._closing:
            return
        while not self._ui_queue.empty():
            callback, args = self._ui_queue.get_nowait()
            try:
                callback(*args)
            except Exception as exc:
                self.log("连接事件处理失败：%s" % exc)
        while not self._log_queue.empty():
            try:
                self.logpanel.add(self._log_queue.get_nowait())
            except queue.Empty:
                break

        active = self.registry.active
        # 1) 每台车各自取最新帧：先分给"绑定这台车"的面板，当前车再广播给旧页面。
        #    多车同屏时每格只会收到自己那台车的帧，不会串画面。
        default_mode = "jpeg" if HAS_PIL else "png"
        for session in self.registry.all():
            try:
                ts, payload = session.frames.get_nowait()
            except queue.Empty:
                continue
            frame_mode = getattr(session, "camera_mode", None) or default_mode
            for callback in list(self._session_frame_listeners.get(session.id, ())):
                try:
                    callback(ts, payload, frame_mode)
                except Exception:
                    pass
            if session is active:
                for callback in list(self.frame_listeners):
                    try:
                        callback(ts, payload, frame_mode)
                    except Exception:
                        pass

        # 2) 每台车的画面状态写回各自的 CarState（面板读的是 state，不是 snapshot）
        for session in self.registry.all():
            camera = session.camera
            if camera is None:
                # 没显示的车不拉流，别把它标成"画面异常"。
                session.state.update(cam_connected=False, cam_error="未显示，暂不拉流",
                                     cam_fps=0, cam_size=None)
                continue
            fresh = bool(camera.connected
                         and time.monotonic() - camera.last_frame_at < 3)
            session.state.update(
                cam_connected=fresh,
                cam_error=(camera.last_error or "等待新画面"),
                cam_fps=camera.fps() if fresh else 0,
                cam_size=camera.size if fresh else None)

        # 3) 每台车的功能订阅：一个连接一套订阅，后台车的导航/雷达才能继续。
        #    实时回调由 _wire_active() 按会话绑定，这里只补话题订阅。
        self._wire_active()
        subscribed = self._subscribed_keys_marker()
        for session in self.registry.all():
            if not session.connected:
                subscribed.pop(session.id, None)
                continue
            key = (session.id, session.generation)
            if key == subscribed.get(session.id):
                continue
            subscribed[session.id] = key
            self._apply_feature_subscriptions(session)
        if active is not None:
            key = (active.id, active.generation)
            if active.connected:
                if key != self._subscribed_key:
                    self._subscribed_key = key
                    self._request_nodes()
            else:
                self._subscribed_key = None
            if not active.connected and self._active_was_connected:
                for feature in self.features:
                    # 按会话继续的后台任务由 target_active() 自己感知目标车掉线，
                    # 这里只收尾跟随焦点的手动动作，别顺手停掉其它车的任务。
                    if getattr(feature, "keep_task_on_vehicle_change", False) is True:
                        continue
                    if hasattr(feature, "stop_all"):
                        feature.stop_all()
                    tracking = getattr(feature, "tracking", None)
                    if tracking:
                        tracking.reset()
                self.log("连接已断开，手动动作已取消")
            self._active_was_connected = active.connected

        st = self.state.snapshot()
        st["vehicles"] = self.registry.snapshots()
        st["active_id"] = self.registry.active_id
        try:
            self.topbar.update_state(st)
            for feat in self.features:
                # 后台页面按自己锁定的车读状态：切车后旧车任务仍看到旧车的
                # ws_connected / pose，不会被新车的连接状态误判或覆盖。
                vid = getattr(feat, "motion_vehicle_id", None)
                session = self.registry.get(vid) if vid else active
                own = session.state.snapshot() if session is not None else st
                own["vehicles"] = st["vehicles"]
                own["active_id"] = st["active_id"]
                feat.on_background_tick(own)
            if self._active_feature:
                self._active_feature.on_tick(st)
        except Exception as exc:
            self.log("界面刷新异常：%s" % exc)

        self._tick_timer = self.root.after(100, self._tick)

    # ---------------- 选项卡 ----------------
    def _tab_changed(self, _event=None):
        selected = self.features[self.nb.index("current")]
        if selected is self._active_feature:
            return
        if self._active_feature:
            self._active_feature.on_deactivate()
        self._active_feature = selected
        selected.on_activate()

    def _window_focus_in(self, _event=None):
        self._had_window_focus = True

    def _window_focus_out(self, _event=None):
        if self._focus_timer:
            self.root.after_cancel(self._focus_timer)
        self._focus_timer = self.root.after_idle(self._check_window_focus)

    def _check_window_focus(self):
        self._focus_timer = None
        if self._closing or not self._had_window_focus:
            return
        if not window_has_focus(self.root):
            self._had_window_focus = False
            # 只停"手动"动作：自动巡航属于后台任务，失焦时继续跑（车还在场上）。
            for feature in self.features:
                if (getattr(feature, "stop_on_focus_loss", True)
                        and getattr(feature, "motion_active", True) and hasattr(feature, "stop_all")):
                    feature.stop_all()

    def stop_all_motion(self):
        """Explicit user stop, including autonomous motion on a hidden page."""
        for feature in self.features:
            if hasattr(feature, "stop_all"):
                try:
                    feature.stop_all()
                except Exception as exc:
                    self.log("停止动作时发生异常：%s" % exc)
        # 兜底停所有车，而不只是当前车：点"停止全部"时必须真的全停。
        registry = getattr(self, "registry", None)
        if registry is not None:
            for session in registry.all():
                try:
                    session.stop_base()
                except Exception as exc:
                    self.log("停止 %s 时发生异常：%s" % (session.name, exc))
        self.log("已停止全部运动；需要手动重新启动")

    def select_tab(self, key):
        """按功能 key 选中选项卡，key 找不到就保持默认。"""
        for idx, feat in enumerate(self.features):
            if feat.key == key:
                self.nb.select(idx)
                return True
        return False

    # ---------------- 退出 ----------------
    def on_close(self):
        self._closing = True
        takeover_plugin = getattr(self, "_ai_takeover_plugin", None)
        if takeover_plugin is not None:
            try:
                takeover_plugin.close()
            except Exception:
                pass
        self._invalidate_ros_data()
        for timer in (self._nodes_timer, self._recover_timer, self._focus_timer, self._tick_timer):
            if timer:
                try:
                    self.root.after_cancel(timer)
                except Exception:
                    pass
        try:
            for feat in self.features:
                feat.on_close()
            self.traffic_light.close()
            native_vision = getattr(self, "native_vision", None)
            if native_vision is not None:
                native_vision.close()
            self.stop_camera()
            registry = getattr(self, "registry", None)
            if registry is not None:
                registry.stop_all()
        finally:
            self.root.destroy()

    def run(self):
        self.root.mainloop()


def main(argv=None):
    import argparse

    ap = argparse.ArgumentParser(description="ClawPi 小车控制台")
    ap.add_argument("--host", help="临时指定小车地址，覆盖 config/settings.json")
    ap.add_argument("--transport", choices=("wired", "wifi", "sta"), help="连接方式：有线、AP 热点、STA 局域网")
    ap.add_argument("--car", help="车辆档案 ID，例如 HW-A0857935")
    ap.add_argument("--tab", help="启动选项卡：gripper、remote、ai、cruise、mapping、navigation、terminal 或 signal")
    args = ap.parse_args(argv)

    cfg = load_config()
    if args.host or args.transport or args.car:
        from carapp.core.connection_profiles import get_profile, endpoint_for
        profile = get_profile(cfg, args.car or cfg["car"].get("profile_id"))
        mode = args.transport
        host = args.host
        if not host:
            mode = mode or cfg["car"].get("transport", "wired")
            host = endpoint_for(profile or {}, mode)
        profile_id = args.car
        if not profile_id and mode in ("sta", "wifi"):
            profile_id = (profile or {}).get("id")
        try:
            apply_connection(cfg, plan_connection(cfg, host, profile_id, mode))
        except ValueError as exc:
            ap.error(str(exc))

    app = App(cfg)
    if args.tab:
        app.select_tab(args.tab)
    app.run()


if __name__ == "__main__":
    main()
