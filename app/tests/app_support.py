"""测试脚手架：用假桥/假相机构造真实会话与 App 骨架（不联网、不开窗）。

只给测试用，文件名不以 test_ 开头，unittest discover 不会收集它。
"""
import os
import queue
import tempfile
import time
import types
from unittest.mock import Mock

from carapp.config import DEFAULTS, effective_config
from carapp.core.vehicle_factory import VehicleSessionFactory
from carapp.core.vehicle_registry import VehicleRegistry
from carapp.core.vehicle_session import VehicleSession
from carapp.features.base import AppContext
from carapp.main import App
from carapp.model.state import CarState

# 兜底重定向（`discover -s tests` 不会执行 tests/__init__.py）。
# 任何遗漏的 save_config 只能写临时文件，不会再覆盖现场 settings.json。
import carapp.config as _config

if not os.environ.get("CARAPP_ALLOW_REAL_CONFIG"):
    _config.CONFIG_PATH = os.path.join(
        tempfile.mkdtemp(prefix="carapp-test-"), "settings.json")


class FakeBridge:
    def __init__(self, host, port, on_message=None, on_status=None, log=None, label=None,
                 connection_guard=None):
        self.host, self.port, self.label = host, port, label
        self.on_message, self.on_status, self.log = on_message, on_status, log
        self.published = []
        self.subscriptions = []
        self.unsubscribed = []
        self.services = []
        self.started = self.stopped = False
        self.connected = False
        self.accept = True

    def start(self):
        self.started = True
        self.connected = True

    def stop(self):
        self.stopped = True
        self.connected = False

    def publish(self, topic, msg):
        if not self.accept or not self.connected:
            return False
        self.published.append((topic, msg))
        return True

    def subscribe(self, topic, throttle_ms=0, message_type=None):
        self.subscriptions.append((topic, throttle_ms, message_type))
        return True

    def unsubscribe(self, topic):
        self.unsubscribed.append(topic)
        return True

    def clear_subscriptions(self):
        self.subscriptions.clear()

    def call_service(self, service, args=None, callback=None):
        self.services.append((service, args, callback))
        return True

    def stats(self):
        return {"last_message_age": 0.0, "messages": len(self.published), "reconnects": 0}


class FakeCamera:
    def __init__(self, host, port, topic, mode, frames, log=None, frame_handler=None,
                 width=0, quality=75):
        self.args = (host, port, topic, mode)
        self.topic = topic
        self.width = width
        self.quality = quality
        self.frames = frames
        self.frame_handler = frame_handler
        self.connected = False
        self.size = None
        self.last_frame_at = 0.0
        self.last_error = None
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def set_frame_handler(self, handler):
        """与真实 CameraStream 一致：运行中替换处理器，不重建连接。"""
        self.frame_handler = handler

    def stop_record(self):
        pass

    def fps(self):
        return 0.0


def make_session(profile_id="HW-TEST", host="127.0.0.1", *, transport="sta",
                 ssid="zte-lab", name=None, on_message=None, started=True,
                 bridge_factory=None, camera_factory=None, stream=True, **kwargs):
    session = VehicleSession(
        profile_id, host, name=name or profile_id, transport=transport, sta_ssid=ssid,
        on_message=on_message,
        bridge_factory=bridge_factory or FakeBridge,
        camera_factory=camera_factory or FakeCamera,
        **kwargs)
    if stream:
        # 默认模拟"这台车正在被显示"：持有画面租约才有视频流。
        session.acquire_stream("test")
    if started:
        session.start()
    return session


class FakeInterlock:
    """红绿灯联锁替身：默认放行，不干预指令。"""
    guard_twist = None

    def __init__(self):
        self.reset = Mock()
        self.close = Mock()

    def frame_handler(self):
        return None

    def guard_motion(self, publish):
        return publish()

    def snapshot(self):
        return {"enabled": False, "blocked": False, "reason": "未开启"}


def make_app(cfg=None, sessions=(), features=None):
    """构造一个可跑 _tick / 消息路由的 App 骨架。"""
    app = App.__new__(App)
    app.cfg = cfg if cfg is not None else {k: v for k, v in DEFAULTS.items()}
    app._closing = False
    app._ui_queue = queue.Queue()
    app._log_queue = queue.Queue()
    app._null_state = CarState()
    app._null_queue = queue.Queue(maxsize=1)
    app.registry = VehicleRegistry(log=lambda text: None)
    for session in sessions:
        app.registry.add(session)
    app.cam_topic = None
    app.frame_listeners = []
    app.video_mode = "active"
    app._session_frame_listeners = {}
    app.features = list(features or [])
    app._active_feature = None
    app._wired_key = None
    app._subscribed_key = None
    app._active_was_connected = False
    app._connection_notice = None
    app.topbar = types.SimpleNamespace(update_state=Mock(), sync_selection=Mock(),
                                       update_video_button=Mock())
    app.logpanel = types.SimpleNamespace(add=Mock())
    app.log = Mock()
    app.root = types.SimpleNamespace(after=Mock(), after_cancel=Mock())
    app.traffic_light = FakeInterlock()
    app._request_nodes = Mock()
    app._apply_feature_subscriptions = Mock()
    app._wire_active = Mock()
    app.ctx = AppContext(app)
    app.factory = VehicleSessionFactory(
        ws_port=app.cfg["car"]["ws_port"], http_port=app.cfg["car"]["http_port"],
        camera_topic=app.cfg["camera"].get("default_topic", "/image_raw"),
        camera_mode="jpeg", base_topic=app.cfg["base"].get("topic", "/controller/cmd_vel"),
        log=app.log, on_message=app._on_session_message,
        bridge_factory=FakeBridge, camera_factory=FakeCamera,
        config_for=lambda pid, profile, transport, host: effective_config(
            app.cfg, pid, profile=profile, transport=transport, host=host))
    return app


def frame(payload=b"frame", ts=None, session=None):
    """往会话的帧队列塞一帧。"""
    target = session or None
    target.frames.put((ts if ts is not None else time.time(), payload))
