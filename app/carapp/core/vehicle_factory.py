# -*- coding: utf-8 -*-
"""会话工厂：把一份车辆档案变成一台车的 :class:`VehicleSession`。

工厂只做"装配"——端口、话题、标定、身份核对函数都从外部注入，因此：

· 换一种配置结构（旧 ``cars[].host`` 或新 ``cars[].endpoints``）由
  :func:`resolve_endpoint` 统一处理，调用方不用关心；
· 测试可以注入假的 bridge/camera 工厂，不碰网络；
· 后面要加"每车不同的摄像头话题/限速"，只改工厂，不动会话本身。
"""

from carapp.core.camera import DEFAULT_QUALITY, CameraStream, normalize_quality
from carapp.core.realtime_ros import RealtimeRosDelivery
from carapp.core.rosbridge import RosBridge
from carapp.core.vehicle_session import (DEFAULT_MAX_SPEED, DEFAULT_MAX_TURN,
                                         VehicleSession)

# 旧配置用 host/wifi_host/sta_host，新配置用 endpoints{...}；两种都认。
_ENDPOINT_KEYS = {"wired": "host", "wifi": "wifi_host", "sta": "sta_host"}


def resolve_endpoint(profile, transport):
    """取该车在指定接入方式下的地址；没有就返回空串。"""
    profile = profile or {}
    endpoints = profile.get("endpoints") or {}
    value = endpoints.get(transport)
    if value:
        return str(value)
    key = _ENDPOINT_KEYS.get(transport)
    return str(profile.get(key) or "") if key else ""


class VehicleSessionFactory:
    """按档案造会话。所有可选依赖都有默认值，便于逐步接入。"""

    def __init__(self, *, ws_port=9090, http_port=8080,
                 camera_topic="/image_raw", camera_mode="jpeg", camera_width=0,
                 camera_quality=DEFAULT_QUALITY,
                 base_topic="/controller/cmd_vel",
                 log=None, on_message=None,
                 identity_provider_factory=None, calibration_for=None,
                 config_for=None, guard_factory=None,
                 bridge_factory=RosBridge, camera_factory=CameraStream,
                 delivery_factory=RealtimeRosDelivery,
                 max_speed=DEFAULT_MAX_SPEED, max_turn=DEFAULT_MAX_TURN):
        self.ws_port = int(ws_port)
        self.http_port = int(http_port)
        self.camera_topic = camera_topic
        self.camera_mode = camera_mode
        # 画面宽度（0=原始）：新建会话也沿用当前设置，切车/加车不会掉回原分辨率。
        self.camera_width = max(0, int(camera_width or 0))
        # JPEG 质量（0=服务端默认）；新建会话沿用，改完需要重启 app 生效。
        self.camera_quality = normalize_quality(camera_quality)
        self.base_topic = base_topic
        self.log = log or (lambda text: None)
        self.on_message = on_message
        self.identity_provider_factory = identity_provider_factory
        self.calibration_for = calibration_for
        self._config_factory = config_for
        self.guard_factory = guard_factory
        self.bridge_factory = bridge_factory
        self.camera_factory = camera_factory
        self.delivery_factory = delivery_factory
        self.max_speed = max_speed
        self.max_turn = max_turn

    def build_config(self, profile_id, profile, transport, host):
        """按档案重算该车的配置视图。

        创建会话时用一次；``change_host`` 复用会话时也用它刷新，避免
        ``config_for()`` 继续返回旧 host。
        """
        if self._config_factory is None:
            return None
        return self._config_factory(profile_id, profile, transport, host) or None

    def create(self, profile, transport="sta", endpoint=None, camera_topic=None):
        profile = profile or {}
        profile_id = str(profile.get("id") or "").strip()
        if not profile_id:
            raise ValueError("车辆档案缺少 ID，无法建立会话")
        host = str(endpoint or resolve_endpoint(profile, transport)).strip()
        if not host:
            raise ValueError("%s 没有 %s 地址，请先填写" % (
                profile.get("name") or profile_id, transport))
        calibration = {}
        if self.calibration_for is not None:
            calibration = self.calibration_for(profile_id) or {}
        config = self.build_config(profile_id, profile, transport, host)
        identity_provider = None
        if self.identity_provider_factory is not None:
            identity_provider = self.identity_provider_factory(host, profile_id)
        guard = None
        if self.guard_factory is not None:
            guard = self.guard_factory({**profile, "transport": transport})
        return VehicleSession(
            profile_id, host,
            name=profile.get("name") or profile_id,
            transport=transport,
            ws_port=self.ws_port, http_port=self.http_port,
            camera_topic=camera_topic or self.camera_topic,
            camera_mode=self.camera_mode,
            camera_width=self.camera_width,
            camera_quality=self.camera_quality,
            base_topic=self.base_topic,
            sta_ssid=profile.get("sta_ssid", "") if transport == "sta" else "",
            calibration=calibration,
            config=config,
            log=self.log,
            on_message=self.on_message,
            max_speed=self.max_speed,
            max_turn=self.max_turn,
            identity_provider=identity_provider,
            connection_guard=guard,
            bridge_factory=self.bridge_factory,
            camera_factory=self.camera_factory,
            delivery_factory=self.delivery_factory)
