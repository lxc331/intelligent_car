"""Build the read-only dashboard snapshot from local app assets."""

from __future__ import annotations

import json
import re
import threading
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable
from urllib.parse import quote

from app_new.features import FEATURES, PAGE_ROUTES


TRANSPORT_LABELS = {
    "sta": "STA 局域网",
    "ap": "AP 热点",
    "wired": "有线网络",
    "ethernet": "有线网络",
}

_SAFE_ID = re.compile(r"^[A-Za-z0-9_.:-]+$")


def _text(value, default: str = "") -> str:
    if value is None:
        return default
    return str(value).strip()


def _safe_vehicle_id(value: str, fallback: str) -> str:
    value = _text(value, fallback)
    return value if _SAFE_ID.match(value) else fallback


def _endpoint_for(vehicle: dict, transport: str) -> str:
    host_key = {
        "sta": "sta_host",
        "ap": "wifi_host",
        "wired": "host",
        "ethernet": "host",
    }.get(transport, "host")
    return _text(vehicle.get(host_key) or vehicle.get("host"))


def _count_map_sets(saved_maps: Path) -> int:
    if not saved_maps.is_dir():
        return 0
    try:
        children = [path for path in saved_maps.iterdir() if path.is_dir()]
    except OSError:
        return 0
    return sum(
        1
        for child in children
        if any(child.glob("*.yaml")) or any(child.glob("*.json"))
    )


def _port(value, default: int) -> int:
    try:
        port = int(value)
    except (TypeError, ValueError, OverflowError):
        return default
    return port if 1 <= port <= 65535 else default


def _as_events(items: Iterable[dict]) -> list[dict]:
    return [dict(item) for item in items]


@dataclass(frozen=True)
class DashboardPaths:
    settings: Path
    saved_maps: Path


class DashboardRepository:
    """Reads the original app's local configuration without modifying it."""

    def __init__(
        self,
        settings_path: Path,
        saved_maps_path: Path,
        *,
        features: Iterable[dict] = FEATURES,
        pages: Iterable[dict] = PAGE_ROUTES,
        probe=None,
    ) -> None:
        self.paths = DashboardPaths(
            settings=Path(settings_path),
            saved_maps=Path(saved_maps_path),
        )
        self._features = tuple(dict(feature) for feature in features)
        self._pages = tuple(dict(page) for page in pages)
        self._probe = probe
        self._lock = threading.Lock()
        self._loaded_at = datetime.now().astimezone()
        self._config_error = ""
        self._config = self._load_config()

    def set_probe(self, probe) -> None:
        """Attach a probe after the server has loaded the configured fleet."""
        self._probe = probe

    def _load_config(self) -> dict:
        try:
            with self.paths.settings.open("r", encoding="utf-8") as handle:
                payload = json.load(handle)
            if not isinstance(payload, dict):
                raise ValueError("配置根节点不是对象")
            return payload
        except (OSError, ValueError, TypeError) as exc:
            self._config_error = str(exc)
            return {}

    def _vehicles(self) -> list[dict]:
        car = self._config.get("car") or {}
        transport = _text(car.get("transport"), "sta").lower()
        configured = self._config.get("cars") or []
        if isinstance(configured, dict):
            configured = list(configured.values())
        vehicles = []
        for index, profile in enumerate(configured):
            if not isinstance(profile, dict):
                continue
            vehicle_id = _safe_vehicle_id(
                _text(profile.get("id")), "vehicle-%d" % (index + 1)
            )
            vehicles.append(
                {
                    "id": vehicle_id,
                    "name": _text(profile.get("name"), vehicle_id),
                    "transport": transport,
                    "transport_label": TRANSPORT_LABELS.get(transport, transport),
                    "endpoint": _endpoint_for(profile, transport),
                    "host": _text(profile.get("host")),
                    "wifi_host": _text(profile.get("wifi_host")),
                    "sta_host": _text(profile.get("sta_host")),
                    "ssid": _text(profile.get("sta_ssid") or profile.get("ssid")),
                    "ws_port": _port(car.get("ws_port"), 9090),
                    "http_port": _port(car.get("http_port"), 8080),
                }
            )
        if not vehicles:
            manual_host = _text(car.get("host"))
            vehicles.append(
                {
                    "id": "manual",
                    "name": "手动地址车辆",
                    "transport": transport,
                    "transport_label": TRANSPORT_LABELS.get(transport, transport),
                    "endpoint": manual_host,
                    "host": manual_host,
                    "wifi_host": "",
                    "sta_host": "",
                    "ssid": _text(car.get("sta_ssid")),
                    "ws_port": _port(car.get("ws_port"), 9090),
                    "http_port": _port(car.get("http_port"), 8080),
                }
            )
        return vehicles

    def _selected_vehicle(self, vehicles: list[dict], requested: str | None) -> dict:
        if requested == "all":
            return {
                "id": "all",
                "name": "全部车辆",
                "transport": "mixed",
                "transport_label": "多车视图",
                "endpoint": "%d 台配置车辆" % len(vehicles),
                "host": "",
                "wifi_host": "",
                "sta_host": "",
                "ssid": "",
                "ws_port": 0,
                "http_port": 0,
            }
        if requested:
            for vehicle in vehicles:
                if vehicle["id"] == requested:
                    return dict(vehicle)
        profile_id = _text((self._config.get("car") or {}).get("profile_id"))
        for vehicle in vehicles:
            if vehicle["id"] == profile_id:
                return dict(vehicle)
        return dict(vehicles[0])

    def _probe_state(self, vehicle_id: str) -> dict:
        empty = {
            "ros_reachable": None,
            "camera_reachable": None,
            "checked_at": None,
        }
        if self._probe is None:
            return empty
        try:
            return dict(self._probe.snapshot(vehicle_id))
        except Exception:
            return empty

    def _vehicle_status(self, vehicle: dict) -> dict:
        probe = self._probe_state(vehicle["id"])
        online = bool(probe.get("ros_reachable") or probe.get("camera_reachable"))
        return {
            **vehicle,
            "ros_reachable": probe.get("ros_reachable"),
            "camera_reachable": probe.get("camera_reachable"),
            "checked_at": probe.get("checked_at"),
            "online": online,
            "ros_label": self._reachability_label(probe.get("ros_reachable")),
            "camera_label": self._reachability_label(
                probe.get("camera_reachable"), true_label="图传端口可达"
            ),
        }

    @staticmethod
    def _reachability_label(value, *, true_label: str = "ROS 端口可达") -> str:
        if value is True:
            return true_label
        if value is False:
            return "未连接"
        return "检测中"

    def camera_target(self, vehicle_id: str | None = None) -> dict:
        vehicles = self._vehicles()
        selected = self._selected_vehicle(vehicles, vehicle_id)
        if selected["id"] == "all":
            raise ValueError("多车视图不支持单路画面")
        camera = self._config.get("camera") or {}
        topic = _text(camera.get("default_topic"), "/image_raw")
        try:
            width = max(0, int(camera.get("width") or 0))
        except (TypeError, ValueError, OverflowError):
            width = 0
        try:
            quality = max(0, min(100, int(camera.get("quality", 75))))
        except (TypeError, ValueError, OverflowError):
            quality = 75
        if not topic.startswith("/") or any(char.isspace() for char in topic):
            raise ValueError("图像话题配置无效")
        if not selected["endpoint"]:
            raise ValueError("没有可用的车辆地址")
        return {
            "host": selected["endpoint"],
            "port": _port(selected["http_port"], 8080),
            "topic": topic,
            "mode": "jpeg",
            "width": width,
            "quality": quality,
            "path": "/snapshot?topic=%s&width=960" % quote(topic, safe="/"),
            "vehicle_id": selected["id"],
        }

    def control_target(self, vehicle_id: str | None = None) -> dict:
        vehicles = self._vehicles()
        selected = self._selected_vehicle(vehicles, vehicle_id)
        if selected["id"] == "all":
            raise ValueError("多车视图不支持单一控制目标")
        base = self._config.get("base") or {}
        return {
            "vehicle_id": selected["id"],
            "name": selected["name"],
            "host": selected["endpoint"],
            "transport": selected.get("transport", "sta"),
            "ws_port": selected.get("ws_port", 9090),
            "http_port": selected.get("http_port", 8080),
            "base_topic": _text(
                base.get("topic"),
                "/controller/cmd_vel",
            ),
            "turn_speed": base.get("turn_speed", 0.4),
            "config": self._config,
        }

    def snapshot(self, requested_vehicle: str | None = None) -> dict:
        with self._lock:
            vehicles = self._vehicles()
            selected = self._selected_vehicle(vehicles, requested_vehicle)
            statuses = [self._vehicle_status(vehicle) for vehicle in vehicles]
            selected_status = (
                {
                    **selected,
                    "online": any(item["online"] for item in statuses),
                    "ros_reachable": any(
                        item["ros_reachable"] is True for item in statuses
                    ),
                    "camera_reachable": any(
                        item["camera_reachable"] is True for item in statuses
                    ),
                    "ros_label": (
                        "%d 路可达"
                        % sum(item["ros_reachable"] is True for item in statuses)
                    ),
                    "camera_label": (
                        "%d 路可达"
                        % sum(item["camera_reachable"] is True for item in statuses)
                    ),
                    "checked_at": next(
                        (
                            item["checked_at"]
                            for item in statuses
                            if item.get("checked_at")
                        ),
                        None,
                    ),
                }
                if selected["id"] == "all"
                else self._vehicle_status(selected)
            )

            online_count = sum(item["online"] for item in statuses)
            map_count = _count_map_sets(self.paths.saved_maps)
            now = datetime.now().astimezone()
            features = []
            for feature in self._features:
                features.append(
                    {
                        "id": feature["id"],
                        "icon": feature["icon"],
                        "title": feature["title"],
                        "english": feature["english"],
                        "entry": feature["entry"],
                        "accent": feature["accent"],
                        "description": feature["description"],
                        "capabilities": list(feature["capabilities"]),
                        "capability_count": len(feature["capabilities"]),
                        "status": (
                            "链路可达"
                            if selected_status.get("online")
                            else "入口就绪"
                        ),
                    }
                )

            page_routes = [
                {
                    "id": page["id"],
                    "hash": page["hash"],
                    "title": page["title"],
                    "short_title": page["short_title"],
                    "english": page["english"],
                    "icon": page["icon"],
                    "accent": page["accent"],
                    "description": page["description"],
                    "legacy_entries": list(page["legacy_entries"]),
                    "capabilities": list(page["capabilities"]),
                    "implementation": "placeholder",
                    "status_label": "接口已保留",
                }
                for page in self._pages
            ]

            loaded_at = self._loaded_at.strftime("%H:%M:%S")
            events = [
                {
                    "time": loaded_at,
                    "level": "success" if not self._config_error else "warning",
                    "title": (
                        "车辆档案已载入"
                        if not self._config_error
                        else "车辆档案读取异常"
                    ),
                    "detail": (
                        "已读取 %d 台配置车辆" % len(vehicles)
                        if not self._config_error
                        else self._config_error[:80]
                    ),
                },
                {
                    "time": now.strftime("%H:%M:%S"),
                    "level": "info",
                    "title": "控制台功能索引",
                    "detail": "已映射 %d 个既有功能页" % len(features),
                },
                {
                    "time": now.strftime("%H:%M:%S"),
                    "level": "success" if online_count else "muted",
                    "title": "链路探测",
                    "detail": (
                        "%d / %d 台车辆端口可达" % (online_count, len(vehicles))
                        if statuses and statuses[0].get("checked_at")
                        else "正在执行首次端口探测"
                    ),
                },
            ]
            return {
                "generated_at": now.isoformat(timespec="seconds"),
                "generated_at_label": now.strftime("%H:%M:%S"),
                "source": {
                    "label": "本机配置与端口探测",
                    "mode": "read-only",
                },
                "selected_vehicle_id": selected_status["id"],
                "vehicle": {
                    "id": selected_status["id"],
                    "name": selected_status["name"],
                    "transport": selected_status.get("transport", ""),
                    "transport_label": selected_status.get("transport_label", ""),
                    "endpoint": selected_status.get("endpoint", ""),
                    "ssid": selected_status.get("ssid", ""),
                    "ws_port": selected_status.get("ws_port", 0),
                    "http_port": selected_status.get("http_port", 0),
                    "ros_label": selected_status.get("ros_label", "检测中"),
                    "camera_label": selected_status.get("camera_label", "检测中"),
                    "online": bool(selected_status.get("online")),
                    "checked_at": selected_status.get("checked_at"),
                },
                "vehicles": statuses,
                "features": features,
                "page_routes": page_routes,
                "system": {
                    "feature_count": len(features),
                    "capability_count": sum(
                        item["capability_count"] for item in features
                    ),
                    "page_count": len(page_routes),
                    "vehicle_count": len(vehicles),
                    "online_count": online_count,
                    "online_rate": (
                        round(online_count / len(vehicles) * 100)
                        if vehicles
                        else 0
                    ),
                    "map_count": map_count,
                    "map_readiness": min(100, map_count * 20),
                    "config_ok": not self._config_error,
                },
                "safety": {
                    "mode": "只读监控",
                    "chassis": "未占用",
                    "traffic": "等待联动",
                    "motion_ready": False,
                },
                "events": _as_events(events),
            }
