"""Read-only fleet status and desktop localization caches, independent of Tk."""

from __future__ import annotations

import json
from http.client import HTTPException
import math
from pathlib import Path
import socket
import threading
import time
import urllib.request


VEHICLE_IDS = ("HW-10CCA58E", "HW-A0857935")
DEFAULT_PROJECT_ID = "28c3627578fc"


def load_vehicles(settings_path):
    settings = json.loads(Path(settings_path).read_text(encoding="utf-8-sig"))
    configured = {v["id"]: v for v in settings.get("cars", [])}
    vehicles = []
    for number, vehicle_id in enumerate(VEHICLE_IDS, 1):
        vehicle = configured.get(vehicle_id, {})
        vehicles.append({
            "id": vehicle_id, "number": number, "name": "%d 号车" % number,
            "endpoint": vehicle.get("sta_host") or vehicle.get("host")
                or ("192.168.167.118" if number == 1 else "192.168.167.136"),
            "http_port": int(settings.get("car", {}).get("http_port", 8080)),
            "ws_port": int(settings.get("car", {}).get("ws_port", 9090)),
            "topic": settings.get("camera", {}).get("default_topic", "/image_raw"),
        })
    return vehicles


def finite_number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


class DashboardPoseCache:
    """Preserve source age plus transit time and expire on a monotonic clock."""

    def __init__(self, project_id, vehicle_ids=VEHICLE_IDS, *, clock=time.monotonic):
        self.project_id = project_id
        self.vehicle_ids = frozenset(vehicle_ids)
        self._clock = clock
        self._lock = threading.Lock()
        self._records = {}
        self._reason = "等待桌面 App 的有效 map 定位"

    def update(self, payload, request_started):
        records = {}
        reason = "等待当前沙盘工程中已确认的 map 定位"
        if payload.get("project_id") != self.project_id:
            reason = "定位源工程与当前沙盘工程不一致"
        elif payload.get("frame_id") != "map":
            reason = "定位源不是 map 坐标系"
        else:
            for pose in payload.get("vehicles", []):
                if not isinstance(pose, dict):
                    continue
                vehicle_id = pose.get("vehicle_id")
                if not isinstance(vehicle_id, str) or vehicle_id not in self.vehicle_ids:
                    continue
                if not all(finite_number(pose.get(k)) for k in ("x", "y", "yaw", "age_ms")):
                    continue
                if not 0 <= pose["age_ms"] < 2000:
                    continue
                records[vehicle_id] = {
                    "vehicle_id": vehicle_id, "x": float(pose["x"]), "y": float(pose["y"]),
                    "yaw": math.atan2(math.sin(pose["yaw"]), math.cos(pose["yaw"])),
                    "observed_at": request_started - pose["age_ms"] / 1000.,
                }
        with self._lock:
            self._records, self._reason = records, reason

    def clear(self, reason):
        with self._lock:
            self._records, self._reason = {}, reason

    def snapshot(self, vehicle_id=None):
        if vehicle_id is not None and vehicle_id not in self.vehicle_ids:
            raise KeyError(vehicle_id)
        now = self._clock()
        with self._lock:
            records, reason = dict(self._records), self._reason
        vehicles = []
        for key, record in records.items():
            age_ms = (now - record["observed_at"]) * 1000.
            if 0 <= age_ms < 2000 and (vehicle_id is None or vehicle_id == key):
                vehicles.append({k: v for k, v in record.items() if k != "observed_at"}
                                | {"age_ms": age_ms})
        return {"project_id": self.project_id, "frame_id": "map", "vehicles": vehicles,
                "source_status": "ready" if vehicles else "waiting",
                "reason": "" if vehicles else reason}


class DashboardFeed:
    """Network I/O lives in background workers. HTTP reads only take short locks."""

    def __init__(self, vehicles, cameras, *, project_id=DEFAULT_PROJECT_ID,
                 pose_source="http://127.0.0.1:8768/api/fleet/poses"):
        self.vehicles, self.cameras = vehicles, cameras
        self.poses = DashboardPoseCache(project_id, (v["id"] for v in vehicles))
        self.pose_source = pose_source
        self._halt = threading.Event()
        self._lock = threading.Lock()
        self._ros = {}
        self._threads = []

    def start(self):
        jobs = [(self._poll_poses, (), "dashboard-poses")]
        jobs.extend((self._probe_ros, (v,), "dashboard-status-%d" % v["number"])
                    for v in self.vehicles)
        for target, args, name in jobs:
            thread = threading.Thread(target=target, args=args, name=name, daemon=True)
            self._threads.append(thread)
            thread.start()

    def _poll_poses(self):
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while not self._halt.is_set():
            started = time.monotonic()
            try:
                with opener.open(self.pose_source, timeout=.6) as response:
                    data = response.read(64 * 1024 + 1)
                if len(data) > 64 * 1024:
                    raise ValueError("定位响应过大")
                payload = json.loads(data)
                if not isinstance(payload, dict) or not isinstance(payload.get("vehicles"), list):
                    raise ValueError("定位响应格式无效")
                self.poses.update(payload, started)
            except (OSError, HTTPException, ValueError, TypeError) as exc:
                self.poses.clear("桌面定位源暂不可用，等待恢复 (%s)" % type(exc).__name__)
            self._halt.wait(max(0., .25 - (time.monotonic() - started)))

    def _probe_ros(self, vehicle):
        while not self._halt.is_set():
            reachable = False
            try:
                with socket.create_connection((vehicle["endpoint"], vehicle["ws_port"]), timeout=.5):
                    reachable = True
            except OSError:
                pass
            with self._lock:
                self._ros[vehicle["id"]] = (time.monotonic(), reachable)
            self._halt.wait(2.)

    def snapshot(self):
        now = time.monotonic()
        with self._lock:
            states = dict(self._ros)
        vehicles = []
        for vehicle in self.vehicles:
            stamp, status = states.get(vehicle["id"], (0., False))
            ros = bool(status and 0 <= now - stamp < 6.)
            camera = self.cameras.reachable(vehicle["id"])
            vehicles.append({k: vehicle[k] for k in ("id", "number", "name", "endpoint")} | {
                "online": bool(ros or camera), "camera_reachable": camera,
                "ros_reachable": ros, "camera_label": "图传已连接" if camera else "图传未连接",
                "ros_label": "ROS 已连接" if ros else "ROS 未连接",
            })
        return {"vehicles": vehicles}

    def close(self):
        self._halt.set()
        for thread in self._threads:
            thread.join(timeout=1.)
        self.poses.clear("服务已停止")
