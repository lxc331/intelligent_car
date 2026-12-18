"""Continuous dual-camera bridge built on the original app CameraStream."""

from __future__ import annotations

import queue
import sys
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable


APP_DIR = Path(__file__).resolve().parents[2] / "app"
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.core.camera import CameraStream  # noqa: E402


@dataclass(frozen=True)
class CameraSource:
    vehicle_id: str
    host: str
    http_port: int
    topic: str
    mode: str = "jpeg"
    width: int = 0
    quality: int = 75


class CameraHub:
    """One original-app CameraStream per vehicle, fanned out to web clients."""

    def __init__(
        self,
        sources: Iterable[dict],
        *,
        camera_factory: Callable = CameraStream,
        log: Callable[[str], None] | None = None,
    ) -> None:
        self._sources = {
            source.vehicle_id: source
            for source in (self._normalize_source(item) for item in sources)
        }
        self._camera_factory = camera_factory
        self._log = log or (lambda text: None)
        self._lock = threading.Lock()
        self._streams: dict[str, CameraStream] = {}
        self._subscribers: dict[str, set[queue.Queue]] = {
            vehicle_id: set() for vehicle_id in self._sources
        }
        self._latest: dict[str, tuple] = {}
        self._last_log: dict[str, str] = {}
        self._stopped = threading.Event()

    @staticmethod
    def _normalize_source(item: dict) -> CameraSource:
        vehicle_id = str(item.get("vehicle_id") or "").strip()
        host = str(item.get("host") or "").strip()
        topic = str(item.get("topic") or "").strip()
        if not vehicle_id or not host or not topic.startswith("/"):
            raise ValueError("Camera source requires vehicle_id, host and topic")
        mode = str(item.get("mode") or "jpeg").lower()
        if mode not in ("jpeg", "png"):
            mode = "jpeg"
        return CameraSource(
            vehicle_id=vehicle_id,
            host=host,
            http_port=int(item.get("port") or 8080),
            topic=topic,
            mode=mode,
            width=max(0, int(item.get("width") or 0)),
            quality=max(0, min(100, int(item.get("quality", 75)))),
        )

    @property
    def stopped(self) -> bool:
        return self._stopped.is_set()

    def vehicle_ids(self) -> tuple[str, ...]:
        return tuple(self._sources)

    def start(self) -> None:
        if self._streams:
            return
        for vehicle_id, source in self._sources.items():
            frame_queue = queue.Queue(maxsize=1)
            stream = self._camera_factory(
                source.host,
                source.http_port,
                source.topic,
                source.mode,
                frame_queue,
                log=lambda text, vid=vehicle_id: self._stream_log(vid, text),
                frame_handler=lambda timestamp, payload, mode, vid=vehicle_id: (
                    self._on_frame(vid, timestamp, payload, mode)
                ),
                width=source.width,
                quality=source.quality,
            )
            self._streams[vehicle_id] = stream
            stream.start()

    def stop(self) -> None:
        self._stopped.set()
        for stream in self._streams.values():
            try:
                stream.stop()
            except Exception:
                pass
        self._streams.clear()
        with self._lock:
            self._subscribers.clear()
            self._latest.clear()

    def subscribe(self, vehicle_id: str) -> queue.Queue:
        vehicle_id = str(vehicle_id)
        if vehicle_id not in self._sources:
            raise KeyError("未知车辆画面：%s" % vehicle_id)
        subscriber = queue.Queue(maxsize=1)
        with self._lock:
            self._subscribers.setdefault(vehicle_id, set()).add(subscriber)
            latest = self._latest.get(vehicle_id)
        if latest is not None:
            subscriber.put_nowait(latest)
        return subscriber

    def unsubscribe(self, vehicle_id: str, subscriber: queue.Queue) -> None:
        with self._lock:
            subscribers = self._subscribers.get(str(vehicle_id))
            if subscribers is not None:
                subscribers.discard(subscriber)

    def state(self, vehicle_id: str) -> dict:
        stream = self._streams.get(str(vehicle_id))
        if stream is None:
            return {
                "connected": False,
                "fps": 0.0,
                "mbps": 0.0,
                "size": None,
                "last_error": "视频流未启动",
            }
        return {
            "connected": bool(stream.connected),
            "fps": round(float(stream.fps()), 1),
            "mbps": round(float(stream.mbps()), 2),
            "size": stream.size,
            "last_error": stream.last_error,
        }

    def all_states(self) -> dict:
        return {vehicle_id: self.state(vehicle_id) for vehicle_id in self._sources}

    def _on_frame(self, vehicle_id: str, timestamp: float, payload: bytes, mode: str) -> None:
        item = (timestamp, payload, mode)
        with self._lock:
            self._latest[vehicle_id] = item
            subscribers = tuple(self._subscribers.get(vehicle_id, ()))
        for subscriber in subscribers:
            try:
                while True:
                    subscriber.get_nowait()
            except queue.Empty:
                pass
            try:
                subscriber.put_nowait(item)
            except queue.Full:
                pass

    def _stream_log(self, vehicle_id: str, text: str) -> None:
        with self._lock:
            if self._last_log.get(vehicle_id) == text:
                return
            self._last_log[vehicle_id] = text
        self._log("[%s] %s" % (vehicle_id, text))
