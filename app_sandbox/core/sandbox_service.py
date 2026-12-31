"""Sandbox ecology data: roadside signal broadcast and camera slots."""

from __future__ import annotations

import json
import threading
from pathlib import Path


from app_sandbox.core.signal_receiver import (
    DEFAULT_PORT,
    SignalReceiver,
    corrected_lamp_message,
)


DEFAULT_CAMERA_CONFIG = (
    Path(__file__).resolve().parents[1] / "data" / "sandbox_cameras.json"
)


class SandboxService:
    def __init__(
        self,
        settings,
        *,
        camera_config=DEFAULT_CAMERA_CONFIG,
        receiver_factory=SignalReceiver,
    ):
        signal = (settings or {}).get("signal") or {}
        try:
            port = int(signal.get("port", DEFAULT_PORT))
        except (TypeError, ValueError, OverflowError):
            port = DEFAULT_PORT
        try:
            timeout = float(signal.get("timeout", 3.0))
        except (TypeError, ValueError, OverflowError):
            timeout = 3.0
        self._port = port if 1 <= port <= 65535 else DEFAULT_PORT
        self._timeout = max(0.5, timeout)
        self._receiver = receiver_factory(self._port, timeout=self._timeout)
        self._camera_config = Path(camera_config)
        self._lock = threading.Lock()
        self._started = False

    def start(self):
        with self._lock:
            if self._started:
                return bool(self._receiver.running)
            self._started = self._receiver.start()
        return self._started

    def stop(self):
        self._receiver.stop()

    @property
    def signal_receiver(self):
        """共享的 UDP 广播接收器实例（``snapshot`` / ``running`` / ``start``）。"""
        return self._receiver

    def signal_snapshot(self):
        """原始广播接收器快照（含 ``state`` 原始报文），供路线红绿灯检查点读取。"""
        return self._receiver.snapshot()

    def snapshot(self):
        signal = self._receiver.snapshot()
        message = corrected_lamp_message(signal.get("state") or {})
        return {
            "signal": {
                "port": self._port,
                "running": bool(self._receiver.running),
                "error": signal.get("error"),
                "peer": signal.get("peer"),
                "packets": int(signal.get("packets") or 0),
                "bad": int(signal.get("bad") or 0),
                "stale": bool(signal.get("stale")),
                "age": signal.get("age"),
                "seq": message.get("seq"),
                "h": message.get("h"),
                "v": message.get("v"),
                "phase": message.get("phase"),
                "mask_hex": message.get("mask_hex"),
                "countdown": message.get("countdown"),
                "remaining": message.get("remaining"),
            },
            "cameras": self._cameras(),
        }

    def _cameras(self):
        defaults = [
            {
                "id": "roadside-1",
                "name": "路侧摄像头 1",
                "url": "",
                "status": "unconfigured",
            },
            {
                "id": "roadside-2",
                "name": "路侧摄像头 2",
                "url": "",
                "status": "unconfigured",
            },
        ]
        try:
            payload = json.loads(self._camera_config.read_text(encoding="utf-8"))
            configured = payload.get("cameras") if isinstance(payload, dict) else None
        except (OSError, ValueError, TypeError):
            configured = None
        if not isinstance(configured, list):
            return defaults
        result = []
        for index, fallback in enumerate(defaults):
            item = configured[index] if index < len(configured) else {}
            if not isinstance(item, dict):
                item = {}
            url = str(item.get("url") or "").strip()
            supported = url.startswith(("http://", "https://"))
            result.append(
                {
                    "id": str(item.get("id") or fallback["id"]),
                    "name": str(item.get("name") or fallback["name"]),
                    "url": url if supported else "",
                    "raw_url": url,
                    "status": (
                        "configured"
                        if supported
                        else ("unsupported" if url else "unconfigured")
                    ),
                }
            )
        return result
