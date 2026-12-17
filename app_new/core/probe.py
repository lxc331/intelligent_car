"""Small TCP reachability probe for configured vehicle endpoints."""

from __future__ import annotations

import socket
import threading
import time
from datetime import datetime
from typing import Callable, Iterable


def socket_reachable(host: str, port: int, timeout: float = 0.35) -> bool:
    """Return whether a TCP endpoint accepts a connection."""
    if not host or not port:
        return False
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except (OSError, ValueError, OverflowError):
        return False


class EndpointProbe:
    """Periodically probes ROS and camera ports without sending commands."""

    def __init__(
        self,
        targets: Iterable[dict],
        *,
        interval: float = 7.0,
        timeout: float = 0.35,
        checker: Callable[[str, int, float], bool] = socket_reachable,
    ) -> None:
        self._targets = tuple(dict(target) for target in targets)
        self._interval = max(1.0, float(interval))
        self._timeout = max(0.05, float(timeout))
        self._checker = checker
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._states = {
            str(target.get("id") or ""): {
                "ros_reachable": None,
                "camera_reachable": None,
                "checked_at": None,
            }
            for target in self._targets
        }

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="app-new-endpoint-probe",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.5)

    def refresh_once(self) -> None:
        checked_at = datetime.now().astimezone().isoformat(timespec="seconds")
        updates: dict[str, dict] = {}
        for target in self._targets:
            vehicle_id = str(target.get("id") or "")
            host = str(target.get("host") or "")
            ros_port = int(target.get("ws_port") or 9090)
            camera_port = int(target.get("http_port") or 8080)
            updates[vehicle_id] = {
                "ros_reachable": bool(
                    self._checker(host, ros_port, self._timeout)
                ),
                "camera_reachable": bool(
                    self._checker(host, camera_port, self._timeout)
                ),
                "checked_at": checked_at,
            }
        with self._lock:
            self._states.update(updates)

    def snapshot(self, vehicle_id: str | None = None) -> dict:
        with self._lock:
            if vehicle_id is not None:
                return dict(
                    self._states.get(
                        str(vehicle_id),
                        {
                            "ros_reachable": None,
                            "camera_reachable": None,
                            "checked_at": None,
                        },
                    )
                )
            return {key: dict(value) for key, value in self._states.items()}

    def _run(self) -> None:
        while not self._stop.is_set():
            self.refresh_once()
            self._stop.wait(self._interval)
