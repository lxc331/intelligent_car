"""One upstream JPEG stream per vehicle, with bounded latest-frame delivery."""

from __future__ import annotations

import queue
import threading
import time

from .camera import CameraStream, parse_size


class DashboardCameraHub:
    """Clients share immutable JPEG bytes and never accumulate frame queues."""

    FRESH_SECONDS = 1.5

    def __init__(self, vehicles, *, stream_factory=CameraStream, clock=time.monotonic):
        self._vehicles = {v["id"]: v for v in vehicles}
        self._factory = stream_factory
        self._clock = clock
        self._condition = threading.Condition()
        self._frames = {}
        self._streams = {}
        self._sequence = 0
        self._clients = {key: 0 for key in self._vehicles}
        self.stopped = False

    def start(self):
        if self.stopped:
            raise RuntimeError("Camera hub has stopped")
        if self._streams:
            return
        for vehicle_id, vehicle in self._vehicles.items():
            stream = self._factory(
                vehicle["endpoint"], vehicle["http_port"], vehicle["topic"],
                "jpeg", queue.Queue(maxsize=1),
                frame_handler=lambda stamp, data, mode, key=vehicle_id:
                    self._receive(key, stamp, data, mode),
                width=640, quality=75,
            )
            self._streams[vehicle_id] = stream
            stream.start()

    def _receive(self, vehicle_id, stamp, data, mode):
        if (mode != "jpeg" or len(data) > 4 * 1024 * 1024
                or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9")
                or not parse_size(data, "jpeg")):
            return
        with self._condition:
            if self.stopped:
                return
            self._sequence += 1
            self._frames[vehicle_id] = (self._sequence, stamp, data)
            self._condition.notify_all()

    def reachable(self, vehicle_id):
        with self._condition:
            item = self._frames.get(vehicle_id)
            return bool(not self.stopped and item
                        and 0 <= self._clock() - item[1] < self.FRESH_SECONDS)

    def acquire(self, vehicle_id):
        with self._condition:
            if vehicle_id not in self._vehicles:
                raise KeyError(vehicle_id)
            self._clients[vehicle_id] += 1

    def release(self, vehicle_id):
        with self._condition:
            self._clients[vehicle_id] = max(0, self._clients[vehicle_id] - 1)

    def client_count(self, vehicle_id):
        with self._condition:
            return self._clients[vehicle_id]

    def wait_frame(self, vehicle_id, after=0, timeout=1.):
        deadline = time.monotonic() + timeout
        with self._condition:
            while not self.stopped:
                item = self._frames.get(vehicle_id)
                if (item and item[0] > after
                        and 0 <= self._clock() - item[1] < self.FRESH_SECONDS):
                    return item
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._condition.wait(remaining)
        return None

    def close(self):
        with self._condition:
            self.stopped = True
            self._frames.clear()
            self._condition.notify_all()
        for stream in self._streams.values():
            stream.stop()
        deadline = time.monotonic() + 2.
        for stream in self._streams.values():
            stream.join(timeout=max(0., deadline - time.monotonic()))
