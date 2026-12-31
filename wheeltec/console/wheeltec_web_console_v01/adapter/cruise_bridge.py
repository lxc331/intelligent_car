"""One independent status/heartbeat loop per car. STOP never waits for a poll."""
from __future__ import annotations

from http.client import HTTPConnection, HTTPException
import json
import math
import threading
import time
from urllib.parse import urlsplit
import uuid


class CruiseBridge:
    def __init__(self, meta, url):
        if url is None:
            self.host, self.port = "offline", 0
            self.identity = dict(vehicle_id=meta.vehicle_id, number=meta.sandtable_number,
                                 board_sn=meta.board_sn, domain_id=meta.domain_id)
            self._worker = None
            return
        endpoint = urlsplit(url)
        if endpoint.scheme != "http" or not endpoint.hostname or endpoint.path not in ("", "/"):
            raise ValueError("Vehicle endpoint must be http://host:port")
        self.host, self.port = endpoint.hostname, endpoint.port or 80
        self.identity = dict(vehicle_id=meta.vehicle_id, number=meta.sandtable_number,
                             board_sn=meta.board_sn, domain_id=meta.domain_id)
        self.session = uuid.uuid4().hex
        self._shutdown = threading.Event()
        # Never hold this lock during network I/O. STOP must bypass an in-flight command.
        self._lock = threading.Lock()
        self._generation = 0
        self._cruising = False
        self._owns_motion = False
        self._snapshot = (0, self._offline("connecting"))
        self._worker = threading.Thread(target=self._poll, daemon=True, name=f"poll-{meta.vehicle_id}")
        self._worker.start()

    def _offline(self, reason):
        return dict(self.identity, ok=False, connected=False, ready=False, state="offline",
                    reason=reason, motion_enabled=False, pose=None, battery_voltage=None,
                    battery_mv=None, executed=False, motion_sent=False)

    def _exchange(self, command=None, payload=None, *, session=None):
        started = time.monotonic()
        timeout = (1.4 if command in ("route_list", "route_save", "route_load")
                   else 0.5 if command in ("heartbeat", "press") else 0.35)
        conn = HTTPConnection(self.host, self.port, timeout=timeout)
        try:
            if command:
                body = dict(payload or {})
                # Preserve the sender's sequence. A delayed request must not become a new press.
                data = {**body, **self.identity, "command": command, "session": session or self.session}
                conn.request("POST", "/api/control", json.dumps(data, allow_nan=False).encode(),
                             {"Content-Type": "application/json"})
            else:
                conn.request("GET", "/api/state")
            response = conn.getresponse()
            # The route library and the active route can both include via points.
            state = json.loads(response.read(65536))
            if not isinstance(state, dict) or any(state.get(k) != v for k, v in self.identity.items()):
                raise ValueError("vehicle_identity_mismatch")
            if state.get("simulated") and self.host not in ("127.0.0.1", "localhost", "::1"):
                raise ValueError("simulation_requires_loopback")
            if response.status != 200:
                state["ok"] = False
            state["connected"] = True
            state["round_trip_ms"] = round((time.monotonic() - started) * 1000)
        except ConnectionRefusedError:
            state = self._offline("connection_refused")
        except TimeoutError:
            state = self._offline("heartbeat_reply_timeout" if command == "heartbeat" else
                                  "command_reply_timeout" if command else "status_timeout")
        except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            state = self._offline("transport_interrupted")
        except (HTTPException, OSError, ValueError, RecursionError) as exc:
            state = self._offline(str(exc))
        finally:
            conn.close()
        if command and not state["connected"] and state["reason"] != "connection_refused":
            # A lost reply cannot tell us whether a command reached the car.
            state.update(executed=None, motion_sent=None, delivery_unknown=True)
        # Configuration replies may include the route library. They are not
        # heartbeats and must not replace telemetry or interrupt a live hold.
        if command in ("route_list", "route_save"):
            return state
        with self._lock:
            # A GET may start during a write and observe the previous stop_id.
            # Keep the newest car-side snapshot even when responses arrive out of order.
            stamp, cached = self._snapshot
            newer = started >= stamp
            if (state.get("connected") and cached.get("connected")
                    and "control_time" in state and "control_time" in cached):
                newer = state["control_time"] >= cached["control_time"] or started - stamp > 1.
            if newer:
                # Keep rejection details in the POST reply, not in the vehicle's stop reason.
                snapshot = state
                if "state_reason" in state:
                    snapshot = dict(state, ok=True, reason=state["state_reason"])
                self._snapshot = (started, snapshot)
        return dict(state)

    def _poll(self):
        fail_since = None
        fail_gen = None
        while not self._shutdown.is_set():
            # Only autonomous cruise is renewed here. No cached manual inputs.
            with self._lock:
                heartbeat, generation = self._cruising, self._generation
                session = self.session
            if not heartbeat or generation != fail_gen:
                fail_since = None
                fail_gen = generation
            attempt_started = time.monotonic()
            result = self._exchange("heartbeat" if heartbeat else None, session=session)
            if heartbeat:
                if result.get("ok"):
                    fail_since = None
                else:
                    transient = (not result.get("connected") and result.get("reason") in (
                        "heartbeat_reply_timeout", "transport_interrupted", "status_timeout"))
                    if transient:
                        if fail_since is None:
                            fail_since = attempt_started
                        expired = (time.monotonic() - fail_since) >= 1.15
                    else:
                        expired = True
                    if expired:
                        fail_since = None
                        with self._lock:
                            if generation == self._generation:
                                self._cruising = False
            self._shutdown.wait(0.16)

    def state(self):
        if self._worker is None:
            return self._offline("plan_only")
        with self._lock:
            started, data = self._snapshot
        elapsed = time.monotonic() - started
        if elapsed > 1.0:
            return self._offline("status_timeout")
        result = dict(data)
        result["status_age_ms"] = int(elapsed * 1000)
        pose = data.get("pose")
        result["pose"] = None
        source = "simulation" if data.get("simulated") else "amcl"
        if (isinstance(pose, dict) and pose.get("frame_id") == "map" and pose.get("source") == source
                and all(type(pose.get(k)) in (int, float) and math.isfinite(pose[k])
                        for k in ("x", "y", "yaw", "age_ms"))):
            age = int(pose["age_ms"] + elapsed * 1000)
            if 0 <= age < 2000:
                result["pose"] = dict(pose, age_ms=age)
        return result

    def send(self, command, payload):
        if self._worker is None:
            return self._offline("plan_only")
        if command in ("route_list", "route_save", "route_load", "traffic_lights", "cruise_profile", "obstacle_stop", "red_bypass_296"):
            if self._shutdown.is_set():
                return self._offline("shutdown")
            return self._exchange(command, payload)
        with self._lock:
            if self._shutdown.is_set() and command not in ("stop", "estop", "release"):
                return self._offline("shutdown")
            self._generation += 1
            generation = self._generation
            # Stop renewing immediately on takeover or release, even if the reply is lost.
            self._cruising = False
            if command == "cruise_start":
                self.session = uuid.uuid4().hex
            session = self.session
        state = self._exchange(command, payload, session=session)
        with self._lock:
            if generation == self._generation and state.get("ok"):
                self._owns_motion = state.get("running", False)
                self._cruising = (command == "cruise_start" and self._owns_motion
                                  and not self._shutdown.is_set())
        return state

    def close(self):
        if self._worker is None:
            return
        with self._lock:
            self._shutdown.set()
            self._cruising = False
            owns_motion = self._owns_motion
        if owns_motion:
            self.send("stop", {})
        self._worker.join(timeout=1)
