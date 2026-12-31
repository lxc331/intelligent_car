"""Offline contract core, not a ROS adapter, transport, or identity authenticator.

One serialized owner supplies normalized observations and an externally verified
peer binding. No I/O, ROS imports, node startup, or control dispatch occurs here.
Source sequence numbers MUST count native observations, not retransmitted packets.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from math import atan2, isfinite, sqrt
from time import monotonic
from typing import Callable


READABLE = ("voltage_readout", "raw_odometry", "filtered_odometry")
UNIMPLEMENTED = ("map_localization", "battery_current", "battery_percentage",
                 "sensor_status", "control", "navigation")
TOPICS = dict(zip(READABLE, ("/PowerVoltage", "/odom", "/odom_combined")))


def number(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValueError("expected a finite number, not a flag or string")
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError("number out of range") from error
    if not isfinite(result):
        raise ValueError("expected a finite number")
    return result


def text(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("expected nonempty text")
    return value


def vector(value, size):
    if not isinstance(value, (tuple, list)) or len(value) != size:
        raise ValueError("unexpected vector size")
    return tuple(number(item) for item in value)


@dataclass(frozen=True)
class Sample:
    data: dict
    received_s: float
    sequence: int
    source_time_ns: int | None
    source_clock_valid: bool | None
    source_epoch: str | None = None


class ReadOnlyVehicleState:
    """Fail-closed, in-memory state for one externally bound vehicle.

    TTLs are configurable contract examples, not validated vehicle safety limits.
    All methods must share one local monotonic clock and one serialized owner.
    """

    def __init__(self, vehicle_id: str, peer_id: str, *,
                 verified_capabilities=(), sample_ttl_s=2.0,
                 connection_ttl_s=5.0, clock: Callable[[], float] = monotonic):
        self.vehicle_id, self.peer_id = text(vehicle_id), text(peer_id)
        self.sample_ttl_s = number(sample_ttl_s)
        self.connection_ttl_s = number(connection_ttl_s)
        if min(self.sample_ttl_s, self.connection_ttl_s) <= 0:
            raise ValueError("TTLs must be positive")
        self.verified = frozenset(verified_capabilities)
        if not self.verified.issubset(READABLE):
            raise ValueError("unsupported verification claim")
        self.clock = clock
        self._last_now = None
        self._sessions: set[str] = set()
        self._session = None
        self._endpoint = None
        self._last_seen = None
        self._connected = False
        self._reason = "not_connected"
        self._samples: dict[str, Sample] = {}
        self._source_epochs: dict[str, str | None] = {}
        self._source_reasons: dict[str, str] = {}
        self._source_highwater: dict[str, tuple[int, int | None]] = {}

    def _now(self):
        now = number(self.clock())
        if now < 0 or (self._last_now is not None and now < self._last_now):
            raise ValueError("local monotonic clock regressed")
        self._last_now = now
        return now

    def _reply(self, status="ok", data=None, reason=None, **metadata):
        return dict(schema_version="0.1", mode="offline_contract",
                    vehicle_id=self.vehicle_id, session_id=self._session,
                    status=status, data=deepcopy(data), reason=reason, **metadata)

    def _online(self, now):
        if (self._connected and self._last_seen is not None and
                now - self._last_seen >= self.connection_ttl_s):
            self._connected, self._reason = False, "heartbeat_timeout"
        return self._connected

    def _gate(self, vehicle_id, session_id, now):
        if vehicle_id != self.vehicle_id:
            return "vehicle_id_mismatch"
        if session_id != self._session:
            return "session_id_mismatch"
        if not self._online(now):
            return self._reason
        return None

    def begin_session(self, *, vehicle_id, peer_id, session_id, endpoint):
        now = self._now()
        if vehicle_id != self.vehicle_id or peer_id != self.peer_id:
            return self._reply("error", reason="identity_mismatch")
        text(session_id)
        text(endpoint)
        if session_id in self._sessions:
            return self._reply("error", reason="session_id_reused")
        self._sessions.add(session_id)
        self._session, self._endpoint = session_id, endpoint
        self._last_seen, self._connected, self._reason = now, True, None
        self._samples.clear()
        self._source_epochs.clear()
        self._source_reasons.clear()
        self._source_highwater.clear()
        return self.get_connection_status(vehicle_id)

    def heartbeat(self, *, vehicle_id, session_id):
        now = self._now()
        reason = self._gate(vehicle_id, session_id, now)
        if reason:
            return self._reply("error", reason=reason)
        self._last_seen = now
        return self._reply()

    def disconnect(self, reason="transport_closed"):
        text(reason)
        self._connected, self._reason = False, reason

    def invalidate_source(self, kind, *, vehicle_id, session_id, reason, source_epoch=None):
        """Serialized owner operation: revoke one source without resetting others."""
        if kind not in READABLE:
            return self._reply("unsupported", reason="source_not_supported")
        text(reason)
        if source_epoch is not None:
            text(source_epoch)
        denied = self._gate(vehicle_id, session_id, self._now())
        if denied:
            return self._reply("error", reason=denied)
        self._samples.pop(kind, None)
        if source_epoch != self._source_epochs.get(kind):
            self._source_highwater.pop(kind, None)
        self._source_epochs[kind] = source_epoch
        self._source_reasons[kind] = reason
        return self._reply()

    def _accept(self, kind, data, *, vehicle_id, session_id, sequence,
                source_time_ns=None, source_clock_valid=None, source_epoch=None):
        now = self._now()
        reason = self._gate(vehicle_id, session_id, now)
        if reason:
            return self._reply("error", reason=reason)
        if source_epoch != self._source_epochs.get(kind):
            return self._reply("error", reason="source_epoch_mismatch")
        if type(sequence) is not int or sequence < 0:
            return self._reply("error", reason="invalid_sequence")
        previous = self._source_highwater.get(kind)
        if previous is not None and sequence <= previous[0]:
            return self._reply("error", reason="duplicate_or_old_observation")
        if previous is not None and source_time_ns is not None:
            if previous[1] is not None and source_time_ns <= previous[1]:
                return self._reply("error", reason="source_time_not_advancing")
        self._samples[kind] = Sample(deepcopy(data), now, sequence,
                                     source_time_ns, source_clock_valid, source_epoch)
        self._source_reasons.pop(kind, None)
        self._source_highwater[kind] = (sequence, source_time_ns)
        self._last_seen = now
        return self._reply()

    def observe_voltage(self, voltage_v, *, vehicle_id, session_id, sequence, source_epoch=None):
        try:
            voltage_v = number(voltage_v)
            if voltage_v <= 0:
                raise ValueError("nonpositive voltage")
        except ValueError:
            return self._reply("error", reason="invalid_voltage")
        # Float32 has no Header: no fabricated source timestamp or percentage.
        return self._accept("voltage_readout", dict(voltage_v=voltage_v),
                            vehicle_id=vehicle_id, session_id=session_id, sequence=sequence,
                            source_epoch=source_epoch)

    def observe_odometry(self, *, source, frame_id, child_frame_id, position_m,
                         orientation_xyzw, linear_m_s, angular_rad_s,
                         source_time_ns, source_clock_valid, **identity):
        if source not in ("raw_odometry", "filtered_odometry"):
            return self._reply("unsupported", reason="odometry_source_not_supported")
        try:
            text(frame_id)
            text(child_frame_id)
            if frame_id == "map":
                raise ValueError("map localization is not verified")
            position = vector(position_m, 3)
            quaternion = vector(orientation_xyzw, 4)
            linear, angular = vector(linear_m_s, 3), vector(angular_rad_s, 3)
            if abs(sqrt(sum(item * item for item in quaternion)) - 1.0) > 0.001:
                raise ValueError("nonunit quaternion")
            if type(source_time_ns) is not int or source_time_ns < 0:
                raise ValueError("invalid source stamp")
            if source_clock_valid is not None and type(source_clock_valid) is not bool:
                raise ValueError("invalid clock validity")
        except ValueError:
            return self._reply("error", reason="invalid_odometry")
        # Reject obvious epoch-era clocks; a recent date alone NEVER proves sync.
        if source_time_ns < 946684800 * 10**9:
            source_clock_valid = False
        x, y, z, w = quaternion
        data = dict(source_topic=TOPICS[source],
                    pose=dict(frame_id=frame_id, position_m=position,
                              orientation_xyzw=quaternion),
                    twist=dict(frame_id=child_frame_id, linear_m_s=linear,
                               angular_rad_s=angular),
                    heading=dict(frame_id=frame_id,
                                 value_rad=atan2(2 * (w*z + x*y),
                                                 1 - 2 * (y*y + z*z))),
                    map_id=None, accuracy_verified=False)
        return self._accept(source, data, source_time_ns=source_time_ns,
                            source_clock_valid=source_clock_valid, **identity)

    def _read(self, kind, vehicle_id):
        now = self._now()
        if vehicle_id != self.vehicle_id:
            return self._reply("error", reason="vehicle_id_mismatch")
        if not self._online(now):
            return self._reply("unavailable", reason=self._reason)
        sample = self._samples.get(kind)
        if sample is None:
            return self._reply("unavailable", reason=self._source_reasons.get(kind, "no_observation"),
                               source_epoch=self._source_epochs.get(kind))
        metadata = dict(age_ms=(now - sample.received_s) * 1000,
                        source_time_ns=sample.source_time_ns,
                        source_clock_valid=sample.source_clock_valid,
                        source_epoch=sample.source_epoch,
                        freshness_basis="native_observation_sequence")
        if now - sample.received_s >= self.sample_ttl_s:
            return self._reply("stale", reason="sample_timeout", **metadata)
        if kind != "voltage_readout" and sample.source_clock_valid is not True:
            return self._reply("unavailable", reason="source_clock_unverified", **metadata)
        return self._reply(data=sample.data, **metadata)

    def get_identity(self):
        return self._reply(data=dict(vehicle_id=self.vehicle_id,
                                    peer_binding=self.peer_id, model=None,
                                    identity_basis="externally_verified_binding"))

    def get_connection_status(self, vehicle_id):
        now = self._now()
        if vehicle_id != self.vehicle_id:
            return self._reply("error", reason="vehicle_id_mismatch")
        connected = self._online(now)
        age = None if self._last_seen is None else (now - self._last_seen) * 1000
        return self._reply(data=dict(connected=connected, age_ms=age,
                                    endpoint=self._endpoint, reason=self._reason))

    def get_capabilities(self, vehicle_id):
        if vehicle_id != self.vehicle_id:
            return self._reply("error", reason="vehicle_id_mismatch")
        values = {key: dict(supported=True, verified=key in self.verified,
                            available=self._read(key, vehicle_id)["status"] == "ok")
                  for key in READABLE}
        values.update({key: dict(supported=False, verified=False, available=False,
                                hardware_support=None, reason="not_implemented")
                       for key in UNIMPLEMENTED})
        return self._reply(data=values)

    def get_battery_status(self, vehicle_id):
        result = self._read("voltage_readout", vehicle_id)
        if result["data"] is not None:
            result["data"].update(current_a=None, percentage=None, bms_status=None,
                                  source_topic=TOPICS["voltage_readout"],
                                  absolute_accuracy_verified=False,
                                  unavailable_fields_reason="not_verified")
        return result

    def get_state(self, vehicle_id, *, source="filtered_odometry", frame="odom_combined"):
        if vehicle_id != self.vehicle_id:
            return self._reply("error", reason="vehicle_id_mismatch")
        if source not in ("raw_odometry", "filtered_odometry"):
            return self._reply("unsupported", reason="odometry_source_not_supported")
        if frame == "map":
            return self._reply("unavailable", reason="map_localization_not_verified")
        result = self._read(source, vehicle_id)
        if result["data"] is not None and result["data"]["pose"]["frame_id"] != frame:
            return self._reply("unavailable", reason="requested_frame_not_available")
        return result
