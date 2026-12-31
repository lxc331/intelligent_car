"""Trial JSONL framing and an in-memory host gate. NO transport, ROS or control.

The stream owner must verify the external peer binding, bound line reads, call
close on EOF/error, and poll view while idle. Payload claims do not authenticate
a vehicle. ClockBounds are externally reviewed assumptions, never NTP=yes.
"""
from copy import deepcopy
from dataclasses import dataclass
import json
import time
import uuid

from readonly_state import number, text
from source_clock import EPOCH_FLOOR_NS
from vehicle_binding import VehicleBinding


SCHEMA = "wheeltec.readonly.stream.v1"
CHANNELS = ("voltage", "raw", "filtered")
MAX_LINE_BYTES = 65536
MAX_SEQUENCE = 2**53 - 1
JUMP_NS = 500_000_000  # Trial anomaly threshold, not a synchronization guarantee.
PUBLISHER_DIAGNOSTIC_ENDPOINT_LIMIT = 8


def valid_publisher_diagnostic(value):
    """Validate optional publisher metadata used for diagnosis, never admission."""
    if type(value) is not dict:
        return False
    if not {"topic", "endpoint_count", "expected", "observed", "observed_truncated"}.issubset(value):
        return False
    if set(value) - {"topic", "endpoint_count", "expected", "observed",
                     "observed_truncated", "query_error_type"}:
        return False
    if not isinstance(value["topic"], str):
        return False
    count = value["endpoint_count"]
    if count is not None and (type(count) is not int or count < 0):
        return False
    expected = value["expected"]
    expected_fields = {"node_name", "node_namespace", "message_type"}
    if type(expected) is not dict or set(expected) != expected_fields:
        return False
    if any(not isinstance(expected[key], str) for key in expected_fields):
        return False
    observed = value["observed"]
    if type(observed) is not list or len(observed) > PUBLISHER_DIAGNOSTIC_ENDPOINT_LIMIT:
        return False
    truncated = value["observed_truncated"]
    if type(truncated) is not bool:
        return False
    if count is None:
        if observed or truncated or value.get("query_error_type") != "graph_query_failed":
            return False
    elif (len(observed) != min(count, PUBLISHER_DIAGNOSTIC_ENDPOINT_LIMIT) or
          truncated != (count > PUBLISHER_DIAGNOSTIC_ENDPOINT_LIMIT) or
          "query_error_type" in value):
        return False
    for endpoint in observed:
        if type(endpoint) is not dict or set(endpoint) != expected_fields | {"matches"}:
            return False
        if any(not isinstance(endpoint[key], str) for key in expected_fields):
            return False
        matches = endpoint["matches"]
        if type(matches) is not dict or set(matches) != expected_fields:
            return False
        if any(type(matches[key]) is not bool for key in expected_fields):
            return False
        if any(matches[key] is not (endpoint[key] == expected[key]) for key in expected_fields):
            return False
    return True


def ns_text(value, *, wall=False):
    if (not isinstance(value, str) or not value.isascii() or not value.isdecimal()
            or len(value) > 20 or str(int(value)) != value):
        raise ValueError("requires canonical decimal nanoseconds")
    result = int(value)
    if result < (EPOCH_FLOOR_NS if wall else 0):
        raise ValueError("invalid clock era")
    return result


def clock_pair(wall, mono):
    try:
        m, w = mono(), wall()
    except Exception as error:
        raise ValueError("clock_read_failed") from error
    if type(m) is not int or m < 0 or type(w) is not int or w < EPOCH_FLOOR_NS:
        raise ValueError("invalid clock reading")
    return m, w


def continuous(previous, current):
    return (current[0] >= previous[0] and current[1] >= previous[1]
            and abs((current[1] - previous[1]) - (current[0] - previous[0])) < JUMP_NS)


class StreamFramer:
    """Stamp BEFORE building a snapshot, so getter/serialization delays count.

    One instance per collector run, started AFTER the reviewed host issued its
    fresh stream_token. Never reuse a token or re-tag old frames/snapshots.
    Sequence counts frames, NOT observations. The token is not a credential.
    Wire timestamps (including Header stamps) are decimal strings for JS safety.
    The callable must build a NEW current snapshot, never wrap historical data.
    """

    def __init__(self, peer_id, stream_token, *, wall_time_ns=time.time_ns, monotonic_ns=time.monotonic_ns):
        self.peer_id = text(peer_id)
        self.stream_token = text(stream_token)
        if len(self.stream_token) > 128:
            raise ValueError("stream token too long")
        self.wall, self.mono = wall_time_ns, monotonic_ns
        self.sequence = 0
        self._previous = None
        self._failed = False

    def frame(self, build_snapshot):
        if self._failed:
            raise ValueError("framer_failed_requires_new_run")
        # Any failed frame may have consumed a sequence or observed a clock jump;
        # never silently resume this collector's output after such a failure.
        self._failed = True
        before = clock_pair(self.wall, self.mono)
        payload = deepcopy(build_snapshot())
        after = clock_pair(self.wall, self.mono)
        if (not continuous(before, after) or
                (self._previous is not None and not continuous(self._previous, before))):
            raise ValueError("sender_clock_discontinuity")
        for kind in CHANNELS:
            record = payload.get(kind)
            if isinstance(record, dict) and record.get("source_time_ns") is not None:
                stamp = record["source_time_ns"]
                if type(stamp) is not int or stamp < 0:
                    raise ValueError("invalid source timestamp")
                record["source_time_ns"] = str(stamp)
        self.sequence += 1
        if self.sequence > MAX_SEQUENCE:
            raise ValueError("sequence exhausted")
        self._previous = after
        self._failed = False
        return dict(schema=SCHEMA, peer_id=self.peer_id, stream_token=self.stream_token, sequence=self.sequence,
                    snapshot_wall_ns=str(before[1]), snapshot_mono_ns=str(before[0]),
                    emitted_wall_ns=str(after[1]), emitted_mono_ns=str(after[0]), payload=payload)


@dataclass(frozen=True)
class ClockBounds:
    """receiver_wall - sender_wall bounds valid for the WHOLE reviewed interval.

    Include read-pair error, drift and uncertainty. Nanoseconds are integer values
    in Python; no automatic offset estimation or production guarantee is provided.
    """
    offset_min_ns: int
    offset_max_ns: int
    valid_from_mono_ns: int
    valid_until_mono_ns: int

    def __post_init__(self):
        values = (self.offset_min_ns, self.offset_max_ns,
                  self.valid_from_mono_ns, self.valid_until_mono_ns)
        if (any(type(v) is not int for v in values) or
                self.offset_min_ns > self.offset_max_ns or
                not 0 <= self.valid_from_mono_ns < self.valid_until_mono_ns):
            raise ValueError("invalid externally reviewed clock bounds")


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key")
        result[key] = value
    return result


def finite_tree(value):
    if isinstance(value, dict):
        for item in value.values():
            finite_tree(item)
    elif isinstance(value, list):
        for item in value:
            finite_tree(item)
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        number(value)


class HostStreamGate:
    """Serialized, conditional freshness gate, not a measurement schema validator.

    The reviewed producer still owns units/frames/physical validity. Output data
    exists only under explicit binding + clock assumptions; never marks navigation,
    battery percentage or hardware safety verified. No sockets or auto-reconnect.
    """

    def __init__(self, vehicle_id, peer_id, *, wall_time_ns=time.time_ns,
                 monotonic_ns=time.monotonic_ns, sample_ttl_s=2., silence_ttl_s=5.,
                 binding=None, source_mode=None):
        self.vehicle_id, self.peer_id = text(vehicle_id), text(peer_id)
        self.binding, self.source_mode = binding, source_mode
        if binding is not None and (not isinstance(binding, VehicleBinding) or binding.vehicle_id != vehicle_id or source_mode not in ('vehicle_trial', 'synthetic_local')):
            raise ValueError('gate_binding_or_source_mode_mismatch')
        self.wall, self.mono = wall_time_ns, monotonic_ns
        self.sample_ttl_ns = round(number(sample_ttl_s) * 10**9)
        self.silence_ttl_ns = round(number(silence_ttl_s) * 10**9)
        if min(self.sample_ttl_ns, self.silence_ttl_ns) <= 0:
            raise ValueError("TTLs must be positive")
        self.generation = None
        self._seen_sessions = set()
        self._opened = False
        self._reason = "not_open"
        self._records = {}
        self.session_id = None
        self._sequence = 0

    def open(self, *, peer_id, binding_reviewed=False, clock_bounds=None):
        if binding_reviewed is not True or peer_id != self.peer_id:
            raise ValueError("external_peer_binding_required")
        if clock_bounds is not None and not isinstance(clock_bounds, ClockBounds):
            raise ValueError("requires ClockBounds or None")
        now = clock_pair(self.wall, self.mono)
        if clock_bounds is not None and not (clock_bounds.valid_from_mono_ns <= now[0]
                                             < clock_bounds.valid_until_mono_ns):
            raise ValueError("clock_bounds_not_current")
        self.generation = uuid.uuid4().hex
        self._opened, self._reason = True, "awaiting_frame"
        self.session_id, self._sequence = None, 0
        self._records = {}
        self._anchor = self._previous = now
        self._sender_anchor = self._sender_previous = None
        self._last_received = now[0]
        self._bounds = clock_bounds
        # Pass this fresh public challenge to the newly started producer AFTER
        # reviewing the clocks. It is anti-stale framing, NOT authentication.
        return self.generation

    def close(self, generation, reason="transport_closed"):
        if generation != self.generation or generation is None:
            return False  # Old transport callbacks cannot close the new stream.
        self._opened, self._reason = False, text(reason)
        self._records.clear()
        return True

    def _tick(self):
        now = clock_pair(self.wall, self.mono)
        if not continuous(self._previous, now) or not continuous(self._anchor, now):
            raise ValueError("receiver_clock_discontinuity")
        self._previous = now
        if now[0] - self._last_received >= self.silence_ttl_ns:
            self.close(self.generation, "stream_silence_timeout")
        return now

    def accept_line(self, line, *, generation):
        if generation != self.generation or not self._opened:
            return False
        try:
            now = self._tick()
            if not self._opened:
                return False
            if not isinstance(line, str) or len(line.encode("utf-8")) > MAX_LINE_BYTES:
                raise ValueError("invalid_or_oversized_line")
            frame = json.loads(line, object_pairs_hook=unique_object)
            finite_tree(frame)
            if (frame["schema"] != SCHEMA or frame["peer_id"] != self.peer_id or
                    frame["stream_token"] != self.generation):
                raise ValueError("frame_schema_or_peer_mismatch")
            seq = frame["sequence"]
            if type(seq) is not int or not 1 <= seq <= MAX_SEQUENCE or seq != self._sequence + 1:
                raise ValueError("frame_sequence_mismatch")
            before = (ns_text(frame["snapshot_mono_ns"]), ns_text(frame["snapshot_wall_ns"], wall=True))
            after = (ns_text(frame["emitted_mono_ns"]), ns_text(frame["emitted_wall_ns"], wall=True))
            if (not continuous(before, after) or
                    (self._sender_previous is not None and not continuous(self._sender_previous, before)) or
                    (self._sender_anchor is not None and not continuous(self._sender_anchor, after))):
                raise ValueError("sender_clock_discontinuity")
            payload = frame["payload"]
            if self.binding is not None:
                observed_binding=VehicleBinding(**payload['binding'])
                if observed_binding != self.binding or payload.get('source_mode') != self.source_mode:
                    raise ValueError('stream_binding_or_source_mode_mismatch')
            session = text(payload["session_id"])
            if (payload["mode"] != "readonly_local_trial" or payload["vehicle_id"] != self.vehicle_id or
                    payload["transport_connected"] is not None or
                    payload["identity_verification"] != "caller_review_claim_only"):
                raise ValueError("trial_identity_or_mode_mismatch")
            if self.session_id is None:
                if session in self._seen_sessions:
                    raise ValueError("collector_session_reused")
            elif session != self.session_id:
                raise ValueError("collector_session_changed")
            if payload["event"] not in ("state", "collector_stopped"):
                raise ValueError("event_not_supported")
            records = {}
            if payload["event"] == "state":
                for kind in CHANNELS:
                    record = payload[kind]
                    if (record["vehicle_id"] != self.vehicle_id or record["session_id"] != session or
                            record["collector_session_id"] != session or record["schema_version"] != "0.1" or
                            record["mode"] != "offline_contract" or record["transport_connected"] is not None or
                            record["status"] not in ("ok", "stale", "unavailable", "error", "unsupported")):
                        raise ValueError("nested_record_mismatch")
                    diagnostic = record.get("publisher_diagnostic")
                    if diagnostic is not None and not valid_publisher_diagnostic(diagnostic):
                        raise ValueError("invalid_publisher_diagnostic")
                    if record["status"] == "ok":
                        if (not isinstance(record["data"], dict) or number(record["age_ms"]) < 0 or
                                record.get("freshness_basis") != "native_observation_sequence"):
                            raise ValueError("invalid_observation_metadata")
                        if kind != "voltage":
                            ns_text(record["source_time_ns"], wall=True)
                    records[kind] = deepcopy(record)
            self.session_id, self._sequence = session, seq
            self._seen_sessions.add(session)
            self._sender_anchor = self._sender_anchor or before
            self._sender_previous = after
            self._last_received, self._reason = now[0], "receiving"
            self._records = records
            self._received = now
            self._snapshot_wall, self._emitted_wall = before[1], after[1]
            self._source_clock_reviewed = payload.get("clock", {}).get("validity") is True
            if payload["event"] == "collector_stopped":
                self.close(generation, "collector_stopped")
            return True
        except (ValueError, TypeError, KeyError, AttributeError, RecursionError, OverflowError):
            self.close(generation, "invalid_stream_frame")
            return False

    def view(self):
        """Poll on the owner's local timer, including when NO frames arrive."""
        now = None
        if self._opened:
            try:
                now = self._tick()
            except (ValueError, TypeError, OverflowError):
                self.close(self.generation, "receiver_clock_invalid")
        result = dict(mode="readonly_stream_trial", vehicle_id=self.vehicle_id,
                      session_id=self.session_id, stream_open=self._opened,
                      connection_basis="external_stream_owner", reason=self._reason, channels={})
        gate_reason = self._reason if not self._opened else None
        if self._opened and self._records:
            if not self._source_clock_reviewed:
                gate_reason = "sender_clock_review_required"
            elif self._bounds is None:
                gate_reason = "cross_host_clock_bounds_required"
            elif not self._bounds.valid_from_mono_ns <= now[0] < self._bounds.valid_until_mono_ns:
                gate_reason = "clock_review_expired"
            elif self._received[1] - self._emitted_wall - self._bounds.offset_min_ns < 0:
                self.close(self.generation, "frame_clock_inconsistent")
                return self.view()
            elif (self._received[0] - max(0, self._received[1] - self._snapshot_wall -
                                        self._bounds.offset_min_ns) < self._bounds.valid_from_mono_ns):
                # Reviewing clocks now cannot certify a snapshot built BEFORE
                # that review interval. Include offset uncertainty at its edge.
                gate_reason = "snapshot_outside_clock_review"
        for kind in CHANNELS:
            record = self._records.get(kind)
            entry = dict(status="unavailable", reason=gate_reason or "awaiting_frame",
                         data=None, age_upper_ms=None)
            if record is not None and gate_reason is None:
                entry.update(status=record["status"], reason=record.get("reason"))
                if record["status"] == "ok":
                    age_ns = number(record["age_ms"]) * 10**6
                    if kind != "voltage":
                        age_ns = max(age_ns, self._snapshot_wall - ns_text(record["source_time_ns"], wall=True))
                    age_ns += max(0, self._received[1] - self._snapshot_wall - self._bounds.offset_min_ns)
                    age_ns += now[0] - self._received[0]
                    entry["age_upper_ms"] = age_ns / 10**6
                    if age_ns >= self.sample_ttl_ns:
                        entry.update(status="stale", reason="sample_timeout_on_host")
                    elif kind != "voltage" and record.get("source_clock_valid") is not True:
                        entry.update(status="unavailable", reason="source_clock_unverified")
                    else:
                        entry.update(data=deepcopy(record["data"]))
            if record is not None and record.get("publisher_diagnostic") is not None:
                entry["publisher_diagnostic"] = deepcopy(record["publisher_diagnostic"])
            result["channels"][kind] = entry
        return result
