"""Archive-only gate for the existing bounded pipe receiver. Never a live source.

Accept saved collector JSONL verbatim (legacy events or v1 envelopes). Original
session/Header/age are retained as historical metadata, never stamped as fresh.
"""
from copy import deepcopy
import json
import time
import uuid

from live_panel import empty_view
from readonly_state import number, text, vector
from readonly_stream import CHANNELS, MAX_LINE_BYTES, SCHEMA, unique_object, finite_tree


class RecordedGate:
    def __init__(self, vehicle_id, *, clock=time.monotonic, silence_ttl_s=5.):
        self.vehicle_id, self.peer_id = text(vehicle_id), "local-archive"
        self.clock, self.silence_ttl_s = clock, number(silence_ttl_s)
        if self.silence_ttl_s <= 0:
            raise ValueError("invalid archive silence TTL")
        self.generation = None
        self._view = empty_view(vehicle_id, "archive_not_open")
        self._last_now = self._last_seen = None
        self._original_session = None
        self._wire_sequence = 0
        self._wire_format = None

    def _now(self):
        now = number(self.clock())
        if now < 0 or (self._last_now is not None and now < self._last_now):
            raise ValueError("archive_receiver_clock_invalid")
        self._last_now = now
        return now

    def open(self, *, peer_id, binding_reviewed=False, clock_bounds=None):
        if peer_id != self.peer_id or binding_reviewed is not True or clock_bounds is not None:
            raise ValueError("archive admission differs from live clock review")
        now = self._now()
        self.generation = uuid.uuid4().hex
        self._view = empty_view(self.vehicle_id, "archive_waiting")
        self._view.update(stream_open=True, session_id="replay-" + self.generation,
                          historical=True, vehicle_connected=False, recorded_session_id=None)
        self._original_session, self._wire_sequence, self._wire_format = None, 0, None
        self._last_seen = now
        return self.generation

    def close(self, generation, reason="archive_closed"):
        if generation is None or generation != self.generation:
            return False
        session = self._view["session_id"]
        self._view = empty_view(self.vehicle_id, reason)
        self._view.update(session_id=session, historical=True, vehicle_connected=False,
                          recorded_session_id=self._original_session)
        return True

    @staticmethod
    def _channel(kind, record):
        status = record["status"]
        if status not in ("ok", "stale", "unavailable", "error", "unsupported"):
            raise ValueError("invalid recorded status")
        result = dict(status=status, data=None, reason=record.get("reason"), age_upper_ms=None,
                      recorded_age_ms=record.get("age_ms"), freshness_basis="historical_capture_only")
        if result["recorded_age_ms"] is not None and number(result["recorded_age_ms"]) < 0:
            raise ValueError("negative recorded age")
        if status != "ok":
            return result
        number(record["age_ms"])
        data = deepcopy(record["data"])
        if not isinstance(data, dict):
            raise ValueError("invalid recorded data")
        if kind == "voltage":
            if number(data["voltage_v"]) <= 0 or data.get("source_topic") != "/PowerVoltage":
                raise ValueError("invalid recorded voltage")
        else:
            expected_topic = "/odom" if kind == "raw" else "/odom_combined"
            if data["source_topic"] != expected_topic or record.get("source_clock_valid") is not True:
                return dict(result, status="unavailable", reason="recorded_source_unverified")
            text(data["pose"]["frame_id"])
            text(data["twist"]["frame_id"])
            vector(data["pose"]["position_m"], 3)
            vector(data["pose"]["orientation_xyzw"], 4)
            vector(data["twist"]["linear_m_s"], 3)
            vector(data["twist"]["angular_rad_s"], 3)
            # No conversion to another frame or reinterpretation of Header.
            stamp = record.get("source_time_ns")
            if stamp is not None and not (type(stamp) is int and stamp >= 0 or
                                           isinstance(stamp, str) and stamp.isascii() and stamp.isdecimal()):
                raise ValueError("invalid recorded Header")
            result["recorded_source_time_ns"] = None if stamp is None else str(stamp)
        result["data"] = data
        return result

    def accept_line(self, line, *, generation):
        if generation != self.generation or not self._view["stream_open"]:
            return False
        try:
            now = self._now()
            if now - self._last_seen >= self.silence_ttl_s:
                raise ValueError("archive_silence_timeout")
            if not isinstance(line, str) or len(line.encode()) > MAX_LINE_BYTES:
                raise ValueError("archive line too large")
            event = json.loads(line, object_pairs_hook=unique_object)
            finite_tree(event)
            framed = event.get("schema") == SCHEMA
            if self._wire_format is not None and self._wire_format != framed:
                raise ValueError("mixed archive formats")
            self._wire_format = framed
            if framed:
                seq = event["sequence"]
                if type(seq) is not int or seq != self._wire_sequence + 1:
                    raise ValueError("recorded sequence mismatch")
                self._wire_sequence = seq
                event = event["payload"]
            session = text(event["session_id"])
            if event["mode"] != "readonly_local_trial" or event["vehicle_id"] != self.vehicle_id:
                raise ValueError("recorded vehicle mismatch")
            if self._original_session is not None and session != self._original_session:
                raise ValueError("mixed archive sessions")
            self._original_session = session
            self._last_seen = now
            if event["event"] == "collector_stopped":
                self.close(generation, "collector_stopped")
                return True
            if event["event"] != "state":
                raise ValueError("unknown recorded event")
            records = {}
            for kind in CHANNELS:
                record = event[kind]
                if (record["vehicle_id"] != self.vehicle_id or record["session_id"] != session or
                        record.get("collector_session_id") != session or record.get("mode") != "offline_contract" or
                        record.get("schema_version") != "0.1"):
                    raise ValueError("recorded nested identity mismatch")
                records[kind] = self._channel(kind, record)
            self._view.update(channels=records, reason="archive_replaying", recorded_session_id=session)
            return True
        except (ValueError, KeyError, TypeError, AttributeError, RecursionError, OverflowError):
            self.close(generation, "invalid_archive_frame")
            return False

    def view(self):
        if self._view["stream_open"]:
            try:
                if self._now() - self._last_seen >= self.silence_ttl_s:
                    self.close(self.generation, "archive_silence_timeout")
            except Exception:
                self.close(self.generation, "archive_receiver_clock_invalid")
        return deepcopy(self._view)
