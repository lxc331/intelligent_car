#!/usr/bin/env python3
"""WHEELTEC Sandtable Traffic-Light UDP 8765 Passive Receiver, Parser & Safety Gate.

Strictly passive listener & offline replay auditor for lab preparation (Task C):
- Never transmits any packet or modifies lab network / controller state;
- Captures raw UTF-8 JSON datagrams (`type == "traffic_signal"`) on UDP 8765;
- Preserves raw `h`, `v`, `mask_hex`, `phase`, `countdown`, `seq` without guessing
  whether historical `red <-> green` inversion applies;
- Tracks sequence continuity (`in_order`, `gap`, `reordered`, `duplicate`), arrival jitter,
  and freshness TTL (`stale` after `timeout_s`, default 3.0 s);
- Provides `SignalReleaseGate` which defaults to FAIL-CLOSED (`mapping_verified=False` ->
  always hold before stop line) until onsite physical lamp colors are verified.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import threading
import time
from typing import Any, Callable

DEFAULT_UDP_PORT = 8765
DEFAULT_STALE_TIMEOUT_S = 3.0
DEFAULT_GREEN_MARGIN_S = 3.0

COLOR_ALIASES: dict[str, str] = {
    "red": "red",
    "r": "red",
    "红": "red",
    "红灯": "red",
    "yellow": "yellow",
    "amber": "yellow",
    "y": "yellow",
    "黄": "yellow",
    "黄灯": "yellow",
    "green": "green",
    "g": "green",
    "绿": "green",
    "绿灯": "green",
}


def normalize_lamp_color(value: Any) -> str:
    """Normalize broadcast color token to 'red' | 'yellow' | 'green' | '' (unknown)."""
    if value is None:
        return ""
    return COLOR_ALIASES.get(str(value).strip().lower(), "")


def parse_countdown_ceil(value: Any) -> int | None:
    """Parse optional countdown seconds into conservative integer ceiling; never guess on bad values."""
    if value is None or isinstance(value, bool):
        return None
    try:
        num = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(num) or num < 0.0:
        return None
    return int(math.ceil(num))


def swap_red_green(color: str) -> str:
    """Historical reference app hypothesis (`red <-> green`, `yellow` unchanged)."""
    if color == "red":
        return "green"
    if color == "green":
        return "red"
    if color == "yellow":
        return "yellow"
    return ""


def heading_to_sandtable_axis(yaw_rad: float, q13_axis: str = "v") -> str:
    """Map world heading (rad, CCW from +X) to sandtable broadcast axis ('h' or 'v').

    Sandtable corridors sit along ~+46 deg / -134 deg (Q1/Q3, e.g. edge 278 -> 296)
    and ~+136 deg / -44 deg (Q2/Q4). `q13_axis` is configurable via verified mapping profile.
    """
    other = "h" if q13_axis == "v" else "v"
    if not math.isfinite(yaw_rad):
        return q13_axis
    ang = math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))
    half_pi = math.pi * 0.5
    if abs(ang) < 1e-9 or abs(abs(ang) - math.pi) < 1e-9:
        return q13_axis
    if abs(abs(ang) - half_pi) < 1e-9:
        return other
    if ang >= 0.0:
        return q13_axis if ang < half_pi else other
    return other if ang >= -half_pi else q13_axis


@dataclass(frozen=True)
class SignalMappingProfile:
    """Externalizable onsite verification contract mapping raw UDP fields to physical lamps."""

    verified: bool = False
    color_mode: str = "unverified"  # "direct_raw" | "swap_red_green" | "unverified"
    q13_corridor_axis: str = "v"    # Axis governing Q1/Q3 corridors such as 278 -> 296 (+46 deg)
    stale_timeout_s: float = DEFAULT_STALE_TIMEOUT_S
    min_green_margin_s: float = DEFAULT_GREEN_MARGIN_S
    verified_by: str = ""
    verified_at_utc: str = ""

    def resolve_color(self, raw_color: str) -> str:
        norm = normalize_lamp_color(raw_color)
        if not self.verified or self.color_mode not in ("direct_raw", "swap_red_green"):
            return ""
        if self.color_mode == "swap_red_green":
            return swap_red_green(norm)
        return norm


def parse_datagram(raw_bytes: bytes) -> tuple[dict[str, Any] | None, str]:
    """Decode and validate a single UDP 8765 datagram without mutating raw fields."""
    try:
        text = raw_bytes.decode("utf-8")
    except UnicodeDecodeError:
        return None, "invalid_utf8"
    try:
        payload = json.loads(text)
    except ValueError:
        return None, "invalid_json"
    if not isinstance(payload, dict):
        return None, "not_json_object"
    if payload.get("type") != "traffic_signal":
        return None, "unexpected_type"

    raw_h = payload.get("h")
    raw_v = payload.get("v")
    norm_h = normalize_lamp_color(raw_h)
    norm_v = normalize_lamp_color(raw_v)
    raw_seq = payload.get("seq")
    seq_int: int | None = raw_seq if (isinstance(raw_seq, int) and not isinstance(raw_seq, bool)) else None

    parsed = {
        "type": "traffic_signal",
        "seq": seq_int,
        "raw_seq": raw_seq,
        "raw_h": raw_h,
        "raw_v": raw_v,
        "norm_h": norm_h,
        "norm_v": norm_v,
        "swapped_h": swap_red_green(norm_h),
        "swapped_v": swap_red_green(norm_v),
        "mask_hex": str(payload["mask_hex"]) if payload.get("mask_hex") is not None else None,
        "phase": str(payload["phase"]) if payload.get("phase") is not None else None,
        "countdown_raw": payload.get("countdown"),
        "countdown_s": parse_countdown_ceil(payload.get("countdown")),
        "has_unknown_color": (norm_h == "" or norm_v == ""),
        "raw_payload": payload,
    }
    return parsed, "ok"


class SignalProbeAuditor:
    """Stateful passive packet auditor tracking freshness, sequence gaps, and observed phase combos."""

    def __init__(
        self,
        stale_timeout_s: float = DEFAULT_STALE_TIMEOUT_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.stale_timeout_s = float(stale_timeout_s)
        self.clock = clock
        self._lock = threading.Lock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self._latest: dict[str, Any] | None = None
            self._latest_rx_mono: float | None = None
            self._latest_peer: tuple[str, int] | None = None
            self._last_seq: int | None = None
            self._valid_packets = 0
            self._bad_packets = 0
            self._bad_reasons: dict[str, int] = {}
            self._seq_stats: dict[str, int] = {
                "first": 0,
                "in_order": 0,
                "gap": 0,
                "duplicate": 0,
                "reordered": 0,
                "missing_seq": 0,
            }
            self._intervals_ms: list[float] = []
            self._observed_patterns: dict[str, dict[str, Any]] = {}

    def ingest_datagram(
        self,
        raw_bytes: bytes,
        peer: tuple[str, int] = ("0.0.0.0", 0),
        rx_mono: float | None = None,
        wall_utc: str | None = None,
    ) -> dict[str, Any]:
        now_mono = self.clock() if rx_mono is None else float(rx_mono)
        ts_utc = wall_utc or datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        parsed, reason = parse_datagram(raw_bytes)

        with self._lock:
            if parsed is None:
                self._bad_packets += 1
                self._bad_reasons[reason] = self._bad_reasons.get(reason, 0) + 1
                return {
                    "event": "bad_datagram",
                    "wall_utc": ts_utc,
                    "rx_mono_s": round(now_mono, 6),
                    "sender_ip": peer[0],
                    "sender_port": peer[1],
                    "reason": reason,
                    "raw_len": len(raw_bytes),
                }

            if self._latest_rx_mono is not None:
                dt_ms = max(0.0, (now_mono - self._latest_rx_mono) * 1000.0)
                self._intervals_ms.append(dt_ms)
                if len(self._intervals_ms) > 2000:
                    self._intervals_ms = self._intervals_ms[-2000:]

            seq = parsed["seq"]
            if seq is None:
                seq_status = "missing_seq"
            elif self._last_seq is None:
                seq_status = "first"
                self._last_seq = seq
            elif seq == self._last_seq + 1:
                seq_status = "in_order"
                self._last_seq = seq
            elif seq > self._last_seq + 1:
                seq_status = "gap"
                self._last_seq = seq
            elif seq == self._last_seq:
                seq_status = "duplicate"
            else:
                seq_status = "reordered"

            self._seq_stats[seq_status] = self._seq_stats.get(seq_status, 0) + 1
            self._valid_packets += 1
            self._latest = parsed
            self._latest_rx_mono = now_mono
            self._latest_peer = (peer[0], int(peer[1]))

            pat_key = f"mask={parsed['mask_hex']}|h={parsed['raw_h']}|v={parsed['raw_v']}|phase={parsed['phase']}"
            entry = self._observed_patterns.get(pat_key)
            if entry is None:
                self._observed_patterns[pat_key] = {
                    "mask_hex": parsed["mask_hex"],
                    "raw_h": parsed["raw_h"],
                    "raw_v": parsed["raw_v"],
                    "norm_h": parsed["norm_h"],
                    "norm_v": parsed["norm_v"],
                    "historical_swapped_h": parsed["swapped_h"],
                    "historical_swapped_v": parsed["swapped_v"],
                    "phase": parsed["phase"],
                    "count": 1,
                    "sample_countdown": parsed["countdown_raw"],
                    "physical_296_corridor_lamp_fill_onsite": "TODO(填实物灯色: 红/黄/绿)",
                    "physical_cross_corridor_lamp_fill_onsite": "TODO(填垂直向实物灯色: 红/黄/绿)",
                }
            else:
                entry["count"] += 1

            return {
                "event": "traffic_signal_rx",
                "wall_utc": ts_utc,
                "rx_mono_s": round(now_mono, 6),
                "sender_ip": peer[0],
                "sender_port": int(peer[1]),
                "seq": seq,
                "seq_status": seq_status,
                "mask_hex": parsed["mask_hex"],
                "raw_h": parsed["raw_h"],
                "raw_v": parsed["raw_v"],
                "norm_h": parsed["norm_h"],
                "norm_v": parsed["norm_v"],
                "historical_swapped_h": parsed["swapped_h"],
                "historical_swapped_v": parsed["swapped_v"],
                "phase": parsed["phase"],
                "countdown_raw": parsed["countdown_raw"],
                "countdown_s": parsed["countdown_s"],
                "has_unknown_color": parsed["has_unknown_color"],
            }

    def snapshot(self, now_mono: float | None = None) -> dict[str, Any]:
        now = self.clock() if now_mono is None else float(now_mono)
        with self._lock:
            if self._latest is None or self._latest_rx_mono is None:
                age_s = None
                stale = True
            else:
                age_s = max(0.0, now - self._latest_rx_mono)
                stale = age_s > self.stale_timeout_s
            return {
                "has_sample": self._latest is not None,
                "stale": stale,
                "age_s": round(age_s, 4) if age_s is not None else None,
                "sender": f"{self._latest_peer[0]}:{self._latest_peer[1]}" if self._latest_peer else None,
                "latest": dict(self._latest) if self._latest else None,
                "valid_packets": self._valid_packets,
                "bad_packets": self._bad_packets,
                "bad_reasons": dict(self._bad_reasons),
                "seq_stats": dict(self._seq_stats),
            }

    def evaluate_stop_line_gate(
        self,
        approach_yaw_rad: float,
        profile: SignalMappingProfile,
        now_mono: float | None = None,
    ) -> dict[str, Any]:
        """Fail-closed stop-line release check for checkpoints (e.g. 278 -> 296, yaw=+46 deg)."""
        snap = self.snapshot(now_mono=now_mono)
        axis = heading_to_sandtable_axis(approach_yaw_rad, q13_axis=profile.q13_corridor_axis)
        if not profile.verified:
            return {
                "allow_proceed": False,
                "action": "HOLD_BEFORE_STOP_LINE",
                "reason": "mapping_unverified",
                "axis": axis,
                "resolved_color": "unknown",
            }
        if not snap["has_sample"]:
            return {
                "allow_proceed": False,
                "action": "HOLD_BEFORE_STOP_LINE",
                "reason": "no_broadcast_received",
                "axis": axis,
                "resolved_color": "unknown",
            }
        if snap["age_s"] is None or snap["age_s"] > profile.stale_timeout_s:
            return {
                "allow_proceed": False,
                "action": "HOLD_BEFORE_STOP_LINE",
                "reason": "broadcast_stale",
                "axis": axis,
                "resolved_color": "unknown",
            }

        latest = snap["latest"]
        assert latest is not None
        raw_axis_val = latest["raw_h"] if axis == "h" else latest["raw_v"]
        color = profile.resolve_color(raw_axis_val)
        countdown = latest["countdown_s"]

        if color != "green":
            return {
                "allow_proceed": False,
                "action": "HOLD_BEFORE_STOP_LINE",
                "reason": f"lamp_{color or 'unknown'}",
                "axis": axis,
                "resolved_color": color or "unknown",
                "countdown_s": countdown,
            }
        if countdown is not None and countdown < profile.min_green_margin_s:
            return {
                "allow_proceed": False,
                "action": "HOLD_BEFORE_STOP_LINE",
                "reason": "green_margin_insufficient",
                "axis": axis,
                "resolved_color": "green",
                "countdown_s": countdown,
            }
        return {
            "allow_proceed": True,
            "action": "PROCEED",
            "reason": "verified_green_ok",
            "axis": axis,
            "resolved_color": "green",
            "countdown_s": countdown,
        }

    def build_audit_summary(self) -> dict[str, Any]:
        with self._lock:
            ivs = list(self._intervals_ms)
            mean_ms = round(sum(ivs) / len(ivs), 2) if ivs else None
            max_ms = round(max(ivs), 2) if ivs else None
            return {
                "valid_packets": self._valid_packets,
                "bad_packets": self._bad_packets,
                "bad_reasons": dict(self._bad_reasons),
                "seq_stats": dict(self._seq_stats),
                "interval_mean_ms": mean_ms,
                "interval_max_ms": max_ms,
                "sender": f"{self._latest_peer[0]}:{self._latest_peer[1]}" if self._latest_peer else None,
                "observed_phase_patterns": list(self._observed_patterns.values()),
                "checkpoint_296_note": (
                    "环线样例 4 进入 296 检查点边为 278→296 (朝向约 +46.0°, 第一象限)。"
                    "现场须肉眼核对 296 路口实物红/黄/绿灯色与 observed_phase_patterns 中 raw_h / raw_v 的真实对应，"
                    "确认是否需要启用 swap_red_green 及 q13_corridor_axis='v' 或 'h'。"
                ),
            }


def capture_udp_passive(
    bind_addr: str = "0.0.0.0",
    port: int = DEFAULT_UDP_PORT,
    duration_s: float = 15.0,
    stale_timeout_s: float = DEFAULT_STALE_TIMEOUT_S,
    out_jsonl: Path | None = None,
    ready_event: threading.Event | None = None,
    bound_port_holder: list[int] | None = None,
) -> dict[str, Any]:
    """Passively capture UDP traffic-light broadcasts for a bounded duration."""
    auditor = SignalProbeAuditor(stale_timeout_s=stale_timeout_s)
    records: list[dict[str, Any]] = []

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.settimeout(0.25)
        sock.bind((bind_addr, int(port)))
        actual_port = int(sock.getsockname()[1])
        if bound_port_holder is not None:
            bound_port_holder.append(actual_port)
        if ready_event is not None:
            ready_event.set()

        deadline = time.monotonic() + max(0.1, float(duration_s))
        while time.monotonic() < deadline:
            try:
                data, peer = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except ConnectionResetError:
                # Survive Windows Winsock UDP ICMP unreachable resets cleanly
                continue
            rec = auditor.ingest_datagram(data, peer=(peer[0], int(peer[1])))
            records.append(rec)
    finally:
        sock.close()

    if out_jsonl is not None:
        out_jsonl.parent.mkdir(parents=True, exist_ok=True)
        with out_jsonl.open("w", encoding="utf-8") as fh:
            for rec in records:
                fh.write(json.dumps(rec, ensure_ascii=False) + "\n")

    summary = auditor.build_audit_summary()
    summary["listen_bind"] = bind_addr
    summary["listen_port"] = bound_port_holder[0] if bound_port_holder else int(port)
    summary["duration_s"] = float(duration_s)
    return summary


def replay_jsonl_file(jsonl_path: Path, stale_timeout_s: float = DEFAULT_STALE_TIMEOUT_S) -> dict[str, Any]:
    """Offline audit of previously captured JSONL records or raw traffic_signal lines."""
    auditor = SignalProbeAuditor(stale_timeout_s=stale_timeout_s)
    for raw_line in jsonl_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except ValueError:
            auditor.ingest_datagram(line.encode("utf-8"))
            continue
        if isinstance(obj, dict) and obj.get("event") == "traffic_signal_rx":
            synth = {
                "type": "traffic_signal",
                "seq": obj.get("seq"),
                "h": obj.get("raw_h"),
                "v": obj.get("raw_v"),
                "mask_hex": obj.get("mask_hex"),
                "phase": obj.get("phase"),
                "countdown": obj.get("countdown_raw"),
            }
            auditor.ingest_datagram(
                json.dumps(synth, ensure_ascii=False).encode("utf-8"),
                peer=(str(obj.get("sender_ip", "0.0.0.0")), int(obj.get("sender_port", 0))),
                rx_mono=float(obj.get("rx_mono_s", time.monotonic())),
                wall_utc=str(obj.get("wall_utc", "")),
            )
        else:
            auditor.ingest_datagram(line.encode("utf-8"))
    return auditor.build_audit_summary()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="0.0.0.0", help="Passive bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=DEFAULT_UDP_PORT, help="UDP broadcast port (default: 8765)")
    parser.add_argument("--duration", type=float, default=30.0, help="Bounded passive capture seconds (default: 30)")
    parser.add_argument("--timeout", type=float, default=DEFAULT_STALE_TIMEOUT_S, help="Freshness TTL seconds")
    parser.add_argument("--out-jsonl", type=Path, default=None, help="Optional path to save raw packet JSONL")
    parser.add_argument("--summary-json", type=Path, default=None, help="Optional path to save audit summary JSON")
    parser.add_argument("--replay-jsonl", type=Path, default=None, help="Offline replay of a captured JSONL file")
    args = parser.parse_args(argv)

    if args.replay_jsonl is not None:
        summary = replay_jsonl_file(args.replay_jsonl, stale_timeout_s=args.timeout)
    else:
        summary = capture_udp_passive(
            bind_addr=args.bind,
            port=args.port,
            duration_s=args.duration,
            stale_timeout_s=args.timeout,
            out_jsonl=args.out_jsonl,
        )

    out_txt = json.dumps(summary, indent=2, ensure_ascii=False)
    if args.summary_json is not None:
        args.summary_json.parent.mkdir(parents=True, exist_ok=True)
        args.summary_json.write_text(out_txt + "\n", encoding="utf-8")
    print(out_txt)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
