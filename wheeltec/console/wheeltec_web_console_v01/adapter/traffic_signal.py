"""Read-only Sandtable Traffic-Light UDP 8765 / Offline Simulation Service.

Directly reuses `interfaces/wheeltec_traffic_signal_probe_20261213/signal_probe.py`:
- Strictly passive (`recvfrom` only in `udp_passive` mode; zero `sendto`, zero ROS/chassis control);
- Starts offline/idle by default with fail-closed `HOLD_BEFORE_STOP_LINE` (`默认禁行`);
- Supports offline simulation (`sim_cycle`, `sim_stale`, `sim_unknown`) and passive UDP 8765
  listening (`udp_passive`) while enforcing fail-closed prohibit on timeout, unknown lamp state,
  or unverified physical lamp mapping.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import socket
import sys
import threading
import time
from typing import Any, Callable

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parents[2]
SIGNAL_PROBE_DIR = PROJECT_ROOT / "interfaces/wheeltec_traffic_signal_probe_20261213"

if str(SIGNAL_PROBE_DIR) not in sys.path:
    sys.path.insert(0, str(SIGNAL_PROBE_DIR))

from signal_probe import (  # noqa: E402
    DEFAULT_STALE_TIMEOUT_S,
    DEFAULT_UDP_PORT,
    SignalMappingProfile,
    SignalProbeAuditor,
)

CHECKPOINT_296_APPROACH_YAW_RAD = math.radians(46.0)

_SIM_PHASES: tuple[tuple[str, str, str, str, int], ...] = (
    # (h, v, phase, mask_hex, duration_s)
    ("red", "green", "NS_GREEN_EW_RED", "0x21", 5),
    ("red", "yellow", "NS_YELLOW_EW_RED", "0x11", 2),
    ("green", "red", "EW_GREEN_NS_RED", "0x0C", 5),
    ("yellow", "red", "EW_YELLOW_NS_RED", "0x0A", 2),
)

_COLOR_ZH = {
    "red": "红灯",
    "yellow": "黄灯",
    "green": "绿灯",
    "": "不明",
}

_PROHIBIT_REASON_ZH = {
    "no_broadcast_received": "未收到广播报文 · 默认禁行",
    "broadcast_stale": "广播已超时 (>3.0s) · 默认禁行",
    "unknown_lamp_color": "报文灯色不明/缺失 · 默认禁行",
    "mapping_unverified": "现场实物灯色与方向未核实 · 默认禁行",
    "lamp_red": "红灯 · 停止线前禁行",
    "lamp_yellow": "黄灯 · 停止线前禁行",
    "lamp_unknown": "灯态不明 · 默认禁行",
    "green_margin_insufficient": "绿灯剩余倒计时不足安全裕度 · 禁行",
    "verified_green_ok": "已核实绿灯且余量充足（本阶段运动仍由 HTTP 423 锁定）",
}


class TrafficSignalReadonlyService:
    """Thread-safe passive traffic-signal observer with fail-closed default prohibit."""

    def __init__(
        self,
        *,
        default_port: int = DEFAULT_UDP_PORT,
        stale_timeout_s: float = DEFAULT_STALE_TIMEOUT_S,
        clock: Callable[[], float] = time.monotonic,
        profile: SignalMappingProfile | None = None,
        on_update: Callable[[dict[str, Any]], None] | None = None,
        on_log: Callable[[str, str, str], None] | None = None,
    ) -> None:
        self._default_port = int(default_port)
        self._stale_timeout_s = max(0.5, float(stale_timeout_s))
        self._clock = clock
        self._profile = profile or SignalMappingProfile(
            verified=False,
            color_mode="unverified",
            q13_corridor_axis="v",
            stale_timeout_s=self._stale_timeout_s,
        )
        self._auditor = SignalProbeAuditor(stale_timeout_s=self._stale_timeout_s, clock=clock)
        self._on_update = on_update
        self._on_log = on_log

        self._lock = threading.RLock()
        self._mode: str = "offline"
        self._bind_host: str = "0.0.0.0"
        self._bound_port: int = self._default_port
        self._running: bool = False
        self._listen_error: str | None = None
        self._stop_worker = threading.Event()
        self._worker_thread: threading.Thread | None = None
        self._sock: socket.socket | None = None
        self._sim_seq: int = 0

    def _emit_log(self, level: str, message: str) -> None:
        if self._on_log is not None:
            self._on_log(level, "traffic_signal", message)

    def _notify(self) -> None:
        if self._on_update is not None:
            self._on_update(self.snapshot())

    def _stop_current_worker(self) -> None:
        with self._lock:
            self._stop_worker.set()
            sock, self._sock = self._sock, None
            worker, self._worker_thread = self._worker_thread, None
            self._running = False
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if worker is not None and worker.is_alive() and worker is not threading.current_thread():
            worker.join(timeout=0.45)

    def configure(self, action: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        """Switch traffic-signal read-only source ('offline', 'sim_cycle', 'sim_stale', 'sim_unknown', 'udp_passive')."""
        opts = params or {}
        act = str(action or "offline").strip().lower()
        if act in ("offline", "stop", "reset"):
            self._stop_current_worker()
            with self._lock:
                self._mode = "offline"
                self._listen_error = None
                self._auditor.reset()
            self._emit_log("info", "沙盘红绿灯面板已切换为离线静默，恢复默认禁行 (HOLD_BEFORE_STOP_LINE)")
            snap = self.snapshot()
            self._notify()
            return snap

        if act == "sim_cycle":
            self._stop_current_worker()
            with self._lock:
                self._auditor.reset()
                self._mode = "sim_cycle"
                self._listen_error = None
                self._running = True
                self._stop_worker = threading.Event()
                stop_ev = self._stop_worker
            # Seed first simulated frame immediately so UI updates synchronously
            self._emit_sim_step(0, 0)
            worker = threading.Thread(
                target=self._sim_loop,
                args=(stop_ev,),
                name="wheeltec-signal-sim",
                daemon=True,
            )
            with self._lock:
                self._worker_thread = worker
            worker.start()
            self._emit_log("info", "启动沙盘红绿灯离线模拟循环（非现场实灯 · 未核实映射保持默认禁行）")
            snap = self.snapshot()
            self._notify()
            return snap

        if act == "sim_stale":
            self._stop_current_worker()
            now = self._clock()
            with self._lock:
                self._auditor.reset()
                self._mode = "sim_stale"
                self._listen_error = None
                self._running = False
                self._sim_seq += 1
                seq = self._sim_seq
            payload = {
                "type": "traffic_signal",
                "seq": seq,
                "h": "green",
                "v": "red",
                "phase": "EW_GREEN_NS_RED",
                "mask_hex": "0x0C",
                "countdown": 4,
            }
            # Ingest with a timestamp already older than stale_timeout_s to prove stale fail-closed prohibit
            self._auditor.ingest_datagram(
                json.dumps(payload).encode("utf-8"),
                peer=("127.0.0.1", 0),
                rx_mono=max(0.0, now - self._stale_timeout_s - 1.2),
            )
            self._emit_log("warn", "注入红绿灯广播超时场景 (>3.0s 无新包) -> 自动判定过期并锁定默认禁行")
            snap = self.snapshot()
            self._notify()
            return snap

        if act == "sim_unknown":
            self._stop_current_worker()
            with self._lock:
                self._auditor.reset()
                self._mode = "sim_unknown"
                self._listen_error = None
                self._running = False
                self._sim_seq += 1
                seq = self._sim_seq
            payload = {
                "type": "traffic_signal",
                "seq": seq,
                "h": "unknown_token",
                "v": "",
                "phase": "UNKNOWN_FAULT",
                "mask_hex": "0x00",
                "countdown": None,
            }
            self._auditor.ingest_datagram(
                json.dumps(payload).encode("utf-8"),
                peer=("127.0.0.1", 0),
            )
            self._emit_log("warn", "注入红绿灯不明灯色报文 -> 自动锁定默认禁行 (HOLD_BEFORE_STOP_LINE)")
            snap = self.snapshot()
            self._notify()
            return snap

        if act == "udp_passive":
            bind_host = str(opts.get("bind_host") or "0.0.0.0").strip()
            raw_port = opts.get("port", self._default_port)
            try:
                port = int(raw_port)
            except (TypeError, ValueError) as exc:
                raise ValueError("UDP 端口号无效") from exc
            if not (0 <= port <= 65535):
                raise ValueError("UDP 端口号超出范围 (0..65535)")

            self._stop_current_worker()
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
                else:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                sock.settimeout(0.2)
                sock.bind((bind_host, port))
                actual_port = int(sock.getsockname()[1])
            except OSError as exc:
                try:
                    sock.close()
                except OSError:
                    pass
                with self._lock:
                    self._auditor.reset()
                    self._mode = "udp_passive"
                    self._bind_host = bind_host
                    self._bound_port = port or self._default_port
                    self._running = False
                    self._listen_error = f"UDP {bind_host}:{port} 监听失败 ({exc.strerror or exc})"
                self._emit_log("warn", f"沙盘红绿灯只读监听启动失败：{self._listen_error} -> 保持默认禁行")
                snap = self.snapshot()
                self._notify()
                return snap

            with self._lock:
                self._auditor.reset()
                self._mode = "udp_passive"
                self._bind_host = bind_host
                self._bound_port = actual_port
                self._listen_error = None
                self._running = True
                self._sock = sock
                self._stop_worker = threading.Event()
                stop_ev = self._stop_worker

            worker = threading.Thread(
                target=self._udp_loop,
                args=(sock, stop_ev),
                name="wheeltec-signal-udp",
                daemon=True,
            )
            with self._lock:
                self._worker_thread = worker
            worker.start()
            self._emit_log(
                "info",
                f"启动沙盘红绿灯 UDP {bind_host}:{actual_port} 被动只读监听（零发送 · 超时/未核实默认禁行）",
            )
            snap = self.snapshot()
            self._notify()
            return snap

        raise ValueError(f"Unsupported traffic signal action: {action}")

    def _emit_sim_step(self, phase_idx: int, elapsed_in_phase: int) -> None:
        h_col, v_col, phase_name, mask_hex, dur_s = _SIM_PHASES[phase_idx % len(_SIM_PHASES)]
        with self._lock:
            self._sim_seq += 1
            seq = self._sim_seq
        remaining = max(1, dur_s - elapsed_in_phase)
        payload = {
            "type": "traffic_signal",
            "seq": seq,
            "h": h_col,
            "v": v_col,
            "phase": phase_name,
            "mask_hex": mask_hex,
            "countdown": remaining,
        }
        self._auditor.ingest_datagram(
            json.dumps(payload).encode("utf-8"),
            peer=("127.0.0.1", 0),
        )

    def _sim_loop(self, stop_ev: threading.Event) -> None:
        phase_idx = 0
        elapsed = 1
        while not stop_ev.wait(0.95):
            with self._lock:
                if self._mode != "sim_cycle" or stop_ev.is_set():
                    return
            dur = _SIM_PHASES[phase_idx][4]
            if elapsed >= dur:
                phase_idx = (phase_idx + 1) % len(_SIM_PHASES)
                elapsed = 0
            self._emit_sim_step(phase_idx, elapsed)
            elapsed += 1
            self._notify()

    def _udp_loop(self, sock: socket.socket, stop_ev: threading.Event) -> None:
        last_stale_notified: bool | None = None
        while not stop_ev.is_set():
            try:
                data, peer = sock.recvfrom(4096)
            except socket.timeout:
                snap = self._auditor.snapshot()
                if snap["has_sample"] and snap["stale"] and last_stale_notified is not True:
                    last_stale_notified = True
                    self._notify()
                continue
            except ConnectionResetError:
                continue
            except OSError:
                break
            self._auditor.ingest_datagram(data, peer=(peer[0], int(peer[1])))
            last_stale_notified = False
            self._notify()

    def ingest_datagram_for_test(
        self,
        raw_bytes: bytes,
        *,
        peer: tuple[str, int] = ("127.0.0.1", 8765),
        rx_mono: float | None = None,
    ) -> dict[str, Any]:
        """Deterministic offline packet injection entry point for unit tests."""
        rec = self._auditor.ingest_datagram(raw_bytes, peer=peer, rx_mono=rx_mono)
        self._notify()
        return rec

    def snapshot(self, *, now_mono: float | None = None) -> dict[str, Any]:
        """Return read-only traffic-light state and fail-closed stop-line gate verdict."""
        with self._lock:
            mode = self._mode
            port = self._bound_port
            bind_host = self._bind_host
            running = self._running
            listen_error = self._listen_error
            profile = self._profile

        raw_snap = self._auditor.snapshot(now_mono=now_mono)
        raw_gate = self._auditor.evaluate_stop_line_gate(
            CHECKPOINT_296_APPROACH_YAW_RAD,
            profile,
            now_mono=now_mono,
        )

        latest = raw_snap["latest"] or {}
        has_sample = bool(raw_snap["has_sample"])
        stale = bool(raw_snap["stale"])
        age_s = raw_snap["age_s"]
        age_ms = round(age_s * 1000) if age_s is not None else None
        norm_h = latest.get("norm_h", "") if has_sample else ""
        norm_v = latest.get("norm_v", "") if has_sample else ""
        has_unknown = bool(latest.get("has_unknown_color")) if has_sample else True

        # Determine priority fail-closed reason so timeout / missing / unknown always shows clearly
        if not has_sample:
            prohibit_reason = "no_broadcast_received"
        elif stale:
            prohibit_reason = "broadcast_stale"
        elif has_unknown:
            prohibit_reason = "unknown_lamp_color"
        else:
            prohibit_reason = str(raw_gate.get("reason") or "mapping_unverified")

        allow_proceed = bool(
            has_sample and not stale and not has_unknown and raw_gate.get("allow_proceed") is True
        )
        gate_action = "PROCEED" if allow_proceed else "HOLD_BEFORE_STOP_LINE"

        mode_labels = {
            "offline": "离线未监听",
            "sim_cycle": "离线模拟循环 · 非现场实灯",
            "sim_stale": "离线模拟 · 广播超时 (>3.0s)",
            "sim_unknown": "离线模拟 · 灯色不明故障",
            "udp_passive": f"UDP {port} 被动只读监听" if running else f"UDP {port} 监听异常",
        }
        is_sim = mode.startswith("sim_")
        is_live_broadcast = mode == "udp_passive" and running and has_sample and not stale

        h_text = "—" if not has_sample else (
            f"{_COLOR_ZH.get(norm_h, '不明')}（已超时）" if stale else _COLOR_ZH.get(norm_h, "不明")
        )
        v_text = "—" if not has_sample else (
            f"{_COLOR_ZH.get(norm_v, '不明')}（已超时）" if stale else _COLOR_ZH.get(norm_v, "不明")
        )
        active_h = norm_h if (has_sample and not stale and norm_h) else "unknown"
        active_v = norm_v if (has_sample and not stale and norm_v) else "unknown"
        countdown_s = latest.get("countdown_s") if (has_sample and not stale) else None

        return {
            "readonly": True,
            "transmits_packets": False,
            "controls_chassis": False,
            "mode": mode,
            "mode_label": mode_labels.get(mode, mode),
            "is_simulated": is_sim,
            "is_live_broadcast": is_live_broadcast,
            "bind_host": bind_host,
            "port": port,
            "running": running,
            "error": listen_error,
            "stale_timeout_s": self._stale_timeout_s,
            "has_sample": has_sample,
            "stale": stale,
            "age_s": age_s,
            "age_ms": age_ms,
            "peer": raw_snap["sender"],
            "seq": latest.get("seq") if has_sample else None,
            "mask_hex": latest.get("mask_hex") if has_sample else None,
            "phase": latest.get("phase") if has_sample else None,
            "raw_h": latest.get("raw_h") if has_sample else None,
            "raw_v": latest.get("raw_v") if has_sample else None,
            "norm_h": norm_h,
            "norm_v": norm_v,
            "active_h": active_h,
            "active_v": active_v,
            "h_label": h_text,
            "v_label": v_text,
            "countdown_s": countdown_s,
            "countdown_raw": latest.get("countdown_raw") if has_sample else None,
            "valid_packets": raw_snap["valid_packets"],
            "bad_packets": raw_snap["bad_packets"],
            "bad_reasons": raw_snap["bad_reasons"],
            "seq_stats": raw_snap["seq_stats"],
            "mapping_verified": bool(profile.verified),
            "color_mode": profile.color_mode,
            "safety_gate": {
                "checkpoint_node": 296,
                "default_prohibit": not allow_proceed,
                "allow_proceed": allow_proceed,
                "action": gate_action,
                "verdict_label": "可通行" if allow_proceed else "默认禁行 (HOLD)",
                "reason": prohibit_reason,
                "reason_label": _PROHIBIT_REASON_ZH.get(prohibit_reason, prohibit_reason),
                "axis": raw_gate.get("axis", "v"),
                "resolved_color": raw_gate.get("resolved_color", "unknown"),
            },
            # Upstream `app_1_2/core/sandbox_service.py` `/api/sandbox/state` compatible sub-object
            "upstream_signal": {
                "port": port,
                "running": running,
                "error": listen_error,
                "peer": raw_snap["sender"],
                "packets": raw_snap["valid_packets"],
                "bad": raw_snap["bad_packets"],
                "stale": stale,
                "age": age_s,
                "seq": latest.get("seq") if has_sample else None,
                "h": norm_h or None,
                "v": norm_v or None,
                "phase": latest.get("phase") if has_sample else None,
                "mask_hex": latest.get("mask_hex") if has_sample else None,
                "countdown": countdown_s,
                "remaining": countdown_s,
            },
        }

    def shutdown(self) -> None:
        self._stop_current_worker()
