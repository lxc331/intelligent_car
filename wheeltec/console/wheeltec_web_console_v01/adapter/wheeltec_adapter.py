"""Concrete WHEELTEC Vehicle Adapter Layer implementing VehicleAdapter.

Strictly isolates per-vehicle state, provenance badges, SSH ProxyJump planning,
HostStreamGate read-only pipes and historical archive playback. Cruise control uses independent HTTP connections.
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import tempfile
import threading
import time
from typing import Any, Callable
import uuid

from .cruise_bridge import CruiseBridge
from .history_loader import (
    build_car1_sim_loop4_frames,
    load_car1_20261218_frames,
    load_car2_20261202_frames,
)
from .map_loader import PROJECT_ROOT, SandtableMapStore
from .trajectory_preview import trajectory
from route_controller import (CRUISE_DEFAULT, GAMEPAD_LIMIT, MANUAL_LIMIT, MANUAL_TRIALS,
                              finite, validate_cruise_profile, validate_gamepad_press, wrap_angle)
from .live_readonly import (
    APPROVED_CODE_DIR,
    CAR1,
    LiveCollector,
    LivePreflightError,
    prepare_car1_collector,
)
from .ssh_proxyjump import (
    ProxyJumpSSHProfile,
    audit_lab_ssh_config_offline,
    probe_vehicle_ssh_readonly,
)
from .stream_slot import CrossPlatformStreamSlot, classify_stream_diagnostic
from .traffic_signal import TrafficSignalReadonlyService


THRESHOLDS_3S_V: dict[str, float] = {
    "min_valid_v": 9.0,
    "critical_min_v": 10.5,
    "charge_stop_at_or_below_v": 10.5,
    "warn_min_v": 11.1,
    "nominal_v": 11.1,
    "full_v": 12.6,
    "max_normal_v": 12.65,
    "max_valid_v": 13.2,
}
VOLTAGE_HINT = "≤11.1 V 提醒 · ≤10.5 V 停车充电 · <10.5 V 急停"

WEB_CHANNEL_DIAGNOSTIC_FIELDS = (
    "collector_status", "collector_reason", "source_gate", "publisher_diagnostic",
    "graph_age_ms", "car_age_ms", "source_clock_valid", "source_time_ns",
)


def _channel_diagnostics_payload(meta: dict[str, Any] | None) -> dict[str, Any]:
    """Expose reviewed source timing and endpoint evidence without session IDs."""
    values = meta or {}
    return {field: values.get(field) for field in WEB_CHANNEL_DIAGNOSTIC_FIELDS}


def classify_3s_battery(voltage_v: float | None, status: str, reason: str) -> dict[str, Any]:
    """Classify 3S LiPo pack readout without fabricating SOC% or current calibration."""
    if voltage_v is None:
        return {
            "chemistry": "3S_LiPo",
            "cleared": True,
            "health_level": "cleared",
            "health_label": "已清值 / 无有效读数",
            "health_tone": "slate",
            "threshold_hint": VOLTAGE_HINT,
            "thresholds_3s_v": dict(THRESHOLDS_3S_V),
            "clear_reason": str(reason or status or "unavailable"),
        }
    v = float(voltage_v)
    if v < THRESHOLDS_3S_V["min_valid_v"] or v > THRESHOLDS_3S_V["max_valid_v"]:
        level, label, tone = "abnormal_range", f"超出 3S 合理范围 ({v:.2f}V)", "rose"
    elif v < THRESHOLDS_3S_V["critical_min_v"]:
        level, label, tone = "critical", "3S 欠压告警 (<10.5V · 立即停测补电)", "rose"
    elif v <= THRESHOLDS_3S_V["charge_stop_at_or_below_v"]:
        level, label, tone = "charge_stop", "3S 电压过低，停车充电", "rose"
    elif v <= THRESHOLDS_3S_V["warn_min_v"]:
        level, label, tone = "low_warn", "3S 电压偏低", "amber"
    elif v <= THRESHOLDS_3S_V["max_normal_v"]:
        level, label, tone = "normal", "3S 电压正常 (11.1–12.6V)", "emerald"
    else:
        level, label, tone = "high_warn", "高于 3S 满电 (>12.65V · 核查外接供电)", "amber"
    return {
        "chemistry": "3S_LiPo",
        "cleared": False,
        "health_level": level,
        "health_label": label,
        "health_tone": tone,
        "threshold_hint": VOLTAGE_HINT,
        "thresholds_3s_v": dict(THRESHOLDS_3S_V),
        "clear_reason": None,
    }


@dataclass(frozen=True)
class WheeltecVehicleMeta:
    vehicle_id: str
    physical_number: int
    sandtable_number: int
    legacy_alias: str
    board_sn: str
    domain_id: int
    lab_ipv4: str
    host_key_alias: str
    ssh_alias: str
    hardware: str
    kinematics: str
    baseline_note: str

    @property
    def display_number(self) -> int:
        # Operator numbering follows the stickers, independent of the wire number.
        return self.physical_number + 2

    @property
    def display_name(self) -> str:
        return f"{self.display_number}号车（车贴{self.physical_number}号）"

    @property
    def sandtable_label(self) -> str:
        return f"沙盘{self.display_number}号车"

    @property
    def physical_label(self) -> str:
        return f"车贴{self.physical_number}号"

    @property
    def mapping_label(self) -> str:
        return f"{self.sandtable_label}={self.physical_label}"


# Physical numbers follow the 2026-12-23 stickers. SSH aliases and SDK bindings retain their old numbers.
VEHICLE_CATALOG: tuple[WheeltecVehicleMeta, ...] = (
    WheeltecVehicleMeta(
        vehicle_id="wheeltec-02",
        physical_number=2,
        sandtable_number=3,
        legacy_alias="vehicle2",
        board_sn="LOCAL_SN2_HERE",
        domain_id=1,
        lab_ipv4="LOCAL_IP2_HERE",
        host_key_alias="LOCAL_HOST2_HERE",
        ssh_alias="wheeltec-lab-1",
        hardware="Jetson 16GB · LSN10P · Yesense · CH343×3",
        kinematics="Ackermann (前向优先 · 禁止 Spin)",
        baseline_note="已跑通实车沙盘闭环。小圈起点 1 → 123，默认开启红绿灯监听。",
    ),
    WheeltecVehicleMeta(
        vehicle_id="wheeltec-01",
        physical_number=1,
        sandtable_number=4,
        legacy_alias="vehicle1",
        board_sn="LOCAL_SN1_HERE",
        domain_id=2,
        lab_ipv4="LOCAL_IP1_HERE",
        host_key_alias="LOCAL_HOST1_HERE",
        ssh_alias="wheeltec-lab-2",
        hardware="Orin Nano 8GB Super · LSN10P · Yesense",
        kinematics="Ackermann (前向优先 · 禁止 Spin)",
        baseline_note="已完成原速单圈。雷达 A01 复测出帧，根因未确认，异常期间禁止运动。",
    ),
)

VEHICLE_BY_ID: dict[str, WheeltecVehicleMeta] = {v.vehicle_id: v for v in VEHICLE_CATALOG}


def _quat_to_yaw_rad(xyzw: list[float] | tuple[float, ...]) -> float:
    if len(xyzw) != 4:
        return 0.0
    x, y, z, w = [float(v) for v in xyzw]
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _normalize_odom(raw: dict[str, Any] | None) -> dict[str, Any] | None:
    if not raw:
        return None
    pose = raw.get("pose") or {}
    twist = raw.get("twist") or {}
    pos = pose.get("position_m") or [0.0, 0.0, 0.0]
    ori = pose.get("orientation_xyzw") or [0.0, 0.0, 0.0, 1.0]
    lin = twist.get("linear_m_s") or [0.0, 0.0, 0.0]
    ang = twist.get("angular_rad_s") or [0.0, 0.0, 0.0]
    yaw_rad = _quat_to_yaw_rad(ori)
    return {
        "frame_id": pose.get("frame_id", "odom_combined"),
        "child_frame_id": twist.get("frame_id", pose.get("child_frame_id", "base_footprint")),
        "x_m": round(float(pos[0]), 4),
        "y_m": round(float(pos[1]), 4),
        "z_m": round(float(pos[2]), 4),
        "yaw_rad": round(yaw_rad, 4),
        "yaw_deg": round(math.degrees(yaw_rad), 1),
        "vx_m_s": round(float(lin[0]), 4),
        "vy_m_s": round(float(lin[1]), 4),
        "wz_rad_s": round(float(ang[2]), 4),
        "rate_hz": raw.get("rate_hz"),
        "count": raw.get("count"),
    }


def _identity_payload(meta: WheeltecVehicleMeta) -> dict[str, Any]:
    return {
        "vehicle_id": meta.vehicle_id,
        "physical_number": meta.physical_number,
        "display_number": meta.display_number,
        "sandtable_number": meta.sandtable_number,
        "display_name": meta.display_name,
        "sandtable_label": meta.sandtable_label,
        "physical_label": meta.physical_label,
        "mapping_label": meta.mapping_label,
        "legacy_alias": meta.legacy_alias,
        "board_sn": meta.board_sn,
        "domain_id": meta.domain_id,
        "lab_ipv4": meta.lab_ipv4,
        "host_key_alias": meta.host_key_alias,
        "ssh_alias": meta.ssh_alias,
        "hardware": meta.hardware,
        "kinematics": meta.kinematics,
    }


def _voltage_channel_payload(
    volt_v: float | None,
    status: str,
    reason: str,
    age_ms: int | float | None,
    history: list[float],
) -> dict[str, Any]:
    clean_v = round(float(volt_v), 3) if volt_v is not None else None
    bat = classify_3s_battery(clean_v, status, reason)
    return {
        "value_v": clean_v,
        "status": status,
        "reason": reason,
        "age_ms": age_ms,
        "history": history,
        "source_topic": "/PowerVoltage",
        "publisher_node": "wheeltec_robot",
        "has_ros_header": False,
        **bat,
    }


def _raw_odom_channel_payload(
    status: str,
    reason: str,
    data: dict[str, Any] | None,
    *,
    age_ms: int | float | None = None,
    source_gate: str | None = None,
) -> dict[str, Any]:
    return {
        "status": status,
        "reason": reason,
        "age_ms": age_ms,
        "data": data,
        "source_topic": "/odom",
        "publisher_node": "wheeltec_robot",
        "source_kind": "raw_chassis_odometry",
        "is_fused": False,
        "source_label": "原始底盘里程计 /odom (wheeltec_robot · 非EKF融合)",
        "frame_warning": "Header frame_id=odom_combined 为底盘节点固定父帧名，不代表 EKF 已运行",
        "source_gate": source_gate,
    }


def _filtered_odom_channel_payload(
    status: str,
    reason: str,
    data: dict[str, Any] | None,
    *,
    age_ms: int | float | None = None,
    source_gate: str | None = None,
    collector_observed_status: str | None = None,
    collector_observed_reason: str | None = None,
) -> dict[str, Any]:
    return {
        "status": status,
        "reason": reason,
        "age_ms": age_ms,
        "data": data,
        "source_topic": "/odom_combined",
        "publisher_node": "ekf_filter_node",
        "source_kind": "ekf_fused_odometry",
        "is_fused": True,
        "ekf_verified": False,
        "source_label": "局部融合里程计 /odom_combined (ekf_filter_node · 需核动态TF)",
        "source_gate": source_gate,
        "collector_observed_status": collector_observed_status,
        "collector_observed_reason": collector_observed_reason,
    }


class WheeltecAdapter:
    """WHEELTEC-specific implementation of VehicleAdapter for V0.1 Web Dev Console."""

    adapter_name = "wheeltec_adapter_v01"

    def __init__(
        self,
        *,
        plan_only: bool = False,
        control_urls: dict[str, str] | None = None,
        network: str = "current",
        ssh_probe_fn: Callable[[str], dict[str, Any]] | None = None,
        approved_collector_dir: str | None = None,
        live_prepare_fn: Callable[[str], LiveCollector] = prepare_car1_collector,
        traffic_signal_service: TrafficSignalReadonlyService | None = None,
    ) -> None:
        if approved_collector_dir is not None and not APPROVED_CODE_DIR.fullmatch(approved_collector_dir):
            raise ValueError("采集器目录须位于已授权的车端独立审计路径")
        self._lock = threading.RLock()
        self._source_locks = {meta.vehicle_id: threading.Lock() for meta in VEHICLE_CATALOG}
        self.live_vehicle_enabled = approved_collector_dir is not None
        self._collector_dir = approved_collector_dir
        self._live_prepare = live_prepare_fn
        self._callback: Callable[[str, dict[str, Any]], None] | None = None
        self._ssh_probe_fn = ssh_probe_fn or (
            lambda vid: probe_vehicle_ssh_readonly(vid, collector_dir=approved_collector_dir if vid == CAR1 else None)
        )
        self._map_store = SandtableMapStore(network)
        self._lab_ssh_audit = ({"available": False, "reason": "plan_only", "vehicle_contacted": False}
                               if plan_only else audit_lab_ssh_config_offline())
        self._ssh_probe_result: dict[str, dict[str, Any] | None] = {
            "wheeltec-02": None,
            "wheeltec-01": None,
        }
        self._live_continuous: dict[str, bool] = {
            "wheeltec-02": False,
            "wheeltec-01": False,
        }
        self._live_max_windows: dict[str, int] = {
            "wheeltec-02": 20,
            "wheeltec-01": 20,
        }
        self._live_window_index: dict[str, int] = {
            "wheeltec-02": 0,
            "wheeltec-01": 0,
        }
        self._live_windows_completed: dict[str, int] = {
            "wheeltec-02": 0,
            "wheeltec-01": 0,
        }
        self._live_active_gen: dict[str, str | None] = {
            "wheeltec-02": None,
            "wheeltec-01": None,
        }
        self._live_renewing: dict[str, bool] = {
            "wheeltec-02": False,
            "wheeltec-01": False,
        }
        self._live_preflight_meta: dict[str, dict[str, Any] | None] = {
            "wheeltec-02": None,
            "wheeltec-01": None,
        }

        car1_sim_loop4 = build_car1_sim_loop4_frames(self._map_store.replay_loop4())

        self._archives: dict[str, dict[str, list[dict[str, Any]]]] = {
            "wheeltec-02": {
                "sim_loop4": car1_sim_loop4,
            },
            "wheeltec-01": {
            },
        }
        # Start honestly disconnected so historical/simulated data never masquerades as live vehicle state
        self._active_mode: dict[str, str] = {
            "wheeltec-02": "disconnected",
            "wheeltec-01": "disconnected",
        }
        self._cursor: dict[str, int] = {
            "wheeltec-02": 0,
            "wheeltec-01": 0,
        }
        self._sim_pose_mono_ns: dict[str, int] = {
            "wheeltec-02": time.monotonic_ns(),
            "wheeltec-01": time.monotonic_ns(),
        }
        self._playing: dict[str, bool] = {
            "wheeltec-02": False,
            "wheeltec-01": False,
        }
        self._voltage_history: dict[str, list[float]] = {
            "wheeltec-02": [],
            "wheeltec-01": [],
        }
        self._last_reserved_teleop: dict[str, dict[str, Any] | None] = {
            "wheeltec-02": None,
            "wheeltec-01": None,
        }
        self._last_control_log: dict[str, tuple[float, str]] = {}
        self._pending_motion: dict[object, tuple[str, bool]] = {}
        self._last_reserved_gamepad: dict[str, dict[str, Any] | None] = {
            "wheeltec-02": None,
            "wheeltec-01": None,
        }
        self._last_reserved_nav2: dict[str, dict[str, Any]] = {
            v.vehicle_id: {
                "action_name": "/navigate_to_pose",
                "action_type": "nav2_msgs/action/NavigateToPose",
                "status": "LOCKED_IDLE",
                "motion_enabled": False,
                "active_goal": None,
                "last_preview_goal": None,
            }
            for v in VEHICLE_CATALOG
        }
        defaults = {"wheeltec-02": "http://127.0.0.1:8791", "wheeltec-01": "http://127.0.0.1:8792"}
        self._bridges = {
            vid: CruiseBridge(VEHICLE_BY_ID[vid], None if plan_only else (control_urls or {}).get(vid) or url)
            for vid, url in defaults.items()
        }

        self._traffic_signal = traffic_signal_service or TrafficSignalReadonlyService(
            on_update=lambda sig_snap: self._emit_event("traffic_signal", sig_snap),
            on_log=lambda lvl, cat, msg: self._emit_log(lvl, cat, msg, None),
        )

        self._slots: dict[str, CrossPlatformStreamSlot] = {}
        for meta in VEHICLE_CATALOG:
            vid = meta.vehicle_id
            self._slots[vid] = CrossPlatformStreamSlot(
                vid,
                meta.display_name,
                sample_ttl_s=1.1,
                silence_ttl_s=3.2,
                live_silence_ttl_s=7.5,
                on_update=lambda v=vid: self._on_slot_update(v),
                on_log=lambda lvl, cat, msg, v=vid: self._emit_log(lvl, cat, msg, v),
                on_window_complete=lambda gen, reason, clean, v=vid: self._on_live_window_complete(
                    v, gen, reason, clean
                ),
            )

        self._stop_playback = threading.Event()
        self._playback_thread = threading.Thread(
            target=self._playback_loop,
            name="wheeltec-offline-playback",
            daemon=True,
        )
        self._playback_thread.start()

    def set_event_callback(self, callback: Callable[[str, dict[str, Any]], None] | None) -> None:
        with self._lock:
            self._callback = callback

    def _emit_event(self, event_type: str, payload: dict[str, Any]) -> None:
        cb = self._callback
        if cb is not None:
            try:
                cb(event_type, payload)
            except Exception:
                pass

    def _emit_log(self, level: str, category: str, message: str, vehicle_id: str | None = None) -> None:
        self._emit_event(
            "log",
            {
                "level": level,
                "category": category,
                "vehicle_id": vehicle_id,
                "message": message,
            },
        )

    def _on_slot_update(self, vehicle_id: str) -> None:
        snap = self.get_vehicle_snapshot(vehicle_id)
        self._emit_event("snapshot", {"vehicle_id": vehicle_id, "snapshot": snap})

    def _playback_loop(self) -> None:
        while not self._stop_playback.wait(0.6):
            advanced: list[str] = []
            now_mono = time.monotonic_ns()
            with self._lock:
                for vid in VEHICLE_BY_ID:
                    if not self._playing[vid]:
                        continue
                    mode = self._active_mode[vid]
                    frames = self._archives.get(vid, {}).get(mode)
                    if not frames:
                        self._playing[vid] = False
                        continue
                    nxt = self._cursor[vid] + 1
                    if nxt >= len(frames):
                        self._cursor[vid] = len(frames) - 1
                        self._playing[vid] = False
                    else:
                        self._cursor[vid] = nxt
                    self._sim_pose_mono_ns[vid] = now_mono
                    advanced.append(vid)
            for vid in advanced:
                self._on_slot_update(vid)

    def _reset_live_state_locked(self, vehicle_id: str) -> None:
        self._live_continuous[vehicle_id] = False
        self._live_renewing[vehicle_id] = False
        self._live_active_gen[vehicle_id] = None

    def _on_live_window_complete(
        self,
        vehicle_id: str,
        generation: str,
        stop_reason: str,
        cleanup_complete: bool,
    ) -> None:
        """Triggered when a bounded 30s collector window exits cleanly (rc=0, collector_stopped)."""
        meta = self._require_vehicle(vehicle_id)
        should_renew = False
        win_idx = 0
        max_wins = 1
        with self._lock:
            if (
                self._stop_playback.is_set()
                or self._active_mode[vehicle_id] != "live_ssh"
                or not self._live_continuous[vehicle_id]
                or self._live_active_gen[vehicle_id] != generation
            ):
                return
            self._live_windows_completed[vehicle_id] += 1
            win_idx = self._live_window_index[vehicle_id]
            max_wins = self._live_max_windows[vehicle_id]
            if stop_reason in ("duration_elapsed", "collector_stopped") and cleanup_complete and win_idx < max_wins:
                self._live_renewing[vehicle_id] = True
                should_renew = True
            else:
                self._live_continuous[vehicle_id] = False
                self._live_renewing[vehicle_id] = False

        if not should_renew:
            self._emit_log(
                "info",
                "stream",
                f"{meta.display_name} 持续只读窗口序列已结束 (已完成 {win_idx}/{max_wins} 窗, stop_reason={stop_reason})",
                vehicle_id,
            )
            self._on_slot_update(vehicle_id)
            return

        self._emit_log(
            "info",
            "stream",
            f"{meta.display_name} 第 {win_idx} 个 30s 只读采集窗到期清值，正在自动预检并续签第 {win_idx + 1} 窗…",
            vehicle_id,
        )
        self._on_slot_update(vehicle_id)
        threading.Thread(
            target=self._renew_live_window,
            args=(vehicle_id, generation),
            name=f"wheeltec-live-renew-{vehicle_id}",
            daemon=True,
        ).start()

    def _renew_live_window(self, vehicle_id: str, prev_generation: str) -> None:
        meta = self._require_vehicle(vehicle_id)
        with self._source_locks[vehicle_id]:
            with self._lock:
                if (
                    self._stop_playback.is_set()
                    or not self._live_continuous[vehicle_id]
                    or self._active_mode[vehicle_id] != "live_ssh"
                    or self._live_active_gen[vehicle_id] != prev_generation
                ):
                    self._live_renewing[vehicle_id] = False
                    return
                collector_dir = self._collector_dir
            if not collector_dir:
                return
            try:
                launch = self._live_prepare(collector_dir)
                with self._lock:
                    if (
                        self._stop_playback.is_set()
                        or not self._live_continuous[vehicle_id]
                        or self._active_mode[vehicle_id] != "live_ssh"
                        or self._live_active_gen[vehicle_id] != prev_generation
                    ):
                        self._live_renewing[vehicle_id] = False
                        return
                    self._live_window_index[vehicle_id] += 1
                    next_idx = self._live_window_index[vehicle_id]
                    attempts = int(getattr(launch, "probe_attempts", 1) or 1)
                    rtt_ms = getattr(launch, "probe_rtt_ms", None)
                    self._live_preflight_meta[vehicle_id] = {
                        "ok": True,
                        "code": "ok",
                        "detail": "续窗时钟与身份预检通过",
                        "attempts": attempts,
                        "rtt_ms": rtt_ms,
                    }
                    self._ssh_probe_result[vehicle_id] = {
                        "ok": True,
                        "boot_id": launch.profile.binding.boot_id,
                        "board_sn": launch.profile.binding.board_sn,
                        "collector_deployed": True,
                        "ntp_synchronized": True,
                    }
                new_gen = self._slots[vehicle_id].start_live(
                    binding=launch.profile.binding,
                    peer_id=launch.profile.peer_id,
                    clock_bounds=launch.clock_bounds,
                    command=launch.command,
                    preserve_session_counters=True,
                )
                with self._lock:
                    self._live_active_gen[vehicle_id] = new_gen
                    self._live_renewing[vehicle_id] = False
                self._emit_log(
                    "info",
                    "stream",
                    f"{meta.display_name} 已无缝续签第 {next_idx} 个 30s 只读采集窗 (预检重试={attempts}, RTT={rtt_ms or '—'}ms)",
                    vehicle_id,
                )
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                err_code = exc.code if isinstance(exc, LivePreflightError) else "live_preflight_failed"
                err_detail = str(exc) if isinstance(exc, ValueError) else "SSH 续窗预检或启动失败"
                attempts = getattr(exc, "attempts", 1)
                rtt_ms = getattr(exc, "last_rtt_ms", None)
                with self._lock:
                    self._reset_live_state_locked(vehicle_id)
                    self._active_mode[vehicle_id] = "ssh_interrupted"
                    self._live_preflight_meta[vehicle_id] = {
                        "ok": False,
                        "code": err_code,
                        "detail": err_detail,
                        "attempts": attempts,
                        "rtt_ms": rtt_ms,
                    }
                    self._ssh_probe_result[vehicle_id] = {
                        "ok": False,
                        "reason": err_code,
                        "detail": err_detail,
                    }
                self._emit_log(
                    "warn",
                    "gate",
                    f"{meta.display_name} 自动续窗预检失败 ({err_code}): {err_detail} -> 已停流清值",
                    vehicle_id,
                )
            self._on_slot_update(vehicle_id)

    def _require_vehicle(self, vehicle_id: str) -> WheeltecVehicleMeta:
        meta = VEHICLE_BY_ID.get(vehicle_id)
        if meta is None:
            raise KeyError(f"Unknown vehicle_id: {vehicle_id}")
        return meta

    def _record_voltage_sample(self, vehicle_id: str, voltage_v: float | None) -> list[float]:
        hist = self._voltage_history[vehicle_id]
        if voltage_v is None:
            hist.clear()
        else:
            val = round(float(voltage_v), 3)
            if not hist or hist[-1] != val:
                hist.append(val)
                if len(hist) > 40:
                    del hist[:-40]
        return list(hist)

    def list_vehicles(self) -> list[dict[str, Any]]:
        out = []
        for meta in VEHICLE_CATALOG:
            snap = self.get_vehicle_snapshot(meta.vehicle_id)
            control = self.get_control_state(meta.vehicle_id)
            live = control["connected"] and snap["connection"]["source_mode"] == "disconnected"
            simulated = control.get("simulated", False)
            voltage = snap["telemetry"]["voltage"]
            out.append(
                {
                    "vehicle_id": meta.vehicle_id,
                    "physical_number": meta.physical_number,
                    "display_number": meta.display_number,
                    "sandtable_number": meta.sandtable_number,
                    "display_name": meta.display_name,
                    "sandtable_label": meta.sandtable_label,
                    "physical_label": meta.physical_label,
                    "mapping_label": meta.mapping_label,
                    "legacy_alias": meta.legacy_alias,
                    "board_sn": meta.board_sn,
                    "domain_id": meta.domain_id,
                    "lab_ipv4": meta.lab_ipv4,
                    "host_key_alias": meta.host_key_alias,
                    "ssh_alias": meta.ssh_alias,
                    "hardware": meta.hardware,
                    "kinematics": meta.kinematics,
                    "baseline_note": meta.baseline_note,
                    "control": control,
                    "source_mode": ("simulation" if simulated else "cruise_http") if live else snap["connection"]["source_mode"],
                    "provenance_badge": ("隔离模拟" if simulated else "车端控制服务") if live else snap["connection"]["provenance_badge"],
                    "provenance_tone": ("amber" if simulated else "emerald") if live else snap["connection"]["provenance_tone"],
                    "ssh_connected": snap["connection"].get("ssh_connected", False),
                    "stream_open": snap["connection"]["stream_open"],
                    "vehicle_connected": not simulated if live else snap["connection"]["vehicle_connected"],
                    "voltage_v": control["battery_voltage"] if live else voltage["value_v"],
                    "voltage_health_level": control["voltage_level"] if live else voltage["health_level"],
                    "available_sources": self._available_sources_for(meta.vehicle_id),
                }
            )
        return out

    def _available_sources_for(self, vehicle_id: str) -> list[dict[str, str]]:
        sources = []
        if vehicle_id == "wheeltec-02":
            sources.extend(
                [
                    {"id": "sim_loop4", "label": "模拟预览 · 环线样例4巡航"},
                ]
            )
        sources.extend(
            [
                {"id": "mock_normal", "label": "本地 Mock 流 · 正常 (HostStreamGate)"},
                {"id": "proxyjump_mock_normal", "label": "模拟 ProxyJump 双跳 Mock 流 · 正常"},
                {"id": "mock_sample_timeout", "label": "本地 Mock 流 · 注入样本超期清值"},
                {"id": "mock_abrupt_disconnect", "label": "本地 Mock 流 · 注入异常断线清值"},
                {"id": "mock_wrong_identity", "label": "本地 Mock 流 · 注入错车 SN/Domain 拦截"},
                {"id": "disconnected", "label": "断开连接并清值"},
            ]
        )
        return sources

    def get_vehicle_snapshot(self, vehicle_id: str) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        with self._lock:
            mode = self._active_mode[vehicle_id]
            playing = self._playing[vehicle_id]
            cursor = self._cursor[vehicle_id]
            observed_us = time.monotonic_ns() // 1_000
            control = self.get_control_state(vehicle_id)
            reserved = {
                "motion_enabled": mode == "disconnected" and control["motion_enabled"],
                "lock_reason": ("readonly_source" if mode != "disconnected" else
                                None if control["ready"] else
                                control.get("block") or control.get("reason") or control["state"]),
                "last_teleop": self._last_reserved_teleop[vehicle_id],
                "last_gamepad": self._last_reserved_gamepad[vehicle_id],
                "nav2": dict(self._last_reserved_nav2[vehicle_id]),
            }

            if mode in ("mock_stream", "proxyjump_mock", "live_ssh"):
                raw_snap = self._slots[vehicle_id].snapshot()
                is_live = mode == "live_ssh"
                is_renewing = is_live and self._live_renewing[vehicle_id]
                is_pj = raw_snap["stream_mode"] == "proxyjump_mock"
                badge = (
                    "模拟 ProxyJump SSH JSONL 流 · 非实车"
                    if is_pj
                    else "本地 Mock SSH JSONL 流 · 非实车"
                )
                tone = "violet" if raw_snap["stream_open"] else "slate"
                volt_v = raw_snap["voltage_v"]
                volt_hist = self._record_voltage_sample(vehicle_id, volt_v)
                raw_odom = _normalize_odom(raw_snap["raw_odom"])
                flt_odom = _normalize_odom(raw_snap["filtered_odom"])
                telemetry_online = is_live and (volt_v is not None or raw_odom is not None or flt_odom is not None)
                eff_reason = "window_renewing" if (is_renewing and not raw_snap["stream_open"]) else raw_snap["reason"]
                if is_live:
                    if telemetry_online:
                        badge = f"实时 ROS 2 数据 · 第 {max(1, self._live_window_index[vehicle_id])} 窗"
                        tone = "emerald"
                    elif is_renewing:
                        badge = f"只读续窗重连中 · 第 {self._live_window_index[vehicle_id] + 1} 窗预检"
                        tone = "cyan"
                    else:
                        badge = "真实只读采集 · 等待有效数据"
                        tone = "slate"

                slot_diag = raw_snap.get("diagnostics") or {}
                ch_diag = slot_diag.get("channels") or {}
                raw_gate = (ch_diag.get("raw") or {}).get("source_gate")
                flt_gate = (ch_diag.get("filtered") or {}).get("source_gate")
                volt_gate = (ch_diag.get("voltage") or {}).get("source_gate")
                link_diag = classify_stream_diagnostic(str(eff_reason))

                return {
                    "schema_version": "wheeltec.web.console.v0.1",
                    "timestamp_unix": round(time.time(), 3),
                    "observed_mono_us": observed_us,
                    "identity": _identity_payload(meta),
                    "connection": {
                        "source_mode": mode if is_live else raw_snap["stream_mode"],
                        "scenario": raw_snap["scenario"],
                        "provenance_badge": badge,
                        "provenance_tone": tone,
                        "ssh_connected": bool(raw_snap["vehicle_connected"] or is_renewing),
                        "stream_open": bool(raw_snap["stream_open"] or is_renewing),
                        "window_renewing": is_renewing,
                        "continuous_renewal": self._live_continuous[vehicle_id] if is_live else False,
                        "window_index": self._live_window_index[vehicle_id] if is_live else 1,
                        "windows_completed": self._live_windows_completed[vehicle_id] if is_live else 0,
                        "vehicle_connected": raw_snap["vehicle_connected"],
                        "telemetry_online": telemetry_online,
                        "session_id": raw_snap["session_id"],
                        "reason": eff_reason,
                        "frames_accepted": raw_snap["frames_accepted"],
                        "transport_kind": "ssh_proxyjump_readonly" if is_live else (
                            "proxyjump_mock_pipe" if is_pj else "direct_mock_pipe"
                        ),
                        "ssh_probe": self._ssh_probe_result[vehicle_id] if is_live else None,
                    },
                    "replay": None,
                    "telemetry": {
                        "voltage": _voltage_channel_payload(
                            volt_v,
                            raw_snap["voltage_status"],
                            raw_snap["voltage_reason"],
                            raw_snap["voltage_age_ms"],
                            volt_hist,
                        ),
                        "raw_odom": _raw_odom_channel_payload(
                            raw_snap["raw_status"],
                            raw_snap["raw_reason"],
                            raw_odom,
                            age_ms=raw_snap.get("raw_age_ms"),
                            source_gate=raw_gate,
                        ),
                        "filtered_odom": _filtered_odom_channel_payload(
                            raw_snap["filtered_status"],
                            raw_snap["filtered_reason"],
                            flt_odom,
                            age_ms=raw_snap.get("filtered_age_ms"),
                            source_gate=flt_gate,
                            collector_observed_status=raw_snap["filtered_status"],
                            collector_observed_reason=raw_snap["filtered_reason"],
                        ),
                        "sensors": {
                            "imu_summary": raw_snap["imu_summary"],
                            "lidar_summary": raw_snap["lidar_summary"],
                            "lidar_fault": raw_snap["lidar_fault"],
                        },
                        "diagnostics": {
                            "link": link_diag,
                            "preflight": self._live_preflight_meta[vehicle_id] if is_live else None,
                            "collector_clock": slot_diag.get("collector_clock"),
                            "channels": {
                                "voltage": _channel_diagnostics_payload(ch_diag.get("voltage")),
                                "raw": _channel_diagnostics_payload(ch_diag.get("raw")),
                                "filtered": _channel_diagnostics_payload(ch_diag.get("filtered")),
                            },
                            "publishers": {
                                "voltage": {
                                    "topic": "/PowerVoltage",
                                    "expected_node": "wheeltec_robot",
                                    "gate": volt_gate,
                                    "status": raw_snap["voltage_status"],
                                    "reason": raw_snap["voltage_reason"],
                                    "classified": classify_stream_diagnostic(str(volt_gate or raw_snap["voltage_reason"])),
                                },
                                "raw_odom": {
                                    "topic": "/odom",
                                    "expected_node": "wheeltec_robot",
                                    "gate": raw_gate,
                                    "status": raw_snap["raw_status"],
                                    "reason": raw_snap["raw_reason"],
                                    "classified": classify_stream_diagnostic(str(raw_gate or raw_snap["raw_reason"])),
                                },
                                "filtered_odom": {
                                    "topic": "/odom_combined",
                                    "expected_node": "ekf_filter_node",
                                    "gate": flt_gate,
                                    "status": raw_snap["filtered_status"],
                                    "reason": raw_snap["filtered_reason"],
                                    "classified": classify_stream_diagnostic(str(flt_gate or raw_snap["filtered_reason"])),
                                },
                            },
                            "counters": {
                                "window_index": self._live_window_index[vehicle_id] if is_live else 1,
                                "windows_completed": self._live_windows_completed[vehicle_id] if is_live else 0,
                                "stale_clear_count": slot_diag.get("stale_clear_count", 0),
                                "gap_count": slot_diag.get("gap_count", 0),
                                "publisher_fluctuation_count": slot_diag.get("publisher_fluctuation_count", 0),
                                "source_time_alert_count": slot_diag.get("source_time_alert_count", 0),
                                "last_frame_interval_ms": slot_diag.get("last_frame_interval_ms"),
                                "max_frame_interval_ms": slot_diag.get("max_frame_interval_ms"),
                            },
                            "clear_policy": {
                                "cleared_now": volt_v is None and raw_odom is None and flt_odom is None,
                                "sample_ttl_s": 2.0 if is_live else 1.1,
                                "rule": "断连、超期(>=TTL)或身份/时钟异常时立即清零，严禁保留陈旧值",
                            },
                        },
                    },
                    "map_pose_preview": None,  # Odom is NOT map localization; never draw fake map pose
                    "summary_note": (
                        f"HostStreamGate 实时管道校验中 (scenario={raw_snap['scenario']}, "
                        f"reason={eff_reason}, accepted={raw_snap['frames_accepted']}, "
                        f"诊断={link_diag['category_label']})。"
                    ),
                    "capabilities": self._capabilities_payload(reserved["motion_enabled"]),
                    "reserved": reserved,
                }

            if mode in ("disconnected", "ssh_connected", "ssh_connecting", "ssh_interrupted"):
                self._record_voltage_sample(vehicle_id, None)
                probe = self._ssh_probe_result.get(vehicle_id)
                if mode == "ssh_connected" and probe:
                    collector_txt = (
                        "车端只读采集器已就绪（待授权启动流）"
                        if probe.get("collector_deployed")
                        else "车端未部署 readonly_collector.py，尚未开启实时数据流"
                    )
                    badge = "SSH 核验通过 · 待实车只读数据流"
                    tone = "cyan"
                    reason = "ssh_verified_no_telemetry_stream"
                    summary = (
                        f"{meta.display_name} SSH 跳板核验通过（SN={probe.get('board_sn')}，"
                        f"boot={str(probe.get('boot_id') or '')[:8]}…，NTP={'已同步' if probe.get('ntp_synchronized') else '未同步'}，"
                        f"DDS={'校验通过' if probe.get('dds_profile_verified') else '异常'}）；{collector_txt}。"
                    )
                    ssh_ok = True
                    transport_kind = f"ssh_{probe.get('transport_mode', 'proxyjump')}_readonly"
                elif mode == "ssh_interrupted":
                    err_reason = (probe or {}).get("reason") or "ssh_interrupted"
                    err_detail = (probe or {}).get("detail") or "SSH 连接中断或核验失败"
                    badge = f"数据中断 · {err_reason}"
                    tone = "rose"
                    reason = err_reason
                    summary = f"{meta.display_name} SSH 连接中断/拒绝：{err_detail}（所有遥测读数已清空）。"
                    ssh_ok = False
                    transport_kind = "ssh_interrupted"
                elif mode == "ssh_connecting":
                    badge = "正在核验 SSH"
                    tone = "slate"
                    reason = "ssh_connecting"
                    summary = "正在通过跳板核验车辆身份。"
                    ssh_ok = False
                    transport_kind = "ssh_proxyjump_readonly"
                else:
                    badge = "离线 · 未连接"
                    tone = "slate"
                    reason = "not_connected"
                    summary = "当前处于离线状态，未连接车辆，电压、里程计和传感器状态均已清空。"
                    ssh_ok = False
                    transport_kind = "none"

                link_diag = classify_stream_diagnostic(str(reason))
                return {
                    "schema_version": "wheeltec.web.console.v0.1",
                    "timestamp_unix": round(time.time(), 3),
                    "observed_mono_us": observed_us,
                    "identity": _identity_payload(meta),
                    "connection": {
                        "source_mode": mode,
                        "scenario": "none",
                        "provenance_badge": badge,
                        "provenance_tone": tone,
                        "ssh_connected": ssh_ok,
                        "stream_open": False,
                        "window_renewing": False,
                        "continuous_renewal": False,
                        "window_index": 0,
                        "windows_completed": self._live_windows_completed[vehicle_id],
                        "vehicle_connected": False,
                        "session_id": f"ssh:{probe['boot_id'][:8]}" if (ssh_ok and probe and probe.get("boot_id")) else None,
                        "reason": reason,
                        "frames_accepted": 0,
                        "transport_kind": transport_kind,
                        "ssh_probe": probe,
                        "live_available": bool(
                            self._collector_dir and vehicle_id == CAR1 and ssh_ok and probe
                            and probe.get("collector_path") == self._collector_dir + "/readonly_collector.py"
                        ),
                    },
                    "replay": None,
                    "telemetry": {
                        "voltage": _voltage_channel_payload(None, "unavailable", reason, None, []),
                        "raw_odom": _raw_odom_channel_payload("unavailable", reason, None),
                        "filtered_odom": _filtered_odom_channel_payload("unavailable", reason, None),
                        "sensors": {
                            "imu_summary": "—（未开启实车遥测流）" if ssh_ok else "—（离线/已清空）",
                            "lidar_summary": "—（未开启实车遥测流）" if ssh_ok else "—（离线/已清空）",
                            "lidar_fault": vehicle_id == "wheeltec-01",
                        },
                        "diagnostics": {
                            "link": link_diag,
                            "preflight": self._live_preflight_meta[vehicle_id],
                            "collector_clock": None,
                            "publishers": {},
                            "counters": {
                                "window_index": 0,
                                "windows_completed": self._live_windows_completed[vehicle_id],
                                "stale_clear_count": 0,
                                "gap_count": 0,
                                "publisher_fluctuation_count": 0,
                                "source_time_alert_count": 0,
                            },
                            "clear_policy": {
                                "cleared_now": True,
                                "sample_ttl_s": 2.0,
                                "rule": "离线或无实时流时保持全部遥测读数清空",
                            },
                        },
                    },
                    "map_pose_preview": None,
                    "summary_note": summary,
                    "capabilities": self._capabilities_payload(reserved["motion_enabled"]),
                    "reserved": reserved,
                }

            # Offline historical archive or synthetic preview
            frames = self._archives[vehicle_id][mode]
            idx = max(0, min(len(frames) - 1, cursor))
            fr = frames[idx]
            is_sim = mode == "sim_loop4"
            badge = (
                "离线模拟预览 · 环线样例4 (非实车)"
                if is_sim
                else (
                    "历史实采回放 · 2026-12-18 静止感知"
                    if mode == "history_20261218"
                    else "历史实采回放 · 2026-12-02 底盘记录"
                )
            )
            tone = "amber" if is_sim else "cyan"
            volt_v = fr["voltage_v"]
            volt_hist = self._record_voltage_sample(vehicle_id, volt_v)
            norm_raw = _normalize_odom(fr["raw_odom"])
            norm_flt = _normalize_odom(fr["filtered_odom"])
            return {
                "schema_version": "wheeltec.web.console.v0.1",
                "timestamp_unix": round(time.time(), 3),
                "observed_mono_us": observed_us,
                "identity": _identity_payload(meta),
                "connection": {
                    "source_mode": mode,
                    "scenario": "synthetic_preview" if is_sim else "historical_archive",
                    "provenance_badge": badge,
                    "provenance_tone": tone,
                    "ssh_connected": False,
                    "stream_open": bool(fr["stream_open"]),
                    "window_renewing": False,
                    "continuous_renewal": False,
                    "window_index": 0,
                    "windows_completed": 0,
                    "vehicle_connected": False,
                    "session_id": f"archive:{mode}",
                    "reason": fr["reason"],
                    "frames_accepted": idx + 1,
                    "transport_kind": "offline_archive",
                },
                "replay": {
                    "mode": mode,
                    "cursor": idx,
                    "total_frames": len(frames),
                    "playing": playing,
                },
                "telemetry": {
                    "voltage": _voltage_channel_payload(
                        volt_v,
                        fr["voltage_status"],
                        fr["voltage_reason"],
                        fr["voltage_age_ms"],
                        volt_hist,
                    ),
                    "raw_odom": _raw_odom_channel_payload(
                        fr["raw_status"],
                        fr["raw_reason"],
                        norm_raw,
                    ),
                    "filtered_odom": _filtered_odom_channel_payload(
                        fr["filtered_status"],
                        fr["filtered_reason"],
                        norm_flt,
                    ),
                    "sensors": {
                        "imu_summary": fr["imu_summary"],
                        "lidar_summary": fr["lidar_summary"],
                        "lidar_fault": fr["lidar_fault"],
                    },
                    "diagnostics": {
                        "link": classify_stream_diagnostic(str(fr["reason"])),
                        "preflight": None,
                        "collector_clock": None,
                        "publishers": {},
                        "counters": {
                            "window_index": 0,
                            "windows_completed": 0,
                            "stale_clear_count": 0,
                            "gap_count": 0,
                            "publisher_fluctuation_count": 0,
                            "source_time_alert_count": 0,
                        },
                        "clear_policy": {
                            "cleared_now": volt_v is None and norm_raw is None,
                            "sample_ttl_s": 2.0,
                            "rule": "回放会话末尾或 publisher_missing 帧按门禁清空读数",
                        },
                    },
                },
                "map_pose_preview": fr.get("map_pose_preview"),
                "summary_note": fr["summary"],
                "capabilities": self._capabilities_payload(reserved["motion_enabled"]),
                "reserved": reserved,
            }

    def _capabilities_payload(self, motion_enabled: bool) -> dict[str, Any]:
        return {
            "telemetry_readonly": {"supported": True, "enabled": True, "live_vehicle": self.live_vehicle_enabled},
            "ssh_proxyjump_plan": {"supported": True, "enabled": True, "offline_only": True},
            "manual_teleop": {"supported": True, "enabled": motion_enabled},
            "gamepad_input": {
                "supported": True,
                "enabled": False,
                "local_preview_only": True,
                "reason": "v01_readonly_motion_locked",
            },
            "nav2_action": {
                "supported": True,
                "enabled": False,
                "reason": "v01_readonly_motion_locked",
            },
        }

    def get_all_snapshots(self) -> dict[str, dict[str, Any]]:
        return {v.vehicle_id: self.get_vehicle_snapshot(v.vehicle_id) for v in VEHICLE_CATALOG}

    def get_map_bundle(self) -> dict[str, Any]:
        return self._map_store.bundle

    def plan_route(self, payload):
        graph = self._map_store.graph
        if payload.get("network_id") != graph.id:
            raise ValueError("路网版本不一致，请刷新页面")
        options = payload.get("trajectory")
        plan = graph.plan(payload.get("nodes"), fill=payload.get("fill") is True,
                          edits=payload.get("edits"), with_path=options is not None)
        if options is not None:
            plan["trajectory"] = trajectory(plan, plan.pop("path"), graph, options, self._map_store.bends)
        return plan

    def get_map_layer_png(self, layer_name: str) -> bytes:
        return self._map_store.get_layer_png(layer_name)

    def get_lab_ssh_audit(self) -> dict[str, Any]:
        return self._lab_ssh_audit

    def get_traffic_signal_snapshot(self) -> dict[str, Any]:
        return self._traffic_signal.snapshot()

    def configure_traffic_signal(self, action: str, params: dict[str, Any]) -> dict[str, Any]:
        return self._traffic_signal.configure(action, params)

    # ---- Multi-Junction Traffic Checkpoints & Teaching Calibration ----

    def _checkpoints_file(self) -> Path:
        return self._map_store.network_path.with_name("traffic_checkpoints.json")

    def _default_checkpoints_doc(self) -> dict[str, Any]:
        graph = self._map_store.graph
        incoming: dict[int, list[int]] = {}
        for u, node in graph.nodes.items():
            for v in node.get("to") or ():
                incoming.setdefault(int(v), []).append(int(u))
        presets = self._map_store.bundle.get("presets") or []
        left_edges = set(zip(presets[0]["nodes"], presets[0]["nodes"][1:])) if len(presets) > 0 else set()
        right_edges = set(zip(presets[1]["nodes"], presets[1]["nodes"][1:])) if len(presets) > 1 else set()
        items = []
        for wp, node in sorted(graph.nodes.items()):
            if not node.get("traffic_light"):
                continue
            for src in incoming.get(int(wp), ()):
                x, y = node["pose"]
                sx, sy = graph.nodes[src]["pose"]
                axis = "h" if (x - sx) * (y - sy) < 0 else "v"
                loops = []
                if (src, int(wp)) in left_edges:
                    loops.append("left")
                if (src, int(wp)) in right_edges:
                    loops.append("right")
                if not loops:
                    loops.append("global")
                items.append(
                    {
                        "key": f"{src}:{int(wp)}",
                        "source": int(src),
                        "waypoint": int(wp),
                        "label": f"路口 {int(wp)}",
                        "axis": axis,
                        "stop_m": 0.27,
                        "observe_m": 0.45,
                        "enabled": True,
                        "calibrated": False,
                        "loops": loops,
                    }
                )
                break
        return {
            "version": 1,
            "network_id": graph.id,
            "default_observe_m": 0.45,
            "default_stop_m": 0.27,
            "checkpoints": items,
        }

    def _read_checkpoints_doc(self) -> dict[str, Any]:
        cfg_path = self._checkpoints_file()
        if cfg_path.is_file():
            try:
                doc = json.loads(cfg_path.read_text(encoding="utf-8"))
                if isinstance(doc, dict) and isinstance(doc.get("checkpoints"), list):
                    return doc
            except (OSError, ValueError):
                pass
        return self._default_checkpoints_doc()

    def _enrich_checkpoint(self, item: dict[str, Any], live_colors: dict[str, str] | None = None) -> dict[str, Any]:
        graph = self._map_store.graph
        src = int(item["source"])
        wp = int(item["waypoint"])
        key = str(item.get("key") or f"{src}:{wp}")
        src_node = graph.nodes.get(src)
        wp_node = graph.nodes.get(wp)
        sx, sy = src_node["pose"] if src_node else (0.0, 0.0)
        wx, wy = wp_node["pose"] if wp_node else (0.0, 0.0)
        yaw = math.atan2(wy - sy, wx - sx) if (src_node and wp_node) else 0.0
        axis = item.get("axis") if item.get("axis") in ("h", "v") else ("h" if (wx - sx) * (wy - sy) < 0 else "v")
        stop_m = round(float(item.get("stop_m", 0.27)), 4)
        observe_m = round(float(item.get("observe_m", max(0.45, stop_m + 0.18))), 4)
        raw_xy = item.get("stop_xy")
        raw_syaw = item.get("stop_yaw")
        if (isinstance(raw_xy, (list, tuple)) and len(raw_xy) == 2
                and all(finite(v) for v in raw_xy)):
            stop_x, stop_y = float(raw_xy[0]), float(raw_xy[1])
            stop_yaw = float(raw_syaw) if finite(raw_syaw) else yaw
        else:
            stop_x = wx - math.cos(yaw) * stop_m
            stop_y = wy - math.sin(yaw) * stop_m
            stop_yaw = yaw
        cx, cy = math.cos(stop_yaw), math.sin(stop_yaw)
        obs_lead = max(0.22, observe_m - max(0.0, stop_m))
        obs_x = stop_x - cx * obs_lead
        obs_y = stop_y - cy * obs_lead
        nx, ny = -cy, cx
        half_w = 0.22
        out = dict(item)
        out.update(
            {
                "key": key,
                "source": src,
                "waypoint": wp,
                "label": str(item.get("label") or f"路口 {wp}"),
                "axis": axis,
                "stop_m": stop_m,
                "observe_m": observe_m,
                "enabled": bool(item.get("enabled", True)),
                "calibrated": bool(item.get("calibrated", False)),
                "loops": list(item.get("loops") or ["global"]),
                "source_xy": [round(sx, 4), round(sy, 4)],
                "waypoint_xy": [round(wx, 4), round(wy, 4)],
                "yaw": round(yaw, 5),
                "stop_yaw": round(stop_yaw, 5),
                "stop_xy": [round(stop_x, 4), round(stop_y, 4)],
                "observe_xy": [round(obs_x, 4), round(obs_y, 4)],
                "line_p1": [round(stop_x + nx * half_w, 4), round(stop_y + ny * half_w, 4)],
                "line_p2": [round(stop_x - nx * half_w, 4), round(stop_y - ny * half_w, 4)],
                "live_color": (live_colors or {}).get(axis, "unknown"),
            }
        )
        return out

    def get_traffic_checkpoints(self) -> dict[str, Any]:
        doc = self._read_checkpoints_doc()
        live_colors: dict[str, str] = {}
        for vid in ("wheeltec-01", "wheeltec-02"):
            st = self.get_control_state(vid)
            lamps = st.get("signal_lamps") if st.get("connected") else None
            if isinstance(lamps, dict) and lamps.get("age_ms") is not None:
                live_colors = {"h": lamps.get("h", "unknown"), "v": lamps.get("v", "unknown")}
                break
        if not live_colors:
            sig = self._traffic_signal.snapshot()
            if sig.get("has_sample") and not sig.get("stale"):
                live_colors = {"h": sig.get("active_h", "unknown"), "v": sig.get("active_v", "unknown")}
        enriched = [self._enrich_checkpoint(item, live_colors) for item in doc.get("checkpoints", [])]
        return {
            "ok": True,
            "version": int(doc.get("version", 1)),
            "network_id": self._map_store.graph.id,
            "default_observe_m": float(doc.get("default_observe_m", 0.45)),
            "default_stop_m": float(doc.get("default_stop_m", 0.27)),
            "live_colors": live_colors,
            "checkpoints": enriched,
        }

    def save_traffic_checkpoints(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise ValueError("参数须为 JSON 对象")
        doc = self._read_checkpoints_doc()
        existing = {str(c.get("key") or f"{c['source']}:{c['waypoint']}"): dict(c) for c in doc.get("checkpoints", [])}
        by_wp = {int(c["waypoint"]): str(c.get("key") or f"{c['source']}:{c['waypoint']}") for c in doc.get("checkpoints", [])}
        incoming = payload.get("checkpoints")
        if not isinstance(incoming, list) or not incoming:
            raise ValueError("checkpoints 不能为空")
        for patch in incoming:
            if not isinstance(patch, dict):
                raise ValueError("检查点条目格式无效")
            key = str(patch.get("key") or "").strip()
            if not key and patch.get("waypoint") is not None:
                key = by_wp.get(int(patch["waypoint"]), "")
            if key not in existing:
                continue
            item = existing[key]
            if "stop_m" in patch:
                val = patch["stop_m"]
                if not finite(val) or not -0.60 <= float(val) <= 0.80:
                    raise ValueError(f"路口 {key} 停止线距离须在 -0.60 ~ 0.80 m 之间")
                item["stop_m"] = round(float(val), 4)
            if "stop_xy" in patch:
                raw_xy = patch["stop_xy"]
                if raw_xy is None:
                    item.pop("stop_xy", None)
                    item.pop("stop_yaw", None)
                elif isinstance(raw_xy, (list, tuple)) and len(raw_xy) == 2 and all(finite(v) for v in raw_xy):
                    item["stop_xy"] = [round(float(raw_xy[0]), 4), round(float(raw_xy[1]), 4)]
                    if finite(patch.get("stop_yaw")):
                        item["stop_yaw"] = round(float(patch["stop_yaw"]), 5)
                else:
                    raise ValueError(f"路口 {key} stop_xy 格式无效")
            if "observe_m" in patch:
                obs = patch["observe_m"]
                if not finite(obs) or not 0.20 <= float(obs) <= 1.40:
                    raise ValueError(f"路口 {key} 观察距离须在 0.20 ~ 1.40 m 之间")
                item["observe_m"] = round(float(obs), 4)
            if "enabled" in patch:
                if type(patch["enabled"]) is not bool:
                    raise ValueError(f"路口 {key} enabled 须为布尔值")
                item["enabled"] = patch["enabled"]
            if "calibrated" in patch and type(patch["calibrated"]) is bool:
                item["calibrated"] = patch["calibrated"]
            if "label" in patch and isinstance(patch["label"], str) and patch["label"].strip():
                item["label"] = patch["label"].strip()[:32]
            existing[key] = item

        ordered = [existing[str(c.get("key") or f"{c['source']}:{c['waypoint']}")] for c in doc.get("checkpoints", [])]
        new_doc = {
            "version": int(doc.get("version", 1)),
            "network_id": self._map_store.graph.id,
            "default_observe_m": float(doc.get("default_observe_m", 0.45)),
            "default_stop_m": float(doc.get("default_stop_m", 0.27)),
            "checkpoints": ordered,
        }
        cfg_path = self._checkpoints_file()
        cfg_path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=cfg_path.parent, delete=False, suffix=".tmp") as tmp:
            json.dump(new_doc, tmp, ensure_ascii=False, indent=2)
            tmp.write("\n")
            tmp_path = Path(tmp.name)
        tmp_path.replace(cfg_path)

        # Best-effort sync to online vehicles without breaking file persistence.
        stops_map = {
            c["key"]: {
                "stop_m": c["stop_m"],
                "observe_m": c["observe_m"],
                "enabled": c["enabled"],
                **({"stop_xy": c["stop_xy"]} if isinstance(c.get("stop_xy"), list) else {}),
            }
            for c in ordered
        }
        sync_status: dict[str, dict[str, Any]] = {}
        for vid in ("wheeltec-01", "wheeltec-02"):
            cur = self.get_control_state(vid)
            if not cur.get("connected"):
                sync_status[vid] = {"synced": False, "status": "offline", "detail": "离线，下次连接自动生效"}
                continue
            if cur.get("network_id") != self._map_store.graph.id:
                sync_status[vid] = {"synced": False, "status": "network_mismatch", "detail": "路网版本不一致，未下发"}
                continue
            if not cur.get("motion_enabled") or not cur.get("stop_id"):
                sync_status[vid] = {"synced": False, "status": "readonly", "detail": "只读模式，未下发"}
                continue
            try:
                prev_seq = getattr(self, "_checkpoint_sync_seq", 0)
                seq = max(prev_seq + 1, int(time.time() * 1000) * 1000)
                self._checkpoint_sync_seq = seq
                reply = self.control_vehicle(
                    vid,
                    "traffic_lights",
                    {
                        "vehicle_id": vid,
                        "checkpoint_stops": stops_map,
                        "stop_id": cur["stop_id"],
                        "sequence": seq,
                        "input_source": "ui_button",
                    },
                )
                if reply.get("ok"):
                    sync_status[vid] = {"synced": True, "status": "synced", "detail": "已实时同步到车端"}
                else:
                    reason = str(reply.get("reason") or "rejected")
                    if reason == "invalid_light_config":
                        sync_status[vid] = {
                            "synced": False,
                            "status": "legacy_car_reconnect_needed",
                            "detail": "配置已保存，当前在线车端为旧版进程，重连车辆后生效",
                        }
                    else:
                        sync_status[vid] = {"synced": False, "status": reason, "detail": f"配置已保存，车端暂未同步 ({reason})"}
            except Exception as exc:
                sync_status[vid] = {"synced": False, "status": "error", "detail": f"配置已保存，同步异常: {exc}"}

        self._emit_log("info", "traffic_signal", f"已保存红绿灯停止线配置 ({len(ordered)} 个路口)")
        result = self.get_traffic_checkpoints()
        result["sync_status"] = sync_status
        return result

    def _teaching_dir(self) -> Path:
        return PROJECT_ROOT / "test" / "小车测试"

    def list_teaching_files(self) -> dict[str, Any]:
        tdir = self._teaching_dir()
        files = []
        if tdir.is_dir():
            for p in sorted(tdir.glob("*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
                try:
                    data = json.loads(p.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    continue
                if not isinstance(data, dict):
                    continue
                if data.get("kind") != "teaching" and not isinstance(data.get("frames"), list):
                    continue
                frames = data.get("frames") if isinstance(data.get("frames"), list) else []
                marks = data.get("marks") if isinstance(data.get("marks"), list) else []
                files.append(
                    {
                        "name": p.name,
                        "mtime": datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M"),
                        "frames_count": len(frames),
                        "marks_count": len(marks),
                        "route_name": str(data.get("route_name") or ""),
                    }
                )
        return {"ok": True, "dir": str(tdir.relative_to(PROJECT_ROOT)), "files": files}

    def calibrate_traffic_checkpoints(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            raise ValueError("参数须为 JSON 对象")
        data = payload.get("teaching_data")
        if data is None:
            filename = str(payload.get("filename") or "").strip()
            if not filename or "/" in filename or "\\" in filename or ".." in filename:
                raise ValueError("请提供有效的录制文件名或上传 JSON")
            target = (self._teaching_dir() / filename).resolve()
            if target.parent != self._teaching_dir().resolve() or not target.is_file():
                raise ValueError(f"未找到录制文件: {filename}")
            data = json.loads(target.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("录制 JSON 格式无效")
        if data.get("frame") is not None and data.get("frame") != "map":
            raise ValueError(f"录制坐标系须为 map（当前为 {data.get('frame')}）")
        if data.get("network_id") and data.get("network_id") != self._map_store.graph.id:
            raise ValueError(f"录制路网版本 ({data.get('network_id')}) 与当前路网 ({self._map_store.graph.id}) 不匹配")
        frames = data.get("frames") if isinstance(data.get("frames"), list) else []
        marks = data.get("marks") if isinstance(data.get("marks"), list) else []
        if not marks:
            return {
                "ok": False,
                "reason": "no_marks",
                "detail": "该录制文件不含手柄 X 键打点（marks 为空），请先在手动驾驶页开启录制并在各路口停止线处按手柄 X 键打点",
                "matched": [],
                "unmatched": [],
                "checkpoints": self.get_traffic_checkpoints()["checkpoints"],
            }

        # Extract pose for each mark
        cur = self.get_traffic_checkpoints()
        cps = cur["checkpoints"]
        matched: list[dict[str, Any]] = []
        unmatched: list[dict[str, Any]] = []
        best_by_key: dict[str, dict[str, Any]] = {}

        for m_idx, mark in enumerate(marks):
            if not isinstance(mark, dict):
                continue
            pose_x = mark.get("x")
            pose_y = mark.get("y")
            pose_yaw = mark.get("yaw")
            if not (finite(pose_x) and finite(pose_y)):
                frame = None
                idx = mark.get("index")
                if isinstance(idx, int) and 0 <= idx < len(frames):
                    frame = frames[idx]
                elif mark.get("time_ms") is not None and frames:
                    t_ms = mark["time_ms"]
                    frame = min(frames, key=lambda f: abs((f.get("time_ms") or 0) - t_ms))
                if isinstance(frame, dict) and finite(frame.get("x")) and finite(frame.get("y")):
                    pose_x, pose_y, pose_yaw = frame["x"], frame["y"], frame.get("yaw")
            if not (finite(pose_x) and finite(pose_y)):
                unmatched.append({"mark_index": m_idx, "note": str(mark.get("note") or ""), "reason": "无有效位姿"})
                continue
            x, y = float(pose_x), float(pose_y)
            best = None
            for cp in cps:
                wx, wy = cp["waypoint_xy"]
                yaw = float(cp["yaw"])
                cx, cy = math.cos(yaw), math.sin(yaw)
                # Longitudinal distance along approach lane to waypoint (>0 means before waypoint)
                long_m = (wx - x) * cx + (wy - y) * cy
                # Lateral offset perpendicular to lane
                lat_m = -(x - wx) * cy + (y - wy) * cx
                dist_wp = math.hypot(wx - x, wy - y)
                if dist_wp > 0.85 or abs(lat_m) > 0.45 or not (-0.25 <= long_m <= 0.75):
                    continue
                yaw_diff_deg = None
                if finite(pose_yaw):
                    yaw_diff_deg = round(abs(math.degrees(wrap_angle(float(pose_yaw) - yaw))), 1)
                    if yaw_diff_deg > 65.0:
                        continue
                score = abs(lat_m) + 0.35 * abs(long_m - 0.20)
                if best is None or score < best[0]:
                    best = (score, cp, long_m, lat_m, yaw_diff_deg)
            if best is None:
                unmatched.append(
                    {
                        "mark_index": m_idx,
                        "note": str(mark.get("note") or ""),
                        "mark_xy": [round(x, 4), round(y, 4)],
                        "reason": "未匹配到附近红绿灯路口（距路口>0.85m或航向不符）",
                    }
                )
                continue
            _, cp, long_m, lat_m, yaw_diff_deg = best
            clamped = round(max(-0.60, min(0.80, long_m)), 2)
            rec = {
                "mark_index": m_idx,
                "note": str(mark.get("note") or f"标记 {m_idx + 1}"),
                "key": cp["key"],
                "waypoint": cp["waypoint"],
                "label": cp["label"],
                "old_stop_m": cp["stop_m"],
                "stop_m": clamped,
                "raw_long_m": round(long_m, 4),
                "lateral_m": round(lat_m, 4),
                "yaw_diff_deg": yaw_diff_deg,
                "mark_xy": [round(x, 4), round(y, 4)],
            }
            matched.append(rec)
            # Keep the latest mark per junction
            best_by_key[cp["key"]] = rec

        preview_patches = [
            {"key": k, "stop_m": r["stop_m"], "stop_xy": None, "calibrated": True}
            for k, r in best_by_key.items()
        ]
        if payload.get("apply") is True and preview_patches:
            saved = self.save_traffic_checkpoints({"checkpoints": preview_patches})
            saved["matched"] = matched
            saved["unmatched"] = unmatched
            saved["applied"] = True
            return saved

        preview_cps = []
        for cp in cps:
            if cp["key"] in best_by_key:
                upd = dict(cp)
                upd["stop_m"] = best_by_key[cp["key"]]["stop_m"]
                upd.pop("stop_xy", None)
                upd.pop("stop_yaw", None)
                upd["calibrated"] = True
                preview_cps.append(self._enrich_checkpoint(upd, cur.get("live_colors")))
            else:
                preview_cps.append(cp)
        return {
            "ok": True,
            "applied": False,
            "matched": matched,
            "unmatched": unmatched,
            "checkpoints": preview_cps,
        }

    def _describe_pose_for_unified(self, snap: dict[str, Any]) -> dict[str, Any]:
        conn = snap["connection"]
        mode = conn["source_mode"]
        is_live = mode == "live_ssh"
        raw = snap["telemetry"]["raw_odom"]
        flt = snap["telemetry"]["filtered_odom"]
        preview = snap.get("map_pose_preview")

        if preview and preview.get("synthetic") and conn.get("stream_open"):
            return {
                "pose_source": "synthetic_map_preview",
                "pose_source_label": "离线模拟环线预览 (非实车 · 仅沙盘几何推演)",
                "is_fused": False,
                "map_localized": False,
                "map_pose": None,
                "synthetic_map_preview": {
                    "frame_id": "map",
                    "x_m": preview["x_m"],
                    "y_m": preview["y_m"],
                    "yaw_rad": preview["yaw_rad"],
                    "from_node": preview["from_node"],
                    "to_node": preview["to_node"],
                },
                "local_odom": raw["data"],
            }
        if flt["data"] is not None:
            prefix = "" if is_live else "[非实车流] "
            return {
                "pose_source": "fused_odom_combined",
                "pose_source_label": f"{prefix}局部融合里程计 /odom_combined (ekf_filter_node · 非全局地图定位)",
                "is_fused": True,
                "map_localized": False,
                "map_pose": None,
                "synthetic_map_preview": None,
                "local_odom": {
                    **flt["data"],
                    "source_topic": "/odom_combined",
                    "publisher_node": "ekf_filter_node",
                    "age_ms": flt.get("age_ms"),
                },
            }
        if raw["data"] is not None:
            prefix = "" if is_live else "[回放/模拟] "
            return {
                "pose_source": "raw_odom",
                "pose_source_label": f"{prefix}原始底盘里程计 /odom (wheeltec_robot · 非EKF融合 · 非地图定位)",
                "is_fused": False,
                "map_localized": False,
                "map_pose": None,
                "synthetic_map_preview": None,
                "local_odom": {
                    **raw["data"],
                    "source_topic": "/odom",
                    "publisher_node": "wheeltec_robot",
                    "age_ms": raw.get("age_ms"),
                },
            }
        return {
            "pose_source": "none",
            "pose_source_label": "无有效位姿 (离线或已按门禁清值)",
            "is_fused": False,
            "map_localized": False,
            "map_pose": None,
            "synthetic_map_preview": None,
            "local_odom": None,
        }

    def build_unified_fleet_snapshot(self) -> dict[str, Any]:
        """Vehicle-agnostic normalized snapshot aligned with upstream `app_web` / `app_3_4`."""
        now = datetime.now().astimezone()
        map_meta = self._map_store.bundle["map_meta"]
        sig = self._traffic_signal.snapshot()
        vehicles_out: list[dict[str, Any]] = []

        for meta in VEHICLE_CATALOG:
            snap = self.get_vehicle_snapshot(meta.vehicle_id)
            conn = snap["connection"]
            volt = snap["telemetry"]["voltage"]
            diag = snap["telemetry"]["diagnostics"]
            is_live = conn["source_mode"] == "live_ssh"
            live_online = bool(is_live and conn.get("telemetry_online"))
            volt_v = volt["value_v"]
            battery_mv = round(float(volt_v) * 1000) if volt_v is not None else None
            pose_info = self._describe_pose_for_unified(snap)
            control = self.get_control_state(meta.vehicle_id)
            simulated = bool(control.get("simulated"))
            bridge = self._bridges[meta.vehicle_id]
            if control["connected"]:
                is_live = not simulated
                live_online = True
                volt_v, battery_mv = control["battery_voltage"], control["battery_mv"]
                volt = _voltage_channel_payload(volt_v, "ok" if volt_v else "unavailable",
                                                control.get("voltage_level", ""), None, [])
                pose_info = dict(pose_source=control["pose"]["source"] if control["pose"] else "none",
                                 map_localized=bool(control["pose"]), map_pose=control["pose"])
                conn = dict(conn, source_mode="simulation" if simulated else "cruise_http",
                            provenance_badge="隔离模拟" if simulated else "车端巡航节点")
                diag = dict(diag, link=dict(category="ok", category_label=conn["provenance_badge"],
                                           code="connected", detail=control.get("state", "")))

            vehicles_out.append(
                {
                    "number": meta.sandtable_number,
                    "display_number": meta.display_number,
                    "sandtable_number": meta.sandtable_number,
                    "sandtable_label": meta.sandtable_label,
                    "physical_number": meta.physical_number,
                    "physical_label": meta.physical_label,
                    "mapping_label": meta.mapping_label,
                    "id": meta.vehicle_id,
                    "vehicle_id": meta.vehicle_id,
                    "name": meta.display_name,
                    "display_name": meta.display_name,
                    "legacy_alias": meta.legacy_alias,
                    "domain_id": meta.domain_id,
                    "board_sn": meta.board_sn,
                    "kinematics": ("ackermann_guarded_reverse" if "reverse_keyboard" in control
                                   else "ackermann_forward_only"),
                    "kinematics_label": meta.kinematics,
                    "control": control,
                    "simulated": simulated,
                    "transport": "http",
                    "transport_label": "隔离模拟" if simulated else "巡航 HTTP",
                    "endpoint": f"{bridge.host}:{bridge.port}",
                    "host_key_alias": meta.host_key_alias,
                    "online": live_online,
                    "ssh_connected": bool(conn.get("ssh_connected")),
                    "stream_open": bool(conn.get("stream_open")),
                    "is_live_vehicle": is_live,
                    "source_mode": conn["source_mode"],
                    "provenance_badge": conn["provenance_badge"],
                    "battery": {
                        "chemistry": "3S_LiPo",
                        "voltage_v": volt_v,
                        "battery_voltage": volt_v,
                        "battery_mv": battery_mv,
                        "battery_label": f"{volt_v:.2f} V" if volt_v is not None else "--",
                        "health_level": volt["health_level"],
                        "health_label": volt["health_label"],
                        "age_ms": volt["age_ms"],
                        "status": volt["status"],
                        "cleared": volt["cleared"],
                        "thresholds_v": volt["thresholds_3s_v"],
                    },
                    "pose": pose_info,
                    "link_diagnostics": {
                        "category": diag["link"]["category"],
                        "category_label": diag["link"]["category_label"],
                        "code": diag["link"]["code"],
                        "detail": diag["link"]["detail"],
                        "counters": diag["counters"],
                    },
                    "traffic_gate": sig["safety_gate"],
                    "safety": {
                        "readonly": not control["motion_enabled"],
                        "motion_enabled": control["motion_enabled"],
                        "motion_locked": not control["ready"],
                        "nav2_locked": True,
                        "cruise_locked": not control["ready"],
                        "lock_reason": None if control["ready"] else (
                            control.get("block") or control.get("reason") or control["state"]),
                    },
                }
            )

        online_count = sum(1 for item in vehicles_out if item["online"])
        has_live = any(v["online"] and v["is_live_vehicle"] for v in vehicles_out)
        enabled = any(v["control"]["motion_enabled"] for v in vehicles_out)
        mode = ("实车控制" if enabled else "实车只读") if has_live else ("隔离模拟" if online_count else "未连接")
        return {
            "schema_version": "unified.fleet.snapshot.v1",
            "generated_at": now.isoformat(timespec="seconds"),
            "generated_at_label": now.strftime("%H:%M:%S"),
            "timestamp_unix": round(time.time(), 3),
            "observed_mono_us": time.monotonic_ns() // 1_000,
            "backend": {
                "service": "wheeltec_web_dev_console",
                "role": "app_3_4",
                "adapter": self.adapter_name,
                "upstream_alignment": "lxc331/intelligent_car@e49a08a (app_web + app_3_4)",
                "numbers": [3, 4],
                "mode": "control",
                "live_vehicle_enabled": has_live,
            },
            "sandbox": {
                "project_id": map_meta["project_id"],
                "frame_id": map_meta["frame_id"],
                "map_version": map_meta["map_version"],
                "resolution_m": map_meta["resolution_m"],
                "origin": [map_meta["origin_x_m"], map_meta["origin_y_m"], map_meta["origin_yaw_rad"]],
                "width": map_meta["width_px"],
                "height": map_meta["height_px"],
                "localization_verified": map_meta["localization_verified"],
            },
            "fleet_mapping": [
                {
                    "sandtable_number": m.sandtable_number,
                    "display_number": m.display_number,
                    "sandtable_label": m.sandtable_label,
                    "physical_number": m.physical_number,
                    "physical_label": m.physical_label,
                    "mapping_label": m.mapping_label,
                    "vehicle_id": m.vehicle_id,
                    "legacy_alias": m.legacy_alias,
                    "domain_id": m.domain_id,
                    "board_sn": m.board_sn,
                }
                for m in VEHICLE_CATALOG
            ],
            "vehicles": vehicles_out,
            "traffic_signal": sig,
            "safety": {
                "mode": mode,
                "readonly": not enabled,
                "motion_enabled": enabled,
                "any_vehicle_ready": any(v["control"]["ready"] for v in vehicles_out),
                "motion_ready": all(v["control"]["ready"] for v in vehicles_out),
                "all_motion_endpoints_http_423": False,
                "traffic_default_prohibit": sig["safety_gate"]["default_prohibit"],
                "traffic_gate_action": sig["safety_gate"]["action"],
            },
            "system": {
                "vehicle_count": len(vehicles_out),
                "online_count": online_count,
                "map_count": 1,
                "config_ok": True,
            },
            "upstream_endpoints": {
                "unified_snapshot": "/api/v1/fleet/snapshot",
                "app_web_fleet": "/api/fleet",
                "app_web_poses": "/api/fleet/poses",
                "app_web_sandbox_state": "/api/sandbox/state",
            },
        }

    def build_upstream_app_fleet(self, requested_vehicle: str | None = None) -> dict[str, Any]:
        """Direct `GET /api/fleet` payload compatible with `app_web` (`app_3_4` `legacyBaseUrl`)."""
        unified = self.build_unified_fleet_snapshot()
        vehicles: list[dict[str, Any]] = []
        control_map: dict[str, dict[str, Any]] = {}

        for item in unified["vehicles"]:
            is_live_ok = bool(item["online"])
            ssh_ok = bool(item["ssh_connected"])
            volt_v = item["battery"]["voltage_v"] if is_live_ok else None
            volt_mv = item["battery"]["battery_mv"] if is_live_ok else None
            bridge = self._bridges[item["id"]]
            ros_reachable: bool | None = True if is_live_ok else (False if not ssh_ok else None)
            ros_label = (
                "ROS 2 只读流在线"
                if is_live_ok
                else ("SSH 已核验 · 待启动流" if ssh_ok else "未连接")
            )
            if item["simulated"]:
                ros_reachable, ros_label = False, "隔离模拟 · 无 ROS"
            elif item["control"]["connected"]:
                ros_label = "巡航节点在线"
            entry = {
                "number": item["number"],
                "display_number": item["display_number"],
                "id": item["id"],
                "name": item["name"],
                "physical_number": item["physical_number"],
                "physical_label": item["physical_label"],
                "mapping_label": item["mapping_label"],
                "legacy_alias": item["legacy_alias"],
                "domain_id": item["domain_id"],
                "board_sn": item["board_sn"],
                "kinematics": item["kinematics"],
                "simulated": item["simulated"],
                "transport": item["transport"],
                "transport_label": item["transport_label"],
                "endpoint": item["endpoint"],
                "host": bridge.host,
                "wifi_host": "",
                "sta_host": bridge.host,
                "ssid": "",
                "ws_port": 0,
                "http_port": bridge.port,
                "ros_reachable": ros_reachable,
                "camera_reachable": False,
                "checked_at": unified["generated_at"],
                "online": is_live_ok,
                "ros_label": ros_label,
                "camera_label": "未接入图传",
                "control_connected": item["control"]["connected"],
                "battery_mv": volt_mv,
                "battery_voltage": volt_v,
                "battery_label": f"{volt_v:.2f} V" if volt_v is not None else "--",
                "battery_chemistry": "3S_LiPo",
                "battery_health_level": item["battery"]["health_level"] if is_live_ok else "cleared",
                "pose_source": item["pose"]["pose_source"],
                "motion_locked": item["safety"]["motion_locked"],
            }
            vehicles.append(entry)
            control_map[item["id"]] = item["control"]

        if requested_vehicle == "all":
            selected: dict[str, Any] = {
                "id": "all",
                "name": "3、4 号旧车组",
                "transport": "mixed",
                "transport_label": "WHEELTEC 巡航组",
                "endpoint": f"{len(vehicles)} 台配置旧车",
                "online": any(v["online"] for v in vehicles),
                "ros_reachable": any(v["ros_reachable"] is True for v in vehicles),
                "camera_reachable": False,
                "ros_label": f"{sum(1 for v in vehicles if v['ros_reachable'] is True)} 路可达",
                "camera_label": "0 路可达",
                "battery_voltage": None,
                "battery_mv": None,
                "battery_label": "--",
            }
        else:
            selected = next((dict(v) for v in vehicles if v["id"] == requested_vehicle), dict(vehicles[0]))

        return {
            "generated_at": unified["generated_at"],
            "generated_at_label": unified["generated_at_label"],
            "source": {"label": "WHEELTEC 控制网关 (app_3_4 兼容)", "mode": "control"},
            "selected_vehicle_id": selected["id"],
            "vehicle": selected,
            "vehicles": vehicles,
            "control": control_map,
            "system": {
                "config_ok": True,
                "map_count": 1,
                "vehicle_count": len(vehicles),
                "online_count": sum(1 for v in vehicles if v["online"]),
            },
            "safety": unified["safety"],
            "events": [
                {
                    "time": unified["generated_at_label"],
                    "level": "success" if any(v["online"] for v in vehicles) else "muted",
                    "title": "3、4 号车控制网关",
                    "detail": (
                        f"{vehicles[0]['name']} {vehicles[0]['ros_label']} · "
                        f"{vehicles[1]['name']} {vehicles[1]['ros_label']}"
                    ),
                }
            ],
        }

    def build_upstream_fleet_poses(self, *, include_sim: bool = False) -> dict[str, Any]:
        """Only fresh map localization, plus explicit synthetic previews on request."""
        map_meta = self._map_store.bundle["map_meta"]
        poses = []
        now_mono = time.monotonic_ns()
        for meta in VEHICLE_CATALOG:
            pose = self.get_control_state(meta.vehicle_id).get("pose")
            if pose:
                poses.append({"vehicle_id": meta.vehicle_id, "number": meta.sandtable_number,
                              "display_number": meta.display_number, **pose})
        if include_sim and not poses:
            for meta in VEHICLE_CATALOG:
                snap = self.get_vehicle_snapshot(meta.vehicle_id)
                preview = snap.get("map_pose_preview")
                if (
                    snap["connection"]["source_mode"] == "sim_loop4"
                    and snap["connection"]["stream_open"]
                    and preview
                    and preview.get("synthetic")
                ):
                    with self._lock:
                        updated_ns = self._sim_pose_mono_ns.get(meta.vehicle_id, now_mono)
                    age_ms = max(0, (now_mono - updated_ns) // 1_000_000)
                    if age_ms < 2000:
                        poses.append(
                            {
                                "vehicle_id": meta.vehicle_id,
                                "x": round(float(preview["x_m"]), 4),
                                "y": round(float(preview["y_m"]), 4),
                                "yaw": round(float(preview["yaw_rad"]), 4),
                                "age_ms": int(age_ms),
                            }
                        )
        return {
            "project_id": map_meta["project_id"],
            "frame_id": map_meta["frame_id"],
            "vehicles": poses,
        }

    def control_vehicle(self, vehicle_id: str, command: str, payload: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        if command in ("press", "teleop") and payload.get("input_source") == "gamepad":
            current = self.get_control_state(vehicle_id)
            limit = current.get("gamepad_limit")
            if command != "press" or not finite(limit) or limit <= 0:
                return dict(current, ok=False, reason="invalid_gamepad")
            validate_gamepad_press(payload, current.get("reverse_gamepad", current.get("reverse_keyboard", False)))
            if payload.get("speed", 0) > limit + 1e-6:
                return dict(current, ok=False, reason="invalid_gamepad")
        if command == "press":
            speed = payload.get("speed", 0.06)
            if not finite(speed) or speed <= 0:
                raise ValueError("遥控速度须为正数")
            if speed > MANUAL_LIMIT:
                current = self.get_control_state(vehicle_id)
                if (not current.get("connected") or speed not in MANUAL_TRIALS
                        or current.get("manual_trial") != speed or payload.get("keys") != ["w"]
                        or not payload.get("stop_id") or type(payload.get("sequence")) is not int):
                    return dict(current, ok=False, reason="manual_trial_locked")
        if command == "teleop" and payload.get("deadman") is True:
            speed = payload.get("linear_x")
            if not finite(speed) or not 0 <= speed <= MANUAL_LIMIT:
                raise ValueError("普通遥控只接受 0 至 0.15 m/s")
        if command == "cruise_profile":
            current = self.get_control_state(vehicle_id)
            if not current.get("connected"):
                return current
            if not current.get("stop_id") or payload.get("stop_id") != current["stop_id"]:
                return dict(current, ok=False, reason="stale_control")
            if (current.get("mode") != "cruising" or not current.get("cruise_speed_adjustable")
                    or current.get("paused") or current.get("fleet_cruise") or current.get("demo_run")
                    or current.get("red_demo_250")):
                return dict(current, ok=False, reason="cruise_profile_locked")
            try:
                validate_cruise_profile(payload.get("cruise_speed"), payload.get("turn_speed"),
                                        default=current.get("cruise_default"), turn_default=current.get("turn_default"),
                                        trial=current.get("active_trial"))
            except ValueError as exc:
                return dict(current, ok=False, reason=str(exc))
        if command == "traffic_lights":
            current = self.get_control_state(vehicle_id)
            if not current.get("connected"):
                return current
            if not current.get("stop_id") or payload.get("stop_id") != current["stop_id"]:
                return dict(current, ok=False, reason="stale_control")
            position_only = "checkpoint_stops" in payload and "enabled" not in payload
            if not current.get("traffic_light_configurable") and not position_only:
                return dict(current, ok=False, reason=current.get("traffic_light_block") or current.get("block")
                            or ("monitor_only" if not current.get("motion_enabled") else "stop_before_light_change"))
            if payload.get("enabled") is False:
                payload = {key: value for key, value in payload.items() if key != "stop_m"}
        if command == "obstacle_stop":
            current = self.get_control_state(vehicle_id)
            if not current.get("connected"):
                return current
            if not current.get("motion_enabled"):
                return dict(current, ok=False, reason="monitor_only")
            if not current.get("stop_id") or payload.get("stop_id") != current["stop_id"]:
                return dict(current, ok=False, reason="stale_control")
            stop_m = payload.get("stop_m")
            if not finite(stop_m) or not 0.18 <= stop_m <= 0.80:
                return dict(current, ok=False, reason="invalid_obstacle_stop")
        if command == "red_bypass_296":
            current = self.get_control_state(vehicle_id)
            if not current.get("connected"):
                return current
            if not current.get("motion_enabled"):
                return dict(current, ok=False, reason="monitor_only")
            if not current.get("stop_id") or payload.get("stop_id") != current["stop_id"]:
                return dict(current, ok=False, reason="stale_control")
            enabled = payload.get("enabled", True)
            if type(enabled) is not bool:
                return dict(current, ok=False, reason="invalid_red_bypass")
        if command in ("cruise_start", "route_list", "route_save", "route_load"):
            current = self.get_control_state(vehicle_id)
            if not current.get("connected"):
                return current
            network = self._map_store.graph.id
            if (current.get("network_id") != network
                    or payload.get("network_id", network if command == "cruise_start" else None) != network):
                return dict(current, ok=False, reason="route_network_mismatch")
            if command == "cruise_start":
                if current.get("running"):
                    return dict(current, ok=False, reason="车辆正在运行，请先停车")
                single_lap = payload.get("single_lap", False)
                if type(single_lap) is not bool or (single_lap and (
                        "stop_at_lap" not in current or not current.get("route_closed"))):
                    return dict(current, ok=False, reason="single_lap_unavailable")
                standard_loop = (not current.get("route_edits")
                                 and current.get("route_nodes") == self._map_store.bundle["presets"][0]["nodes"])
                default = current.get("cruise_default", CRUISE_DEFAULT)
                active_c = current.get("cruise_speed", default)
                speed = payload.get("cruise_speed", active_c if finite(active_c) else default)
                turn_default = current.get("turn_default", min(default, .08))
                active_t = current.get("turn_speed", turn_default)
                turn = payload.get("turn_speed", min(speed, active_t if finite(active_t) else turn_default) if finite(speed) else None)
                normal = (speed, turn) == (default, turn_default)
                try:
                    validate_cruise_profile(speed, turn, default=default, turn_default=turn_default,
                                            trial=current.get("cruise_trial"))
                except ValueError as exc:
                    return dict(current, ok=False, reason=str(exc))
                if (not current.get("cruise_speed_adjustable") and (speed != default or turn != turn_default)
                        or payload.get("fleet") and (not current.get("route_closed") or single_lap)):
                    return dict(current, ok=False, reason="cruise_profile_locked")
                if not current.get("stop_id") or payload.get("stop_id") != current["stop_id"]:
                    return dict(current, ok=False, reason="stale_control")
                demo = payload.get("red_demo_250", False)
                if type(demo) is not bool or (demo and not (
                        vehicle_id == "wheeltec-02" and single_lap and standard_loop and normal
                        and current.get("red_demo_250_available") and current.get("traffic_lights")
                        and payload.get("stop_id") == current.get("stop_id"))):
                    return dict(current, ok=False, reason="red_demo_unavailable")
                payload = {**payload, "network_id": network}
            elif command in ("route_save", "route_load"):
                name = payload.get("name")
                if isinstance(name, str) and name.strip().startswith(
                        "【2 号】" if vehicle_id == "wheeltec-01" else "【1 号】"):
                    return dict(current, ok=False, reason="车贴与专用路线不匹配")
                if current.get("route_block", "route_unavailable"):
                    return dict(current, ok=False, reason=current.get("route_block") or "route_unavailable")
                if not payload.get("stop_id"):
                    return dict(current, ok=False, reason="stale_control")
                plan = self._map_store.graph.plan(payload.get("nodes"), edits=payload.get("edits"))
                if plan["edits"] and "route_edits" not in current:
                    return dict(current, ok=False, reason="route_edits_unavailable")
                if command == "route_load" and plan["blocked"]:
                    return dict(current, ok=False, reason="，".join(plan["blocked"]))
        if payload.get("vehicle_id", vehicle_id) != vehicle_id:
            raise ValueError("vehicle_id mismatch")
        if command == "servo":
            return {"ok": False, "vehicle_id": vehicle_id, "reason": "本车没有夹爪或升降臂接口",
                    "error": "unsupported_servo", "executed": False, "motion_sent": False}
        # A single-car trial must not race a second start. Do not hold a lock
        # over network I/O; STOP, release and heartbeat never enter this gate.
        token = object()
        moving = command in ("cruise_start", "press") or (
            command == "teleop" and payload.get("deadman") and payload.get("linear_x"))
        if moving:
            trial = (command == "press" and payload.get("speed", 0.06) > MANUAL_LIMIT)
            blocked = False
            with self._lock:
                other = [b.state() for vid, b in self._bridges.items() if vid != vehicle_id]
                if (any(vid != vehicle_id and (trial or pending_trial)
                        for vid, pending_trial in self._pending_motion.values())
                        or any(s.get("running") and (
                            trial or s.get("manual_trial_active")
                            or (s.get("mode") != "cruising" and (s.get("linear_x") or 0) > MANUAL_LIMIT)
                        ) for s in other)):
                    blocked = True
                else:
                    self._pending_motion[token] = (vehicle_id, trial)
            if blocked:
                self._emit_log(
                    "warn",
                    "reserved_control",
                    f"拒绝 {command} · 另一辆车处于手动高速试验或并发试验冲突 (single_vehicle_trial)",
                    vehicle_id,
                )
                return dict(self.get_control_state(vehicle_id), ok=False, reason="single_vehicle_trial")
        try:
            result = dict(self._bridges[vehicle_id].send(command, payload), display_number=meta.display_number)
        finally:
            if moving:
                with self._lock:
                    self._pending_motion.pop(token, None)
        if command == "route_list":
            return result
        source = {"keyboard": "键盘", "ui_button": "页面", "gamepad": "手柄"}.get(
            str(payload.get("input_source")), "API")
        action = {"route_load": "装载路线", "route_save": "保存路线", "relocalize": "重置定位",
                  "traffic_lights": "红绿灯配置", "cruise_profile": "巡航调速", "obstacle_stop": "前向避障距离",
                  "red_bypass_296": "中心路口(296)闯红灯",
                  "cruise_start": "启动巡航", "press": "按住遥控", "teleop": "速度控制",
                  "release": "松开", "stop": "停车", "estop": "急停", "reset": "复位"}.get(command, command)
        if command == "cruise_start" and payload.get("red_demo_250"):
            action = "启动单圈 · 250 闯红灯演示"
        if result["ok"] and command in ("press", "teleop"):
            speed = payload.get("speed", 0.06) if command == "press" else payload.get("linear_x")
            if command == "press":
                keys = payload.get("keys")
                if keys is None:
                    keys = [{"turn_left": "a", "turn_right": "d"}.get(payload.get("action"), "w")]
                action = "倒车" if keys == ["reverse"] else "左前" if "a" in keys else "右前" if "d" in keys else "前进"
            if command == "teleop" and (not speed or payload.get("deadman") is False):
                action = "松开"
            elif type(speed) in (int, float):
                action += f" {speed:.2f} m/s"
        message = f"{source} · {action} · " + ("车端已接收" if result["ok"] else
                                               f"未确认 ({result.get('reason') or '无回执'})")
        now = time.monotonic()
        with self._lock:
            previous, last = self._last_control_log.get(vehicle_id, (0, ""))
            self._last_control_log[vehicle_id] = now, message
        if command not in ("press", "teleop") or message != last or now - previous >= 0.55:
            self._emit_log("info" if result["ok"] else "warn", "reserved_control", message, vehicle_id)
        return result

    def build_upstream_sandbox_state(self) -> dict[str, Any]:
        """Direct `GET /api/sandbox/state` payload compatible with upstream sandbox page."""
        sig = self._traffic_signal.snapshot()
        return {
            "signal": sig["upstream_signal"],
            "safety_gate": sig["safety_gate"],
            "cameras": [
                {"id": "roadside-1", "name": "路侧摄像头 1", "url": "", "status": "unconfigured"},
                {"id": "roadside-2", "name": "路侧摄像头 2", "url": "", "status": "unconfigured"},
            ],
        }

    def configure_source(self, vehicle_id: str, action: str, params: dict[str, Any]) -> dict[str, Any]:
        self._require_vehicle(vehicle_id)
        with self._source_locks[vehicle_id]:
            if self._stop_playback.is_set():
                raise PermissionError("控制台正在关闭")
            return self._configure_source(vehicle_id, action, params)

    def _configure_source(self, vehicle_id: str, action: str, params: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        if action == "live_ssh":
            if vehicle_id != CAR1 or self._collector_dir is None:
                raise PermissionError("实时采集仅对已配置授权目录的 wheeltec-02 开放")
            continuous = bool(params.get("continuous", True))
            max_windows = max(1, min(60, int(params.get("max_windows", 20))))
            with self._lock:
                self._reset_live_state_locked(vehicle_id)
            self._slots[vehicle_id].disconnect_and_clear("switching_to_live")
            with self._lock:
                self._active_mode[vehicle_id] = "ssh_connecting"
                self._playing[vehicle_id] = False
                self._ssh_probe_result[vehicle_id] = None
                self._live_preflight_meta[vehicle_id] = None
                self._live_window_index[vehicle_id] = 0
                self._live_windows_completed[vehicle_id] = 0
                self._voltage_history[vehicle_id].clear()
            self._on_slot_update(vehicle_id)
            try:
                launch = self._live_prepare(self._collector_dir)
                attempts = int(getattr(launch, "probe_attempts", 1) or 1)
                rtt_ms = getattr(launch, "probe_rtt_ms", None)
                with self._lock:
                    self._active_mode[vehicle_id] = "live_ssh"
                    self._live_continuous[vehicle_id] = continuous
                    self._live_max_windows[vehicle_id] = max_windows
                    self._live_window_index[vehicle_id] = 1
                    self._live_preflight_meta[vehicle_id] = {
                        "ok": True,
                        "code": "ok",
                        "detail": "时钟与身份预检通过",
                        "attempts": attempts,
                        "rtt_ms": rtt_ms,
                    }
                    self._ssh_probe_result[vehicle_id] = {
                        "ok": True,
                        "boot_id": launch.profile.binding.boot_id,
                        "board_sn": launch.profile.binding.board_sn,
                        "collector_deployed": True,
                        "ntp_synchronized": True,
                    }
                gen = self._slots[vehicle_id].start_live(
                    binding=launch.profile.binding,
                    peer_id=launch.profile.peer_id,
                    clock_bounds=launch.clock_bounds,
                    command=launch.command,
                    preserve_session_counters=False,
                )
                with self._lock:
                    self._live_active_gen[vehicle_id] = gen
                self._emit_log(
                    "info",
                    "stream",
                    (
                        f"{meta.display_name} 启动实车只读流 (第 1 窗, 预检重试={attempts}, "
                        f"RTT={rtt_ms if rtt_ms is not None else '—'}ms, 持续续窗={'开启' if continuous else '单窗'})"
                    ),
                    vehicle_id,
                )
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                err_code = exc.code if isinstance(exc, LivePreflightError) else "live_preflight_failed"
                err_detail = str(exc) if isinstance(exc, ValueError) else "SSH 实时采集预检或启动失败"
                attempts = getattr(exc, "attempts", 1)
                rtt_ms = getattr(exc, "last_rtt_ms", None)
                with self._lock:
                    self._reset_live_state_locked(vehicle_id)
                    self._active_mode[vehicle_id] = "ssh_interrupted"
                    self._live_preflight_meta[vehicle_id] = {
                        "ok": False,
                        "code": err_code,
                        "detail": err_detail,
                        "attempts": attempts,
                        "rtt_ms": rtt_ms,
                    }
                    self._ssh_probe_result[vehicle_id] = {
                        "ok": False,
                        "reason": err_code,
                        "detail": err_detail,
                    }
                self._emit_log(
                    "warn",
                    "gate",
                    f"{meta.display_name} 实时入口预检拒绝 ({err_code}, 尝试={attempts}): {err_detail}",
                    vehicle_id,
                )

        elif action == "ssh_connect":
            with self._lock:
                self._reset_live_state_locked(vehicle_id)
            self._slots[vehicle_id].disconnect_and_clear("switching_to_ssh_probe")
            with self._lock:
                self._playing[vehicle_id] = False
                self._active_mode[vehicle_id] = "ssh_connecting"
                self._ssh_probe_result[vehicle_id] = None
                self._voltage_history[vehicle_id].clear()
            self._on_slot_update(vehicle_id)
            self._emit_log(
                "info",
                "proxyjump",
                f"{meta.display_name} 发起只读 SSH ProxyJump 连通与身份核验（不部署程序、不启动 ROS 2 节点）…",
                vehicle_id,
            )
            res = self._ssh_probe_fn(vehicle_id)
            with self._lock:
                self._ssh_probe_result[vehicle_id] = res
                if res.get("ok"):
                    self._active_mode[vehicle_id] = "ssh_connected"
                else:
                    self._active_mode[vehicle_id] = "ssh_interrupted"
            if res.get("ok"):
                self._emit_log(
                    "info",
                    "proxyjump",
                    (
                        f"{meta.display_name} SSH 已连接并通过严格核验 "
                        f"(SN={res.get('board_sn')}, boot={str(res.get('boot_id') or '')[:8]}…, "
                        f"NTP={res.get('ntp_synchronized')}, DDS={res.get('dds_profile_verified')}, "
                        f"collector_deployed={res.get('collector_deployed')}, ros_active={res.get('ros_nodes_active')})"
                    ),
                    vehicle_id,
                )
            else:
                self._emit_log(
                    "warn",
                    "proxyjump",
                    f"{meta.display_name} SSH 连接失败/中断 ({res.get('reason')}): {res.get('detail', '')}",
                    vehicle_id,
                )
        elif action == "disconnect":
            with self._lock:
                self._reset_live_state_locked(vehicle_id)
            self._slots[vehicle_id].disconnect_and_clear("manual_disconnect")
            with self._lock:
                self._playing[vehicle_id] = False
                self._active_mode[vehicle_id] = "disconnected"
                self._ssh_probe_result[vehicle_id] = None
                self._voltage_history[vehicle_id].clear()
            self._emit_log("info", "source", f"{meta.display_name} 已断开连接并清空全部通道读数", vehicle_id)
        elif action == "select":
            source_id = str(params.get("source_id") or "")
            with self._lock:
                self._reset_live_state_locked(vehicle_id)
            if source_id in self._archives.get(vehicle_id, {}):
                self._slots[vehicle_id].disconnect_and_clear("switched_to_archive")
                with self._lock:
                    self._active_mode[vehicle_id] = source_id
                    self._ssh_probe_result[vehicle_id] = None
                    self._playing[vehicle_id] = False
                    frames = self._archives[vehicle_id][source_id]
                    self._cursor[vehicle_id] = min(2, max(0, len(frames) - 1))
                    self._sim_pose_mono_ns[vehicle_id] = time.monotonic_ns()
                    self._voltage_history[vehicle_id].clear()
                self._emit_log("info", "source", f"{meta.display_name} 切换数据源为 {source_id}", vehicle_id)
            elif source_id in (
                "mock_normal",
                "proxyjump_mock_normal",
                "mock_sample_timeout",
                "mock_abrupt_disconnect",
                "mock_wrong_identity",
            ):
                sim_pj = source_id.startswith("proxyjump_")
                scenario = source_id.replace("proxyjump_mock_", "").replace("mock_", "")
                with self._lock:
                    self._playing[vehicle_id] = False
                    self._ssh_probe_result[vehicle_id] = None
                    self._active_mode[vehicle_id] = "proxyjump_mock" if sim_pj else "mock_stream"
                    self._voltage_history[vehicle_id].clear()
                self._slots[vehicle_id].start_local_mock(
                    scenario=scenario,
                    simulate_proxyjump=sim_pj,
                )
            elif source_id == "disconnected":
                self._slots[vehicle_id].disconnect_and_clear("manual_disconnect")
                with self._lock:
                    self._playing[vehicle_id] = False
                    self._ssh_probe_result[vehicle_id] = None
                    self._active_mode[vehicle_id] = "disconnected"
                    self._voltage_history[vehicle_id].clear()
                self._emit_log("info", "source", f"{meta.display_name} 已断开并清空所有通道读数", vehicle_id)
            else:
                raise ValueError(f"Unsupported source_id '{source_id}' for {vehicle_id}")
        elif action == "seek":
            with self._lock:
                mode = self._active_mode[vehicle_id]
                frames = self._archives.get(vehicle_id, {}).get(mode)
                if not frames:
                    raise ValueError("Current source is not seekable")
                idx = int(params.get("index", 0))
                self._cursor[vehicle_id] = max(0, min(len(frames) - 1, idx))
                self._sim_pose_mono_ns[vehicle_id] = time.monotonic_ns()
        elif action == "step":
            delta = int(params.get("delta", 1))
            with self._lock:
                mode = self._active_mode[vehicle_id]
                frames = self._archives.get(vehicle_id, {}).get(mode)
                if not frames:
                    raise ValueError("Current source is not steppable")
                self._cursor[vehicle_id] = max(0, min(len(frames) - 1, self._cursor[vehicle_id] + delta))
                self._sim_pose_mono_ns[vehicle_id] = time.monotonic_ns()
        elif action in ("play", "pause"):
            with self._lock:
                mode = self._active_mode[vehicle_id]
                if mode not in self._archives.get(vehicle_id, {}):
                    raise ValueError("Playback only applies to offline historical/simulated archives")
                self._playing[vehicle_id] = action == "play"
                if action == "play" and self._cursor[vehicle_id] >= len(self._archives[vehicle_id][mode]) - 1:
                    self._cursor[vehicle_id] = 0
                self._sim_pose_mono_ns[vehicle_id] = time.monotonic_ns()
        else:
            raise ValueError(f"Unsupported source action: {action}")

        snap = self.get_vehicle_snapshot(vehicle_id)
        self._emit_event("snapshot", {"vehicle_id": vehicle_id, "snapshot": snap})
        return snap

    def plan_ssh_connection(self, vehicle_id: str, request: dict[str, Any]) -> dict[str, Any]:
        """Offline-only SSH Direct / ProxyJump verification (never connects to any vehicle)."""
        meta = self._require_vehicle(vehicle_id)
        if request.get("audit_lab_config"):
            audit = audit_lab_ssh_config_offline()
            self._emit_log(
                "info",
                "proxyjump",
                f"离线审校 wheeltec-lab.ssh_config 完成 (all_strict_ok={audit.get('all_strict_ok')}, vehicle_contacted=False)",
                vehicle_id,
            )
            return {
                "mode": "lab_ssh_config_audit",
                "vehicle_id": vehicle_id,
                "audit": audit,
            }

        profile_dict = dict(request.get("profile") or request)
        profile_dict.setdefault("vehicle_id", meta.vehicle_id)
        profile = ProxyJumpSSHProfile.from_dict(profile_dict)
        if profile.vehicle_id != meta.vehicle_id:
            raise ValueError("profile vehicle_id mismatch")
        plan = profile.plan(run_ssh_g=bool(request.get("run_ssh_g", True)))
        plan["physical_number"] = meta.physical_number
        self._emit_log(
            "info",
            "proxyjump",
            (
                f"{meta.display_name} 离线 SSH {plan['transport_mode']} 校验通过 "
                f"(connect_host={plan['connect_host']}, alias={plan['host_key_alias']}, "
                f"dual_hop_pinned={plan['pins']['dual_hop_pinned']}, vehicle_contacted=False)"
            ),
            vehicle_id,
        )
        return plan

    def get_control_contract(self, vehicle_id: str) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        control = self.get_control_state(vehicle_id)
        return {
            "vehicle_id": meta.vehicle_id,
            "display_name": meta.display_name,
            "kinematics": meta.kinematics,
            "motion_enabled": control["motion_enabled"],
            "ready": control["ready"],
            "lock_reason": None if control["ready"] else (
                control.get("block") or control.get("reason") or control["state"]),
            "manual": {
                "endpoint": "/api/control/press", "release": "/api/control/release",
                "keys": ["w", "a", "d"], "timeout_ms": 550, "speed_max_m_s": MANUAL_LIMIT,
                "straight_trial_m_s": control.get("manual_trial"),
                "reverse": ({"keys": ["reverse"], "speed_max_m_s": 0.04, "input_source": "ui_button",
                             "keyboard_s": control.get("reverse_keyboard", False),
                             "block": control["reverse_block"]} if (vehicle_id == "wheeltec-02" or "reverse_keyboard" in control)
                            and "rear_min_m" in (control.get("sensors") or {}) and "reverse_block" in control else None),
                "stop_id": control.get("stop_id"),
            },
            "cruise": {"start": "/api/control/start", "stop": "/api/control/stop",
                       "single_lap": "stop_at_lap" in control and bool(control.get("route_closed")),
                       "red_demo_250_available": control.get("red_demo_250_available", False),
                       "default_m_s": control.get("cruise_default", CRUISE_DEFAULT),
                       "straight_trial_m_s": control.get("cruise_trial"), "turn_m_s": control.get("turn_speed", 0.08),
                       "heartbeat_owner": "backend", "timeout_ms": 1200},
            "estop": "/api/control/estop", "reset": "/api/control/reset",
            "teleop": {
                "endpoint": f"/api/v1/vehicles/{meta.vehicle_id}/teleop/cmd_vel",
                "stop_endpoint": f"/api/v1/vehicles/{meta.vehicle_id}/teleop/stop",
                "ros_topic_reserved": "/cmd_vel",
                "ros_type": "geometry_msgs/msg/Twist",
                "limits": {
                    "linear_x_min_m_s": 0.0,  # Ackermann forward-only safety default
                    "linear_x_max_m_s": MANUAL_LIMIT,
                    "reverse_requires_explicit_unlock": True,
                    "angular_z_abs_max_rad_s": 0.55,
                    "heartbeat_timeout_ms": 300,
                },
                "required_fields": ["linear_x", "angular_z", "seq", "deadman", "input_source"],
            },
            "gamepad": {
                "endpoint": f"/api/v1/vehicles/{meta.vehicle_id}/gamepad/state",
                "browser_api": "navigator.getGamepads()",
                "deadzone_default": 0.12,
                "mapping": {
                    "axis_steer": "left_stick_x (inverted for ROS +Z left)",
                    "axis_throttle": "RT (button 7)",
                    "reverse": "LT (button 6), straight reverse with live rear clearance",
                    "stop_button": "A (button 0)",
                    "deadman_button": "LB (button 4)",
                    "estop_button": "B / East (button 1)",
                },
                "drive_endpoint": "/api/control/press",
                "speed_max_m_s": control.get("gamepad_limit"),
                "reverse_enabled": control.get("reverse_gamepad", control.get("reverse_keyboard", False)),
                "reverse_block": control.get("gamepad_reverse_block", control.get("reverse_block")),
            },
            "nav2_action": {
                "send_endpoint": f"/api/v1/vehicles/{meta.vehicle_id}/nav2/navigate_to_pose",
                "cancel_endpoint": f"/api/v1/vehicles/{meta.vehicle_id}/nav2/cancel",
                "state_endpoint": f"/api/v1/vehicles/{meta.vehicle_id}/nav2/state",
                "ros_action_reserved": "/navigate_to_pose",
                "ros_action_type": "nav2_msgs/action/NavigateToPose",
                "behavior_tree_default": "wheeltec_ackermann_forward_only.xml",
                "required_fields": ["frame_id", "x_m", "y_m", "yaw_rad"],
                "optional_fields": ["visit_id", "behavior_tree"],
            },
        }

    def get_control_state(self, vehicle_id: str) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        return dict(self._bridges[vehicle_id].state(), display_number=meta.display_number)

    def validate_teleop_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        try:
            linear_x = float(payload.get("linear_x", 0.0))
            angular_z = float(payload.get("angular_z", 0.0))
            seq = int(payload.get("seq", 0))
            deadman = bool(payload.get("deadman", False))
            input_source = str(payload.get("input_source") or "ui_button")
        except (TypeError, ValueError) as exc:
            raise ValueError(f"invalid teleop payload: {exc}") from exc

        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            raise ValueError("teleop velocities must be finite numbers")
        if input_source not in ("ui_button", "keyboard", "gamepad", "api_client"):
            raise ValueError("invalid input_source")

        warnings: list[str] = []
        if linear_x < 0.0:
            warnings.append("Ackermann 前向安全约束：默认禁止倒车 (linear_x < 0)，需显式解锁")
        if abs(linear_x) > 0.35:
            warnings.append("线速度超过 V0.1 预留上限 0.35 m/s")
        if abs(angular_z) > 0.8:
            warnings.append("角速度超过 V0.1 预留上限 0.80 rad/s")
        if not deadman:
            warnings.append("deadman 未按下：即便未来解锁也会强制输出零速")

        record = {
            "vehicle_id": meta.vehicle_id,
            "seq": seq,
            "input_source": input_source,
            "deadman": deadman,
            "linear_x": round(linear_x, 4),
            "angular_z": round(angular_z, 4),
            "warnings": warnings,
            "schema_valid": True,
            "executed": False,
            "motion_sent": False,
            "lock_reason": "v01_readonly_motion_locked",
            "timestamp_unix": round(time.time(), 3),
        }
        with self._lock:
            self._last_reserved_teleop[vehicle_id] = record
        self._emit_log(
            "info",
            "reserved_control",
            (
                f"[预留遥控 DRY-RUN · 已锁定] {meta.display_name} seq={seq} src={input_source} "
                f"vx={linear_x:.2f} wz={angular_z:.2f} deadman={deadman} -> 未发送任何运动指令"
            ),
            vehicle_id,
        )
        return record

    def validate_stop_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        reason = str(payload.get("reason") or "operator_stop_request")
        record = {
            "vehicle_id": meta.vehicle_id,
            "reason": reason,
            "executed": False,
            "motion_sent": False,
            "physical_stop_confirmed": False,
            "lock_reason": "v01_readonly_motion_locked",
            "note": "软件停止意图与硬件物理停稳显式分离；V0.1 不连接实车。",
            "timestamp_unix": round(time.time(), 3),
        }
        self._emit_log(
            "warn",
            "reserved_control",
            f"[预留停止请求 DRY-RUN] {meta.display_name} reason={reason} -> 未发车端指令，物理停稳=False",
            vehicle_id,
        )
        return record

    def validate_gamepad_preview(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        gamepad_id = str(payload.get("gamepad_id") or "")[:128]
        if not gamepad_id or gamepad_id == "synthetic_gamepad_probe":
            raise ValueError("请刷新页面，使用本机手柄预览")

        def values(raw, count, low):
            if not isinstance(raw, list) or len(raw) > count or any(
                    not finite(x) or not low <= x <= 1 for x in raw):
                raise ValueError("invalid gamepad data")
            return [round(v, 4) for v in raw]

        axes = values(payload.get("axes", []), 32, -1)
        buttons = values(payload.get("buttons", []), 64, 0)
        ranges = payload.get("ranges", {})
        if not isinstance(ranges, dict) or type(ranges.get("updates", 0)) is not int:
            raise ValueError("invalid gamepad ranges")
        mapping = str(payload.get("mapping", ""))[:24]
        deadzone = 0.12
        deadman = payload.get("deadman") is True
        estop = payload.get("estop") is True
        vx = wz = 0.
        if (mapping == "standard" and axes and len(buttons) >= 8 and deadman
                and not estop and not payload.get("stop") and buttons[6] <= deadzone):
            vx = round(max(0., buttons[7] - deadzone) / (1 - deadzone) * GAMEPAD_LIMIT, 3)
            steer = math.copysign(max(0., abs(axes[0]) - deadzone) / (1 - deadzone), -axes[0])
            wz = round(steer * vx / 0.30, 4)
        record = {
            "vehicle_id": meta.vehicle_id,
            "gamepad_id": gamepad_id,
            "mapping": mapping, "deadzone": deadzone, "deadman": deadman, "estop": estop,
            "axes": axes, "buttons": buttons,
            "ranges": {"min": values(ranges.get("min", []), 32, -1),
                       "max": values(ranges.get("max", []), 32, -1),
                       "peak": values(ranges.get("peak", []), 64, 0),
                       "updates": ranges.get("updates", 0)},
            "mapped_preview": {"linear_x": vx, "angular_z": wz},
            "executed": False,
            "motion_sent": False,
            "lock_reason": "v01_readonly_motion_locked",
            "timestamp_unix": round(time.time(), 3),
        }
        with self._lock:
            self._last_reserved_gamepad[vehicle_id] = record
        return record

    def validate_nav2_goal_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        frame_id = str(payload.get("frame_id") or "map")
        try:
            x_m = float(payload["x_m"])
            y_m = float(payload["y_m"])
            yaw_rad = float(payload.get("yaw_rad", 0.0))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"invalid Nav2 goal pose: {exc}") from exc

        if not (math.isfinite(x_m) and math.isfinite(y_m) and math.isfinite(yaw_rad)):
            raise ValueError("Nav2 goal pose coordinates must be finite")
        if frame_id not in ("map", "odom_combined"):
            raise ValueError("Nav2 frame_id must be 'map' or 'odom_combined'")

        ext = self._map_store.bundle["map_meta"]["extent_xy_m"]
        in_map_bounds = bool(ext[0] <= x_m <= ext[2] and ext[1] <= y_m <= ext[3])
        visit_id = str(payload.get("visit_id") or f"dev_preview:{uuid.uuid4().hex[:8]}")
        bt = str(payload.get("behavior_tree") or "wheeltec_ackermann_forward_only.xml")
        goal_uuid = str(uuid.uuid4())

        preview = {
            "goal_uuid": goal_uuid,
            "vehicle_id": meta.vehicle_id,
            "action_name": "/navigate_to_pose",
            "frame_id": frame_id,
            "x_m": round(x_m, 4),
            "y_m": round(y_m, 4),
            "yaw_rad": round(yaw_rad, 4),
            "yaw_deg": round(math.degrees(yaw_rad), 1),
            "in_map_bounds": in_map_bounds,
            "visit_id": visit_id,
            "behavior_tree": bt,
            "executed": False,
            "action_sent": False,
            "lock_reason": "v01_readonly_motion_locked",
            "timestamp_unix": round(time.time(), 3),
        }
        with self._lock:
            self._last_reserved_nav2[vehicle_id]["last_preview_goal"] = preview
        self._emit_log(
            "info",
            "reserved_nav2",
            (
                f"[预留 Nav2 Goal DRY-RUN · 已锁定] {meta.display_name} "
                f"frame={frame_id} ({x_m:.2f}, {y_m:.2f}, yaw={math.degrees(yaw_rad):.1f}°) "
                f"uuid={goal_uuid[:8]}… in_bounds={in_map_bounds} -> 未派发 Action"
            ),
            vehicle_id,
        )
        return preview

    def validate_nav2_cancel_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        meta = self._require_vehicle(vehicle_id)
        goal_uuid = str(payload.get("goal_uuid") or "all_active_goals")
        res = {
            "vehicle_id": meta.vehicle_id,
            "goal_uuid": goal_uuid,
            "executed": False,
            "action_sent": False,
            "lock_reason": "v01_readonly_motion_locked",
            "timestamp_unix": round(time.time(), 3),
        }
        self._emit_log(
            "info",
            "reserved_nav2",
            f"[预留 Nav2 Cancel DRY-RUN · 已锁定] {meta.display_name} goal={goal_uuid} -> 未派发取消指令",
            vehicle_id,
        )
        return res

    def shutdown(self) -> None:
        self._stop_playback.set()
        for bridge in self._bridges.values():
            bridge.close()
        with self._lock:
            for vid in VEHICLE_BY_ID:
                self._reset_live_state_locked(vid)
        self._traffic_signal.shutdown()
        for vid, slot in self._slots.items():
            with self._source_locks[vid]:
                slot.disconnect_and_clear("server_shutdown")
