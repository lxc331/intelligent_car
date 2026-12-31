"""Historical capture and synthetic preview loaders for WHEELTEC Web Console V0.1.

Reuses:
- `vehicle_readonly/recorded_gate.py` (`RecordedGate`) for authentic 2026-12-02 Car 2 JSONL
- `evidence/replay/physical1_stationary_20261218T053702Z/snapshots.jsonl`
  for authentic 2026-12-18 Car 1 lab stationary perception capture
- `waypoint_task/task_state.py` (`TaskLedger`) for Car 1 synthetic Loop 4 preview
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import sys
from typing import Any
import uuid

HERE = Path(__file__).resolve().parent
PROTOTYPES_ROOT = HERE.parent.parent
PROJECT_ROOT = PROTOTYPES_ROOT.parent
SDK_CANDIDATE_DIR = PROTOTYPES_ROOT.parent / "interfaces/sdk_candidate"
WAYPOINT_DIR = PROJECT_ROOT / "interfaces/waypoint_task"

for p in (WAYPOINT_DIR, SDK_CANDIDATE_DIR):
    if str(p) in sys.path:
        sys.path.remove(str(p))
    sys.path.insert(0, str(p))

from recorded_gate import RecordedGate  # noqa: E402
from task_state import TaskLedger  # noqa: E402

HISTORICAL_CAR2_JSONL = (
    PROJECT_ROOT / "evidence/replay/physical2_voltage_20261202T134025Z/collector_stdout.jsonl"
)
HISTORICAL_CAR2_SHA256 = "d1008b145f00dd0b9d5101212c4ab9d202fd9e7b78871e4509571d93450cba83"

HISTORICAL_CAR1_20261218_JSONL = (
    PROJECT_ROOT / "evidence/replay/physical1_stationary_20261218T053702Z/snapshots.jsonl"
)


def load_car2_20261202_frames() -> list[dict[str, Any]]:
    """Replay authentic 2026-12-02 Car 2 JSONL capture through frozen RecordedGate."""
    actual_sha = hashlib.sha256(HISTORICAL_CAR2_JSONL.read_bytes()).hexdigest()
    if actual_sha != HISTORICAL_CAR2_SHA256:
        raise ValueError("Vehicle 2 historical JSONL digest mismatch")

    gate = RecordedGate("wheeltec-01")
    gen = gate.open(peer_id="local-archive", binding_reviewed=True)
    frames: list[dict[str, Any]] = []
    raw_lines = HISTORICAL_CAR2_JSONL.read_text(encoding="utf-8").splitlines()
    for idx, line in enumerate(raw_lines):
        ok = gate.accept_line(line, generation=gen)
        if not ok:
            raise ValueError(f"RecordedGate rejected Car 2 archive line {idx}")
        snap = gate.view()
        if not snap["stream_open"]:
            frames.append(
                {
                    "index": idx,
                    "event": "collector_stopped",
                    "stream_open": False,
                    "reason": snap["reason"] or "collector_stopped",
                    "voltage_v": None,
                    "voltage_age_ms": None,
                    "voltage_status": "unavailable",
                    "voltage_reason": snap["reason"] or "collector_stopped",
                    "raw_odom": None,
                    "raw_status": "unavailable",
                    "raw_reason": "collector_stopped",
                    "filtered_odom": None,
                    "filtered_status": "unavailable",
                    "filtered_reason": "collector_stopped",
                    "imu_summary": "—（会话结束 · 已清空）",
                    "lidar_summary": "—（会话结束 · 历史另窗 0 帧阻塞）",
                    "lidar_fault": True,
                    "map_pose_preview": None,
                    "summary": "2026-12-02 实采会话正常结束 (collector_stopped)，所有通道读数已清空。",
                }
            )
            continue

        ch = snap["channels"]
        v_ch = ch["voltage"]
        o_ch = ch["raw"]
        f_ch = ch["filtered"]
        v_val = v_ch["data"]["voltage_v"] if v_ch.get("data") else None
        raw_data = o_ch.get("data")
        flt_data = f_ch.get("data")

        if v_val is not None:
            note = f"2026-12-02 wheeltec-01 实采底盘电压有效（帧 {idx + 1}/{len(raw_lines)}）；该窗口仅启底盘，雷达另次单测 0 帧。"
        elif v_ch.get("reason") == "publisher_missing":
            note = "底盘节点退出 (publisher_missing)，门禁自动清空旧电压，拒绝保留陈旧值。"
        else:
            note = "采集刚启动，等待首帧底盘消息 (awaiting_first_sample)。"

        frames.append(
            {
                "index": idx,
                "event": "state",
                "stream_open": True,
                "reason": "historical_archive",
                "voltage_v": v_val,
                "voltage_age_ms": (
                    round(v_ch["recorded_age_ms"]) if v_ch.get("recorded_age_ms") is not None else None
                ),
                "voltage_status": v_ch.get("status", "unavailable"),
                "voltage_reason": v_ch.get("reason") or ("ok" if v_val is not None else "unavailable"),
                "raw_odom": raw_data,
                "raw_status": o_ch.get("status", "unavailable"),
                "raw_reason": o_ch.get("reason") or ("ok" if raw_data else "not_sampled_in_window"),
                "filtered_odom": flt_data,
                "filtered_status": f_ch.get("status", "unavailable"),
                "filtered_reason": f_ch.get("reason") or "not_sampled_in_window",
                "imu_summary": "历史 11/29 Yesense 200 Hz 已验 · 本窗口未采集",
                "lidar_summary": "0.0 Hz · 重启后单测 10s 0 帧（根因 UNKNOWN）",
                "lidar_fault": True,
                "map_pose_preview": None,
                "summary": note,
            }
        )
    return frames


def load_car1_20261218_frames() -> list[dict[str, Any]]:
    """Load authentic 2026-12-18 Car 1 lab stationary perception snapshots."""
    if not HISTORICAL_CAR1_20261218_JSONL.is_file():
        return []
    raw_lines = HISTORICAL_CAR1_20261218_JSONL.read_text(encoding="utf-8").splitlines()
    frames: list[dict[str, Any]] = []
    for idx, line in enumerate(raw_lines):
        obj = json.loads(line)
        state = obj.get("state", "unknown")
        stage = obj.get("stage", "UNKNOWN")
        obs = obj.get("observation") or {}
        samples = obs.get("samples") or {}

        is_stopped = state == "stopped"
        if is_stopped:
            frames.append(
                {
                    "index": idx,
                    "event": "session_stopped",
                    "stream_open": False,
                    "reason": "owner_stopped_cleanly",
                    "voltage_v": None,
                    "voltage_age_ms": None,
                    "voltage_status": "unavailable",
                    "voltage_reason": "session_stopped",
                    "raw_odom": None,
                    "raw_status": "unavailable",
                    "raw_reason": "session_stopped",
                    "filtered_odom": None,
                    "filtered_status": "unavailable",
                    "filtered_reason": "session_stopped",
                    "imu_summary": "—（静止窗口结束 · 三路串口已释放）",
                    "lidar_summary": "—（静止窗口结束 · 已清空）",
                    "lidar_fault": False,
                    "map_pose_preview": None,
                    "summary": f"2026-12-18 wheeltec-02 60s 实训室静止感知窗口干净结束（帧 {idx + 1}/{len(raw_lines)}），三路串口已释放，读数已清空。",
                }
            )
            continue

        pv = samples.get("/PowerVoltage") or {}
        od = samples.get("/odom") or {}
        sc = samples.get("/scan") or {}
        imu_b = samples.get("/imu/data_board") or {}
        imu_r = samples.get("/imu/data_raw") or {}
        od_c = samples.get("/odom_combined") or {}

        volt_val = (pv.get("last") or {}).get("voltage_v") if pv.get("valid") else None
        volt_age_ms = round(pv["receipt_age_s"] * 1000) if pv.get("receipt_age_s") is not None else None

        raw_odom = None
        if od.get("valid") and od.get("last"):
            last_od = od["last"]
            pos = last_od.get("position_m") or [0.0, 0.0, 0.0]
            lin = last_od.get("vector_xyz") or [0.0, 0.0, 0.0]
            ang = last_od.get("angular_xyz") or [0.0, 0.0, 0.0]
            raw_odom = {
                "pose": {
                    "frame_id": last_od.get("frame_id", "odom_combined"),
                    "child_frame_id": last_od.get("child_frame_id", "base_footprint"),
                    "position_m": [float(pos[0]), float(pos[1]), float(pos[2])],
                    "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
                },
                "twist": {
                    "linear_m_s": [float(lin[0]), float(lin[1]), float(lin[2])],
                    "angular_rad_s": [float(ang[0]), float(ang[1]), float(ang[2])],
                },
                "rate_hz": round(float(od.get("rate_rx_hz") or 0.0), 2),
                "count": int(od.get("count") or 0),
            }

        imu_parts = []
        if imu_b.get("valid"):
            imu_parts.append(f"板载 {imu_b.get('rate_rx_hz', 0):.1f} Hz ({imu_b.get('count', 0)}条)")
        if imu_r.get("valid"):
            imu_parts.append(f"Yesense {imu_r.get('rate_rx_hz', 0):.1f} Hz ({imu_r.get('count', 0)}条)")
        imu_summary = " · ".join(imu_parts) if imu_parts else "等待 IMU 首帧"

        if sc.get("valid") and sc.get("last"):
            sl = sc["last"]
            lidar_summary = (
                f"LSN10P {sc.get('rate_rx_hz', 0):.2f} Hz · "
                f"{sl.get('valid_points', 0)}/{sl.get('beams', 0)} 有效点 (累计 {sc.get('count', 0)} 帧)"
            )
        else:
            lidar_summary = "等待 /scan 首帧"

        summary = (
            f"2026-12-18 wheeltec-02 实训室冻结版静止感知实采（帧 {idx + 1}/{len(raw_lines)} · {stage}）："
            f"电压={f'{volt_val:.3f}V' if volt_val is not None else '—'}，"
            f"/odom={od.get('count', 0)}条，/scan={sc.get('count', 0)}帧，EKF=/odom_combined 未请求(0条)。"
        )
        frames.append(
            {
                "index": idx,
                "event": "state",
                "stream_open": True,
                "reason": stage,
                "voltage_v": round(float(volt_val), 3) if volt_val is not None else None,
                "voltage_age_ms": volt_age_ms,
                "voltage_status": "ok" if volt_val is not None else "unavailable",
                "voltage_reason": "ok" if volt_val is not None else "awaiting_first_sample",
                "raw_odom": raw_odom,
                "raw_status": "ok" if raw_odom is not None else "unavailable",
                "raw_reason": "ok" if raw_odom is not None else "awaiting_first_sample",
                "filtered_odom": None,
                "filtered_status": "unavailable",
                "filtered_reason": "ekf_not_requested_in_window" if od_c.get("count", 0) == 0 else "ok",
                "imu_summary": imu_summary,
                "lidar_summary": lidar_summary,
                "lidar_fault": False,
                "map_pose_preview": None,  # real_localization=False -> NEVER draw fake pose on map!
                "summary": summary,
            }
        )
    return frames


def build_car1_sim_loop4_frames(loop4_bundle: dict[str, Any]) -> list[dict[str, Any]]:
    """Build clearly-tagged synthetic preview frames along Sample Loop 4 (non-vehicle)."""
    traj = loop4_bundle["trajectory"]
    nodes = loop4_bundle["nodes"]
    visit_ids = [f"loop4:lap1:{i:02d}_n{nid}" for i, nid in enumerate(nodes)]
    ledger = TaskLedger(visit_ids)

    stride = max(1, len(traj) // 32)
    sampled = traj[::stride]
    if sampled[-1] is not traj[-1]:
        sampled.append(traj[-1])

    frames: list[dict[str, Any]] = []
    completed_edges = -1
    for pt in sampled:
        edge_idx = int(pt["edge_index"])
        while completed_edges + 1 < edge_idx and ledger.cursor < len(visit_ids):
            completed_edges += 1
            uid = str(uuid.uuid5(uuid.NAMESPACE_DNS, f"wheeltec-web-loop4-sim-{completed_edges:03d}"))
            ledger.bind_goal(uid)
            ledger.observe(uid, 4)

        yaw = float(pt["yaw_rad"])
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        raw_odom = {
            "pose": {
                "frame_id": "odom_combined",
                "child_frame_id": "base_footprint",
                "position_m": [float(pt["x_m"]), float(pt["y_m"]), 0.0],
                "orientation_xyzw": [0.0, 0.0, round(qz, 4), round(qw, 4)],
            },
            "twist": {
                "linear_m_s": [0.16, 0.0, 0.0],
                "angular_rad_s": [0.0, 0.0, 0.08],
            },
        }
        frames.append(
            {
                "index": len(frames),
                "event": "sim_preview",
                "stream_open": True,
                "reason": "synthetic_preview",
                "voltage_v": round(12.18 - 0.003 * len(frames), 3),
                "voltage_age_ms": 40,
                "voltage_status": "ok",
                "voltage_reason": "synthetic_preview",
                "raw_odom": raw_odom,
                "raw_status": "ok",
                "raw_reason": "synthetic_preview",
                "filtered_odom": raw_odom,
                "filtered_status": "ok",
                "filtered_reason": "synthetic_preview",
                "imu_summary": "[模拟] 板载 20.0 Hz · Yesense 200.0 Hz",
                "lidar_summary": "[模拟] LSN10P 10.0 Hz (512/529 有效点)",
                "lidar_fault": False,
                "map_pose_preview": {
                    "x_m": pt["x_m"],
                    "y_m": pt["y_m"],
                    "yaw_rad": pt["yaw_rad"],
                    "yaw_deg": pt["yaw_deg"],
                    "px": pt["px"],
                    "py": pt["py"],
                    "synthetic": True,
                    "route_cursor": ledger.cursor,
                    "route_total": len(visit_ids),
                    "from_node": pt["from_node"],
                    "to_node": pt["to_node"],
                },
                "summary": (
                    f"[模拟预览 · 非实车] 沿环线样例 4 前向推进 ({pt['from_node']} → {pt['to_node']})，"
                    f"站点账本 {ledger.cursor}/{len(visit_ids)}。"
                ),
            }
        )

    # Terminal cleared frame demonstrating disconnect/end-of-session clearing
    frames.append(
        {
            "index": len(frames),
            "event": "session_end",
            "stream_open": False,
            "reason": "session_closed",
            "voltage_v": None,
            "voltage_age_ms": None,
            "voltage_status": "unavailable",
            "voltage_reason": "session_closed",
            "raw_odom": None,
            "raw_status": "unavailable",
            "raw_reason": "session_closed",
            "filtered_odom": None,
            "filtered_status": "unavailable",
            "filtered_reason": "session_closed",
            "imu_summary": "—（模拟会话结束 · 已清空）",
            "lidar_summary": "—（模拟会话结束 · 已清空）",
            "lidar_fault": False,
            "map_pose_preview": None,
            "summary": "[模拟预览结束] 会话关闭，所有读数与地图模拟位姿已清空。",
        }
    )
    return frames
