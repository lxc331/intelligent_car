#!/usr/bin/env python3
"""Local subprocess JSONL stream producer reusing `sdk_candidate` framing & state.

Emits authentic `wheeltec.readonly.stream.v1` JSONL lines over stdout so `QProcess` +
`HostStreamGate` exercise the exact cross-platform pipe framing, challenge token,
identity/SN/Domain check, sample timeout, abrupt disconnect, and reconnect clearing
before connecting to Vehicle 2 over OpenSSH.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
PROTO_ROOT = HERE.parent.parent
SDK_CANDIDATE_DIR = PROTO_ROOT.parent / "interfaces/sdk_candidate"
if str(SDK_CANDIDATE_DIR) not in sys.path:
    sys.path.insert(0, str(SDK_CANDIDATE_DIR))

from readonly_state import ReadOnlyVehicleState  # noqa: E402
from readonly_stream import StreamFramer  # noqa: E402
from vehicle_binding import IDENTITIES, VehicleBinding  # noqa: E402


FIXTURE_BOOT_IDS = {
    "wheeltec-02": "11111111-2222-4333-8444-555555555501",  # Car 1 simulation fixture UUID only
    "wheeltec-01": "11111111-2222-4333-8444-555555555502",  # Car 2 simulation fixture UUID only
}


def _enrich_record(rec: dict, session_id: str) -> dict:
    out = dict(rec)
    out.update(
        connection_scope="simulated_collector",
        transport_connected=None,
        collector_session_id=session_id,
        provenance="graph_snapshot",
    )
    return out


def run_producer(
    vehicle_id: str,
    peer_id: str,
    stream_token: str,
    scenario: str = "normal",
    max_frames: int = 80,
    interval_s: float = 0.12,
    boot_id: str | None = None,
) -> int:
    if vehicle_id not in IDENTITIES:
        raise ValueError(f"Unknown vehicle_id: {vehicle_id}")
    _, endpoint, board_sn, domain_id = IDENTITIES[vehicle_id]
    eff_boot = boot_id or FIXTURE_BOOT_IDS[vehicle_id]
    binding = VehicleBinding(
        vehicle_id=vehicle_id,
        endpoint=endpoint,
        board_sn=board_sn,
        domain_id=domain_id,
        boot_id=eff_boot,
    )

    state = ReadOnlyVehicleState(
        vehicle_id,
        peer_id,
        verified_capabilities=("voltage_readout", "raw_odometry", "filtered_odometry"),
        sample_ttl_s=1.2,
        connection_ttl_s=4.0,
    )
    session_id = f"u2mock-{vehicle_id}-{uuid.uuid4().hex[:10]}"
    state.begin_session(
        vehicle_id=vehicle_id,
        peer_id=peer_id,
        session_id=session_id,
        endpoint=endpoint,
    )
    framer = StreamFramer(peer_id, stream_token)

    is_car2 = (vehicle_id == "wheeltec-01")
    base_volt = 10.842 if is_car2 else 12.230
    seq_v = 0
    seq_o = 0

    for step in range(max_frames):
        # Scenario fault injections
        if scenario == "abrupt_disconnect" and step == 5:
            # Exit non-zero WITHOUT collector_stopped frame (simulates SSH / Wi-Fi drop)
            return 1

        if scenario == "sample_timeout" and step >= 4:
            # Stop feeding new observations so sample age exceeds HostStreamGate sample_ttl_s!
            state.heartbeat(vehicle_id=vehicle_id, session_id=session_id)
        else:
            seq_v += 1
            seq_o += 1
            now_ns = time.time_ns()
            ang = step * 0.06
            px = round(0.18 * math.sin(ang), 4)
            py = round(0.12 * (1.0 - math.cos(ang)), 4)
            qz = math.sin(ang * 0.5)
            qw = math.cos(ang * 0.5)

            state.observe_voltage(
                base_volt + 0.002 * math.sin(step * 0.3),
                vehicle_id=vehicle_id,
                session_id=session_id,
                sequence=seq_v,
            )
            state.observe_odometry(
                source="raw_odometry",
                frame_id="odom_combined",
                child_frame_id="base_footprint",
                position_m=(px, py, 0.0),  # position.z = 0.0 verified!
                orientation_xyzw=(0.0, 0.0, qz, qw),
                linear_m_s=(0.0 if is_car2 else 0.14, 0.0, 0.0),
                angular_rad_s=(0.0, 0.0, 0.0 if is_car2 else 0.18),
                source_time_ns=now_ns,
                source_clock_valid=True,
                vehicle_id=vehicle_id,
                session_id=session_id,
                sequence=seq_o,
            )
            state.observe_odometry(
                source="filtered_odometry",
                frame_id="odom_combined",
                child_frame_id="base_footprint",
                position_m=(px, py, 0.0),
                orientation_xyzw=(0.0, 0.0, qz, qw),
                linear_m_s=(0.0 if is_car2 else 0.14, 0.0, 0.0),
                angular_rad_s=(0.0, 0.0, 0.0 if is_car2 else 0.18),
                source_time_ns=now_ns + 1000,
                source_clock_valid=True,
                vehicle_id=vehicle_id,
                session_id=session_id,
                sequence=seq_o,
            )

        wire_binding = binding.wire()
        if scenario == "wrong_identity" and step == 2:
            # Tamper board_sn & domain_id mid-stream to prove HostStreamGate immediately rejects & clears!
            wire_binding = {
                "vehicle_id": "wheeltec-02" if is_car2 else "wheeltec-01",
                "endpoint": "LOCAL_HOST2_HERE" if is_car2 else "LOCAL_HOST1_HERE",
                "board_sn": "LOCAL_SN2_HERE" if is_car2 else "LOCAL_SN1_HERE",
                "domain_id": 1 if is_car2 else 2,
                "boot_id": eff_boot,
            }

        sensors_ext = {
            "imu": (
                {
                    "status": "stale" if (scenario == "sample_timeout" and step >= 6) else "ok",
                    "summary": "板载 /imu/data_board 20.0 Hz · Yesense 200.0 Hz",
                    "reason": "sample_timeout" if (scenario == "sample_timeout" and step >= 6) else "ok",
                }
            ),
            "lidar": (
                {
                    "status": "unavailable",
                    "summary": "0.0 Hz (0 帧输入受阻 · UNKNOWN)",
                    "reason": "zero_frames_blocked",
                    "fault": True,
                }
                if is_car2
                else {
                    "status": "stale" if (scenario == "sample_timeout" and step >= 6) else "ok",
                    "summary": "LSN10P /scan 10.02 Hz (530 束)",
                    "reason": "sample_timeout" if (scenario == "sample_timeout" and step >= 6) else "ok",
                    "fault": False,
                }
            ),
        }

        def build_snap() -> dict:
            return {
                "mode": "readonly_local_trial",
                "event": "state",
                "vehicle_id": vehicle_id,
                "session_id": session_id,
                "transport_connected": None,
                "identity_verification": "caller_review_claim_only",
                "source_mode": "synthetic_local",
                "binding": wire_binding,
                "clock": {"validity": True, "reason": "local_mock_monotonic"},
                "voltage": _enrich_record(state.get_battery_status(vehicle_id), session_id),
                "raw": _enrich_record(
                    state.get_state(vehicle_id, source="raw_odometry", frame="odom_combined"),
                    session_id,
                ),
                "filtered": _enrich_record(
                    state.get_state(vehicle_id, source="filtered_odometry", frame="odom_combined"),
                    session_id,
                ),
                "u2_sensors": sensors_ext,
            }

        frame_obj = framer.frame(build_snap)
        sys.stdout.write(json.dumps(frame_obj, separators=(",", ":")) + "\n")
        sys.stdout.flush()
        time.sleep(interval_s)

    # Emit clean terminal collector_stopped frame
    def build_stop() -> dict:
        return {
            "mode": "readonly_local_trial",
            "event": "collector_stopped",
            "vehicle_id": vehicle_id,
            "session_id": session_id,
            "transport_connected": None,
            "identity_verification": "caller_review_claim_only",
            "source_mode": "synthetic_local",
            "binding": binding.wire(),
            "clock": {"validity": True, "reason": "collector_stopped"},
        }

    stop_obj = framer.frame(build_stop)
    sys.stdout.write(json.dumps(stop_obj, separators=(",", ":")) + "\n")
    sys.stdout.flush()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vehicle-id", required=True, choices=tuple(IDENTITIES.keys()))
    parser.add_argument("--peer-id", required=True)
    parser.add_argument("--stream-token", required=True)
    parser.add_argument(
        "--scenario",
        default="normal",
        choices=("normal", "sample_timeout", "abrupt_disconnect", "wrong_identity"),
    )
    parser.add_argument("--max-frames", type=int, default=80)
    parser.add_argument("--interval-s", type=float, default=0.12)
    args = parser.parse_args(argv)
    return run_producer(
        vehicle_id=args.vehicle_id,
        peer_id=args.peer_id,
        stream_token=args.stream_token,
        scenario=args.scenario,
        max_frames=args.max_frames,
        interval_s=args.interval_s,
    )


if __name__ == "__main__":
    raise SystemExit(main())
