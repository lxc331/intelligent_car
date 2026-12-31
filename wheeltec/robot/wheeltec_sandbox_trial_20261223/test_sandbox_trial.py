#!/usr/bin/env python3
"""Offline unit & closed-loop Ackermann simulation tests for Car 1 sandbox trial."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

from route_controller import (
    AckermannPurePursuit,
    build_dense_route,
    evaluate_voltage,
    load_voltage_limits,
    min_front_range,
    network_file,
    parse_c30d_frames,
    parse_p5_pgm,
    score_scan_on_map,
    voltage_allows_motion,
)

ROAD_NET = network_file(PROJECT_ROOT)
MAP_PGM = PROJECT_ROOT / "maps/sandbox_track_20261102_9610ae51/original/map.pgm"
KEEPOUT_PGM = PROJECT_ROOT / "maps/sandbox_track_20261102_9610ae51/original/keepout.pgm"
VOLTAGE_CFG = PROJECT_ROOT / "config/test_voltage.json"


def _make_c30d_frame(mv: int, vx_mms: int = 0, flag_stop: int = 0) -> bytes:
    arr = bytearray(24)
    arr[0] = 0x7B
    arr[1] = flag_stop & 0xFF
    arr[2] = (vx_mms >> 8) & 0xFF
    arr[3] = vx_mms & 0xFF
    arr[20] = (mv >> 8) & 0xFF
    arr[21] = mv & 0xFF
    bcc = 0
    for b in arr[:22]:
        bcc ^= b
    arr[22] = bcc
    arr[23] = 0x7D
    return bytes(arr)


def _footprint_clear(w: int, h: int, pix: bytes, x: float, y: float, yaw: float) -> bool:
    c, s = math.cos(yaw), math.sin(yaw)
    for lx in (-0.10, -0.05, 0.0, 0.07, 0.14, 0.22):
        for ly in (-0.085, 0.0, 0.085):
            wx = x + c * lx - s * ly
            wy = y + s * lx + c * ly
            px = int(round((wx - (-5.04)) / 0.05))
            py = int(round(h - (wy - (-7.53)) / 0.05))
            if not (0 <= px < w and 0 <= py < h) or pix[py * w + px] < 100:
                return False
    return True


class SandboxTrialOfflineTests(unittest.TestCase):
    def test_01_voltage_gates_match_sandbox_trial_policy(self):
        limits = load_voltage_limits(VOLTAGE_CFG, "wheeltec-02", "sandbox-trial")
        self.assertEqual(limits["emergency_below_v"], 10.5)
        self.assertEqual(limits["charge_stop_at_or_below_v"], 10.5)
        self.assertEqual(limits["reminder_at_or_below_v"], 11.1)

        self.assertEqual(evaluate_voltage(10.49, limits), "emergency")
        self.assertFalse(voltage_allows_motion(10.49, limits))
        self.assertEqual(evaluate_voltage(10.500, limits), "charge_stop")
        self.assertFalse(voltage_allows_motion(10.500, limits))
        self.assertEqual(evaluate_voltage(10.501, limits), "reminder")
        self.assertTrue(voltage_allows_motion(10.501, limits))
        self.assertEqual(evaluate_voltage(11.10, limits), "reminder")
        self.assertTrue(voltage_allows_motion(11.10, limits))
        self.assertEqual(evaluate_voltage(12.20, limits), "ok")
        self.assertTrue(voltage_allows_motion(12.20, limits))
        self.assertFalse(voltage_allows_motion(float("nan"), limits))

    def test_02_c30d_frame_parser(self):
        good = _make_c30d_frame(12150, vx_mms=0, flag_stop=0)
        corrupt = bytearray(_make_c30d_frame(12150))
        corrupt[22] ^= 0xFF
        parsed = parse_c30d_frames(b"\x00\xAA" + bytes(corrupt) + good + _make_c30d_frame(11980))
        self.assertEqual(len(parsed), 2)
        self.assertAlmostEqual(parsed[0]["voltage_v"], 12.15, places=3)
        self.assertAlmostEqual(parsed[1]["voltage_v"], 11.98, places=3)

    def test_03_closed_loop_ackermann_sim_clears_map_and_keepout(self):
        path = build_dense_route(ROAD_NET)
        mw, mh, mpix = parse_p5_pgm(MAP_PGM.read_bytes())
        kw, kh, kpix = parse_p5_pgm(KEEPOUT_PGM.read_bytes())

        for r_min in (0.25, 0.30, 0.35, 0.40):
            for dx, dy, dyaw_deg in ((0.0, 0.0, 0.0), (0.04, -0.04, 10.0), (-0.04, 0.04, -10.0)):
                tracker = AckermannPurePursuit(path, lookahead_m=0.24, min_turning_r_m=0.30)
                x, y, yaw = path[0][0] + dx, path[0][1] + dy, path[0][2] + math.radians(dyaw_deg)
                reached = False
                for _ in range(700):
                    cmd = tracker.step(x, y, yaw)
                    if cmd["status"] == "GOAL_REACHED":
                        reached = True
                        self.assertEqual(cmd["vx"], 0.0)
                        self.assertEqual(cmd["wz"], 0.0)
                        break
                    self.assertEqual(cmd["status"], "TRACKING", f"Failed at r_min={r_min}: {cmd}")
                    # Enforce physical vehicle R_min clamp
                    vx = cmd["vx"]
                    max_phys_wz = vx / r_min
                    wz = max(-max_phys_wz, min(max_phys_wz, cmd["wz"]))
                    x += vx * math.cos(yaw) * 0.05
                    y += vx * math.sin(yaw) * 0.05
                    yaw += wz * 0.05
                    self.assertTrue(_footprint_clear(mw, mh, mpix, x, y, yaw),
                                    f"Map collision r_min={r_min} pert={(dx,dy,dyaw_deg)}")
                    self.assertTrue(_footprint_clear(kw, kh, kpix, x, y, yaw),
                                    f"Keepout collision r_min={r_min} pert={(dx,dy,dyaw_deg)}")
                self.assertTrue(reached, f"Did not reach 250 for r_min={r_min}")

    def test_04_front_lidar_and_off_track_guards(self):
        # 360 beams from -pi to +pi, 1 deg step
        ranges = [2.0] * 360
        ranges[180] = 0.15  # 0 rad straight ahead
        self.assertAlmostEqual(
            min_front_range(ranges, -math.pi, math.radians(1.0)), 0.15, places=3
        )
        # Side obstacle at +90 deg ignored by +-18 deg front sector
        ranges_side = [2.0] * 360
        ranges_side[270] = 0.12
        self.assertAlmostEqual(
            min_front_range(ranges_side, -math.pi, math.radians(1.0)), 2.0, places=3
        )
        # Off-track triggers immediate stop
        path = build_dense_route(ROAD_NET)
        tracker = AckermannPurePursuit(path)
        res = tracker.step(path[0][0] + 0.50, path[0][1], path[0][2])
        self.assertEqual(res["status"], "OFF_TRACK_STOP")
        self.assertEqual(res["vx"], 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
