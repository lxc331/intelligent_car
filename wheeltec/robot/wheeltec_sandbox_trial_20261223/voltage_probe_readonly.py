#!/usr/bin/env python3
"""Read-only C30D battery voltage probe on /dev/wheeltec_controller before chassis launch.

Opens serial port O_RDONLY | O_NOCTTY (never writes a single byte), decodes BCC-verified
24-byte frames, evaluates against sandbox-trial voltage limits, and exits cleanly.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import select
import statistics
import sys
import termios
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from route_controller import evaluate_voltage, load_voltage_limits, parse_c30d_frames, voltage_allows_motion


def _configure_115200_raw(fd: int) -> None:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
    attrs[3] = 0  # lflag
    attrs[4] = termios.B115200  # ispeed
    attrs[5] = termios.B115200  # ospeed
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/wheeltec_controller")
    parser.add_argument("--vehicle-id", choices=("wheeltec-01", "wheeltec-02"), default="wheeltec-02")
    parser.add_argument("--voltage-config", type=Path, required=True)
    parser.add_argument("--timeout-s", type=float, default=3.5)
    parser.add_argument("--min-frames", type=int, default=4)
    args = parser.parse_args()

    limits = load_voltage_limits(args.voltage_config, args.vehicle_id, "sandbox-trial")
    buf = bytearray()
    frames = []
    started = time.monotonic()
    fd = os.open(args.device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    original = None
    try:
        original = termios.tcgetattr(fd)
        _configure_115200_raw(fd)
        while time.monotonic() - started < args.timeout_s:
            ready, _, _ = select.select([fd], [], [], 0.25)
            if not ready:
                continue
            chunk = os.read(fd, 512)
            if not chunk:
                continue
            buf.extend(chunk)
            parsed = parse_c30d_frames(bytes(buf))
            frames.extend(parsed)
            buf = buf[-23:]
            if len(frames) >= args.min_frames:
                break
    finally:
        try:
            if original is not None:
                termios.tcsetattr(fd, termios.TCSANOW, original)
        finally:
            os.close(fd)

    if not frames or len(frames) < args.min_frames:
        result = {
            "ok": False,
            "vehicle_id": args.vehicle_id,
            "reason": "insufficient_c30d_frames" if frames else "no_valid_c30d_frames",
            "frame_count": len(frames),
            "limits": limits,
            "level": "invalid",
            "allows_motion": False,
        }
        print(json.dumps(result, ensure_ascii=False))
        return 2

    voltages = [f["voltage_v"] for f in frames]
    med_v = round(statistics.median(voltages), 3)
    # Keep the median for comparison, but never mask a low reading.
    lowest = min(voltages) if max(voltages) < 20 else None
    level = evaluate_voltage(lowest, limits)
    allowed = voltage_allows_motion(lowest, limits)
    result = {
        "ok": True,
        "vehicle_id": args.vehicle_id,
        "device": args.device,
        "frame_count": len(frames),
        "voltage_v": med_v,
        "min_v": min(voltages),
        "max_v": max(voltages),
        "last_flag_stop": frames[-1]["flag_stop"],
        "limits": limits,
        "level": level,
        "allows_motion": allowed,
    }
    print(json.dumps(result, ensure_ascii=False))
    return 0 if allowed else 2 if level == "invalid" else 3


if __name__ == "__main__":
    raise SystemExit(main())
