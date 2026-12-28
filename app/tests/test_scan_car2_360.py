"""2 号车全周测距离线验证，不连接实车。"""
import csv
import io
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from tools import scan_car2_360 as probe


def frame():
    return dict(header=dict(frame_id="lidar_frame", stamp=dict(sec=1, nanosec=2)),
                angle_min=-math.pi, angle_increment=math.tau / 1440,
                range_min=0.1, range_max=10.0, ranges=[None] * 1440)


class ScanTests(unittest.TestCase):
    def test_full_circle_filters_invalid_and_uses_nearest_at_wraparound(self):
        msg = frame()
        ranges = msg["ranges"]
        ranges[0], ranges[360], ranges[1080] = 0.1, 10.0, 1.1
        ranges[719:722] = [0.32, 0.7, 0.4]  # 359.75° 和 0.25° 都归入 0°
        ranges[120:127] = [float("nan"), float("inf"), -1, 0, 0.099, 10.01, True]
        with patch.object(probe, "RosBridge") as bridge:
            def send():
                bridge.call_args.kwargs["on_status"](True)
                bridge.call_args.kwargs["on_message"]("/scan_raw", msg)
            bridge.return_value.start.side_effect = send
            distances = probe.nearest_by_degree(probe.read_scan("dummy", 9090, 0.1))
            bridge.return_value.subscribe.assert_called_once_with("/scan_raw", throttle_ms=100)
            bridge.return_value.unsubscribe.assert_called_once_with("/scan_raw")
            bridge.return_value.stop.assert_called_once()
            bridge.return_value.publish.assert_not_called()
        self.assertEqual(len(distances), 360)
        self.assertEqual([(i, v) for i, v in enumerate(distances) if v is not None],
                         [(0, 0.32), (90, 1.1), (180, 0.1), (270, 10.0)])

    def test_disconnect_and_partial_scans_do_not_yield_old_data(self):
        with patch.object(probe, "RosBridge") as bridge:
            def send():
                status = bridge.call_args.kwargs["on_status"]
                message = bridge.call_args.kwargs["on_message"]
                status(True)
                message("/scan_raw", frame())
                status(False)
                message("/scan_raw", frame())
                status(True)
                message("/odom", frame())
                partial = frame()
                partial["ranges"] = partial["ranges"][:1300]
                message("/scan_raw", partial)
            bridge.return_value.start.side_effect = send
            with self.assertRaisesRegex(TimeoutError, "完整一圈"):
                probe.read_scan("dummy", 9090, 0.01)
            bridge.return_value.unsubscribe.assert_called_once_with("/scan_raw")
            bridge.return_value.stop.assert_called_once()

    def test_only_verified_second_car_is_used(self):
        cfg = dict(car=dict(profile_id="car1", host="one", ws_port=9091),
                   cars=[dict(id=probe.CAR_ID, sta_host="two"), dict(id="car1", sta_host="one")])
        with patch.object(probe, "local_password", return_value=""), \
                patch.object(probe, "verify_vehicle_identity") as verify:
            verify.return_value = dict(ok=True, identity="car1")
            with self.assertRaisesRegex(RuntimeError, "不是 2 号车"):
                probe.car2_endpoint(cfg)
            self.assertEqual(verify.call_args.args[0], "two")
            verify.return_value = dict(ok=True, identity=probe.CAR_ID)
            self.assertEqual(probe.car2_endpoint(cfg), ("two", 9091))

    def test_no_echo_csv_retains_all_angles_and_will_not_overwrite(self):
        scan = frame()
        scan["received_at"] = time.monotonic()
        with tempfile.TemporaryDirectory() as folder, \
                patch.object(probe, "car2_endpoint", return_value=("two", 9090)), \
                patch.object(probe, "read_scan", return_value=scan), \
                patch("sys.stdout", new_callable=io.StringIO) as output, \
                patch("sys.stderr", new_callable=io.StringIO):
            dest = Path(folder) / "scan.csv"
            with patch.object(Path, "read_text", return_value="{}"):
                self.assertEqual(probe.main(["--csv", str(dest)]), 0)
                self.assertIn("整圈无有效回波", output.getvalue())
                scan["ranges"][0] = 1.0
                self.assertEqual(probe.main(["--csv", str(dest)]), 1)
            with dest.open(encoding="utf-8-sig", newline="") as stream:
                self.assertEqual(list(csv.DictReader(stream)),
                                 [dict(angle_deg=str(i), distance_m="") for i in range(360)])
