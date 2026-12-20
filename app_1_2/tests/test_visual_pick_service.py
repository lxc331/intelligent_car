import json
import queue
import tempfile
import time
import unittest
from pathlib import Path

from app_1_2.core.visual_pick_service import VisualPickService


class FakeTracker:
    def __init__(self, color):
        self.color = color
        self.started = False
        self.stopped = False
        self.reset_color = None
        self.observation = {
            "frame_id": 4,
            "seen_at": 0.0,
            "target": None,
            "stable": 0,
        }

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def reset(self, color=None):
        if color:
            self.color = color
            self.reset_color = color
        self.observation.update(stable=0, target=None)

    def submit(self, payload):
        pass

    def snapshot(self):
        return dict(self.observation)


class FakeCameraHub:
    def __init__(self):
        self.queues = {}

    def subscribe(self, vehicle_id):
        subscriber = queue.Queue(maxsize=1)
        self.queues[vehicle_id] = subscriber
        return subscriber

    def unsubscribe(self, vehicle_id, subscriber):
        pass


class FakeControlHub:
    def __init__(self):
        self.servo_calls = []
        self.stopped = []
        self.connected = True

    def is_connected(self, vehicle_id):
        return self.connected

    def stop_vehicle(self, vehicle_id):
        self.stopped.append(vehicle_id)

    def publish_servo_targets(self, vehicle_id, targets, duration):
        self.servo_calls.append((vehicle_id, dict(targets), duration))
        return True

    def odometry(self, vehicle_id):
        return {"pose": (0.0, 0.0, 0.0), "seen_at": time.monotonic()}

    def drive_visual(self, vehicle_id, vx, wz):
        return True


class VisualPickServiceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.trackers = []

        def tracker_factory(color):
            tracker = FakeTracker(color)
            self.trackers.append(tracker)
            return tracker

        self.camera = FakeCameraHub()
        self.control = FakeControlHub()
        config = {
            "servo": {
                "ids": {"pitch": 1, "yaw": 2, "arm": 3, "gripper": 4},
                "actions": {
                    "open": 2000,
                    "close": 1500,
                    "half_open": 1750,
                    "arm_up": 1200,
                    "arm_down": 1700,
                    "look_down": 1300,
                    "look_forward": 1500,
                },
                "limits": {
                    "pitch": [1150, 2250],
                    "yaw": [650, 2350],
                    "arm": [1200, 2000],
                    "gripper": [1500, 2000],
                },
            },
            "tracking_pick": {
                "color": "red",
                "stable_frames": 3,
                "frame_timeout": 0.6,
                "calibrations": {},
                "preparation_poses": {},
                "max_speed": 0.06,
                "min_speed": 0.02,
                "max_turn": 0.3,
                "turn_gain": 1.2,
                "control_hz": 10,
                "x_tolerance": 0.035,
                "arrive_margin": 0,
                "overshoot_margin": 0.08,
                "straight_margin": 0.12,
                "near_align_enter": 0.04,
                "near_align_exit": 0.015,
                "close_x_tolerance": 0.02,
                "lost_timeout": 2,
                "odom_timeout": 0.8,
                "max_seconds": 45,
                "max_distance": 0.8,
            },
        }
        self.service = VisualPickService(
            [
                {
                    "vehicle_id": "CAR-1",
                    "host": "10.0.0.1",
                    "transport": "sta",
                    "config": config,
                }
            ],
            self.camera,
            self.control,
            calibration_path=Path(self.temp.name) / "calibrations.json",
            tracker_factory=tracker_factory,
        )

    def tearDown(self):
        self.service.stop()
        self.temp.cleanup()

    def test_analysis_switch_starts_and_stops_colour_tracker(self):
        result = self.service.set_analysis_enabled("CAR-1", True)
        self.assertTrue(result["ok"])
        self.assertTrue(self.trackers[0].started)
        self.assertTrue(result["state"]["enabled"])

        result = self.service.set_analysis_enabled("CAR-1", False)
        self.assertTrue(result["ok"])
        self.assertTrue(self.trackers[0].stopped)
        self.assertFalse(result["state"]["enabled"])

    def test_prepare_uses_original_pose_and_open_gripper(self):
        self.service.set_analysis_enabled("CAR-1", True)
        result = self.service.prepare("CAR-1")
        self.assertTrue(result["ok"])
        vehicle_id, targets, duration = self.control.servo_calls[-1]
        self.assertEqual(vehicle_id, "CAR-1")
        self.assertEqual(targets["gripper"], 2000)
        self.assertEqual(targets["pitch"], 1300)
        self.assertEqual(targets["arm"], 1700)
        self.assertEqual(duration, 1.0)

    def test_stable_near_target_is_saved_as_two_jaw_calibration(self):
        self.service.set_analysis_enabled("CAR-1", True)
        self.service.prepare("CAR-1")
        self.service._prepared_at["CAR-1"] = time.monotonic() - 2.0
        self.trackers[0].observation = {
            "frame_id": 5,
            "seen_at": time.monotonic(),
            "stable": 5,
            "target": {
                "x": 0.5,
                "y": 0.8,
                "width": 0.2,
                "height": 0.2,
                "area": 0.04,
            },
        }
        result = self.service.calibrate("CAR-1")
        self.assertTrue(result["ok"])
        saved = json.loads(
            self.service.calibration_path.read_text(encoding="utf-8")
        )
        calibration = saved["CAR-1:red"]
        self.assertEqual(calibration["x"], 0.5)
        self.assertEqual(calibration["version"], 2)
        self.assertTrue(calibration["contact_confirmed"])


if __name__ == "__main__":
    unittest.main()
