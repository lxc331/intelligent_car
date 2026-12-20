import unittest

from app_1_2.core.control_hub import ControlHub


class FakeBridge:
    def __init__(self):
        self.messages = []

    def publish(self, topic, message):
        self.messages.append((topic, message))
        return True


class FakeSession:
    def __init__(self, vehicle_id, host, **kwargs):
        self.id = vehicle_id
        self.host = host
        self.connected = True
        self.battery_mv = 7420.0
        self.published = []
        self.stops = 0
        self.started = False
        self.stopped = False
        self.bridge = FakeBridge()

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def snapshot(self):
        return {
            "id": self.id,
            "host": self.host,
            "ws_connected": self.connected,
            "battery_mv": self.battery_mv,
            "reason": "在线" if self.connected else "等待 ROS 连接",
        }

    def publish_twist(self, vx=0.0, vy=0.0, wz=0.0, quiet=False):
        self.published.append((vx, vy, wz, quiet))
        return self.connected

    def stop_base(self):
        self.stops += 1


class ControlHubTests(unittest.TestCase):
    def setUp(self):
        self.sessions = {}

        def factory(vehicle_id, host, **kwargs):
            session = FakeSession(vehicle_id, host, **kwargs)
            self.sessions[vehicle_id] = session
            return session

        self.hub = ControlHub(
            [
                {
                    "vehicle_id": "CAR-1",
                    "name": "一号车",
                    "host": "10.0.0.1",
                    "transport": "sta",
                    "ws_port": 9090,
                    "http_port": 8080,
                    "base_topic": "/controller/cmd_vel",
                    "turn_speed": 0.4,
                    "config": {
                        "servo": {
                            "ids": {"gripper": 4, "arm": 3},
                            "actions": {
                                "open": 2000,
                                "close": 1500,
                                "half_open": 1750,
                                "arm_up": 1200,
                                "arm_down": 1700,
                            },
                            "limits": {
                                "gripper": [1500, 2000],
                                "arm": [1200, 2000],
                            },
                        }
                    },
                },
                {
                    "vehicle_id": "CAR-2",
                    "name": "二号车",
                    "host": "10.0.0.2",
                    "transport": "sta",
                },
            ],
            session_factory=factory,
            deadman_seconds=1.0,
        )
        self.hub.start()

    def tearDown(self):
        self.hub.stop()

    def test_starts_one_original_vehicle_session_per_car(self):
        self.assertEqual(set(self.sessions), {"CAR-1", "CAR-2"})
        self.assertTrue(all(session.started for session in self.sessions.values()))

    def test_forward_and_strafe_commands_use_expected_twist(self):
        result = self.hub.press("CAR-1", "forward", 0.1)
        self.assertTrue(result["ok"])
        self.assertEqual(self.sessions["CAR-1"].published[-1], (0.1, 0.0, 0.0, True))

        result = self.hub.press("CAR-1", "strafe_left", 0.08)
        self.assertTrue(result["ok"])
        self.assertEqual(self.sessions["CAR-1"].published[-1], (0.0, 0.08, 0.0, True))

    def test_release_and_deadman_send_stop(self):
        self.hub.press("CAR-1", "backward", 0.06)
        self.hub.release("CAR-1")
        self.assertEqual(self.sessions["CAR-1"].stops, 1)

        self.hub.press("CAR-1", "turn_left", 0.06)
        self.hub.tick_once(now=10**12)
        self.assertGreaterEqual(self.sessions["CAR-1"].stops, 2)
        self.assertIsNone(self.hub.state("CAR-1")["hold"])

    def test_battery_uses_original_app_voltage_threshold_value(self):
        state = self.hub.state("CAR-1")
        self.assertEqual(state["battery_mv"], 7420.0)
        self.assertEqual(state["battery_voltage"], 7.42)

    def test_keyboard_combinations_match_original_teleop(self):
        result = self.hub.press_keys("CAR-1", ["w", "d"], 0.1)
        self.assertTrue(result["ok"])
        self.assertEqual(
            self.sessions["CAR-1"].published[-1],
            (0.1, 0.0, -0.4, True),
        )

        result = self.hub.press_keys("CAR-1", ["w", "q"], 0.1)
        self.assertTrue(result["ok"])
        vx, vy, wz, quiet = self.sessions["CAR-1"].published[-1]
        self.assertAlmostEqual(vx, 0.1 / (2 ** 0.5))
        self.assertAlmostEqual(vy, 0.1 / (2 ** 0.5))
        self.assertEqual(wz, 0.0)
        self.assertTrue(quiet)

    def test_keyboard_rejects_unknown_keys(self):
        result = self.hub.press_keys("CAR-1", ["w", "x"], 0.1)
        self.assertFalse(result["ok"])

    def test_stale_keyboard_press_cannot_override_newer_release(self):
        self.hub.press_keys("CAR-1", ["w"], 0.1, sequence=10)
        self.hub.release("CAR-1", sequence=11)
        stale = self.hub.press_keys("CAR-1", ["w"], 0.1, sequence=10)
        self.assertTrue(stale["ok"])
        self.assertTrue(stale["stale"])
        self.assertIsNone(self.hub.state("CAR-1")["hold"])

    def test_gripper_action_uses_original_servo_topic_and_config(self):
        result = self.hub.servo_action("CAR-1", "open")
        self.assertTrue(result["ok"])
        topic, message = self.sessions["CAR-1"].bridge.messages[-1]
        self.assertEqual(topic, "/ros_robot_controller/pwm_servo/set_state")
        self.assertEqual(message["duration"], 0.8)
        self.assertEqual(
            message["state"][0],
            {"id": [4], "position": [2000], "offset": [0]},
        )


if __name__ == "__main__":
    unittest.main()
