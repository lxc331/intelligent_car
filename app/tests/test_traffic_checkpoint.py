"""Route-driven traffic-light checkpoint rules, without Tk or ROS."""
import math
import copy
import types
import unittest
from unittest.mock import Mock

from carapp.config import DEFAULTS
from carapp.core.traffic_checkpoint import (
    TrafficCheckpoint, TrafficCheckpointObserver, TrafficCheckpointPolicy,
    TrafficCheckpointSettings)
from carapp.features.navigation import NavigationTask


def signal(color="green", *, axis="h", age=.1, stale=False, error=""):
    color = (color or "").lower()
    return dict(available=bool(color) and not stale, age=age,
                axis=axis, color=color,
                red=color in ("red", "yellow"), green=color == "green",
                clear=color == "green",
                error=error)


class SettingsTests(unittest.TestCase):
    def test_defaults_reuse_the_per_vehicle_traffic_light_camera_angles(self):
        traffic = dict(DEFAULTS["traffic_light"])
        traffic.update(confirm_pitch=1680, restore_pitch=1490)
        settings = TrafficCheckpointSettings.from_config(
            DEFAULTS["navigation"], traffic)
        self.assertTrue(settings.enabled)
        self.assertEqual(settings.camera_pitch, 1680)
        self.assertEqual(settings.restore_pitch, 1490)
        self.assertAlmostEqual(settings.approach_distance, .20)
        self.assertAlmostEqual(settings.stop_distance, .05)
        self.assertAlmostEqual(settings.red_speed, .08)

    def test_invalid_values_are_rejected(self):
        for values in (
                dict(approach_distance=.1), dict(stop_distance=.4),
                dict(red_speed=0.), dict(settle_seconds=-.1),
                dict(signal_timeout=math.inf), dict(camera_pitch=1000)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                TrafficCheckpointSettings(**values)

    def test_global_red_clear_release_default_is_unchanged(self):
        self.assertEqual(DEFAULTS["traffic_light"]["release_green_frames"], 0)


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.checkpoint = TrafficCheckpoint(42, 0., 0.)
        self.policy = TrafficCheckpointPolicy(
            TrafficCheckpointSettings(settle_seconds=.3, signal_timeout=1.2))
        self.policy.start((self.checkpoint,))

    def test_far_route_does_not_start_camera_or_slow_the_car(self):
        state = self.policy.update((2., 0., 0.), signal("red"), 10.)
        self.assertFalse(state["observing"])
        self.assertFalse(state["blocked"])
        self.assertIsNone(state["speed_limit"])

    def test_red_inside_approach_distance_only_limits_speed(self):
        self.policy.update((.15, 0., 0.), signal("green"), 10.)
        state = self.policy.update((.15, 0., 0.), signal("red"), 10.31)
        self.assertTrue(state["observing"])
        self.assertFalse(state["blocked"])
        self.assertAlmostEqual(state["speed_limit"], .08)
        self.assertIn("减速", state["reason"])

    def test_red_at_checkpoint_stops_until_red_disappears(self):
        self.policy.update((.05, 0., 0.), signal("green"), 10.)
        red = self.policy.update((.05, 0., 0.), signal("red"), 10.31)
        self.assertTrue(red["blocked"])
        self.assertEqual(red["checkpoint_node"], 42)
        self.assertEqual(red["reason"], "红绿灯检查点：广播红灯/黄灯，停车")

        cleared = self.policy.update((.05, 0., 0.), signal("green"), 11.)
        self.assertFalse(cleared["blocked"])
        self.assertFalse(cleared["observing"])
        self.assertIsNone(cleared["checkpoint_node"])

    def test_red_hold_survives_pose_dropout_and_checkpoint_overshoot(self):
        self.policy.update((.15, 0., 0.), signal("green"), 10.)
        red = self.policy.update((.04, 0., 0.), signal("red"), 10.31)
        self.assertTrue(red["blocked"])

        missing = self.policy.update(None, signal("red"), 11.)
        self.assertTrue(missing["blocked"])
        self.assertIn("定位", missing["reason"])

        invalid = self.policy.update((math.nan, 0., 0.), signal("red"), 11.2)
        self.assertTrue(invalid["blocked"])

        passed = self.policy.update((.4, 0., 0.), signal("red"), 11.4)
        self.assertTrue(passed["blocked"])
        self.assertEqual(passed["checkpoint_node"], 42)

        cleared = self.policy.update((.4, 0., 0.), signal("green"), 11.8)
        self.assertFalse(cleared["blocked"])
        self.assertFalse(cleared["observing"])

    def test_missing_or_stale_broadcast_holds_at_the_stop_line(self):
        state = self.policy.update((.05, 0., 0.),
                                   signal(color=None, age=None), .7)
        self.assertTrue(state["blocked"])
        self.assertFalse(state["signal_ready"])
        self.assertIn("等待有效广播", state["reason"])

    def test_clear_light_at_the_stop_line_passes_without_stopping(self):
        self.policy.update((.05, 0., 0.), signal("green"), 10.)
        state = self.policy.update((.05, 0., 0.), signal("green"), 10.31)
        self.assertFalse(state["blocked"])
        self.assertFalse(state["observing"])

    def test_multiple_checkpoints_are_consumed_in_route_order(self):
        second = TrafficCheckpoint(43, 2., 0.)
        self.policy.start((self.checkpoint, second))
        self.policy.update((.05, 0., 0.), signal("green"), 10.)
        self.policy.update((.05, 0., 0.), signal("green"), 10.31)
        self.policy.update((1.85, 0., 0.), signal("red"), 11.)
        state = self.policy.update((1.85, 0., 0.), signal("red"), 11.31)
        self.assertEqual(state["checkpoint_node"], 43)
        self.assertFalse(state["blocked"])
        self.assertAlmostEqual(state["speed_limit"], .08)


class MotionInterlockTests(unittest.TestCase):
    def task(self, checkpoint):
        task = NavigationTask.__new__(NavigationTask)
        task.feature = types.SimpleNamespace(ctx=types.SimpleNamespace(
            motion_interlock=lambda: dict(
                enabled=False, blocked=False, speed_limit=None, reason='未开启')))
        task._traffic_checkpoint_snapshot = checkpoint
        return task

    def test_red_approach_supplies_speed_limit_without_pausing(self):
        state = self.task(dict(enabled=True, observing=True, blocked=False,
                               speed_limit=.08, reason='前方红灯，减速')).motion_interlock()
        self.assertTrue(state['enabled'])
        self.assertFalse(state['blocked'])
        self.assertAlmostEqual(state['speed_limit'], .08)

    def test_checkpoint_stop_pauses_and_release_restores_base_speed(self):
        task = self.task(dict(enabled=True, observing=True, blocked=True,
                              speed_limit=None, reason='红灯，停车'))
        self.assertTrue(task.motion_interlock()['blocked'])
        task._traffic_checkpoint_snapshot = {}
        state = task.motion_interlock()
        self.assertFalse(state['enabled'])
        self.assertFalse(state['blocked'])
        self.assertIsNone(state['speed_limit'])


class ObserverGuardTests(unittest.TestCase):
    def observer(self, **state):
        observer = TrafficCheckpointObserver.__new__(TrafficCheckpointObserver)
        observer.policy = types.SimpleNamespace(snapshot=lambda: dict(state))
        return observer

    def test_red_speed_limit_is_applied_without_blocking(self):
        sent = []
        self.observer(blocked=False, speed_limit=.08).guard_twist(
            .15, 0., .3, lambda vx, vy, wz: sent.append((vx, vy, wz)) or True)
        self.assertAlmostEqual(sent[0][0], .08)
        self.assertAlmostEqual(sent[0][2], .16)

    def test_checkpoint_hold_sends_zero(self):
        sent = []
        self.observer(blocked=True, speed_limit=None).guard_twist(
            .15, 0., .3, lambda vx, vy, wz: sent.append((vx, vy, wz)) or True)
        self.assertEqual(sent, [(0., 0., 0.)])


class BroadcastObserverTests(unittest.TestCase):
    def observer(self, snapshot):
        settings = TrafficCheckpointSettings(settle_seconds=.3, signal_timeout=1.2)
        observer = TrafficCheckpointObserver(snapshot, settings, clock=lambda: 10.31)
        observer.start((TrafficCheckpoint(42, 0., 0.),))
        return observer

    @staticmethod
    def broadcast(**state):
        return dict(state=state, age=.1, stale=False, error="")

    def test_horizontal_route_uses_h_and_vertical_route_uses_v(self):
        snapshot = lambda: self.broadcast(h="red", v="green")
        observer = self.observer(snapshot)
        observer.update((.15, 0., 0.), 10.)
        red = observer.update((.15, 0., 0.), 10.31)
        self.assertTrue(red["red"])
        self.assertEqual(red["signal_axis"], "h")

        observer = self.observer(snapshot)
        observer.update((.15, 0., math.pi / 2), 10.)
        green = observer.update((.15, 0., math.pi / 2), 10.31)
        self.assertTrue(green["green"])
        self.assertFalse(green["red"])
        self.assertEqual(green["signal_axis"], "v")

    def test_yellow_and_stale_broadcast_hold_at_the_stop_line(self):
        yellow = self.observer(lambda: self.broadcast(h="yellow"))
        yellow.policy.update((.03, 0., 0.), signal("green"), 10.)
        state = yellow.update((.03, 0., 0.), 10.31)
        self.assertTrue(state["blocked"])
        self.assertIn("红灯/黄灯", state["reason"])

        stale = self.observer(lambda: dict(
            state={"h": "green"}, age=.1, stale=True, error=""))
        stale.policy.update((.03, 0., 0.), signal("green"), 10.)
        state = stale.update((.03, 0., 0.), 10.31)
        self.assertTrue(state["blocked"])
        self.assertIn("等待有效广播", state["reason"])

    def test_axis_is_latched_when_heading_noise_crosses_a_quadrant(self):
        snapshot = lambda: self.broadcast(h="red", v="green")
        observer = self.observer(snapshot)
        observer.policy.update((.15, 0., 0.), signal("green"), 10.)
        red = observer.update((.03, 0., math.pi / 2), 10.31)
        self.assertTrue(red["blocked"])
        self.assertEqual(red["signal_axis"], "h")

        still_red = observer.update((.35, 0., -math.pi / 2), 10.7)
        self.assertTrue(still_red["blocked"])
        self.assertEqual(still_red["signal_axis"], "h")


class BroadcastWiringTests(unittest.TestCase):
    def task(self, receiver):
        task = NavigationTask.__new__(NavigationTask)
        task.vehicle_id = "HW-TEST"
        task._traffic_checkpoint = None
        cfg = copy.deepcopy(DEFAULTS)
        task.feature = types.SimpleNamespace(ctx=types.SimpleNamespace(
            config_for=lambda vehicle_id: cfg,
            signal_receiver=lambda: receiver))
        return task

    def test_checkpoint_observer_wraps_the_shared_broadcast_receiver(self):
        snapshot = Mock(return_value=dict(state=None, age=None, stale=True, error=""))
        receiver = types.SimpleNamespace(
            running=True, snapshot=snapshot)
        observer = self.task(receiver)._checkpoint_observer()
        self.assertIs(observer.snapshot_source, snapshot)

    def test_broadcast_bind_failure_prevents_checkpoint_start(self):
        receiver = types.SimpleNamespace(
            running=False, start=lambda: False, last_error="绑定端口失败",
            snapshot=lambda: {})
        with self.assertRaisesRegex(ValueError, "绑定端口失败"):
            self.task(receiver)._checkpoint_observer()


if __name__ == "__main__":
    unittest.main()
