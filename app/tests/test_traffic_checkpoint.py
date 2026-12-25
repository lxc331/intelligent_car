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


def signal(color="green", *, axis="h", age=.1, stale=False, error="",
           countdown=10):
    color = (color or "").lower()
    return dict(available=bool(color) and not stale, age=age,
                axis=axis, color=color,
                red=color in ("red", "yellow"), green=color == "green",
                clear=color == "green" and countdown is not None and countdown > 2,
                countdown=countdown,
                error=error)


class SettingsTests(unittest.TestCase):
    def test_defaults_configure_broadcast_behavior_without_camera_angles(self):
        traffic = dict(DEFAULTS["traffic_light"])
        traffic.update(confirm_pitch=1680, restore_pitch=1490)
        settings = TrafficCheckpointSettings.from_config(
            DEFAULTS["navigation"], traffic)
        self.assertTrue(settings.enabled)
        self.assertAlmostEqual(settings.approach_distance, .20)
        self.assertAlmostEqual(settings.stop_distance, .10)
        self.assertAlmostEqual(settings.red_speed, .08)
        self.assertFalse(hasattr(settings, "camera_pitch"))
        self.assertFalse(hasattr(settings, "restore_pitch"))

    def test_invalid_values_are_rejected(self):
        for values in (
                dict(approach_distance=.1), dict(stop_distance=.4),
                dict(red_speed=0.), dict(settle_seconds=-.1),
                dict(signal_timeout=math.inf)):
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

    def test_low_speed_listening_starts_at_twenty_centimetres(self):
        outside = self.policy.update((.201, 0., 0.), signal("red"), 10.)
        self.assertFalse(outside["observing"])
        self.assertIsNone(outside["speed_limit"])

        boundary = self.policy.update((.20, 0., 0.), signal("red"), 10.31)
        self.assertTrue(boundary["observing"])
        self.assertAlmostEqual(boundary["speed_limit"], .08)

    def test_red_inside_approach_distance_only_limits_speed(self):
        self.policy.update((.15, 0., 0.), signal("green"), 10.)
        state = self.policy.update((.15, 0., 0.), signal("red"), 10.31)
        self.assertTrue(state["observing"])
        self.assertFalse(state["blocked"])
        self.assertAlmostEqual(state["speed_limit"], .08)
        self.assertIn("低速接近", state["reason"])

    def test_approach_slows_while_waiting_for_the_first_valid_signal(self):
        state = self.policy.update((.15, 0., 0.),
                                   signal(color=None, age=None), 10.)
        self.assertTrue(state["observing"])
        self.assertFalse(state["blocked"])
        self.assertFalse(state["signal_ready"])
        self.assertAlmostEqual(state["speed_limit"], .08)
        self.assertIn("正在监听", state["reason"])

    def test_green_still_approaches_slowly_then_restores_speed_after_checkpoint(self):
        self.policy.update((.15, 0., 0.), signal("green"), 10.)
        approach = self.policy.update((.12, 0., 0.), signal("green"), 10.31)
        self.assertFalse(approach["blocked"])
        self.assertAlmostEqual(approach["speed_limit"], .08)
        self.assertIn("绿灯", approach["reason"])

        passed = self.policy.update((.05, 0., 0.), signal("green"), 10.62)
        self.assertFalse(passed["blocked"])
        self.assertFalse(passed["observing"])
        self.assertIsNone(passed["speed_limit"])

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

    def test_stop_line_decision_uses_two_second_green_countdown(self):
        for distance, countdown, blocked in ((.07, 3, False),
                                              (.07, 2, True),
                                              (.07, 1, True)):
            with self.subTest(distance=distance, countdown=countdown):
                policy = TrafficCheckpointPolicy(TrafficCheckpointSettings(
                    settle_seconds=.3, signal_timeout=1.2))
                policy.start((self.checkpoint,))
                policy.update((distance, 0., 0.),
                              signal("green", countdown=countdown), 10.)
                state = policy.update((distance, 0., 0.),
                                      signal("green", countdown=countdown), 10.31)
                self.assertEqual(bool(state["blocked"]), blocked)

    def test_stop_line_threshold_is_strictly_less_than_ten_centimetres(self):
        self.policy.update((.10, 0., 0.), signal("green"), 10.)
        boundary = self.policy.update((.10, 0., 0.), signal("red"), 10.31)
        self.assertFalse(boundary["at_checkpoint"])
        self.assertFalse(boundary["blocked"])

        self.policy.update((.10, 0., 0.), signal("green"), 11.)
        inside = self.policy.update((.099, 0., 0.), signal("red"), 11.31)
        self.assertTrue(inside["at_checkpoint"])
        self.assertTrue(inside["blocked"])

    def test_green_without_countdown_stops_at_the_checkpoint(self):
        self.policy.update((.07, 0., 0.), signal("green", countdown=None), 10.)
        state = self.policy.update((.07, 0., 0.),
                                   signal("green", countdown=None), 10.31)
        self.assertTrue(state["blocked"])
        self.assertIn("倒计时未就绪", state["reason"])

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
        message = dict(countdown=10)
        message.update(state)
        return dict(state=message, age=.1, stale=False, error="")

    def test_swapped_quadrants_select_the_opposite_broadcast_axis(self):
        snapshot = lambda: self.broadcast(h="red", v="green")
        observer = self.observer(snapshot)
        observer.update((.15, 0., 0.), 10.)
        red = observer.update((.15, 0., 0.), 10.31)
        self.assertTrue(red["red"])
        self.assertEqual(red["signal_axis"], "v")

        observer = self.observer(snapshot)
        observer.update((.15, 0., math.pi / 2), 10.)
        green = observer.update((.15, 0., math.pi / 2), 10.31)
        self.assertTrue(green["green"])
        self.assertFalse(green["red"])
        self.assertEqual(green["signal_axis"], "h")

    def test_all_quadrants_use_the_requested_axis_after_broadcast_swap(self):
        snapshot = lambda: self.broadcast(h="red", v="green")
        cases = (
            (45., "v", "red"),
            (135., "h", "green"),
            (225., "v", "red"),
            (315., "h", "green"),
        )
        for degrees, axis, color in cases:
            with self.subTest(degrees=degrees):
                observer = self.observer(snapshot)
                yaw = math.radians(degrees)
                observer.update((.15, 0., yaw), 10.)
                state = observer.update((.15, 0., yaw), 10.31)
                self.assertEqual(state["signal_axis"], axis)
                self.assertTrue(state[color])

    def test_yellow_and_stale_broadcast_hold_at_the_stop_line(self):
        yellow = self.observer(lambda: self.broadcast(v="yellow"))
        yellow.policy.update((.03, 0., 0.), signal("green", axis="v"), 10.)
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
        observer.policy.update((.15, 0., 0.), signal("green", axis="v"), 10.)
        red = observer.update((.03, 0., math.pi / 2), 10.31)
        self.assertTrue(red["blocked"])
        self.assertEqual(red["signal_axis"], "v")

        still_red = observer.update((.35, 0., -math.pi / 2), 10.7)
        self.assertTrue(still_red["blocked"])
        self.assertEqual(still_red["signal_axis"], "v")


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


class CheckpointStateSyncTests(unittest.TestCase):
    def test_empty_completed_state_clears_the_previous_status(self):
        observer = types.SimpleNamespace(
            update=Mock(side_effect=[
                dict(observing=False, reason="红绿灯检查点：已通过"),
                {},
            ]),
            snapshot=Mock(return_value={}),
        )
        car_state = Mock()
        task = NavigationTask.__new__(NavigationTask)
        task._traffic_checkpoint = observer
        task._traffic_checkpoint_snapshot = dict(
            observing=True, reason="红绿灯检查点：正在观察")
        task._traffic_checkpoints = (TrafficCheckpoint(42, 0., 0.),)
        task._signal_listening_enabled = lambda: True
        task.model = types.SimpleNamespace(snapshot=Mock(return_value=dict(
            pose=(.1, 0., 0.), pose_stale=False)))
        task.task_state = lambda: car_state

        task.update_traffic_checkpoint()
        car_state.update.assert_called_once_with(
            traffic_checkpoint=dict(
                observing=False, reason="红绿灯检查点：已通过"))

        task.update_traffic_checkpoint()
        self.assertEqual(task._traffic_checkpoint_snapshot, {})
        car_state.update.assert_called_with(traffic_checkpoint={})


class ListenerGateTests(unittest.TestCase):
    def task(self, enabled):
        self.enabled = enabled
        cfg = copy.deepcopy(DEFAULTS)
        state = types.SimpleNamespace(update=Mock())
        receiver = types.SimpleNamespace(
            running=True, start=Mock(return_value=True),
            snapshot=Mock(return_value=dict(
                state=dict(h="red", v="green"), age=.1, stale=False, error="")))
        task = NavigationTask.__new__(NavigationTask)
        task.vehicle_id = "HW-TEST"
        task._traffic_checkpoint = None
        task._traffic_checkpoint_snapshot = {}
        task._traffic_checkpoints = ()
        task.model = types.SimpleNamespace(snapshot=Mock(return_value=dict(
            pose=(2., 0., 0.), pose_stale=False)))
        task.feature = types.SimpleNamespace(ctx=types.SimpleNamespace(
            config_for=lambda vehicle_id: cfg,
            state_for=lambda vehicle_id: state,
            signal_receiver=lambda: receiver,
            signal_listening_enabled=lambda: self.enabled,
            motion_interlock=lambda: dict(
                enabled=False, blocked=False, speed_limit=None, reason=""),
            publish_servo=Mock(return_value=True),
            log=Mock()))
        return task, receiver, state

    def test_disabled_switch_keeps_route_plan_without_starting_observer(self):
        task, receiver, state = self.task(False)
        checkpoints = (TrafficCheckpoint(42, 0., 0.),)
        self.assertFalse(task.start_traffic_checkpoint(checkpoints))
        self.assertEqual(task._traffic_checkpoints, checkpoints)
        self.assertIsNone(task._traffic_checkpoint)
        receiver.start.assert_not_called()
        state.update.assert_called_with(traffic_checkpoint={})

    def test_switch_off_releases_an_active_checkpoint_immediately(self):
        task, receiver, _state = self.task(True)
        self.assertTrue(task.start_traffic_checkpoint((TrafficCheckpoint(42, 0., 0.),)))
        self.assertIsNotNone(task._traffic_checkpoint)

        self.enabled = False
        self.assertEqual(task.update_traffic_checkpoint(), {})
        self.assertIsNone(task._traffic_checkpoint)
        self.assertEqual(task.traffic_checkpoint_state(), {})
        self.assertFalse(task.motion_interlock()["blocked"])
        receiver.start.assert_not_called()

    def test_switch_on_during_navigation_rearms_the_saved_route(self):
        task, _receiver, _state = self.task(False)
        checkpoints = (TrafficCheckpoint(42, 0., 0.),)
        self.assertFalse(task.start_traffic_checkpoint(checkpoints))

        self.enabled = True
        task.update_traffic_checkpoint()
        self.assertIsNotNone(task._traffic_checkpoint)
        self.assertTrue(task._traffic_checkpoint.policy.active)

    def test_checkpoint_never_commands_the_camera_gimbal(self):
        task, _receiver, _state = self.task(True)
        task.model = types.SimpleNamespace(snapshot=Mock(return_value=dict(
            pose=(.15, 0., 0.), pose_stale=False)))
        self.assertTrue(task.start_traffic_checkpoint(
            (TrafficCheckpoint(42, 0., 0.),)))

        state = task.update_traffic_checkpoint()
        self.assertTrue(state["observing"])
        task.feature.ctx.publish_servo.assert_not_called()

        task.stop_traffic_checkpoint(close=True)
        task.feature.ctx.publish_servo.assert_not_called()


if __name__ == "__main__":
    unittest.main()
