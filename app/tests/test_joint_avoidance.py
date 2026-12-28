"""Offline tests for vision-gated radar avoidance and its motion sequence."""
import copy
import math
import io
import queue
import unittest
import types
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS, effective_config, joint_avoid_settings
from carapp.core.camera import CameraStream
from carapp.core.joint_avoidance import (
    JOINT_MOTION_STEPS, JointAvoidSequence, JointAvoidSettings,
    VisualRadarGate, joint_approach_speed_limit, wrap_angle)
from carapp.core.red_cone import RedConeDetector
from carapp.core.joint_curve import EXIT_OFFSET, LENGTH, local, quartic
from carapp.features.navigation import NavigationTask


class VisualRadarGateTests(unittest.TestCase):
    def gate(self):
        return VisualRadarGate(JointAvoidSettings(cone_frames=3, cone_hold=1.5,
                                                  radar_distance=.35, slow_distance=.48,
                                                  radar_confirm=.2, cooldown=3.))

    def test_requires_three_cone_frames_then_stable_radar(self):
        gate = self.gate()
        self.assertFalse(gate.observe(cone_visible=True, front_distance=.25,
                                      now=0., vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=True, front_distance=.25,
                                      now=.2, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=True, front_distance=.25,
                                      now=.4, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.25,
                                      now=.45, vision_fresh=True, radar_fresh=True))
        self.assertTrue(gate.observe(cone_visible=False, front_distance=.25,
                                     now=.65, vision_fresh=True, radar_fresh=True))

    def test_polling_the_same_camera_frame_cannot_confirm_a_cone(self):
        gate = self.gate()
        for now in (1., 1.1, 1.2, 1.3):
            self.assertFalse(gate.observe(cone_visible=True, front_distance=.3,
                                          now=now, frame_at=1.))
        self.assertEqual(gate.snapshot()['cone_streak'], 1)
        self.assertFalse(gate.snapshot()['cone_active'])

    def test_radar_measurement_must_hold_for_point_two_seconds(self):
        gate = self.gate()
        for index, now in enumerate((0., .2, .4)):
            gate.observe(cone_visible=True, front_distance=.5,
                         now=now, vision_fresh=True, radar_fresh=True)
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.29,
                                      now=.5, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.49,
                                      now=.6, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.29,
                                      now=.7, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.29,
                                      now=.85, vision_fresh=True, radar_fresh=True))
        self.assertTrue(gate.observe(cone_visible=False, front_distance=.29,
                                     now=.90, vision_fresh=True, radar_fresh=True))

    def test_stale_radar_never_triggers(self):
        gate = self.gate()
        for now in (0., .2, .4):
            gate.observe(cone_visible=True, front_distance=.2,
                         now=now, vision_fresh=True, radar_fresh=True)
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.2,
                                      now=.7, vision_fresh=True, radar_fresh=False))

    def test_radar_boundary_is_35_centimetres(self):
        gate = self.gate()
        for now in (0., .2, .4):
            gate.observe(cone_visible=True, front_distance=.5,
                         now=now, vision_fresh=True, radar_fresh=True)
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.36,
                                      now=.5, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.36,
                                      now=.8, vision_fresh=True, radar_fresh=True))
        self.assertTrue(gate.observe(cone_visible=False, front_distance=.35,
                                     now=.9, vision_fresh=True, radar_fresh=True))

    def test_cooldown_prevents_immediate_retrigger(self):
        gate = self.gate()
        for now in (0., .2, .4):
            gate.observe(cone_visible=True, front_distance=.5,
                         now=now, vision_fresh=True, radar_fresh=True)
        gate.observe(cone_visible=False, front_distance=.2,
                     now=.5, vision_fresh=True, radar_fresh=True)
        self.assertTrue(gate.observe(cone_visible=False, front_distance=.2,
                                     now=.7, vision_fresh=True, radar_fresh=True))
        gate.complete(1.)
        self.assertFalse(gate.observe(cone_visible=True, front_distance=.2,
                                      now=1.5, vision_fresh=True, radar_fresh=True))


class JointAvoidSequenceTests(unittest.TestCase):
    def test_quartic_dimensions_and_endpoint_tangents(self):
        self.assertEqual([(s.kind, s.value) for s in JOINT_MOTION_STEPS], [('quartic', 1.16)])
        for x, y in ((0., 0.), (LENGTH, .05)):
            self.assertAlmostEqual(quartic(x)[0], y)
            self.assertAlmostEqual(quartic(x)[1], 0.)
        self.assertGreater(quartic(0.)[2], 0.)
        self.assertLess(quartic(.61)[2], 0.)

    def test_lateral_and_heading_errors_keep_forward_motion_with_turn_limit(self):
        for pose in ((.4, -.2, 0.), (0., 0., 1.)):
            with self.subTest(pose=pose):
                sequence = JointAvoidSequence()
                sequence.begin((0., 0., 0.), 0.)
                state = sequence.update(pose, .05)
                self.assertEqual(state['phase'], 'active', state['failed'])
                v, lateral, w = state['command']
                self.assertGreater(v, 0.)
                self.assertLessEqual(v, sequence.settings.linear_speed)
                self.assertEqual(lateral, 0.)
                self.assertLessEqual(abs(w), sequence.settings.angular_speed + 1e-9)

    def test_localization_loss_longitudinal_anomaly_timeout_and_external_hold(self):
        for pose in (None, (math.nan, 0., 0.), (-.05, 0., 0.), (LENGTH + .06, 0., 0.)):
            sequence = JointAvoidSequence()
            sequence.begin((0., 0., 0.), 0.)
            state = sequence.update(pose, .05)
            self.assertTrue(state['failed'])
            self.assertEqual(state['command'], (0., 0., 0.))
        sequence = JointAvoidSequence()
        sequence.begin((0., 0., 0.), 0.)
        sequence.extend_deadline(30.)
        self.assertFalse(sequence.update((0., 0., 0.), 31.)['failed'])
        self.assertTrue(sequence.update((0., 0., 0.), 60.)['failed'])

    def test_no_stop_tangent_tracking_in_rotated_frames(self):
        for yaw in (0., 1.25, 3.12, -3.13):
            origin = (2., -3., yaw)
            pose = list(origin)
            sequence = JointAvoidSequence()
            self.assertGreater(sequence.begin(pose, 0.)['command'][0], 0.)
            peak = 0.
            for tick in range(320):
                view = sequence.update(pose, tick * .05)
                self.assertFalse(view['failed'])
                v, lateral, w = view['command']
                self.assertAlmostEqual(v, .12)
                self.assertEqual(lateral, 0.)
                self.assertLessEqual(abs(w), .65)
                x, y = local(origin, pose)
                peak = max(peak, y)
                self.assertAlmostEqual(y, quartic(x)[0], delta=.002)
                self.assertLess(abs(wrap_angle(pose[2] - yaw - quartic(x)[1])), .01)
                if view['done']:
                    break
                pose[0] += .05 * v * math.cos(pose[2] + .025*w)
                pose[1] += .05 * v * math.sin(pose[2] + .025*w)
                pose[2] = wrap_angle(pose[2] + .05*w)
            self.assertTrue(view['done'])
            self.assertAlmostEqual(x, LENGTH, delta=.005)
            self.assertAlmostEqual(y, EXIT_OFFSET, delta=.002)
            self.assertAlmostEqual(peak, .2358, delta=.001)
            self.assertAlmostEqual(view['progress'], 1.)


class JointApproachSlowdownTests(unittest.TestCase):
    def test_default_monitoring_window_across_cruise_speeds(self):
        settings = JointAvoidSettings()
        for cruise in (.06, .10, .15, .20, .25, .35):
            with self.subTest(cruise=cruise):
                def limit(distance):
                    return joint_approach_speed_limit(
                        distance, trigger_distance=settings.radar_distance,
                        slow_distance=settings.slow_distance, base_speed=cruise,
                        minimum_speed=settings.linear_speed)
                target = min(.12, cruise)
                self.assertIsNone(limit(.901))
                self.assertAlmostEqual(limit(.90), cruise)
                self.assertAlmostEqual(limit(.735), math.sqrt((cruise**2 + target**2) / 2))
                self.assertAlmostEqual(limit(.57), target)

    def test_speed_ramps_to_joint_speed_without_accelerating_a_slower_car(self):
        def limit(distance, speed=.15):
            return joint_approach_speed_limit(
                distance, trigger_distance=.57, slow_distance=.75,
                base_speed=speed)
        self.assertIsNone(limit(.76))
        self.assertAlmostEqual(limit(.75), .15)
        self.assertAlmostEqual(limit(.66), math.sqrt((.15**2 + .12**2) / 2))
        self.assertAlmostEqual(limit(.57), .12)
        self.assertAlmostEqual(limit(.57, speed=.06), .06)
        for speed, start in ((.15, .75), (.20, .75), (.25, .75), (.35, .8387)):
            self.assertIsNone(limit(start + .001, speed))
            self.assertAlmostEqual(limit(start, speed), speed)
            duration = 2 * (start - .57) / (speed + .12)
            for step in range(11):
                t = step * duration / 10
                expected = speed - (speed - .12) * step / 10
                distance = start - (speed + expected) * t / 2
                self.assertAlmostEqual(limit(distance, speed), expected)
            self.assertAlmostEqual(limit(.57, speed), .12)

    def test_vehicle_motion_interlock_carries_the_joint_speed_limit(self):
        task = NavigationTask.__new__(NavigationTask)
        task.feature = types.SimpleNamespace(ctx=types.SimpleNamespace(
            motion_interlock=lambda: dict(enabled=False, blocked=False)))
        task._traffic_checkpoint_snapshot = {}
        task._joint_speed_limit = .04
        result = task.motion_interlock()
        self.assertTrue(result["enabled"])
        self.assertFalse(result["blocked"])
        self.assertAlmostEqual(result["speed_limit"], .04)
        self.assertIn("红色锥桶", result["reason"])


class VehicleJointAvoidanceConfigTests(unittest.TestCase):
    def test_both_vehicle_profiles_receive_the_same_policy(self):
        cfg = copy.deepcopy(DEFAULTS)
        policies = [
            joint_avoid_settings(effective_config(
                cfg, profile["id"], transport="sta",
                host=profile.get("sta_host") or profile["host"]))
            for profile in cfg["cars"]
        ]
        self.assertEqual(len(policies), 2)
        self.assertEqual(policies[0], policies[1])
        self.assertTrue(policies[0].enabled)
        self.assertAlmostEqual(policies[0].radar_distance, .57)
        self.assertAlmostEqual(policies[0].slow_distance, .90)
        self.assertAlmostEqual(policies[0].linear_speed, .12)
        self.assertAlmostEqual(policies[0].angular_speed, .65)


class RedConeDetectorTests(unittest.TestCase):
    @staticmethod
    def payload(shape):
        from PIL import Image, ImageDraw
        image = Image.new("RGB", (320, 240), "white")
        draw = ImageDraw.Draw(image)
        draw.polygon(shape, fill=(230, 20, 20))
        output = io.BytesIO()
        image.save(output, format="PNG")
        return output.getvalue()

    def test_central_red_triangle_is_treated_as_a_cone(self):
        result = RedConeDetector().detect(
            self.payload(((160, 50), (120, 180), (200, 180))), "png")
        self.assertTrue(result.visible)
        self.assertEqual(result.objects[0].label, "red_cone")

    def test_off_center_or_flat_red_region_is_ignored(self):
        detector = RedConeDetector()
        self.assertFalse(detector.detect(
            self.payload(((20, 50), (0, 180), (70, 180))), "png").visible)
        self.assertFalse(detector.detect(
            self.payload(((80, 120), (240, 120), (240, 150), (80, 150))),
            "png").visible)


class NavigationJointRequestTests(unittest.TestCase):
    def test_camera_queue_preserves_receive_time_for_cone_confirmation(self):
        ctx = types.SimpleNamespace(cfg=copy.deepcopy(DEFAULTS), state=Mock(), log=Mock())
        task = NavigationTask(types.SimpleNamespace(ctx=ctx), 'offline')
        task.engaged = True
        task.session = Mock()
        task.session.snapshot.return_value = dict(goal_state='navigating', motion_active=True)
        worker = task.cone_worker = Mock()
        task._ensure_cone_worker = lambda: worker
        camera = CameraStream('offline.invalid', 8080, '/image_raw', 'jpeg', queue.Queue())
        cone = types.SimpleNamespace(label='red_cone')
        # Simulate one delayed frame, then three distinct fresh frames. Only
        # inference is stubbed; use the actual queue and navigation timestamp.
        for received, delay, streak in ((10., .8, 0), (11., .1, 1), (11.2, .1, 2), (11.4, .1, 3)):
            with patch('time.time', return_value=1_798_000_000. + received), \
                    patch('time.monotonic', return_value=received):
                camera._deliver(b'frame')
            stamp, payload = camera.frame_q.get_nowait()
            task.accept_frame(stamp, payload, 'jpeg')
            worker.snapshot.return_value = dict(received_at=worker.submit.call_args.args[2],
                                                processed_at=received + delay, objects=(cone,))
            with patch('time.monotonic', return_value=received + delay):
                state = task.update_joint_avoidance()
            self.assertEqual(state['cone_streak'], streak)
            self.assertEqual(bool(task.motion_interlock()['joint_cone']), streak == 3)
        self.assertAlmostEqual(task._joint_cone['until'], 11.4 + 1.5)

    def test_armed_worker_keeps_frames_while_local_state_is_catching_up(self):
        task = NavigationTask.__new__(NavigationTask)
        task.engaged = False
        task.cone_worker = Mock()
        task.accept_frame(12.5, b"jpeg-frame", "jpeg")
        task.cone_worker.submit.assert_called_once_with(
            b"jpeg-frame", "jpeg", 12.5)

    def test_three_distinct_frames_send_a_short_lived_cone_hint_not_an_rpc(self):
        settings = JointAvoidSettings()
        task = NavigationTask.__new__(NavigationTask)
        task.engaged = True
        task._joint_requested = False
        task._joint_last_reason = ""
        task.joint_gate = VisualRadarGate(settings)
        task.config = lambda: {"navigation": {"speed": .15}}
        task.cruise_speed = .35  # live update overrides the initial connection config
        object_type = types.SimpleNamespace(label="red_cone")
        times = (100., 100.1, 100.2, 100.45)
        worker = Mock()
        worker.snapshot.side_effect = [
            dict(processed_at=now, objects=(object_type,), image_size=(640, 480))
            for now in times
        ]
        task._ensure_cone_worker = lambda: worker
        task.monitor = Mock()
        task.monitor.snapshot.side_effect = [
            dict(received_at=now, error="", joint_front_distance=distance)
            for now, distance in zip(times, (.80, .78, .75, .57))
        ]
        task.session = Mock()
        task.session.snapshot.return_value = dict(goal_state="navigating", ready=True,
                                                  motion_active=True)
        task.session.submit.return_value = True
        task.motion_interlock = Mock(return_value=dict(enabled=False, blocked=False))
        task.sandbox = Mock()
        task.task_state = Mock(return_value=types.SimpleNamespace(update=Mock()))
        task._notice = Mock()
        task._cruise_log = Mock()
        with patch("carapp.features.navigation.time.monotonic", side_effect=times):
            for index, _ in enumerate(times):
                task.update_joint_avoidance()
                if index < 2:
                    self.assertIsNone(task._joint_cone)
                elif index == 2:
                    self.assertAlmostEqual(task._joint_speed_limit, math.sqrt(.12**2 + (.35**2 - .12**2) * .18 / .33))
        task.session.submit.assert_not_called()
        self.assertFalse(task._joint_requested)
        self.assertEqual(task._joint_cone['until'], times[-1] + 1.5)
        self.assertEqual(task._joint_cone['radar_distance'], .57)
        self.assertEqual(task._joint_cone['slow_distance'], .90)
        self.assertEqual(task._joint_cone['angular_speed'], .65)
        self.assertEqual(task._joint_cone['linear_speed'], .12)
        self.assertAlmostEqual(task._joint_speed_limit, .12)

    def _requested_task(self, remote):
        task = NavigationTask.__new__(NavigationTask)
        task.engaged = True
        task._joint_requested = True
        task._joint_seen_active = True
        task._joint_last_reason = "避障流程执行中"
        task.joint_gate = VisualRadarGate(JointAvoidSettings(enabled=True))
        task.joint_gate._triggered = True
        task.joint_gate._last_reason = "避障流程执行中"
        task.config = lambda: {"navigation": {"joint_avoid": {"enabled": True}}}
        worker = Mock()
        worker.snapshot.return_value = dict(processed_at=100., objects=())
        task._ensure_cone_worker = lambda: worker
        task.monitor = Mock()
        task.monitor.snapshot.return_value = dict(
            received_at=100., error="", joint_front_distance=None)
        task.session = Mock()
        task.session.snapshot.return_value = remote
        task.motion_interlock = Mock(return_value=dict(enabled=False, blocked=False))
        task.sandbox = Mock()
        task.task_state = Mock(return_value=types.SimpleNamespace(update=Mock()))
        task._notice = Mock()
        task._cruise_log = Mock()
        return task

    def test_resuming_route_clears_stale_executing_state(self):
        task = self._requested_task(dict(
            running=True, busy=False, motion_active=True,
            goal_state="joint_resuming", joint_avoid={"done": True},
        ))
        with patch("carapp.features.navigation.time.monotonic", return_value=100.):
            state = task.update_joint_avoidance()
        self.assertFalse(task._joint_requested)
        self.assertFalse(state["triggered"])
        self.assertNotEqual(state["reason"], "避障流程执行中")
        task._notice.assert_called_with("视觉+雷达联合避障动作完成，正在接回剩余路线。")

    def test_completed_snapshot_clears_state_when_poll_skips_resuming_phase(self):
        task = self._requested_task(dict(
            running=True, busy=False, motion_active=True, goal_state="paused",
            detail="等待定位恢复", joint_avoid={"done": True},
        ))
        with patch("carapp.features.navigation.time.monotonic", return_value=100.):
            state = task.update_joint_avoidance()
        self.assertFalse(task._joint_requested)
        self.assertFalse(state["triggered"])

    def test_stale_navigating_before_car_ack_does_not_complete_joint_avoid(self):
        """提交刚返回时缓存仍是 navigating，不能当成避障已经结束。"""
        task = self._requested_task(dict(
            running=True, busy=True, motion_active=True, goal_state="navigating",
            joint_avoid={},
        ))
        task._joint_seen_active = False
        with patch("carapp.features.navigation.time.monotonic", return_value=100.):
            state = task.update_joint_avoidance()
        self.assertTrue(task._joint_requested)
        self.assertTrue(state["triggered"])

    def test_trigger_is_released_when_current_phase_cannot_accept_it(self):
        task = NavigationTask.__new__(NavigationTask)
        task.engaged = True
        task._joint_requested = False
        task._joint_seen_active = False
        task._joint_last_reason = ""
        gate = Mock()
        gate.observe.return_value = False
        gate.snapshot.return_value = dict(
            enabled=True, triggered=False, cone_active=True, cone_streak=3,
            front_distance=.2, reason="前方 0.20 m 无法通过，启动联合避障",
            cooldown=False)
        gate.cancel_trigger.side_effect = lambda: gate.snapshot.return_value.update(
            triggered=False, reason="等待红色锥桶确认")
        task.joint_gate = gate
        task.config = lambda: {"navigation": {"joint_avoid": {"enabled": True}}}
        worker = Mock()
        worker.snapshot.return_value = dict(processed_at=100., objects=())
        task._ensure_cone_worker = lambda: worker
        task.monitor = Mock()
        task.monitor.snapshot.return_value = dict(
            received_at=100., error="", joint_front_distance=.2)
        task.session = Mock()
        task.session.snapshot.return_value = dict(
            running=True, busy=False, motion_active=True,
            goal_state="joint_resuming")
        task.motion_interlock = Mock(return_value=dict(enabled=False, blocked=False))
        task.sandbox = Mock()
        task.task_state = Mock(return_value=types.SimpleNamespace(update=Mock()))
        task._notice = Mock()
        task._cruise_log = Mock()
        with patch("carapp.features.navigation.time.monotonic", return_value=100.):
            state = task.update_joint_avoidance()
        task.session.submit.assert_not_called()
        self.assertIsNone(task._joint_cone)
        self.assertFalse(gate.observe.call_args.kwargs['trigger_enabled'])
        self.assertFalse(state["triggered"])


if __name__ == "__main__":
    unittest.main()
