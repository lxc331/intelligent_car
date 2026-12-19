"""Offline tests for vision-gated radar avoidance and its motion sequence."""
import copy
import math
import io
import unittest
import types
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS, effective_config, joint_avoid_settings
from carapp.core.joint_avoidance import (
    JOINT_MOTION_STEPS, JointAvoidSequence, JointAvoidSettings,
    VisualRadarGate, joint_approach_speed_limit, wrap_angle)
from carapp.core.red_cone import RedConeDetector
from carapp.features.navigation import NavigationTask


class VisualRadarGateTests(unittest.TestCase):
    def gate(self):
        return VisualRadarGate(JointAvoidSettings(cone_frames=3, cone_hold=1.5,
                                                  radar_distance=.35,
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

    def test_radar_measurement_must_hold_for_point_two_seconds(self):
        gate = self.gate()
        for index, now in enumerate((0., .2, .4)):
            gate.observe(cone_visible=True, front_distance=.5,
                         now=now, vision_fresh=True, radar_fresh=True)
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.29,
                                      now=.5, vision_fresh=True, radar_fresh=True))
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.39,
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
        self.assertFalse(gate.observe(cone_visible=False, front_distance=.35,
                                      now=.9, vision_fresh=True, radar_fresh=True))
        self.assertTrue(gate.observe(cone_visible=False, front_distance=.35,
                                     now=1.1, vision_fresh=True, radar_fresh=True))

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
    def test_sequence_matches_the_shared_dual_vehicle_policy(self):
        self.assertEqual(
            [(step.kind, step.value) for step in JOINT_MOTION_STEPS],
            [
                ("rotate", math.radians(50.)),
                ("forward", .40),
                ("rotate", -math.radians(50.)),
                ("forward", .35),
                ("rotate", -math.radians(50.)),
                ("forward", .33),
                ("rotate", math.radians(50.)),
            ])

    def test_external_safety_hold_extends_the_current_step_deadline(self):
        sequence = JointAvoidSequence()
        sequence.begin((0., 0., 0.), 0.)
        sequence.extend_deadline(14.)
        sequence.update((0., 0., 0.), 20.)
        self.assertFalse(sequence.failed)

    def test_sequence_rotates_and_moves_the_requested_distances(self):
        sequence = JointAvoidSequence()
        sequence.angle_tolerance = .01
        sequence.distance_tolerance = .005
        sequence.settle_seconds = 0.
        pose = [0., 0., 0.]
        now = 0.
        sequence.begin(pose, now)
        commands = []
        for _ in range(2000):
            snapshot = sequence.update(tuple(pose), now)
            command = snapshot["command"]
            commands.append(command)
            pose[2] = wrap_angle(pose[2] + command[2] * .05)
            pose[0] += command[0] * math.cos(pose[2]) * .05
            pose[1] += command[0] * math.sin(pose[2]) * .05
            now += .05
            if snapshot["done"] or snapshot["failed"]:
                break
        self.assertTrue(snapshot["done"], snapshot)
        self.assertFalse(snapshot["failed"])
        self.assertAlmostEqual(pose[2], 0., places=2)
        self.assertGreater(pose[0], .72)
        self.assertTrue(any(abs(command[2]) > .1 for command in commands))


class JointApproachSlowdownTests(unittest.TestCase):
    def test_speed_ramps_from_048_to_035_metres(self):
        def limit(distance):
            return joint_approach_speed_limit(
                distance, trigger_distance=.35, slow_distance=.48,
                base_speed=.10)
        self.assertIsNone(limit(.49))
        self.assertAlmostEqual(limit(.48), .10)
        self.assertAlmostEqual(limit(.415), .05)
        self.assertAlmostEqual(limit(.35), .02)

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
        self.assertAlmostEqual(policies[0].radar_distance, .35)
        self.assertAlmostEqual(policies[0].slow_distance, .48)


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
    def test_armed_worker_keeps_frames_while_local_state_is_catching_up(self):
        task = NavigationTask.__new__(NavigationTask)
        task.engaged = False
        task.cone_worker = Mock()
        task.accept_frame(12.5, b"jpeg-frame", "jpeg")
        task.cone_worker.submit.assert_called_once_with(
            b"jpeg-frame", "jpeg", 12.5)

    def test_three_cone_frames_and_stable_front_distance_request_joint_avoid(self):
        settings = JointAvoidSettings(cone_frames=3, cone_hold=1.5,
                                      radar_distance=.35, slow_distance=.48,
                                      radar_confirm=.2)
        task = NavigationTask.__new__(NavigationTask)
        task.engaged = True
        task._joint_requested = False
        task._joint_last_reason = ""
        task.joint_gate = VisualRadarGate(settings)
        task.config = lambda: {"navigation": {"joint_avoid": {
            "enabled": True, "cone_frames": 3, "cone_hold": 1.5,
            "radar_distance": .35, "slow_distance": .48,
            "radar_confirm": .2,
            "linear_speed": .06, "angular_speed": .35,
        }}}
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
            dict(received_at=now, error="", joint_front_distance=.35)
            for now in times
        ]
        task.session = Mock()
        task.session.snapshot.return_value = dict(goal_state="paused", ready=True,
                                                  motion_active=True)
        task.session.submit.return_value = True
        task.motion_interlock = Mock(return_value=dict(enabled=False, blocked=False))
        task.sandbox = Mock()
        task.task_state = Mock(return_value=types.SimpleNamespace(update=Mock()))
        task._notice = Mock()
        task._cruise_log = Mock()
        with patch("carapp.features.navigation.time.monotonic", side_effect=times):
            for _ in times:
                task.update_joint_avoidance()
        task.session.submit.assert_called_once_with(
            "joint_avoid", speed=.06, angular_speed=.35)
        self.assertTrue(task._joint_requested)
        self.assertAlmostEqual(task._joint_speed_limit, .02)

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
        gate.observe.return_value = True
        gate.snapshot.return_value = dict(
            enabled=True, triggered=True, cone_active=True, cone_streak=3,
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
        gate.cancel_trigger.assert_called_once()
        self.assertFalse(state["triggered"])


if __name__ == "__main__":
    unittest.main()
