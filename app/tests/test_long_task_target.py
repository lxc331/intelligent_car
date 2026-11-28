# -*- coding: utf-8 -*-
"""多车并行回归：长任务按 vehicle_id 路由，切车后旧车任务继续跑。

背景：早期实现把 vehicle_id 当作「必须等于当前车」的门禁，切车即停旧任务。
现在它是**路由键**——指令落到目标会话自己的 bridge；旧任务继续跑完，新车由
新动作自己负责。只有目标车被移除或掉线才收尾，绝不把旧指令发到新车。
"""
import copy
import time
import unittest
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS
from carapp.core.ai_actions import AIActionRunner
from carapp.core.cruise import CruiseRunner
from carapp.core.laser_scan import LaserMonitor
from carapp.core.motion_target import capture_target, target_is_current
from carapp.features.gripper import GripperFeature
from carapp.features.traffic_light import TrafficLightControl
from carapp.main import App
from app_support import make_app, make_session

HOST_A, HOST_B = "192.168.167.118", "192.168.167.136"
ID_A = DEFAULTS["cars"][0]["id"]
ID_B = DEFAULTS["cars"][1]["id"]


def two_cars():
    """真实 App 骨架 + 两台已连接的假会话，active 指向 A 车。"""
    cfg = copy.deepcopy(DEFAULTS)
    cfg["car"]["profile_id"] = ID_A
    app = make_app(cfg=cfg, sessions=[
        make_session(ID_A, HOST_A, stream=False),
        make_session(ID_B, HOST_B, stream=False)])
    for session in app.registry.all():
        session.on_message = app._on_session_message
        session.bridge.on_status(True, "ws")
        session.state.update(cam_connected=True)
    app.registry.set_active(ID_A)
    return app


def sent_to(bridge, vx):
    return any(msg["linear"]["x"] == vx for _, msg in bridge.published)


class ConnectionGuardTests(unittest.TestCase):
    """terminal.py / wifi_setup.py 调用的无参守卫在真实 App 上必须存在。"""

    def test_app_exposes_legacy_guard_entry(self):
        self.assertTrue(hasattr(App, "_connection_guard"))

    def test_sta_profile_needs_no_hotspot_guard(self):
        app = two_cars()
        app.cfg["car"]["transport"] = "sta"
        self.assertIsNone(app._connection_guard())

    def test_wifi_profile_returns_a_guard(self):
        app = two_cars()
        app.cfg["car"]["transport"] = "wifi"
        self.assertTrue(callable(app._connection_guard()))

    def test_unknown_profile_falls_back_to_none(self):
        app = two_cars()
        app.cfg["car"]["profile_id"] = "HW-NOT-IN-LIST"
        self.assertIsNone(app._connection_guard())


class TargetHelperTests(unittest.TestCase):
    def test_appcontext_captures_active_session(self):
        app = two_cars()
        self.assertEqual(capture_target(app.ctx), ID_A)
        self.assertTrue(target_is_current(app.ctx, ID_A))
        app.registry.set_active(ID_B)
        # 车还在线：切车后旧目标依然有效，旧任务继续跑
        self.assertTrue(target_is_current(app.ctx, ID_A))
        self.assertEqual(capture_target(app.ctx), ID_B)
        # 只有目标车被移除才失效
        app.registry.remove(ID_A, stop=False)
        self.assertFalse(target_is_current(app.ctx, ID_A))

    def test_plain_context_without_registry(self):
        class Plain:
            active_vehicle_id = ID_A
        plain = Plain()
        self.assertEqual(capture_target(plain), ID_A)
        self.assertTrue(target_is_current(plain, ID_A))
        plain.active_vehicle_id = ID_B
        self.assertFalse(target_is_current(plain, ID_A))


class ParallelRoutingTests(unittest.TestCase):
    def test_publish_routes_to_each_vehicle_bridge(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        self.assertTrue(app.ctx.publish_twist(.1, 0., vehicle_id=ID_A))
        self.assertTrue(app.ctx.publish_twist(.2, 0., vehicle_id=ID_B))
        self.assertTrue(sent_to(car_a.bridge, .1))
        self.assertTrue(sent_to(car_b.bridge, .2))
        self.assertFalse(sent_to(car_b.bridge, .1), "A 车指令不能落到 B 车")
        self.assertFalse(sent_to(car_a.bridge, .2), "B 车指令不能落到 A 车")

    def test_removed_vehicle_target_is_refused(self):
        app = two_cars()
        app.registry.remove(ID_A, stop=False)
        self.assertFalse(app.ctx.publish_twist(.1, 0., vehicle_id=ID_A))

    def test_change_host_does_not_stop_background_task(self):
        app = two_cars()
        feature = Mock()
        feature.title = "自动巡航"
        feature.keep_task_on_vehicle_change = True
        feature.stop_all = Mock()
        feature.on_vehicle_change = Mock()
        feature.tracking = None
        feature.motion_active = True
        feature.motion_vehicle_id = ID_A
        app.features = [feature]
        with patch("carapp.main.save_preferences"):
            ok = app.change_host(HOST_B, ID_B, "sta")
        self.assertTrue(ok)
        self.assertEqual(app.registry.active_id, ID_B)
        feature.stop_all.assert_not_called()
        feature.on_vehicle_change.assert_not_called()

    def test_background_task_keeps_old_car_stream_lease(self):
        app = two_cars()
        feature = Mock()
        feature.motion_active = True
        feature.motion_vehicle_id = ID_A
        app.features = [feature]
        app.video_mode = "active"
        app.registry.set_active(ID_B)
        self.assertIn(ID_A, app._stream_targets())
        self.assertIn(ID_B, app._stream_targets())


class LongTaskTargetTests(unittest.TestCase):
    def test_cruise_keeps_running_on_old_car_after_switch(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        monitor = LaserMonitor()
        monitor.snapshot = lambda: {"received_at": time.monotonic(), "sequence": 1,
                                    "error": "", "ranges": ()}
        runner = CruiseRunner(app.ctx, monitor)
        runner.running = True
        runner.target = ID_A
        runner.policy.decide = lambda *a, **k: (.1, 0., "前进", False)
        app.registry.set_active(ID_B)
        before_b = list(car_b.bridge.published)
        runner.step()
        self.assertTrue(runner.running, "切车后旧车巡航必须继续")
        self.assertTrue(sent_to(car_a.bridge, .1))
        self.assertEqual(car_b.bridge.published, before_b, "新车不能收到旧任务的指令")

    def test_cruise_survives_camera_lease_change_after_switch(self):
        """切车瞬间 UI tick 会把旧车 cam_connected 置 False；后台巡航不该被打断。

        上次实测「1 号车雷达巡航切到 2 号车就被打断，phase=实时画面中断」就是
        这个残留：画面只在 start() 用于录像就绪检查，运行中不作为终止条件。
        """
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        monitor = LaserMonitor()
        monitor.snapshot = lambda: {"received_at": time.monotonic(), "sequence": 1,
                                    "error": "", "ranges": ()}
        runner = CruiseRunner(app.ctx, monitor, monitor_for=lambda vid: monitor)
        runner.running = True
        runner.target = ID_A
        runner.policy.decide = lambda *a, **k: (.1, 0., "前进", False)
        app.registry.set_active(ID_B)
        car_a.state.update(cam_connected=False)
        before_b = list(car_b.bridge.published)
        runner.step()
        self.assertTrue(runner.running, "切车+画面标志抖动后旧车巡航必须继续")
        self.assertTrue(sent_to(car_a.bridge, .1))
        self.assertEqual(car_b.bridge.published, before_b)
        self.assertNotIn("实时画面中断", runner.phase)

    def test_cruise_publishes_to_bound_target_while_active(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        monitor = LaserMonitor()
        monitor.snapshot = lambda: {"received_at": time.monotonic(), "sequence": 1,
                                    "error": "", "ranges": ()}
        runner = CruiseRunner(app.ctx, monitor)
        runner.running = True
        runner.target = ID_A
        runner.policy.decide = lambda *a, **k: (.1, 0., "前进", False)
        before_b = list(car_b.bridge.published)
        runner.step()
        self.assertTrue(sent_to(car_a.bridge, .1))
        self.assertEqual(car_b.bridge.published, before_b)

    def test_gripper_move_for_continues_after_switch(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        feature = GripperFeature.__new__(GripperFeature)
        feature.ctx = app.ctx
        feature._abort = False
        feature._motion_target = ID_A
        app.registry.set_active(ID_B)
        before_b = list(car_b.bridge.published)
        feature._move_for(.1, 0., .05, vehicle_id=ID_A)
        self.assertTrue(sent_to(car_a.bridge, .1))
        self.assertEqual(car_b.bridge.published, before_b)

    def test_ai_runner_refuses_disconnected_target(self):
        app = two_cars()
        runner = AIActionRunner(app.ctx, allowed=lambda: True)
        runner._target = ID_A
        app.registry.get(ID_A).bridge.on_status(False, "disconnected")
        with self.assertRaises(RuntimeError) as caught:
            runner._check_permission()
        self.assertIn("控制目标已断开", str(caught.exception))

    def test_interlock_retargets_to_current_car_on_reset(self):
        app = two_cars()
        control = TrafficLightControl.__new__(TrafficLightControl)
        control.ctx = app.ctx
        control.target = ID_A
        control.look = Mock(lifted=False)
        control.controller = Mock()
        app.registry.set_active(ID_B)
        control.reset()
        self.assertEqual(control.target, ID_B, "联锁是全局服务，应跟随当前车")


if __name__ == '__main__':
    unittest.main()
