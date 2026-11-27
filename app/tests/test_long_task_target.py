# -*- coding: utf-8 -*-
"""P0 回归：长任务的目标绑定与旧页面接入守卫。

背景：多车场景下原先只有遥控页在动作开始时锁定会话 id，其它持续下发
（巡航 / 夹取 / 追踪 / AI / 红绿灯 / 导航）都走动态 ctx，切车后若任务没
退干净，指令会落到刚切过去的新车。这里锁死「切车即停旧车、不碰新车」。
"""
import copy
import time
import unittest
from unittest.mock import Mock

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
    """真实 App 骨架 + 两台假连接会话，active 指向 A 车。"""
    cfg = copy.deepcopy(DEFAULTS)
    cfg["car"]["profile_id"] = ID_A
    app = make_app(cfg=cfg, sessions=[
        make_session(ID_A, HOST_A, stream=False),
        make_session(ID_B, HOST_B, stream=False)])
    app.registry.set_active(ID_A)
    return app


def zeros(bridge):
    return [msg for _, msg in bridge.published
            if msg["linear"]["x"] == 0. and msg["angular"]["z"] == 0.]


def moving(bridge):
    return [msg for _, msg in bridge.published
            if msg["linear"]["x"] != 0. or msg["angular"]["z"] != 0.]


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
        guard = app._connection_guard()
        self.assertTrue(callable(guard))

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
        self.assertFalse(target_is_current(app.ctx, ID_A))
        self.assertEqual(capture_target(app.ctx), ID_B)

    def test_plain_context_without_registry(self):
        class Plain:
            active_vehicle_id = ID_A
        plain = Plain()
        self.assertEqual(capture_target(plain), ID_A)
        self.assertTrue(target_is_current(plain, ID_A))
        plain.active_vehicle_id = ID_B
        self.assertFalse(target_is_current(plain, ID_A))


class LongTaskTargetTests(unittest.TestCase):
    def test_cruise_switch_stops_old_car_only(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        runner = CruiseRunner(app.ctx, LaserMonitor())
        runner.running = True
        runner.target = ID_A                 # 启动时锁定 A 车
        app.registry.set_active(ID_B)        # 用户中途切到 B 车
        runner.step()
        self.assertFalse(runner.running, "切车后巡航必须收尾")
        self.assertEqual(len(zeros(car_a.bridge)), 3, "旧车应收到 3 次零速")
        self.assertEqual(car_b.bridge.published, [], "新车不能收到任何指令")

    def test_cruise_publishes_to_bound_target_while_active(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        app.registry.get(ID_A).state.update(ws_connected=True, cam_connected=True)
        monitor = LaserMonitor()
        monitor.snapshot = lambda: {"received_at": time.monotonic()}
        runner = CruiseRunner(app.ctx, monitor)
        runner.running = True
        runner.target = ID_A
        runner.policy.decide = lambda *a, **k: (.1, 0., "前进", False)
        runner.step()
        self.assertTrue(moving(car_a.bridge))
        self.assertEqual(car_b.bridge.published, [])

    def test_gripper_move_for_switch_stops_old_car_only(self):
        app = two_cars()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        feature = GripperFeature.__new__(GripperFeature)
        feature.ctx = app.ctx
        feature._abort = False
        feature._motion_target = ID_A
        app.registry.set_active(ID_B)
        feature._move_for(.1, 0., .05, vehicle_id=ID_A)
        self.assertEqual(len(zeros(car_a.bridge)), 3)
        self.assertEqual(car_b.bridge.published, [])

    def test_ai_runner_refuses_stale_target(self):
        app = two_cars()
        runner = AIActionRunner(app.ctx, allowed=lambda: True)
        runner._target = ID_A
        app.registry.set_active(ID_B)
        with self.assertRaises(RuntimeError) as caught:
            runner._check_permission()
        self.assertIn("控制目标已切换", str(caught.exception))

    def test_interlock_retargets_to_current_car_on_reset(self):
        app = two_cars()
        control = TrafficLightControl.__new__(TrafficLightControl)
        control.ctx = app.ctx
        control.target = ID_A
        control.look = Mock(lifted=False)
        control.controller = Mock()
        app.registry.set_active(ID_B)
        control.reset()                       # _bind_interlock() 切车时调用
        self.assertEqual(control.target, ID_B, "联锁是全局服务，应跟随当前车")


if __name__ == "__main__":
    unittest.main()
