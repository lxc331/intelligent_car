"""控制目标绑定：指令必须落到某台车的会话上，切车不能静默失败。

背景：现场出现过"不管选哪台车都在控制 1 号车"。这里的用例锁死三条：
切车不会被"还有动作在执行"阻塞；遥控按键这类手动动作切车即停；后台任务
启动时锁定 vehicle_id，指令按会话路由，切车后旧车任务继续而新车不受影响。
"""
import copy
import types
import unittest
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS
from carapp.core.teleop import TeleopController
from app_support import make_app, make_session


class FleetContext:
    """带两台车的假上下文，记录每条指令的目标车。"""

    def __init__(self):
        self.cfg = copy.deepcopy(DEFAULTS)
        self.state = {"ws_connected": True}
        self.active = "HW-A"
        self.sent = []          # (vehicle_id, vx, vy, wz)
        self.logs = []

    @property
    def active_vehicle_id(self):
        return self.active

    def publish_twist(self, vx, wz, quiet=False, *, vy=0., vehicle_id=None):
        self.sent.append((vehicle_id or self.active, vx, vy, wz))
        return True

    def publish_servo(self, targets, duration=.8, *, vehicle_id=None):
        return True

    def stop_base(self, vehicle_id=None):
        self.sent.append((vehicle_id or self.active, 0., 0., 0.))

    def log(self, message):
        self.logs.append(message)

    def stop_of(self, vehicle_id):
        return [c for c in self.sent if c[0] == vehicle_id and c[1:] == (0., 0., 0.)]

    def motion_of(self, vehicle_id):
        return [c for c in self.sent if c[0] == vehicle_id and c[1]]


class TeleopTargetTests(unittest.TestCase):
    def controller(self, ctx):
        controller = TeleopController(ctx, autostart=False)
        controller.set_speed(.1, .4)
        return controller

    def test_press_binds_to_active_vehicle(self):
        ctx = FleetContext()
        controller = self.controller(ctx)
        controller.press("w")
        self.assertEqual(controller.target, "HW-A")
        self.assertTrue(ctx.motion_of("HW-A"))
        self.assertFalse(ctx.motion_of("HW-B"))

    def test_switching_mid_press_stops_old_and_clears_keys(self):
        ctx = FleetContext()
        controller = self.controller(ctx)
        controller.press("w")
        ctx.active = "HW-B"          # 用户切到 2 号车
        controller.tick()            # 下一次周期性下发
        self.assertTrue(ctx.stop_of("HW-A"), "切车时必须先停住原来那台车")
        self.assertEqual(ctx.motion_of("HW-B"), [], "绝不能把运动指令发给新车")
        self.assertEqual(controller.pressed, set())
        self.assertEqual(controller.target, "")
        self.assertTrue(any("控制目标已切换" in line for line in ctx.logs))

    def test_after_switch_release_then_press_drives_new_vehicle(self):
        ctx = FleetContext()
        controller = self.controller(ctx)
        controller.press("w")
        ctx.active = "HW-B"
        ctx.sent.clear()             # 只关心切车之后的下发
        controller.release("w")      # 物理松开
        controller.press("w")
        self.assertEqual(controller.target, "HW-B")
        self.assertEqual(ctx.motion_of("HW-A"), [], "旧车不应再收到运动指令")
        self.assertTrue(ctx.motion_of("HW-B"))

    def test_stop_goes_to_original_vehicle_after_switch(self):
        ctx = FleetContext()
        controller = self.controller(ctx)
        controller.press("w")
        ctx.active = "HW-B"
        controller.stop()            # 例如页面失焦
        self.assertTrue(ctx.stop_of("HW-A"))
        self.assertEqual(ctx.motion_of("HW-B"), [])

    def test_stopping_idle_controller_does_not_touch_another_motion_owner(self):
        ctx = FleetContext()
        controller = self.controller(ctx)
        controller.stop()
        self.assertEqual(ctx.sent, [])

    def test_publish_with_bound_target_goes_to_that_car(self):
        # vehicle_id 是路由键：即使 active 是 B，带 A 目标的指令仍落到 A 的 bridge。
        from carapp.features.base import AppContext  # noqa: F401
        app = make_app(cfg=copy.deepcopy(DEFAULTS),
                       sessions=[make_session("HW-A", "192.168.167.118", stream=False),
                                 make_session("HW-B", "192.168.167.136", stream=False)])
        car_a, car_b = app.registry.get("HW-A"), app.registry.get("HW-B")
        app.registry.set_active("HW-B")
        self.assertTrue(app.ctx.publish_twist(.1, 0., vehicle_id="HW-A"))
        self.assertTrue(app.ctx.publish_twist(.2, 0., vehicle_id="HW-B"))
        self.assertTrue(any(m["linear"]["x"] == .1 for _, m in car_a.bridge.published))
        self.assertTrue(any(m["linear"]["x"] == .2 for _, m in car_b.bridge.published))
        self.assertFalse(any(m["linear"]["x"] == .1 for _, m in car_b.bridge.published))
        self.assertFalse(any(m["linear"]["x"] == .2 for _, m in car_a.bridge.published))


class SwitchStopsBeforeSwitchingTests(unittest.TestCase):
    """切车收尾跟随焦点的手动动作，但不被后台任务阻塞。"""

    def build(self, stop_clears=True):
        feature = Mock()
        feature.title = "远程遥控"
        feature.tracking = None
        feature.on_vehicle_change = Mock()
        feature.motion_active = True

        def stop_all():
            if stop_clears:
                feature.motion_active = False

        feature.stop_all = Mock(side_effect=stop_all)
        cfg = copy.deepcopy(DEFAULTS)
        app = make_app(cfg=cfg, features=[feature])
        app._ui_ready = False       # 不弹模态框
        return app, feature

    def test_leftover_motion_does_not_block_switching(self):
        app, feature = self.build(stop_clears=True)
        with patch("carapp.main.save_preferences"):
            ok = app.change_host("192.168.167.136", "HW-A0857935", "sta")
        self.assertTrue(ok, "按键状态残留不应该让切车永久失败")
        self.assertEqual(app.registry.active_id, "HW-A0857935")
        feature.stop_all.assert_called()

    def test_stuck_background_motion_no_longer_blocks_switch(self):
        # 旧车任务停不下来也不该阻塞切换（它们按 vehicle_id 继续跑）。
        app, feature = self.build(stop_clears=False)
        with patch("carapp.main.save_preferences"):
            ok = app.change_host("192.168.167.136", "HW-A0857935", "sta")
        self.assertTrue(ok)
        self.assertEqual(app.registry.active_id, "HW-A0857935")
        feature.stop_all.assert_called()


class SwitchKeepsBackgroundNavigationTests(unittest.TestCase):
    """Idle manual-control cleanup must not inject a stop into navigation."""

    class IdleManualFeature:
        keep_task_on_vehicle_change = False
        motion_active = False
        tracking = None

        def __init__(self, controller):
            self.controller = controller

        def stop_all(self):
            self.controller.stop()

        def on_vehicle_change(self):
            self.controller.stop()

    def test_switching_cars_does_not_publish_zero_to_background_navigation(self):
        cfg = copy.deepcopy(DEFAULTS)
        cfg["cars"][0]["sta_host"] = "192.168.167.118"
        cfg["cars"][1]["sta_host"] = "192.168.167.136"
        car_a = make_session("HW-10CCA58E", "192.168.167.118", stream=False)
        car_b = make_session("HW-A0857935", "192.168.167.136", stream=False)
        placeholder = types.SimpleNamespace(stop_all=lambda: None)
        app = make_app(cfg=cfg, sessions=[car_a, car_b], features=[placeholder])
        manual = self.IdleManualFeature(
            TeleopController(app.ctx, autostart=False))
        app.features = [manual]
        app._ui_ready = False
        car_a.bridge.published.clear()

        with patch("carapp.main.save_preferences"):
            self.assertTrue(app.change_host(
                "192.168.167.136", "HW-A0857935", "sta"))

        cmd_vel = [
            message for topic, message in car_a.bridge.published
            if topic == "/controller/cmd_vel"
        ]
        self.assertEqual(
            cmd_vel, [],
            "切到 2 号车时，空闲遥控页不能给仍在导航的 1 号车发零速",
        )


if __name__ == "__main__":
    unittest.main()
