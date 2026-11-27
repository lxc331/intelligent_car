"""控制目标绑定：指令必须落到某台车的会话上，切车不能静默失败。

背景：现场出现过"不管选哪台车都在控制 1 号车"。根因不是路由，而是切车被
"还有动作在执行"直接拒绝，而拒绝只写一行日志；只要遥控按键状态残留，之后
点哪台车都切不过去。这里的用例锁死两条：切车先停车再切；控制目标在动作
开始时锁定，中途切车就停，绝不把指令发给新车。
"""
import copy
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

    def test_publish_with_stale_target_is_refused(self):
        # 直接带旧目标下发也必须被拒绝，不能"顺手"发到当前车。
        from carapp.features.base import AppContext  # noqa: F401  (确保导入路径可用)
        app = make_app(cfg=copy.deepcopy(DEFAULTS),
                       sessions=[make_session("HW-A", "192.168.167.118", stream=False),
                                 make_session("HW-B", "192.168.167.136", stream=False)])
        app.registry.set_active("HW-B")
        self.assertFalse(app.ctx.publish_twist(.1, 0., vehicle_id="HW-A"))
        self.assertTrue(app.ctx.publish_twist(.1, 0., vehicle_id="HW-B"))


class SwitchStopsBeforeSwitchingTests(unittest.TestCase):
    """切车先停车，而不是被"正在运动"直接拒绝。"""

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
        with patch("carapp.main.save_config"):
            ok = app.change_host("192.168.167.136", "HW-A0857935", "sta")
        self.assertTrue(ok, "按键状态残留不应该让切车永久失败")
        self.assertEqual(app.registry.active_id, "HW-A0857935")
        feature.stop_all.assert_called()

    def test_stuck_motion_is_refused_with_reason(self):
        app, feature = self.build(stop_clears=False)
        with patch("carapp.main.save_config"):
            ok = app.change_host("192.168.167.136", "HW-A0857935", "sta")
        self.assertFalse(ok)
        self.assertNotEqual(app.registry.active_id, "HW-A0857935")
        messages = [c.args[0] for c in app.log.call_args_list]
        self.assertTrue(any("远程遥控" in m for m in messages),
                        "拒绝时必须点名是哪一页占着底盘：%s" % messages)


if __name__ == "__main__":
    unittest.main()
