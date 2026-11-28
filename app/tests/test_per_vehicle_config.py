# -*- coding: utf-8 -*-
"""阶段二回归：逐车配置视图、按车互斥、启动恢复、订阅清理、画面墙工厂。

背景：阶段一解决了「指令按车路由、切车不停后台任务」，但配置面仍是全局
单例。阶段二让每台会话持有自己的 config 视图，页面按 vehicle_id 取参数，
切车不再把任何一台车的云台限位 / host / 身份写回全局 cfg。
"""
import copy
import unittest
from unittest.mock import Mock, patch

from carapp.config import CALIBRATIONS, DEFAULTS, effective_config
from carapp.core.vehicle_registry import VehicleRegistry
from carapp.features.base import Feature
from app_support import make_app, make_session

HOST_A, HOST_B = "192.168.167.118", "192.168.167.136"
ID_A = DEFAULTS["cars"][0]["id"]
ID_B = DEFAULTS["cars"][1]["id"]


def two_cars_with_views(cfg=None):
    """两台已连接会话，且各自持有 effective_config 生成的配置视图。"""
    cfg = cfg if cfg is not None else copy.deepcopy(DEFAULTS)
    cfg["car"]["profile_id"] = ID_A
    app = make_app(cfg=cfg, sessions=[
        make_session(ID_A, HOST_A, stream=False),
        make_session(ID_B, HOST_B, stream=False)])
    for session in app.registry.all():
        session.config = effective_config(cfg, session.id,
                                          transport=session.transport, host=session.host)
        session.bridge.on_status(True, "ws")
    app.registry.set_active(ID_A)
    return app


class EffectiveConfigTests(unittest.TestCase):
    def test_effective_config_does_not_mutate_global_cfg(self):
        cfg = copy.deepcopy(DEFAULTS)
        before = copy.deepcopy(cfg)
        view = effective_config(cfg, ID_A, host="1.2.3.4", transport="sta")
        self.assertEqual(cfg, before)
        self.assertEqual(view["car"]["host"], "1.2.3.4")
        self.assertEqual(view["car"]["profile_id"], ID_A)
        self.assertEqual(view["car"]["transport"], "sta")

    def test_each_vehicle_gets_its_own_calibration(self):
        custom = copy.deepcopy(CALIBRATIONS)
        custom[ID_B]["servo"]["actions"]["look_down"] = 1234
        cfg = copy.deepcopy(DEFAULTS)
        with patch.dict(CALIBRATIONS, custom, clear=True):
            view_a = effective_config(cfg, ID_A)
            view_b = effective_config(cfg, ID_B)
        self.assertNotEqual(view_a["servo"]["actions"]["look_down"],
                            view_b["servo"]["actions"]["look_down"])
        self.assertEqual(cfg["servo"]["actions"]["look_down"],
                         DEFAULTS["servo"]["actions"]["look_down"])


class ServoRoutingTests(unittest.TestCase):
    def test_publish_servo_validates_against_target_vehicle_limits(self):
        """切到 B 后给 A 发舵机指令，必须用 A 的限位，不能被 B 的覆盖。"""
        custom = copy.deepcopy(CALIBRATIONS)
        custom[ID_B]["servo"]["limits"]["pitch"] = [1400, 2250]  # B 不接受 1300
        cfg = copy.deepcopy(DEFAULTS)
        with patch.dict(CALIBRATIONS, custom, clear=True):
            app = two_cars_with_views(cfg)
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        app.registry.set_active(ID_B)
        before_a, before_b = list(car_a.bridge.published), list(car_b.bridge.published)
        self.assertTrue(app.ctx.publish_servo({"pitch": 1300}, vehicle_id=ID_A))
        self.assertEqual(len(car_a.bridge.published), len(before_a) + 1,
                         "A 车应收到舵机指令")
        self.assertEqual(car_b.bridge.published, before_b, "不能落到新车 B")
        self.assertFalse(app.ctx.publish_servo({"pitch": 1300}, vehicle_id=ID_B),
                         "同一位置超出 B 车限位，应被拒绝")

    def test_change_host_does_not_rewrite_global_servo(self):
        custom = copy.deepcopy(CALIBRATIONS)
        custom[ID_B]["servo"]["actions"]["look_down"] = 1600
        cfg = copy.deepcopy(DEFAULTS)
        with patch.dict(CALIBRATIONS, custom, clear=True):
            app = make_app(cfg=cfg, sessions=[make_session(ID_A, HOST_A, stream=False)])
            app.registry.set_active(ID_A)
            before = copy.deepcopy(cfg["servo"])
            with patch("carapp.main.save_config"):
                self.assertTrue(app.change_host(HOST_B, ID_B, "sta"))
            self.assertEqual(cfg["servo"], before, "切车不得改写全局云台参数")


class MotionIsolationTests(unittest.TestCase):
    def test_motion_in_use_is_scoped_to_one_vehicle(self):
        app = two_cars_with_views()
        holder = Mock()
        holder.motion_active = True
        holder.motion_vehicle_id = ID_A
        app.features = [holder]
        self.assertTrue(app.ctx.motion_in_use(vehicle_id=ID_A))
        self.assertFalse(app.ctx.motion_in_use(vehicle_id=ID_B))
        self.assertTrue(app.ctx.motion_in_use(), "全局视角仍能看到任意车的任务")

    def test_in_use_here_checks_only_the_selected_vehicle(self):
        app = two_cars_with_views()
        starter = Feature.__new__(Feature)
        starter.ctx = app.ctx
        starter.motion_vehicle_id = ID_A
        blocker = Mock()
        blocker.motion_active = True
        blocker.motion_vehicle_id = ID_A
        app.features = [starter, blocker]
        app.registry.set_active(ID_B)
        self.assertFalse(starter.motion_in_use_here(),
                         "A 车上的后台任务不该阻塞在 B 车启动新动作")


class SessionCleanupTests(unittest.TestCase):
    def test_removing_session_unsubscribes_feature_topics(self):
        app = make_app(cfg=copy.deepcopy(DEFAULTS),
                       sessions=[make_session(ID_A, HOST_A, stream=False)])
        session = app.registry.get(ID_A)
        bridge = session.bridge
        session.subscribe("/map", throttle_ms=1000)
        app.registry.remove(ID_A, stop=True)
        self.assertIn("/map", bridge.unsubscribed)

    def test_factory_injects_per_vehicle_config(self):
        app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[])
        profile = {"id": ID_B, "name": "2 号车",
                   "endpoints": {"sta": HOST_B}, "sta_ssid": ""}
        session = app.factory.create(profile, transport="sta")
        self.assertIsInstance(session.config, dict)
        self.assertEqual(session.config["car"]["profile_id"], ID_B)
        self.assertEqual(session.config["car"]["host"], HOST_B)


class StartupRestoreTests(unittest.TestCase):
    def test_build_sessions_restores_remembered_active(self):
        app = make_app(cfg=copy.deepcopy(DEFAULTS))
        app.registry = VehicleRegistry(log=lambda text: None)
        app.cfg["car"]["profile_id"] = ID_B
        specs = [
            {"id": ID_A, "name": "1 号车", "endpoints": {"sta": HOST_A},
             "sta_ssid": "", "transport": "sta"},
            {"id": ID_B, "name": "2 号车", "endpoints": {"sta": HOST_B},
             "sta_ssid": "", "transport": "sta"},
        ]
        with patch("carapp.main.auto_connect_specs", return_value=specs):
            app._build_sessions()
        self.assertEqual(app.registry.active_id, ID_B,
                         "启动应按 settings.json 记住的车恢复 active")


class VideoWallFactoryTests(unittest.TestCase):
    def test_panel_factory_is_used_for_each_vehicle(self):
        import tkinter as tk
        from carapp.ui.videoscreen import VehicleVideo
        root = tk.Tk()
        root.withdraw()
        try:
            app = two_cars_with_views()
            seen = []

            class Marker(tk.Frame):
                def __init__(self, parent, ctx, **kwargs):
                    super().__init__(parent)
                    seen.append(kwargs.get("vehicle_id"))

                def on_tick(self, st):
                    pass

                def on_close(self):
                    pass

            wall = VehicleVideo(root, app.ctx, panel_factory=Marker)
            wall.on_tick(app.state.snapshot())
            self.assertEqual(seen, [ID_A], "每格面板应绑定自己的会话")
            wall.on_close()
        finally:
            root.destroy()


if __name__ == '__main__':
    unittest.main()
