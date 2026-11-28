"""车辆画面模块：全局显示模式、按车绑定、帧不串台。

行为约定
--------
· ``active`` 模式只显示顶栏选中的那台车，只拉一路流；
· ``all`` 模式显示所有已连接车辆，每台一路流；
· 每格画面绑定 ``vehicle_id``，只收自己那台车的帧；
· 图表/追踪等处理逻辑仍然用公共帧（当前车）。
"""
import copy
import tkinter as tk
import unittest
from unittest.mock import patch

from app_support import make_app, make_session
from carapp.config import DEFAULTS
from carapp.ui.videoscreen import MODE_ACTIVE, MODE_ALL, VehicleVideo


class VideoWallLayoutTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.a = make_session("HW-A", "192.168.167.118", stream=False)
        self.b = make_session("HW-B", "192.168.167.136", stream=False)
        self.app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[self.a, self.b])
        self.wall = VehicleVideo(self.root, self.app.ctx)
        self.wall.pack(fill="both", expand=True)

    def tearDown(self):
        try:
            self.root.destroy()
        except Exception:
            pass

    def tick(self):
        self.wall.on_tick(self.app.state.snapshot())

    def test_active_mode_shows_one_panel_bound_to_active(self):
        self.tick()
        self.assertEqual(list(self.wall._panels), [self.a.id])
        self.assertEqual(self.wall._panels[self.a.id].vehicle_id, self.a.id)

    def test_all_mode_shows_every_vehicle(self):
        self.app.video_mode = MODE_ALL
        self.tick()
        self.assertEqual(list(self.wall._panels), [self.a.id, self.b.id])

    def test_switching_mode_rebuilds_and_unsubscribes_old_panel(self):
        self.tick()
        old = self.wall._panels[self.a.id]
        self.app.video_mode = MODE_ALL
        self.tick()
        self.assertNotIn(old, self.wall._panels.values())
        listeners = self.app._session_frame_listeners.get(self.a.id, [])
        self.assertNotIn(old._on_frame, listeners, "被替换的面板必须退订，否则旧面板一直收帧")
        self.assertEqual(len(listeners), 1)

    def test_switching_active_rebinds_single_panel(self):
        self.tick()
        self.app.registry.set_active(self.b.id)
        self.tick()
        self.assertEqual(list(self.wall._panels), [self.b.id])

    def test_no_vehicle_renders_empty(self):
        empty = make_app(cfg=copy.deepcopy(DEFAULTS))
        wall = VehicleVideo(self.root, empty.ctx)
        wall.on_tick(empty.state.snapshot())
        self.assertEqual(wall._panels, {})


class FrameRoutingTests(unittest.TestCase):
    def setUp(self):
        self.a = make_session("HW-A", "192.168.167.118", stream=False)
        self.b = make_session("HW-B", "192.168.167.136", stream=False)
        self.app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[self.a, self.b])
        self.got = {"a": [], "b": [], "global": []}
        self.app.add_session_frame_listener("HW-A", lambda ts, p, m: self.got["a"].append(p))
        self.app.add_session_frame_listener("HW-B", lambda ts, p, m: self.got["b"].append(p))
        self.app.add_frame_listener(lambda ts, p, m: self.got["global"].append(p))

    def test_frame_goes_only_to_its_own_vehicle(self):
        self.b.frames.put((1., b"b-frame"))
        self.app._tick()
        self.assertEqual(self.got["b"], [b"b-frame"])
        self.assertEqual(self.got["a"], [])
        self.assertEqual(self.got["global"], [], "非当前车的帧不应广播给公共订阅者")

    def test_active_frame_reaches_both_bound_panel_and_global_listeners(self):
        self.a.frames.put((2., b"a-frame"))
        self.app._tick()
        self.assertEqual(self.got["a"], [b"a-frame"])
        self.assertEqual(self.got["global"], [b"a-frame"])

    def test_removed_listener_stops_receiving(self):
        callback = lambda ts, p, m: self.got["a"].append(p)
        self.app.add_session_frame_listener("HW-A", callback)
        self.app.remove_session_frame_listener("HW-A", callback)
        self.a.frames.put((3., b"a2"))
        self.app._tick()
        self.assertEqual(self.got["a"], [b"a2"], "只应剩下 setUp 里注册的那个回调")


class VideoModePolicyTests(unittest.TestCase):
    def build(self):
        a = make_session("HW-A", "192.168.167.118", stream=False)
        b = make_session("HW-B", "192.168.167.136", stream=False)
        return a, b, make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[a, b])

    def test_all_mode_pulls_every_vehicle_and_restores_on_active(self):
        a, b, app = self.build()
        app._sync_streams()
        self.assertTrue(a.streaming)
        self.assertFalse(b.streaming)
        with patch("carapp.main.save_preferences"):
            self.assertTrue(app.set_video_mode(MODE_ALL))
        self.assertTrue(a.streaming and b.streaming, "全部车模式下每台车都要拉流")
        self.assertEqual(app.video_mode, MODE_ALL)
        self.assertEqual(app.cfg["camera"]["show_mode"], MODE_ALL)
        with patch("carapp.main.save_preferences"):
            app.set_video_mode(MODE_ACTIVE)
        self.assertTrue(a.streaming)
        self.assertFalse(b.streaming, "切回当前车模式后必须释放其它车")

    def test_toggle_flips_between_modes(self):
        _, _, app = self.build()
        with patch("carapp.main.save_preferences"):
            self.assertTrue(app.toggle_video_mode())
            self.assertEqual(app.video_mode, MODE_ALL)
            self.assertTrue(app.toggle_video_mode())
            self.assertEqual(app.video_mode, MODE_ACTIVE)

    def test_same_mode_is_noop(self):
        _, _, app = self.build()
        self.assertFalse(app.set_video_mode(MODE_ACTIVE))

    def test_lease_assigned_before_start_takes_effect_on_start(self):
        # 启动前分配租约，会话启动时才建流（否则多车启动会先建一次再停一次）。
        session = make_session("HW-A", "192.168.167.118", stream=False, started=False)
        app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[session])
        app._sync_streams()
        self.assertFalse(session.streaming)
        session.start()
        self.assertTrue(session.streaming, "启动前分配的租约必须在启动时生效")

    def test_unknown_mode_falls_back_to_active(self):
        _, _, app = self.build()
        with patch("carapp.main.save_preferences"):
            app.set_video_mode("nonsense")
        self.assertEqual(app.video_mode, MODE_ACTIVE)


class TopBarVideoButtonTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = make_app(cfg=copy.deepcopy(DEFAULTS))
        from carapp.ui.topbar import TopBar
        self.bar = TopBar(self.root, self.app)

    def tearDown(self):
        try:
            self.root.destroy()
        except Exception:
            pass

    def test_button_text_follows_global_mode(self):
        self.assertIn("当前车", self.bar.btn_video.cget("text"))
        self.app.video_mode = MODE_ALL
        self.bar.update_video_button()
        self.assertIn("全部车", self.bar.btn_video.cget("text"))


if __name__ == "__main__":
    unittest.main()
