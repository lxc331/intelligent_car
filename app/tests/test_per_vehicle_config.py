# -*- coding: utf-8 -*-
"""阶段二回归：逐车配置视图、按车互斥、启动恢复、订阅清理、画面墙工厂。

背景：阶段一解决了「指令按车路由、切车不停后台任务」，但配置面仍是全局
单例。阶段二让每台会话持有自己的 config 视图，页面按 vehicle_id 取参数，
切车不再把任何一台车的云台限位 / host / 身份写回全局 cfg。
"""
import copy
import threading
import types
import unittest
from unittest.mock import Mock, patch

from carapp.config import CALIBRATIONS, DEFAULTS, effective_config
from carapp.core.laser_scan import LaserMonitor
from carapp.core.vehicle_registry import VehicleRegistry
from carapp.features.base import AppContext, Feature
from carapp.features.cruise import CruiseFeature, CruiseTask
from carapp.features.gripper import GripperFeature
from carapp.features.tracking_pick import TrackingPickControls
from carapp.model.state import CarState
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
        """校验按目标车执行，低端和高端都不能串用另一辆车的限位。"""
        app = two_cars_with_views()
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        before_a, before_b = list(car_a.bridge.published), list(car_b.bridge.published)
        self.assertTrue(app.ctx.publish_servo({"pitch": 1901}, vehicle_id=ID_B))
        self.assertEqual(len(car_b.bridge.published), len(before_b) + 1)
        for value in (799, 1901):
            self.assertFalse(app.ctx.publish_servo({"pitch": value, "yaw": 1500}, vehicle_id=ID_A))
        self.assertEqual(car_a.bridge.published, before_a, "整组越界请求不得发出")
        app.registry.set_active(ID_B)
        for value in (800, 1900):
            self.assertTrue(app.ctx.publish_servo({"pitch": value}, vehicle_id=ID_A))
            self.assertEqual(car_a.bridge.published[-1][1]["state"][0]["position"], [value])
        self.assertFalse(app.ctx.publish_servo({"pitch": 800}, vehicle_id=ID_B))
        self.assertEqual(len(car_b.bridge.published), len(before_b) + 1)

    def test_change_host_does_not_rewrite_global_servo(self):
        custom = copy.deepcopy(CALIBRATIONS)
        custom[ID_B]["servo"]["actions"]["look_down"] = 1600
        cfg = copy.deepcopy(DEFAULTS)
        with patch.dict(CALIBRATIONS, custom, clear=True):
            app = make_app(cfg=cfg, sessions=[make_session(ID_A, HOST_A, stream=False)])
            app.registry.set_active(ID_A)
            before = copy.deepcopy(cfg["servo"])
            with patch("carapp.main.save_preferences"):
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


class FrameHandlerSwapTests(unittest.TestCase):
    """换红绿灯帧处理器不得重建视频连接（切车时每一路画面会黑屏重连）。"""

    def test_session_swap_keeps_the_same_camera(self):
        session = make_session(ID_A, HOST_A)          # stream=True，已持有租约
        camera = session.camera
        self.assertIsNotNone(camera)
        handler = (lambda *a, **k: None)
        self.assertTrue(session.set_frame_handler(handler))
        self.assertIs(session.camera, camera, "换 handler 不该重建 CameraStream")
        self.assertIs(camera.frame_handler, handler)

    def test_all_mode_switch_does_not_restart_any_stream(self):
        from app_support import FakeInterlock

        class FreshHandlerInterlock(FakeInterlock):
            """模拟真实 TrafficLightController：每次返回新的闭包对象。"""

            def frame_handler(self):
                return lambda *a, **k: None

        app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=[
            make_session(ID_A, HOST_A, stream=False),
            make_session(ID_B, HOST_B, stream=False)])
        for session in app.registry.all():
            session.bridge.on_status(True, "ws")
        app.registry.set_active(ID_A)
        app.video_mode = "all"
        app.traffic_light = FreshHandlerInterlock()
        app._sync_streams()
        cameras = {s.id: s.camera for s in app.registry.all()}
        self.assertTrue(all(cameras.values()), "全部车模式下两路都应拉流")

        with patch("carapp.main.save_preferences"):
            self.assertTrue(app.change_host(HOST_B, ID_B, "sta"))

        for session in app.registry.all():
            self.assertIs(session.camera, cameras[session.id],
                          "全部车模式下切车不该重建任何一路视频流")
            self.assertTrue(session.camera.started)
        car_a, car_b = app.registry.get(ID_A), app.registry.get(ID_B)
        self.assertIsNone(car_a.camera.frame_handler, "非当前车不再做红绿灯检测")
        self.assertIs(car_b.camera.frame_handler, car_b.frame_handler)


class CruisePerVehicleTests(unittest.TestCase):
    """同一页面可以同时跑多台车的巡航：启动互不阻塞、停止只停当前车。

    旧实现只有一个 CruiseRunner：1 号车在跑时切到 2 号车，2 号车的「启动巡航」
    被 runner.running 静默挡住，「停止巡航」也只停 1 号车。
    """

    @staticmethod
    def make_feature(app):
        feature = CruiseFeature.__new__(CruiseFeature)
        feature.ctx = app.ctx
        feature.active = True
        feature.monitor = LaserMonitor()
        feature._monitors = {}
        feature._task_registries = {}
        feature._cruise = feature.tasks(
            "cruise", lambda vid: CruiseTask(feature, vid))
        feature.record_lock = threading.RLock()
        return feature

    def test_each_vehicle_gets_an_independent_runner(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.features = [feature]
        runner_a = feature.runner_for(ID_A)
        runner_b = feature.runner_for(ID_B)
        self.assertIsNot(runner_a, runner_b, "每台车必须有独立巡航器")
        self.assertIs(feature.runner_for(ID_A), runner_a, "同一台车复用同一个巡航器")

    def test_switching_to_second_car_gets_its_own_runner(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.features = [feature]
        runner_a = feature.runner_for(ID_A)
        runner_a.running = True
        runner_a.target = ID_A
        app.registry.set_active(ID_B)
        runner_b = feature.runner
        self.assertFalse(runner_b.running,
                         "切到 2 号车应拿到 2 号车自己的巡航器，不该被 1 号车挡住")
        runner_b.running = True
        runner_b.target = ID_B
        self.assertEqual(feature.motion_vehicle_ids, {ID_A, ID_B})
        self.assertEqual(set(app._stream_targets()), {ID_A, ID_B},
                         "两台车都在跑，画面租约都要保留")

    def test_stop_current_only_stops_the_selected_vehicle(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.features = [feature]
        runner_a = feature.runner_for(ID_A)
        runner_a.running = True
        runner_a.target = ID_A
        runner_b = feature.runner_for(ID_B)
        runner_b.running = True
        runner_b.target = ID_B
        app.registry.set_active(ID_B)
        feature.stop_current()
        self.assertFalse(runner_b.running, "停止巡航只应停当前车")
        self.assertTrue(runner_a.running, "1 号车必须继续巡航")

    def test_stop_everywhere_still_stops_all_vehicles(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.features = [feature]
        runner_a = feature.runner_for(ID_A)
        runner_a.running = True
        runner_a.target = ID_A
        runner_b = feature.runner_for(ID_B)
        runner_b.running = True
        runner_b.target = ID_B
        app.stop_all_motion()
        self.assertFalse(runner_a.running, "顶部停止全部必须停掉 1 号车")
        self.assertFalse(runner_b.running, "顶部停止全部必须停掉 2 号车")


class GripperPerVehicleTests(unittest.TestCase):
    """夹取/追踪也按车：1 号车在动作时，2 号车能独立操作、独立停止。"""

    @staticmethod
    def make_feature(app):
        feature = GripperFeature.__new__(GripperFeature)
        feature.ctx = app.ctx
        feature._task_registries = {}
        feature.tracking = None
        return feature

    def test_each_vehicle_has_its_own_action_state(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.features = [feature]
        task_a = feature._task_for(ID_A)
        task_b = feature._task_for(ID_B)
        self.assertIsNot(task_a, task_b, "每台车必须有独立的动作状态")
        task_a.busy, task_a.target = True, ID_A
        app.registry.set_active(ID_B)
        self.assertFalse(feature._busy, "2 号车不该被 1 号车的动作挡住")
        self.assertEqual(feature.motion_vehicle_ids, {ID_A})
        self.assertEqual(set(app._stream_targets()), {ID_A, ID_B},
                         "后台动作车的画面租约要保留")

    def test_pitch_controls_follow_selection_even_with_another_car_busy(self):
        import tkinter as tk
        app = two_cars_with_views()
        root = app.root = tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        feature = GripperFeature(app.ctx)
        feature.build(root)
        self.addCleanup(feature.on_close)
        feature.cam.on_tick = Mock()
        other = feature._task_for(ID_A)
        for vid, down, limits in ((ID_A, 1750, (800, 1900)),
                                  (ID_B, 1300, (1150, 2250)),
                                  (ID_A, 1750, (800, 1900))):
            other.busy = vid == ID_B
            app.registry.set_active(vid)
            car = app.registry.get(vid)
            before = len(car.bridge.published)
            if feature._shown_servo is not car.config["servo"]:
                feature.apply_sliders()
                self.assertEqual(len(car.bridge.published), before)
            button = feature._action_buttons["look_down"][0]
            button.invoke()  # 刷新之前点击也不能发上一辆车的目标
            self.assertEqual(len(car.bridge.published), before + 1)
            self.assertEqual(car.state.get("servo_targets")["pitch"], down)
            feature.on_tick(car.state.snapshot())
            self.assertEqual(button["text"], "云台俯视 %d" % down)
            scale = feature._slider_widgets["pitch"][1]
            self.assertEqual((scale["from"], scale["to"]), limits)
            self.assertEqual(feature.sliders["pitch"].get(), down)
            self.assertEqual(feature.tracking.pose()["pitch"], down)
            feature._current_preset("夹取准备")
            self.assertEqual(len(car.bridge.published), before + 2)
            self.assertEqual(car.state.get("servo_targets")["pitch"], down)

    def test_stop_current_only_stops_selected_vehicle(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.features = [feature]
        task_a = feature._task_for(ID_A)
        task_a.busy, task_a.target = True, ID_A
        task_b = feature._task_for(ID_B)
        task_b.busy, task_b.target = True, ID_B
        app.registry.set_active(ID_B)
        feature.stop_current()
        self.assertTrue(task_b.abort, "停止应中止 2 号车")
        self.assertEqual(task_b.target, "")
        self.assertTrue(task_a.busy, "1 号车动作必须继续")
        self.assertFalse(task_a.abort)


class TrackingPerVehicleTests(unittest.TestCase):
    def test_cancel_only_cancels_selected_vehicle(self):
        controls = TrackingPickControls.__new__(TrackingPickControls)
        controls.owner = types.SimpleNamespace(task_vehicle_id=ID_B)
        controls._runners = {ID_A: Mock(), ID_B: Mock()}
        controls.cancel(ID_B)
        controls._runners[ID_B].cancel.assert_called_once()
        controls._runners[ID_A].cancel.assert_not_called()

    def test_frames_go_to_their_own_vehicle_tracker(self):
        """切走被控车后，追踪任务继续吃自己那台车的帧，不会串。"""
        controls = TrackingPickControls.__new__(TrackingPickControls)
        controls.ctx = types.SimpleNamespace(
            camera_for=lambda vid: types.SimpleNamespace(topic="/image_raw"))
        controls.owner = types.SimpleNamespace(task_vehicle_id=ID_A)
        controls.available = True
        controls._analysis_enabled = True
        tracker_a, tracker_b = Mock(), Mock()
        controls._trackers = {ID_A: tracker_a, ID_B: tracker_b}
        controls.on_frame(ID_A, 0., b"a", "jpeg")
        tracker_a.submit.assert_called_once_with(b"a")
        tracker_b.submit.assert_not_called()


class NavigationPerVehicleTests(unittest.TestCase):
    """导航页的身份必须跟当前车走，旧车的 Nav2 目标必须显式撤销。"""

    @staticmethod
    def make_feature(app):
        from carapp.features.navigation import NavigationFeature
        feature = NavigationFeature(app.ctx)
        task = feature._task(ID_A)
        task._motion_target = ID_A
        task.monitor = LaserMonitor()
        task._reset_pose = lambda: None
        task.sandbox = Mock(motion_active=False)
        return feature

    def test_identity_follows_active_vehicle_not_motion_target(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        app.registry.set_active(ID_B)
        identity = feature._car_identity()
        self.assertEqual(identity[0], ID_B,
                         "身份必须跟当前车，否则切车后 on_vehicle_change 不触发")
        self.assertNotEqual(feature._motion_target, ID_B)

    def test_disconnect_cancels_retired_goal_and_clears_target(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        session = Mock()
        feature.session = session
        feature.disconnect()
        # 先停本车运动，再显式撤销旧 Nav2 目标（否则从本页再也停不掉旧车）。
        session.request_cancel.assert_any_call(stop=True)
        session.close_async.assert_called_once()
        self.assertIn(session, feature._retired_sessions)
        self.assertEqual(feature._motion_target, "")

    def test_finish_stops_old_vehicle_then_clears_target(self):
        app = two_cars_with_views()
        feature = self.make_feature(app)
        feature.session = Mock()
        with patch.object(app.ctx, "stop_base") as stop:
            feature.finish()
        stop.assert_called_once_with(ID_A)
        self.assertEqual(feature._motion_target, "")


class InterlockPerVehicleTests(unittest.TestCase):
    """红绿灯抬头视角必须按目标车重建，不能沿用启动车的俯仰。"""

    def test_look_rebuilt_from_target_vehicle_calibration(self):
        from carapp.core.traffic_light import JunctionViews
        from carapp.features.traffic_light import TrafficLightControl
        custom = copy.deepcopy(CALIBRATIONS)
        custom[ID_B]["traffic_light"] = dict(
            custom[ID_B].get("traffic_light") or {},
            dip_pitch=1500, confirm_pitch=1800)
        with patch.dict(CALIBRATIONS, custom, clear=True):
            app = two_cars_with_views()
            control = TrafficLightControl.__new__(TrafficLightControl)
            control.ctx = app.ctx
            control.look = JunctionViews()
            control._rebuild_look(ID_B)
        self.assertEqual(control.look.dip, 1500, "俯角应取 2 号车的标定")
        self.assertEqual(control.look.pitch, 1800, "仰角应取 2 号车的标定")


class TerminalPerVehicleTests(unittest.TestCase):
    """终端：一台车一条 shell，切车只换显示，不打断另一台。"""

    class Registry:
        def __init__(self, ids):
            self.active_id = ids[0]
            self._sessions = {vid: types.SimpleNamespace(id=vid, config={}) for vid in ids}

        @property
        def active(self):
            return self._sessions.get(self.active_id)

        def get(self, vehicle_id):
            return self._sessions.get(vehicle_id)

        def all(self):
            return list(self._sessions.values())

    def setUp(self):
        cfg = copy.deepcopy(DEFAULTS)
        app = types.SimpleNamespace(cfg=cfg, state=CarState(), log=lambda message: None,
                                    registry=self.Registry([ID_A, ID_B]))
        self.ctx = AppContext(app)
        from carapp.features.terminal import TerminalFeature
        self.feature = TerminalFeature(self.ctx)
        self.feature.available = False       # 不建 Tk 控件，只验证按车容器

    def test_each_vehicle_owns_its_shell(self):
        a, b = self.feature._task(ID_A), self.feature._task(ID_B)
        self.assertIsNot(a, b)
        a.session, b.session = Mock(), Mock()
        self.assertIs(self.feature.session, a.session)
        self.ctx.app.registry.active_id = ID_B
        self.assertIs(self.feature.session, b.session, "切车后读到的是 2 号车自己的 shell")
        self.feature.stop_all()
        a.session.disconnect.assert_called_once()
        b.session.disconnect.assert_called_once()
        self.feature.on_close()


class SaveDirPerVehicleTests(unittest.TestCase):
    def test_recording_directories_are_separated_by_vehicle(self):
        import os
        import tempfile
        cfg = copy.deepcopy(DEFAULTS)
        with tempfile.TemporaryDirectory() as folder:
            cfg["camera"]["save_dir"] = folder
            ctx = AppContext(types.SimpleNamespace(cfg=cfg, state=CarState(),
                                                   log=lambda message: None))
            first = ctx.save_dir("自动巡航/20261128_160000", ID_A)
            second = ctx.save_dir("自动巡航/20261128_160000", ID_B)
            self.assertNotEqual(first, second, "两车同秒录像不能写进同一个目录")
            self.assertIn(ID_A, first)
            self.assertIn(ID_B, second)
            self.assertNotIn(ID_B, first)
            self.assertTrue(os.path.isdir(first) and os.path.isdir(second))


if __name__ == '__main__':
    unittest.main()
