"""Navigation page integration without SSH, camera recording or vehicle motion."""
import copy
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import time
import tkinter as tk
import types
import unittest
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS
from carapp.core.map_data import MapModel
from carapp.features.base import AppContext
from carapp.features.navigation import NavigationFeature
from carapp.model.state import CarState

ID_A, ID_B = DEFAULTS["cars"][0]["id"], DEFAULTS["cars"][1]["id"]


class Session:
    def __init__(self):
        self.state = dict(connected=True, running=True, ready=True, busy=False, motion_active=False)
        self.calls, self.cancels, self.closed = [], [], False

    def snapshot(self):
        return dict(self.state)

    def submit(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        return True

    def request_cancel(self, stop=False):
        self.cancels.append(stop)
        return True

    def close_async(self):
        self.closed = True

    def drain(self):
        return []


class Preview(tk.Frame):
    def __init__(self, parent, ctx, *args, **kwargs):
        super().__init__(parent)
        self.on_tick, self.on_close = Mock(), Mock()


class NavigationFeatureTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.logs, self.commands = [], []
        self.state = CarState()
        self.state.update(ws_connected=True, cam_connected=True)
        self.camera = types.SimpleNamespace(recording=True, record_path="offline")
        self.app = types.SimpleNamespace(cfg=copy.deepcopy(DEFAULTS), state=self.state, root=self.root,
            features=[], frame_listeners=[], camera=self.camera, log=self.logs.append,
            bridge=types.SimpleNamespace(publish=lambda topic, msg: self.commands.append(msg) or True))
        self.feature = NavigationFeature(AppContext(self.app))
        with patch("carapp.features.navigation.VehicleVideo", Preview), \
                patch("carapp.features.navigation.local_password", return_value=""):
            self.feature.build(self.root)
        self.app.features = [self.feature]
        self.session = Session()
        self.feature.session = self.session
        self.feature.engaged = True
        self.feature._record = types.SimpleNamespace(camera=self.camera, event=Mock(), frame=Mock(), finish=Mock())
        grid = dict(header=dict(frame_id="map"), data=[0] * 16,
            info=dict(width=4, height=4, resolution=.5,
                origin=dict(position=dict(x=0, y=0), orientation=dict(x=0, y=0, z=0, w=1))))
        grid["data"][3] = 100
        self.bundle = types.SimpleNamespace(source_path=Path("offline.yaml"), grid_message=grid,
            width=4, height=4, resolution=.5, origin=(0.,0.,0.),
            as_upload=lambda: dict(yaml_text="image: map.pgm", image_bytes=b"P5"))
        self.feature.bundle = self.bundle
        self.feature.model.accept_map(grid, time.monotonic())
        self.bundle.grid = self.feature.model.snapshot()['grid']
        self.feature.goal = (.5, .5, 0.)
        self.feature.monitor.snapshot = Mock(return_value=dict(error="", received_at=time.monotonic()))

    def tearDown(self):
        self.feature.on_close()
        self.root.destroy()

    def result(self, operation, **result):
        self.feature._handle_event(dict(operation=operation, result=result, error=None,
                                       target=self.feature.goal))

    def test_navigation_waits_for_successful_preview_and_is_motion_owner_immediately(self):
        self.assertTrue(self.feature.navigate())
        self.assertTrue(self.feature.motion_active)
        self.assertEqual(self.session.calls[-1][0], ("plan", .5, .5, 0.))
        self.assertFalse(any(call[0][0] == "navigate" for call in self.session.calls))
        self.result("plan", path=[(0., 0., 0.), (.5, .5, 0.)], length=.71)
        self.assertEqual(self.session.calls[-1][0], ("navigate", .5, .5, 0.))

    def test_stop_cancels_pending_auto_navigation_even_when_plan_finishes_late(self):
        self.feature.navigate()
        self.feature.stop_all()
        self.result("plan", path=[(0.,0.), (.5,.5)], length=.71)
        self.assertFalse(any(call[0][0] == "navigate" for call in self.session.calls))
        self.assertTrue(self.session.cancels)
        self.assertTrue(all(not msg["linear"]["x"] and not msg["angular"]["z"] for msg in self.commands))

    def test_remote_confirmed_pose_is_visible_without_websocket_tf(self):
        self.result('status',running=True,localized=True,pose=[.8,.9,1.2],pose_frame='map',pose_age=.1)
        self.assertEqual(self.feature.model.snapshot()['pose'],(.8,.9,1.2))
        self.feature.map_panel.on_tick()
        self.assertTrue(self.feature.map_panel.canvas.find_withtag('vehicle'))
        self.assertIn('x=0.80',self.feature.map_panel.pose_label.cget('text'))
        self.assertIn('y=0.90',self.feature.map_panel.pose_label.cget('text'))

    def test_unconfirmed_and_queued_old_pose_never_claim_current_location(self):
        self.result('status',running=True,localized=False,pose=[.8,.9,1.2])
        self.feature.map_panel.on_tick()
        self.assertFalse(self.feature.map_panel.canvas.find_withtag('vehicle'))
        self.assertIn('未定位',self.feature.map_panel.pose_label.cget('text'))
        self.feature._handle_event(dict(operation='status',error=None,received_at=time.monotonic()-5.,
            result=dict(running=True,localized=True,pose=[.8,.9,1.2],pose_age=0.)))
        self.assertIsNone(self.feature.model.snapshot()['pose'])

    def test_failed_path_does_not_launch_movement(self):
        self.feature.navigate()
        self.result("plan", path=[], length=0.)
        self.assertFalse(self.feature.motion_active)
        self.assertFalse(any(call[0][0] == "navigate" for call in self.session.calls))

    def test_old_goal_preview_cannot_launch_new_goal(self):
        self.feature.navigate()
        self.feature._handle_event(dict(operation="plan", result=dict(path=[(0.,0.),(1.,1.)],length=1.),
                                        error=None, target=(1.,1.,0.)))
        self.assertEqual(self.feature._navigate_after_plan, self.feature.goal)
        self.assertFalse(any(call[0][0] == "navigate" for call in self.session.calls))
        self.result("plan", path=[(0.,0.),(.5,.5)],length=.71)
        self.assertEqual(self.session.calls[-1][0][0], "navigate")

    def test_target_marking_never_moves_and_rejects_occupied_unknown_outside(self):
        self.feature.bundle = self.feature.model.snapshot()["grid"]
        self.feature.select_pose("goal", 1.6, .1, 0.)
        self.assertEqual(self.feature.goal, (.5,.5,0.))
        self.feature.select_pose("goal", -1., 0., 0.)
        self.assertEqual(self.feature.goal, (.5,.5,0.))
        self.feature.select_pose("goal", .75, .75, 1.)
        self.assertEqual(self.feature.goal, (.75,.75,1.))
        self.assertTrue(all(call[0][0] != "navigate" for call in self.session.calls))

    def test_navigation_requires_localization_fresh_scan_and_other_motion_clear(self):
        self.assertTrue(self.feature._ready())
        self.session.state["ready"] = False
        self.assertFalse(self.feature.navigate())
        self.session.state["ready"] = True
        self.app.features.append(types.SimpleNamespace(motion_active=True))
        self.assertFalse(self.feature._ready())
        self.app.features.pop()
        # 画面断开只影响录像与显示，不再阻断导航。
        self.state.update(cam_connected=False)
        self.assertTrue(self.feature._ready())
        self.state.update(cam_connected=True)
        self.feature.monitor.snapshot.return_value["received_at"] -= 5.
        self.assertFalse(self.feature._ready())

    def test_readiness_cancel_reports_the_actual_blockers(self):
        with patch.object(self.feature, "ready_blockers",
                          return_value=["ROS 未连接", "雷达数据未就绪"]), \
                patch.object(self.feature, "_stop_vehicle") as stop:
            self.assertTrue(self.feature._cancel_if_not_ready())
        stop.assert_called_once_with()
        self.assertEqual(self.feature._status_text,
                         "导航已取消：ROS 未连接；雷达数据未就绪")

    def test_recoverable_ready_blocker_waits_without_canceling_navigation(self):
        """车端定位/传感器恢复后仍由车端沿剩余路线继续，PC 端不能取消目标。"""
        task = self.feature._task()
        task._launched_at = 0.
        task._ready_miss_since = 0.
        with patch.object(self.feature, "ready_blockers",
                          return_value=["车端定位未就绪（localized）"]), \
                patch.object(self.feature, "_stop_vehicle") as stop:
            self.assertFalse(self.feature._cancel_if_not_ready())
            stop.assert_not_called()
            task._ready_miss_since = time.monotonic() - 20.
            self.assertFalse(self.feature._cancel_if_not_ready())
        stop.assert_not_called()

    def test_recoverable_radar_gap_does_not_cancel_navigation(self):
        task = self.feature._task()
        task._launched_at = 0.
        task._ready_miss_since = time.monotonic() - 20.
        with patch.object(self.feature, "ready_blockers",
                          return_value=["雷达数据未就绪"]), \
                patch.object(self.feature, "_stop_vehicle") as stop:
            self.assertFalse(self.feature._cancel_if_not_ready())
        stop.assert_not_called()

    def test_soft_ready_blocker_is_ignored_right_after_launch(self):
        """刚发车 4 秒内 AMCL 还在收敛，ready=False 只观察、不取消。"""
        task = self.feature._task()
        task._launched_at = time.monotonic()
        task._ready_miss_since = time.monotonic() - 10.
        with patch.object(self.feature, "ready_blockers",
                          return_value=["车端定位未就绪（AMCL 未定位）"]), \
                patch.object(self.feature, "_stop_vehicle") as stop:
            self.assertFalse(self.feature._cancel_if_not_ready())
        stop.assert_not_called()

    def test_launch_records_the_grace_start(self):
        task = self.feature._task()
        task._launched_at = 0.
        task._ready_miss_since = 99.
        self.feature._handle_event(dict(operation="follow_path", result={}, error=None))
        self.assertGreater(task._launched_at, 0.)
        self.assertEqual(task._ready_miss_since, 0.)

    def test_signal_panel_shows_each_vehicle_only_while_observing(self):
        self.assertEqual(self.feature.signal_title.cget("text"), "当前红绿灯状态")
        task_a, task_b = self.feature._task(ID_A), self.feature._task(ID_B)
        task_a.traffic_checkpoint_state = Mock(return_value={})
        task_b.traffic_checkpoint_state = Mock(return_value={})
        self.feature._render_signal_broadcast()
        rows = self.feature.signal_rows
        self.assertEqual(rows[ID_A][1].cget("text"), "")
        self.assertEqual(rows[ID_B][1].cget("text"), "")
        self.assertFalse(rows[ID_A][1].winfo_manager())
        self.assertFalse(rows[ID_B][1].winfo_manager())

        task_a.traffic_checkpoint_state = Mock(return_value=dict(
            observing=True, signal_ready=True, signal_color="red",
            red=True, green=False))
        task_b.traffic_checkpoint_state = Mock(return_value=dict(
            observing=True, signal_ready=False, red=False, green=False))
        self.feature._render_signal_broadcast()
        self.assertEqual(rows[ID_A][1].cget("text"), "1 号车：红灯")
        self.assertEqual(rows[ID_B][1].cget("text"), "2 号车：等待信号")
        self.assertTrue(rows[ID_A][1].winfo_manager())
        self.assertTrue(rows[ID_B][1].winfo_manager())

        task_a.traffic_checkpoint_state = Mock(return_value=dict(
            observing=True, signal_ready=True, signal_color="green",
            red=False, green=True))
        self.feature._render_signal_broadcast()
        self.assertEqual(rows[ID_A][1].cget("text"), "1 号车：绿灯")

    def test_signal_panel_hides_the_light_after_leaving_the_checkpoint(self):
        task = self.feature._task(ID_A)
        task.traffic_checkpoint_state = Mock(return_value=dict(
            observing=True, signal_ready=True, signal_color="red", red=True))
        self.feature._render_signal_broadcast()
        label = self.feature.signal_rows[ID_A][1]
        self.assertEqual(label.cget("text"), "1 号车：红灯")

        task.traffic_checkpoint_state = Mock(return_value={})
        self.feature._render_signal_broadcast()
        self.assertEqual(label.cget("text"), "")
        self.assertFalse(label.winfo_manager())

    def test_signal_panel_shows_broadcast_receiver_state(self):
        class _Receiver:
            port = 8765
            running = True

            def __init__(self, snapshot):
                self._snapshot = snapshot

            def snapshot(self):
                return dict(self._snapshot)

        self.feature.active = False
        self.feature.__dict__["_broadcast_receiver"] = _Receiver(dict(
            state={"type": "traffic_signal", "h": "red", "v": "green", "seq": 7},
            peer="192.168.167.60", age=.4, packets=12, bad=0,
            stale=False, error=None))
        self.feature._render_signal_broadcast()
        text = self.feature.signal_broadcast.cget("text")
        self.assertIn("0.4s 前", text)
        self.assertIn("192.168.167.60", text)
        self.assertIn("12 包", text)
        self.assertFalse(any(word in text for word in ("广播", "横向", "纵向")))

        self.feature.__dict__["_broadcast_receiver"] = _Receiver(dict(
            state=None, peer=None, age=None, packets=0, bad=0,
            stale=True, error=None))
        self.feature._render_signal_broadcast()
        self.assertIn("未收到报文",
                      self.feature.signal_broadcast.cget("text"))

        self.feature.__dict__["_broadcast_receiver"] = _Receiver(dict(
            state={"h": "red", "v": "red"}, peer="192.168.167.60", age=5.2,
            packets=12, bad=2, stale=True, error=None))
        self.feature._render_signal_broadcast()
        text = self.feature.signal_broadcast.cget("text")
        self.assertIn("已超时", text)
        self.assertIn("坏包 2", text)

        self.feature.__dict__["_broadcast_receiver"] = None
        self.feature.__dict__["_signal_start_error"] = "绑定端口 8765 失败"
        self.feature._render_signal_broadcast()
        text = self.feature.signal_broadcast.cget("text")
        self.assertIn("监听未启动", text)
        self.assertIn("绑定端口", text)
    def test_navigation_never_starts_the_receiver_while_the_broadcast_switch_is_off(self):
        receiver = Mock(running=False, last_error=None)
        receiver.start.return_value = True
        self.app._signal_receiver = receiver
        self.assertIsNone(self.feature._start_signal_receiver())
        receiver.start.assert_not_called()

        self.feature.ctx.set_signal_listening_enabled(True)
        self.assertIs(self.feature._start_signal_receiver(), receiver)
        receiver.start.assert_called_once_with()

    def test_initial_pose_failure_keeps_the_session_alive(self):
        self.feature._handle_event(dict(operation="initial_pose", result={}, error="地图与定位服务尚未激活", target=self.feature.goal))
        self.assertTrue(self.feature.engaged)
        self.assertFalse(self.session.cancels)
        self.assertIn("标定位置未提交", self.feature._status_text)
        self.feature._handle_event(dict(operation="initial_pose", result=dict(queued=True), error=None))
        self.assertIn("排队", self.feature._status_text)

    def test_failed_cancel_retires_session_instead_of_retrying_forever(self):
        """复现：cancel 失败 → _stop_vehicle 再 cancel → 失败，每秒数次死循环。"""
        self.session.state.update(connected=True, motion_active=True)
        with patch.object(self.feature, "_reset_pose") as reset:
            self.feature._handle_event(dict(operation="cancel", result={},
                error="ChannelException(2, 'Connect failed')"))
        self.assertIsNone(self.feature.session)
        self.assertTrue(self.session.closed)
        self.assertFalse(self.session.cancels, "停止失败后不得再发一次 cancel")
        self.assertTrue(reset.called)
        text = self.feature.error_label.cget("text")
        self.assertIn("无法结束导航", text)
        self.assertIn("重新连接", text)
        # 后续重复事件不得再触发网络操作，也不得抛异常。
        self.feature._handle_event(dict(operation="cancel", result={},
            error="ChannelException(2, 'Connect failed')"))
        self.assertFalse(self.session.cancels)
        # 没有新事件后，固定错误提示点一次就该消失（原来会被下一条写回）。
        self.feature._clear_error()
        self.assertEqual(self.feature.error_label.cget("text"), "")
        self.assertFalse(self.session.cancels)

    def test_stop_on_disconnected_session_retires_without_another_cancel(self):
        self.session.state.update(connected=False, motion_active=True)
        with patch.object(self.feature, "_reset_pose"):
            self.feature._stop_vehicle()
        self.assertIsNone(self.feature.session)
        self.assertTrue(self.session.closed)
        self.assertFalse(self.session.cancels)

    def test_connect_replaces_a_disconnected_session_even_with_motion_reserved(self):
        self.session.state.update(connected=False, motion_active=True)
        created = []

        class FakeSession:
            def __init__(self, remote):
                self.remote, self.calls = remote, []
                self.state = dict(connected=False, running=False, ready=False,
                                  busy=False, motion_active=False)
                created.append(self)

            def snapshot(self):
                return dict(self.state)

            def submit(self, *args, **kwargs):
                self.calls.append(args)
                return True

            def request_cancel(self, stop=False):
                return True

            def close_async(self):
                pass

        with patch("carapp.features.navigation.NavigationRemote", return_value=object()), \
                patch("carapp.features.navigation.NavigationSession", FakeSession), \
                patch.object(self.feature, "_reset_pose"):
            self.feature.connect()
        self.assertIsNotNone(self.feature.session)
        self.assertIsNot(self.feature.session, self.session)
        self.assertIn(("connect",), created[0].calls)

    def test_connect_replaces_a_session_whose_ssh_transport_died(self):
        """会话还说 connected，但适配器已断开：不能让残废会话挡住重连。"""
        self.session.state.update(connected=True, motion_active=True)
        self.session.remote = types.SimpleNamespace(connected=False)
        created = []

        class FakeSession:
            def __init__(self, remote):
                self.remote, self.calls = remote, []
                self.state = dict(connected=False, running=False, ready=False,
                                  busy=False, motion_active=False)
                created.append(self)

            def snapshot(self):
                return dict(self.state)

            def submit(self, *args, **kwargs):
                self.calls.append(args)
                return True

            def request_cancel(self, stop=False):
                return True

            def close_async(self):
                pass

        with patch("carapp.features.navigation.NavigationRemote", return_value=object()), \
                patch("carapp.features.navigation.NavigationSession", FakeSession), \
                patch.object(self.feature, "_reset_pose"):
            self.feature.connect()
        self.assertIsNotNone(self.feature.session)
        self.assertIsNot(self.feature.session, self.session)
        self.assertIn(("connect",), created[0].calls)

    def test_start_reports_a_dead_ssh_instead_of_retrying_a_zombie(self):
        self.feature.bundle = types.SimpleNamespace(source_path=Path("offline.yaml"))
        self.feature.session.state.update(connected=True, running=False, ready=False)
        self.feature.session.remote = types.SimpleNamespace(connected=False)
        self.feature.start()
        self.assertIn("SSH 连接已断开", self.feature._status_text)
        self.assertIn("启用导航", self.feature._status_text)

    def test_missing_conditions_are_named_so_the_start_button_explains_itself(self):
        # 新流程：有规划线路才进入就绪条件解释，不再看手动标记的目标。
        self.feature.fitted_path = ((0., 0., 0.), (.1, 0., 0.))
        self.assertEqual(self.feature.ready_blockers(), [])
        self.session.state["running"] = False
        self.assertIn("导航定位未启动", " ".join(self.feature.ready_blockers()))
        self.session.state.update(running=True, ready=False)
        self.assertIn("车端定位未就绪", " ".join(self.feature.ready_blockers()))
        self.session.state["ready"] = True
        self.feature._record = None
        self.assertEqual(self.feature.ready_blockers(), [],
                         "录像缺失不再是导航的前置条件")
        self.feature.monitor.snapshot.return_value["received_at"] -= 5.
        self.assertIn("雷达数据未就绪", " ".join(self.feature.ready_blockers()))
        self.feature.monitor.snapshot.return_value["received_at"] = time.monotonic()
        self.feature._show_ready_hint()
        self.assertEqual(self.feature.ready_label.cget("text"), "")
        self.feature.monitor.snapshot.return_value["received_at"] -= 5.
        self.feature._show_ready_hint()
        self.assertIn("开始导航暂不可用", self.feature.ready_label.cget("text"))
        self.feature.monitor.snapshot.return_value["received_at"] = time.monotonic()
        self.feature.fitted_path = ()
        self.feature._show_ready_hint()
        self.assertIn("绘制一条路线", self.feature.ready_label.cget("text"))

    def test_ready_blocker_names_the_not_ready_subsystem(self):
        self.session.state.update(connected=True, running=True, ready=False)
        self.session.state["ready_reasons"] = ["scan", "lifecycle:amcl"]
        text = " ".join(self.feature.ready_blockers())
        self.assertIn("车端定位未就绪", text)
        self.assertIn("雷达无数据", text)
        self.assertIn("节点 amcl 未激活", text)

    def test_hidden_page_maintains_permission_and_does_not_render(self):
        self.feature.on_deactivate()
        self.session.state["motion_active"] = True
        self.feature.map_panel.on_tick = Mock()
        self.feature.on_background_tick(self.state.snapshot())
        self.assertFalse(self.session.cancels)
        self.assertTrue(self.feature.motion_active)
        self.feature.map_panel.on_tick.assert_not_called()
        self.feature.cam.on_tick.assert_not_called()
        self.state.update(cam_connected=False)
        self.feature.on_background_tick(self.state.snapshot())
        self.assertFalse(self.session.cancels, "画面断开不再撤销导航租约")

    def test_vehicle_change_closes_session_clears_goal_pose_and_old_frames(self):
        self.feature._last_frame = (1., b"old", "jpeg")
        self.app.cfg["car"]["host"] = "192.0.2.1"
        self.feature.on_background_tick(self.state.snapshot())
        self.assertTrue(self.session.closed)
        self.assertIsNone(self.feature.session)
        self.assertIsNone(self.feature.goal)
        self.assertIsNone(self.feature._last_frame)
        self.assertIsNotNone(self.feature.model.snapshot()["grid"])

    def test_start_validates_speed_before_remote_start(self):
        self.session.state["running"] = False
        for value in ("nan", "inf", "0.01", "0.351", "bad"):
            self.feature.speed.set(value)
            self.feature.start()
        self.assertFalse(any(call[0][0] == "start" for call in self.session.calls))

    def test_start_disables_the_removed_generic_corridor_guard(self):
        self.session.state["running"] = False
        self.feature.speed.set("0.06")
        with patch("carapp.features.navigation.save_preferences"), \
                patch.object(self.feature, "_start_record"):
            self.feature.start()
        start = next(call for call in self.session.calls if call[0][0] == "start")
        avoid = start[1]["avoid"]
        self.assertFalse(avoid["enabled"])

    def test_fast_preset_buttons_start_and_update_the_same_session(self):
        buttons = {b['text']: b for b in self.feature.speed_picker.winfo_children()
                   if isinstance(b, tk.Button)}
        self.assertEqual(list(buttons), ['0.03', '0.06', '0.10', '0.15', '0.20', '0.25', '0.30', '0.35'])
        self.session.state["running"] = False
        self.session.remote = Mock()
        with patch("carapp.features.navigation.save_preferences"), \
                patch.object(self.feature, "_start_record"):
            buttons["0.35"].invoke()
            self.assertTrue(self.feature.start())
            self.assertEqual(self.session.calls[-1][1]["speed"], .35)
            self.session.state["running"] = True
            for speed in (.20, .25, .30, .35, .10):
                buttons[f"{speed:.2f}"].invoke()
                self.root.after_cancel(self.feature._speed_job)
                self.feature._apply_speed_change()
                self.session.remote.set_speed.assert_called_with(speed)
                self.assertEqual(self.app.cfg["navigation"]["speed"], speed)
                self.assertEqual(self.feature._task().cruise_speed, speed)
            self.assertFalse(self.session.cancels)

    def test_paused_for_an_obstacle_keeps_the_session_and_names_the_reason(self):
        self.feature._handle_event(dict(operation="status", error=None, result=dict(
            running=True, goal_state="paused", motion_active=True,
            detail="前方 0.25 米有障碍，已停车等待让行")))
        self.assertEqual(self.session.cancels, [])
        self.assertIn("障碍", self.feature._status_text)
        self.assertFalse(self.feature._status_error)

    def test_map_import_completion_uses_predecoded_model_without_ui_map_decode(self):
        model = MapModel()
        model.accept_map(self.bundle.grid_message, time.monotonic())
        with patch.object(model, "accept_map", side_effect=AssertionError("UI decoded map")):
            self.feature._install_map(self.bundle, model)
        self.assertIs(self.feature.model, model)
        self.assertIs(self.feature.map_panel.model, model)
        self.feature._reset_pose()
        self.assertIsNotNone(model.snapshot()["grid"])

    def test_scan_has_only_realtime_data_route_and_resets_on_session_change(self):
        vehicle_id = self.feature.ctx.active_vehicle_id
        handlers = self.feature.realtime_ros_handlers_for(vehicle_id)
        self.assertIn("/scan_raw", handlers)
        self.feature.monitor.update = Mock()
        handlers["/scan_raw"]({"ranges": []}, 12.)
        self.feature.monitor.update.assert_called_once_with({"ranges": []}, 12.)
        self.feature.monitor.reset = Mock()
        self.feature.reset_realtime_ros_for(vehicle_id)()
        self.feature.monitor.reset.assert_called_once_with()

    def test_disconnected_session_keeps_motion_ownership_until_async_stop_finishes(self):
        self.session.state["motion_active"] = True
        self.feature.disconnect()
        self.assertIsNone(self.feature.session)
        self.assertTrue(self.feature.motion_active)
        self.assertIn(self.session, self.feature._retired_sessions)
        self.assertIsNotNone(self.feature._record)
        self.session.state.update(motion_active=False, busy=False)
        self.feature.on_background_tick(self.state.snapshot())
        self.assertFalse(self.feature.motion_active)
        self.assertFalse(self.feature._retired_sessions)
        self.assertIsNone(self.feature._record)

    def test_canceled_or_stale_events_cannot_rearm_or_submit_navigation(self):
        for marker in ("stale", "canceled"):
            event = dict(operation="start", result=dict(running=True), error=None)
            event[marker] = True
            self.feature.engaged = False
            self.feature._handle_event(event)
            self.assertFalse(self.feature.engaged)
            self.assertFalse(self.session.calls)


    def test_road_route_preview_uses_network_nodes_without_network_or_car(self):
        self.feature.import_road_network(self._network_file())
        self.assertIsNotNone(self.feature.network)
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.feature.select_pose("start", .25, .25, 0.)
            self.feature.select_pose("goal", .75, .75, 0.)
        self.assertEqual(self.feature.route, (0, 1, 2))
        self.assertGreater(len(self.feature.map_panel.plan), 2)
        self.assertEqual(self.feature.map_panel.route, (0, 1, 2))
        self.assertIn("路网路径：0 → 1 → 2", self.feature._status_text)
        self.assertAlmostEqual(self.feature.goal[0], .75)
        self.assertAlmostEqual(self.feature.goal[1], .75)
        self.assertAlmostEqual(self.feature.goal[2], math.pi / 2)

    def test_road_click_far_from_a_node_is_rejected(self):
        self.feature.goal = None
        self.feature.import_road_network(self._network_file())
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.feature.select_pose("goal", .1, .9, 0.)
        self.assertIsNone(self.feature.goal)
        self.assertIsNone(self.feature.goal_node)
        self.assertIn("离最近节点", self.feature._status_text)

    def test_unreachable_route_reports_and_clears_preview(self):
        self.feature.import_road_network(self._network_file())
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.feature.select_pose("start", .75, .75, 0.)
            self.feature.select_pose("goal", .25, .25, 0.)
        self.assertFalse(self.feature.route)
        self.assertFalse(self.feature.map_panel.plan)
        self.assertIn("路网推演失败", self.feature._status_text)

    def test_plan_with_road_route_requests_preview_from_the_start_node(self):
        self.feature.import_road_network(self._network_file())
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.feature.select_pose("start", .25, .25, 0.)
            self.feature.select_pose("goal", .75, .75, 0.)
        self.assertTrue(self.feature.plan())
        args, kwargs = self.session.calls[-1]
        self.assertEqual(args[0], "plan")
        self.assertEqual(kwargs["start"], (.25, .25, 0.))
        self.feature.route = ()
        self.assertTrue(self.feature.plan())
        self.assertNotIn("start", self.session.calls[-1][1])

    def _network_file(self):
        import tempfile
        document = ("waypoints:\n"
                    "  - id: 0\n    pose: [0.25, 0.25, 0.0]\n    to: [1]\n"
                    "  - id: 1\n    pose: [0.75, 0.25]\n    to: [2]\n"
                    "  - id: 2\n    pose: [0.75, 0.75]\n    to: [1]\n")
        directory = tempfile.mkdtemp(prefix="road-feature-")
        path = Path(directory) / "road_network.yaml"
        path.write_text(document, encoding="utf-8")
        return path


class FleetSession:
    """一台车的最小会话：状态、相机、配置视图。"""

    def __init__(self, vehicle_id, cfg):
        self.id = vehicle_id
        self.state = CarState()
        self.state.update(ws_connected=True, cam_connected=True)
        self.camera = types.SimpleNamespace(recording=True)
        self.config = cfg
        self.bridge = types.SimpleNamespace(connected=True,
                                            publish=lambda topic, message: True)

    def stop_base(self):
        pass


class FleetRegistry:
    def __init__(self, sessions):
        self._sessions = {session.id: session for session in sessions}
        self.active_id = sessions[0].id

    @property
    def active(self):
        return self._sessions.get(self.active_id)

    def get(self, vehicle_id):
        return self._sessions.get(vehicle_id)

    def all(self):
        return list(self._sessions.values())


class NavigationPerVehicleTests(unittest.TestCase):
    """两车两套导航实例：切车只换界面，另一台的会话与目标不受影响。"""

    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        cfg = copy.deepcopy(DEFAULTS)
        self.ctx = AppContext(types.SimpleNamespace(
            cfg=cfg, root=self.root, features=[], frame_listeners=[],
            camera=object(), state=CarState(),
            bridge=types.SimpleNamespace(connected=True, publish=lambda topic, message: True),
            log=lambda message: None, _connection_generation=1,
            add_session_frame_listener=lambda vehicle_id, cb: None,
            remove_session_frame_listener=lambda vehicle_id, cb: None))
        self.sessions = {vid: FleetSession(vid, cfg) for vid in (ID_A, ID_B)}
        self.registry = FleetRegistry([self.sessions[ID_A], self.sessions[ID_B]])
        self.ctx.app.registry = self.registry
        self.feature = NavigationFeature(self.ctx)
        with patch("carapp.features.navigation.VehicleVideo", Preview), \
                patch("carapp.features.navigation.local_password", return_value=""):
            self.feature.build(self.root)
        self.ctx.app.features = [self.feature]
        self.addCleanup(self._close)

    def _close(self):
        self.feature.on_close()
        self.root.destroy()

    def switch(self, vehicle_id):
        self.registry.active_id = vehicle_id
        self.feature.on_background_tick(self.sessions[vehicle_id].state.snapshot())
        self.feature.on_tick(self.sessions[vehicle_id].state.snapshot())

    def attach(self, vehicle_id):
        session = Session()
        session.state["motion_active"] = True
        task = self.feature._task(vehicle_id)
        task.session = session
        task.engaged = True
        task.monitor.snapshot = Mock(return_value=dict(error="", received_at=time.monotonic()))
        task._record = types.SimpleNamespace(camera=task.task_camera(), event=Mock(),
                                            frame=Mock(), finish=Mock())
        return task, session

    def test_each_vehicle_gets_its_own_instance(self):
        a = self.feature._task(ID_A)
        b = self.feature._task(ID_B)
        self.assertIsNot(a, b)
        self.assertIsNot(a.model, b.model)
        self.assertIsNot(a.sandbox, b.sandbox)
        a.goal = (.5, .5, 0.)
        self.assertIsNone(b.goal, "目标不能跟着切车跑")

    def test_switching_vehicle_only_swaps_the_view(self):
        a = self.feature._task(ID_A)
        a.goal = (.5, .6, .1)
        b = self.feature._task(ID_B)
        self.switch(ID_B)
        self.assertIsNone(self.feature.goal)
        self.assertIs(self.feature.model, b.model)
        self.assertIs(self.feature.map_panel.model, b.model)
        self.switch(ID_A)
        self.assertEqual(self.feature.goal, a.goal)
        self.assertIs(self.feature.map_panel.model, a.model)

    def test_pending_speed_change_cannot_retarget_another_vehicle(self):
        a, session_a = self.attach(ID_A)
        b, session_b = self.attach(ID_B)
        session_a.remote = Mock()
        session_b.remote = Mock()
        a.cruise_speed, b.cruise_speed = .25, .10
        self.feature.speed_picker.set_value(.35)
        self.assertTrue(self.feature._speed_job)
        self.switch(ID_B)
        self.assertIsNone(self.feature._speed_job)
        self.assertEqual(self.feature.speed_picker.value(), .10)
        self.feature._apply_speed_change(a)
        self.switch(ID_A)
        self.assertEqual(self.feature.speed_picker.value(), .25)
        session_a.remote.set_speed.assert_not_called()
        session_b.remote.set_speed.assert_not_called()

    def test_background_start_and_retry_keep_the_enabling_vehicles_speed(self):
        a = self.feature._task(ID_A)
        self.feature.speed_picker.set_value(.20)
        self.feature.btn_enable.invoke()
        with patch.object(self.feature, "_auto_step_for_task"):
            self.switch(ID_B)
        self.feature.speed_picker.set_value(.35)
        a.session = Session()
        a.session.state.update(running=False)
        a.bundle = types.SimpleNamespace(as_upload=lambda: {})
        a._auto["stage"] = "wait_connect"
        with patch("carapp.features.navigation.save_preferences") as save, \
                patch.object(self.feature, "_start_record"):
            self.feature._auto_start_step()
            a._auto.update(start_at=0., retry_at={})
            self.feature._auto_start_step()
            save.assert_not_called()
        self.assertEqual([kwargs["speed"] for args, kwargs in a.session.calls
                          if args[0] == "start"], [.20, .20])
        self.assertEqual(a.cruise_speed, .20)
        self.assertEqual(self.feature.speed_picker.value(), .35)

    def test_lower_speed_during_upload_is_delivered_when_service_becomes_ready(self):
        a = self.feature._task(ID_A)
        self.feature.speed_picker.set_value(.35)
        self.feature.btn_enable.invoke()
        a.session = Session()
        a.session.remote = Mock()
        a.session.state.update(running=False)
        a.bundle = types.SimpleNamespace(as_upload=lambda: {})
        a._auto["stage"] = "wait_connect"
        with patch("carapp.features.navigation.save_preferences"), \
                patch.object(self.feature, "_start_record"):
            self.feature._auto_start_step()
            self.assertEqual(a.cruise_speed, .35)
            self.feature.speed_picker.set_value(.20)
            self.root.after_cancel(self.feature._speed_job)
            self.feature._apply_speed_change(a)
            a.session.remote.set_speed.assert_not_called()
            self.switch(ID_B)
            self.feature.speed_picker.set_value(.25)
            a.session.state.update(running=True)
            self.feature._auto_start_step()
        a.session.remote.set_speed.assert_called_once_with(.20)
        self.assertEqual(a.cruise_speed, .20)
        self.assertEqual(self.feature.speed_picker.value(), .25)

    def test_stopping_one_vehicle_leaves_the_other_navigating(self):
        a, session_a = self.attach(ID_A)
        b, session_b = self.attach(ID_B)
        self.switch(ID_B)
        b.stop()
        self.assertTrue(session_b.cancels)
        self.assertEqual(session_a.cancels, [], "只停 2 号车，1 号车继续导航")
        self.feature.stop_all()
        self.assertTrue(session_a.cancels, "停止全部要停到每一台")
        self.assertTrue(session_b.cancels)

    def test_background_tick_keeps_the_other_vehicle_connected(self):
        a, session_a = self.attach(ID_A)
        self.switch(ID_B)
        self.feature.on_background_tick(self.sessions[ID_B].state.snapshot())
        self.assertFalse(session_a.closed, "切车不能断开 1 号车的导航会话")
        self.assertIs(self.feature._task(ID_A).session, session_a)

    def test_enabling_the_second_vehicle_keeps_the_first_chain_running(self):
        """复现：1 号车点启用后切到 2 号车再启用，1 号车停在「定位未启动」。"""
        a = self.feature._task(ID_A)
        b = self.feature._task(ID_B)
        self.switch(ID_A)
        with patch.object(self.feature, "_auto_step_for_task"):
            self.feature._restart_auto_start("测试")
        first = a._auto
        self.assertEqual(first["stage"], "load")
        self.switch(ID_B)
        with patch.object(self.feature, "_auto_step_for_task"):
            self.feature._restart_auto_start("测试")
        self.assertEqual(b._auto["stage"], "load")
        self.assertIsNot(a._auto, b._auto, "两台车的自动链路必须是各自独立的")
        self.assertIs(a._auto, first, "1 号车已排队的链路不能被 2 号车覆盖")
        self.assertIn(a._auto["stage"], ("load", "wait_load"))
        with patch.object(self.feature, "_auto_step_for_task") as step:
            self.feature._auto_start_step()
        advanced = [call.args[0] for call in step.call_args_list]
        self.assertIn(a._auto, advanced, "后台 tick 要同时推进两台车的链路")
        self.assertIn(b._auto, advanced)


class NavigationBackgroundLeaseTests(unittest.TestCase):
    """两台车并行导航：后台车暂时没画面也不能被撤销运动租约。"""

    class FakeSession:
        def __init__(self):
            self.cancels = 0
            self.closed = False

        def snapshot(self):
            return dict(connected=True, running=True, ready=True, busy=False,
                        motion_active=True, goal_state='navigating')

        def drain(self):
            return []

        def request_cancel(self, stop=False):
            self.cancels += 1
            return True

        def close_async(self):
            self.closed = True

    def build(self, not_streaming):
        from app_support import make_app, make_session
        cfg = copy.deepcopy(DEFAULTS)
        app = make_app(cfg=cfg, sessions=[
            make_session(ID_A, '192.168.167.118', stream=False),
            make_session(ID_B, '192.168.167.136', stream=False)])
        for session in app.registry.all():
            session.state.update(ws_connected=True, cam_connected=True)
            session.camera = types.SimpleNamespace(recording=True)
            session.bridge.on_status(True, 'ws')
        if not_streaming:
            app.registry.get(ID_B).state.update(cam_connected=False,
                                               cam_error='未显示，暂不拉流')
        app.registry.set_active(ID_A)
        feature = NavigationFeature(app.ctx)
        app.features = [feature]
        sessions = {}
        for vehicle_id in (ID_A, ID_B):
            task = feature._task(vehicle_id)
            fake = self.FakeSession()
            task.session = fake
            task.engaged = True
            task._was_connected = True
            task.monitor.snapshot = Mock(return_value=dict(error='', received_at=time.monotonic()))
            task._record = types.SimpleNamespace(camera=task.task_camera(),
                                                 event=Mock(), frame=Mock(), finish=Mock())
            sessions[vehicle_id] = fake
        return app, feature, sessions

    def test_not_streaming_is_not_a_lease_failure(self):
        app, feature, sessions = self.build(not_streaming=True)
        st = app.state.snapshot()
        for _ in range(20):
            feature.on_background_tick(st)
        self.assertEqual(sessions[ID_A].cancels, 0)
        self.assertEqual(sessions[ID_B].cancels, 0,
                         '后台车只是没显示画面，不该撤销它的车端运动租约')
        self.assertFalse(sessions[ID_B].closed)

    def test_real_camera_failure_keeps_navigation(self):
        app, feature, sessions = self.build(not_streaming=False)
        app.registry.get(ID_B).state.update(cam_connected=False,
                                           cam_error='摄像头连接中断')
        st = app.state.snapshot()
        for _ in range(3):
            feature.on_background_tick(st)
        self.assertEqual(sessions[ID_B].cancels, 0,
                         '画面故障只影响录像与显示，不再撤销车端运动租约')
        self.assertFalse(sessions[ID_B].closed)


class NavigationStartupTests(unittest.TestCase):
    """「修改配置」弹框、启动配置落盘与首次打开页面的自动链路。"""

    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.state = CarState()
        self.state.update(ws_connected=True, cam_connected=True)
        self.app = types.SimpleNamespace(
            cfg=copy.deepcopy(DEFAULTS), state=self.state, root=self.root,
            features=[], frame_listeners=[], log=lambda *_: None,
            camera=types.SimpleNamespace(recording=True, record_path="offline"),
            bridge=types.SimpleNamespace(publish=lambda topic, msg: True))
        self.feature = NavigationFeature(AppContext(self.app))
        with patch("carapp.features.navigation.VehicleVideo", Preview), \
                patch("carapp.features.navigation.local_password", return_value=""):
            self.feature.build(self.root)
        self.app.features = [self.feature]
        self.addCleanup(self._close)

    def _close(self):
        self.feature.on_close()
        self.root.destroy()

    @staticmethod
    def _buttons(widget):
        out = []
        for child in widget.winfo_children():
            if isinstance(child, tk.Button):
                out.append(child.cget("text"))
            out.extend(NavigationStartupTests._buttons(child))
        return out

    def test_default_config_is_fixed_and_present_on_disk(self):
        import os
        from carapp.config import APP_DIR
        startup = DEFAULTS["navigation"]["startup"]
        self.assertEqual(startup["project_path"], "savedMap/sandbox_track_20261102/sandbox.json")
        self.assertTrue(os.path.exists(os.path.join(APP_DIR, startup["project_path"])))
        self.assertEqual(self.feature.project_path.get(), startup["project_path"])
        self.assertEqual(self.feature.username.get(), "pi")
        self.assertEqual(self.feature.map_path.get(), "")

    def test_low_frequency_buttons_are_hidden_in_the_dialog(self):
        dialog = self.feature.config_dialog
        self.assertEqual(dialog.state(), "withdrawn")
        self.assertEqual(str(self.feature.btn_import.winfo_toplevel()), str(dialog))
        titles = self._buttons(self.feature.main_panel)
        self.assertIn("修改配置", titles)
        self.assertIn("启用导航", titles)
        for hidden in ("导入地图（YAML）", "导入沙盘工程", "配准 / 新建工程",
                       "连接 / 检查", "启动导航定位", "导入路网（YAML）",
                       "结束导航服务"):
            self.assertNotIn(hidden, titles)
        # 路网工具按用户要求回到主界面，紧挨路线存档。
        self.assertIn("路网标注器…", titles)
        self.assertIn("人工路网编辑", titles)
        dialog_titles = self._buttons(dialog)
        self.assertIn("浏览…", dialog_titles)
        self.assertIn("保存配置", dialog_titles)
        for removed in ("载入", "立即执行自动流程", "关闭"):
            self.assertNotIn(removed, dialog_titles)
        # 弹框内已无「关闭」按钮；窗口右上角 × 仍走 withdraw 隐藏协议，
        # 避免把常驻弹框销毁掉。测试根窗口本身 withdraw，故用调用断言验证。
        with patch.object(dialog, "deiconify") as show, \
                patch.object(dialog, "lift") as lift:
            self.feature._open_config_dialog()
            show.assert_called_once()
            lift.assert_called_once()
        with patch.object(dialog, "withdraw") as hide:
            self.feature._close_config_dialog()
            hide.assert_called_once()
        self.feature.project_path.set("changed.json")
        self.feature._open_config_dialog()
        self.assertEqual(self.feature.project_path.get(), "changed.json",
                         '弹框隐藏而非销毁，配置输入不该丢')

    def test_save_applies_config_immediately_without_extra_step(self):
        import os
        import tempfile
        self.feature._auto["stage"] = "done"
        self.feature.project_path.set("savedMap/sandbox_nav_ready_20261101/sandbox.json")
        with patch("carapp.config.CONFIG_PATH",
                   os.path.join(tempfile.mkdtemp(), "settings.json")):
            self.feature._save_startup_config(silent=True)
        self.assertEqual(self.feature._auto["stage"], "load",
                         '保存配置后应立刻重新执行自动链路，无需再点「载入」')
        self.assertEqual(self.feature.ctx.cfg["navigation"]["startup"]["project_path"],
                         "savedMap/sandbox_nav_ready_20261101/sandbox.json")

    def test_save_uses_portable_paths_only_for_bundled_maps(self):
        from carapp.config import APP_DIR
        project = Path(APP_DIR) / "savedMap" / "sandbox_track_20261102" / "sandbox.json"
        external_map = Path(APP_DIR).parent / "other" / "map.yaml"
        self.feature.project_path.set(str(project))
        self.feature.map_path.set(str(external_map))
        with patch("carapp.features.navigation.save_preferences"), \
                patch.object(self.feature, "_restart_auto_start"):
            saved = self.feature._save_startup_config(silent=True)
        self.assertEqual(saved["project_path"], "savedMap/sandbox_track_20261102/sandbox.json")
        self.assertEqual(Path(self.feature._resolve_path(saved["project_path"])), project)
        self.assertEqual(saved["map_path"], str(external_map))

    def test_saving_keeps_both_paths_and_reports_the_load_order(self):
        """两项都能配、都能生效：先地图后工程，不再清空或拒绝。"""
        import os
        import tempfile
        startup = self.feature.ctx.cfg["navigation"]["startup"]
        startup.update(project_path="old/sandbox.json", map_path="old/map.yaml")
        self.feature.project_path.set("new/sandbox.json")
        self.feature.map_path.set("new/map.yaml")
        with patch("carapp.config.CONFIG_PATH",
                   os.path.join(tempfile.mkdtemp(), "settings.json")), \
                patch.object(self.feature, "_restart_auto_start"):
            saved = self.feature._save_startup_config(silent=True)
        self.assertEqual(saved["project_path"], "new/sandbox.json")
        self.assertEqual(saved["map_path"], "new/map.yaml")
        self.assertNotIn("source", saved, "不再需要「二选一」的生效标记")
        self.assertIn("地图 YAML → 沙盘工程", self.feature.config_notice.cget("text"))

    def test_auto_load_runs_map_first_then_project(self):
        """原始流程：地图是底图与配准来源，必须先于工程载入。"""
        import os
        import tempfile
        folder = tempfile.mkdtemp()
        map_file = os.path.join(folder, "map.yaml")
        with open(map_file, "w", encoding="utf-8") as stream:
            stream.write("image: map.pgm\n")
        project = os.path.join(folder, "sandbox.json")
        with open(project, "w", encoding="utf-8") as stream:
            stream.write("{}")
        self.feature.ctx.cfg["navigation"]["startup"].update(project_path=project,
                                                             map_path=map_file)
        self.feature.session = Session()
        auto = self.feature._auto = dict(stage="load",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        calls = []

        def fake_map(path):
            calls.append(("map", path))
            self.feature.bundle = types.SimpleNamespace(source_path=path)

        def fake_project(path):
            calls.append(("project", path))
            self.feature.sandbox.project = types.SimpleNamespace(path=path)

        with patch.object(self.feature, "import_map", side_effect=fake_map), \
                patch.object(self.feature.sandbox, "import_project",
                             side_effect=fake_project), \
                patch.object(self.feature, "connect") as connect:
            self.feature._auto_step_for_task(auto)
            self.assertEqual([name for name, _ in calls], ["map"], "地图必须先载入")
            self.assertEqual(auto["stage"], "wait_load")
            self.feature._auto_step_for_task(auto)
            self.assertEqual([name for name, _ in calls], ["map", "project"])
            self.feature._auto_step_for_task(auto)
        connect.assert_called_once()
        self.assertEqual(auto["stage"], "wait_connect")
        self.assertEqual(auto["loaded"], ["map", "project"])
        self.assertEqual(auto["skipped"], [])

    def test_project_failure_keeps_the_map_and_still_connects(self):
        import os
        import tempfile
        folder = tempfile.mkdtemp()
        map_file = os.path.join(folder, "map.yaml")
        with open(map_file, "w", encoding="utf-8") as stream:
            stream.write("image: map.pgm\n")
        project = os.path.join(folder, "sandbox.json")
        with open(project, "w", encoding="utf-8") as stream:
            stream.write("{}")
        self.feature.ctx.cfg["navigation"]["startup"].update(project_path=project,
                                                             map_path=map_file)
        self.feature.session = Session()
        auto = self.feature._auto = dict(stage="load",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())

        def fake_map(path):
            self.feature.bundle = types.SimpleNamespace(source_path=path)

        with patch.object(self.feature, "import_map", side_effect=fake_map), \
                patch.object(self.feature.sandbox, "import_project",
                             side_effect=lambda path: None), \
                patch.object(self.feature, "connect") as connect:
            self.feature._auto_step_for_task(auto)
            self.feature._auto_step_for_task(auto)
            self.feature._auto_step_for_task(auto)
        connect.assert_called_once()
        self.assertEqual(auto["loaded"], ["map"])
        self.assertEqual(auto["skipped"], ["project"])
        self.assertIn("沙盘工程 未载入成功", self.feature._status_text)
        self.assertIn("不能沿路网发车", self.feature._status_text)

    def test_auto_load_fails_when_no_configured_path_exists(self):
        self.feature.ctx.cfg["navigation"]["startup"].update(
            project_path="no/such/sandbox.json", map_path="no/such/map.yaml")
        auto = self.feature._auto = dict(stage="load",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "connect") as connect:
            self.feature._auto_step_for_task(auto)
        self.assertEqual(auto["stage"], "failed")
        self.assertIn("不存在", self.feature._status_text)
        connect.assert_not_called()

    def test_dialog_explains_the_load_order(self):
        """两项都填时，弹框要说清先地图、后工程。"""
        self.feature.project_path.set("savedMap/sandbox_track_20261102/sandbox.json")
        self.feature.map_path.set("D:/maps/new/map.yaml")
        with patch.object(self.feature.config_dialog, "deiconify"), \
                patch.object(self.feature.config_dialog, "lift"):
            self.feature._open_config_dialog()
        text = self.feature.config_notice.cget("text")
        self.assertIn("先载入地图", text)
        self.assertIn("再载入沙盘工程", text)

    def test_auto_load_uses_the_map_when_no_project_is_configured(self):
        import os
        import tempfile
        folder = tempfile.mkdtemp()
        target = os.path.join(folder, "map.yaml")
        with open(target, "w", encoding="utf-8") as stream:
            stream.write("image: map.pgm\n")
        self.feature.ctx.cfg["navigation"]["startup"].update(project_path="", map_path=target)
        auto = self.feature._auto = dict(stage="load",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "import_map") as import_map:
            self.feature._auto_step_for_task(auto)
        import_map.assert_called_once_with(target)
        self.assertEqual(auto["stage"], "wait_load")

    def test_auto_load_starts_with_the_map_when_both_are_configured(self):
        """两项都有值时先起地图，工程排在队列第二位。"""
        import os
        import tempfile
        folder = tempfile.mkdtemp()
        target = os.path.join(folder, "map.yaml")
        with open(target, "w", encoding="utf-8") as stream:
            stream.write("image: map.pgm\n")
        self.feature.ctx.cfg["navigation"]["startup"].update(
            project_path="savedMap/sandbox_track_20261102/sandbox.json",
            map_path=target)
        auto = self.feature._auto = dict(stage="load",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature.sandbox, "import_project") as load_project, \
                patch.object(self.feature, "import_map") as import_map:
            self.feature._auto_step_for_task(auto)
        import_map.assert_called_once_with(target)
        load_project.assert_not_called()
        self.assertEqual([name for name, _ in auto["pending"]], ["project"])
        self.assertEqual(auto["stage"], "wait_load")

    def test_config_button_disabled_only_while_vehicle_is_moving(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True, motion_active=True)
        self.feature.on_tick(self.state.snapshot())
        self.assertEqual(str(self.feature.btn_config.cget("state")), "disabled")
        self.feature.session.state.update(running=True, motion_active=False, busy=False)
        self.feature.on_tick(self.state.snapshot())
        self.assertEqual(str(self.feature.btn_config.cget("state")), "normal",
                         '车没动时配置按钮必须恢复可用')

    def test_config_button_available_after_manual_enable(self):
        """复现：点「启用导航」后服务长期 running，配置按钮不能一直黑。"""
        self.feature.session = Session()
        self.feature.session.state.update(running=True, ready=True,
                                          motion_active=False, busy=False)
        self.feature.engaged = True
        self.feature.btn_enable.invoke()
        self.feature.on_tick(self.state.snapshot())
        self.assertEqual(str(self.feature.btn_config.cget("state")), "normal")

    def test_background_status_poll_does_not_flicker_config_button(self):
        """复现：绘制完路线后 status 每 0.5s 轮询，busy 脉冲不得让按钮闪。"""
        self.feature.session = Session()
        self.feature.session.state.update(running=True, ready=True, motion_active=False,
                                          busy=True, operation="status")
        self.feature.on_tick(self.state.snapshot())
        self.assertEqual(str(self.feature.btn_config.cget("state")), "normal",
                         '后台 status 轮询不算忙，配置按钮不能跟着闪')
        # 前台操作（非 status）仍然应该短暂禁用
        self.feature.session.state.update(busy=True, operation="initial_pose")
        self.feature.on_tick(self.state.snapshot())
        self.assertEqual(str(self.feature.btn_config.cget("state")), "disabled")

    def test_unchanged_button_state_is_not_rewritten_every_tick(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True, motion_active=False, busy=False)
        self.feature.on_tick(self.state.snapshot())
        button = self.feature.btn_config
        with patch.object(button, "config", wraps=button.config) as config:
            self.feature.on_tick(self.state.snapshot())
            config.assert_not_called()

    def test_enable_navigation_button_reruns_startup_chain(self):
        self.feature._auto["stage"] = "done"
        self.feature.btn_enable.invoke()
        self.assertEqual(self.feature._auto["stage"], "load",
                         '「启用导航」行为应与原「立即执行自动流程」一致')

    def test_on_close_destroys_config_dialog_and_is_idempotent(self):
        dialog = self.feature.config_dialog
        self.assertTrue(dialog.winfo_exists())
        self.feature.on_close()
        self.assertFalse(dialog.winfo_exists())
        self.assertIsNone(self.feature.__dict__.get("config_dialog"))
        self.feature.on_close()  # cleanup 会再调一次，重复关闭必须安全

    def test_road_tools_sit_next_to_the_route_archive_buttons(self):
        """人工路网 / 标注器回到主界面，紧挨「保存路线 / 加载路线…」（与最初版本一致）。"""
        main_titles = NavigationStartupTests._buttons(self.feature.main_panel)
        for label in ("保存路线", "加载路线…", "选择已规划路线…", "应用路线",
                      "人工路网编辑", "路网标注器…"):
            self.assertIn(label, main_titles)
        dialog_titles = NavigationStartupTests._buttons(self.feature.config_dialog)
        for moved in ("人工路网编辑", "路网标注器…", "保存路网", "返回绘制"):
            self.assertNotIn(moved, dialog_titles)
        self.assertIn("导入路网（YAML）", dialog_titles, "导入入口仍留在工程工具里")

    def test_network_mode_shows_the_edit_bar_above_the_map(self):
        self.feature.sandbox.project = types.SimpleNamespace(path=Path("fake.json"))
        self.feature.toggle_network_edit()
        self.assertEqual(self.feature.mode.get(), "network")
        self.assertEqual(self.feature.edit_bar.winfo_manager(), "pack")
        self.assertEqual(self.feature.btn_net_edit.cget("text"), "返回绘制")
        self.feature.toggle_network_edit()
        self.assertEqual(self.feature.mode.get(), "draw")
        self.assertEqual(self.feature.edit_bar.winfo_manager(), "")
        self.assertEqual(self.feature.btn_net_edit.cget("text"), "人工路网编辑")

    def test_network_edit_needs_a_sandbox_project(self):
        self.assertIsNone(self.feature.sandbox.project)
        self.assertFalse(self.feature.toggle_network_edit())
        self.assertEqual(self.feature.mode.get(), "draw")
        self.assertIn("先导入沙盘工程", self.feature._status_text)

    def test_editor_stats_do_not_displace_network_commands(self):
        self.root.attributes("-alpha", 0.)
        self.root.geometry("1000x720")
        self.root.deiconify()
        self.feature.sandbox.project = types.SimpleNamespace(path=Path("fake.json"))
        self.feature.toggle_network_edit()
        self.feature.edit_label.config(text="路网节点统计和当前选中节点 " * 8)
        self.root.update()
        bar = self.feature.edit_bar
        header = self.feature.edit_label.master
        self.assertIn("删除选中节点", self._buttons(header))
        self.assertIn("保存路网", self._buttons(header))
        self.assertCountEqual(self._buttons(bar), [
            "保存路网", "取消选中", "撤销上一条边", "删除选中节点", "清除两点连线",
            "红绿灯检查点（设/取消）", "取货点（设/取消）", "放货点（设/取消）"])
        self.assertTrue(self.feature.edit_curve_menu.winfo_ismapped())
        for row in bar.winfo_children():
            for button in row.winfo_children():
                if isinstance(button, tk.Button):
                    self.assertTrue(button.winfo_ismapped(), button.cget("text"))
                    self.assertGreaterEqual(button.winfo_width(), button.winfo_reqwidth())
                    self.assertLessEqual(button.winfo_x() + button.winfo_width(), row.winfo_width())

    def test_temporary_modes_switch_left_button_and_return_to_draw(self):
        with patch.object(self.feature, "_close_config_dialog") as hide:
            self.feature._enter_temporary_mode("initial", "请标定")
            hide.assert_called_once()
        self.assertEqual(self.feature.mode.get(), "initial")
        self.assertEqual(self.feature.map_panel.mode, "initial")
        self.feature._exit_temporary_mode()
        self.assertEqual(self.feature.mode.get(), "draw")
        self.assertEqual(self.feature.map_panel.mode, "draw")

    def test_ensure_service_stopped_defers_action_until_running_clears(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True)
        calls = []
        self.feature._ensure_service_stopped(lambda: calls.append("done"))
        self.assertFalse(calls)
        self.assertIsNotNone(self.feature.__dict__.get("_pending_after_stop"))
        self.feature._pump_pending_after_stop()
        self.assertFalse(calls, '车端仍在运行，不能提前换工程')
        self.feature.session.state.update(running=False, busy=False)
        self.feature._pump_pending_after_stop()
        self.assertEqual(calls, ["done"])

    def test_restart_waits_for_service_to_stop_before_loading(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True)
        self.feature._restart_auto_start("配置变更")
        self.assertEqual(self.feature._auto["stage"], "stopping")
        self.feature._auto_start_step()
        self.assertEqual(self.feature._auto["stage"], "stopping")
        self.feature.session.state.update(running=False, busy=False)
        self.feature._auto_start_step()
        self.assertEqual(self.feature._auto["stage"], "load")

    def test_speed_change_triggers_service_restart(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True)
        with patch("carapp.features.navigation.save_preferences"), \
                patch.object(self.feature, "_restart_auto_start") as restart:
            self.feature._apply_speed_change()
            restart.assert_called_once()
            self.assertIn("速度", restart.call_args.args[0])

    def test_speed_change_during_cruise_updates_live_speed_without_restart(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True, motion_active=True)
        adapter = Mock()
        self.feature.session.remote = adapter
        self.feature.__dict__["_speed_ready"] = False
        self.feature.speed.set("0.12")
        self.feature.__dict__["_speed_ready"] = True
        with patch("carapp.features.navigation.save_preferences"), \
                patch.object(self.feature, "_restart_auto_start") as restart:
            self.feature._apply_speed_change()
        adapter.set_speed.assert_called_once_with(.12)
        restart.assert_not_called()
        self.assertIn("无需重启导航", self.feature._status_text)

    def test_speed_change_without_running_service_does_not_start_it(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=False)
        with patch.object(self.feature, "_restart_auto_start") as restart:
            self.feature._apply_speed_change()
            restart.assert_not_called()

    def test_error_stays_pinned_and_is_logged_until_cleared(self):
        import os
        import tempfile
        target = os.path.join(tempfile.mkdtemp(), "nav_errors.log")
        with patch.dict(os.environ, {"CARAPP_LOG_FILE": target}):
            self.feature._notice("follow_path 失败：路径起点与当前定位不一致", True)
            self.feature._notice("导航已取消；再次移动需点击开始导航。")
        self.assertIn("路径起点与当前定位不一致", self.feature.error_label.cget("text"))
        self.assertIn("路径起点与当前定位不一致", self.feature._last_error)
        with open(target, encoding="utf-8") as fh:
            self.assertIn("路径起点与当前定位不一致", fh.read())
        self.feature._clear_error()
        self.assertEqual(self.feature.error_label.cget("text"), "")

    def test_save_writes_only_navigation_section_and_never_the_password(self):
        import json
        import os
        import tempfile
        target = os.path.join(tempfile.mkdtemp(), "settings.json")
        with open(target, "w", encoding="utf-8") as fh:
            json.dump({"car": {"host": "keep-me"}, "cruise": {"speed": .35}}, fh)
        self.feature.project_path.set("custom/sandbox.json")
        self.feature.username.set("ubuntu")
        self.feature.auto_start_enabled.set(False)
        with patch("carapp.config.CONFIG_PATH", target):
            self.feature._save_startup_config(silent=True)
        with open(target, encoding="utf-8") as fh:
            written = json.load(fh)
        self.assertEqual(written["car"]["host"], "keep-me")
        self.assertEqual(written["cruise"]["speed"], .35)
        startup = written["navigation"]["startup"]
        self.assertEqual(startup["project_path"], "custom/sandbox.json")
        self.assertEqual(startup["username"], "ubuntu")
        self.assertFalse(startup["enabled"])
        self.assertNotIn("password", json.dumps(written))

    def test_entering_page_does_not_auto_start(self):
        self.assertEqual(self.feature._auto["stage"], "idle")
        self.feature.on_activate()
        self.assertEqual(self.feature._auto["stage"], "idle")
        self.feature.on_tick(self.state.snapshot())
        self.assertEqual(self.feature._auto["stage"], "idle",
                         '进入/显示本页都不得自动连接并启动定位')

    def test_enable_button_starts_the_chain_manually(self):
        self.assertEqual(self.feature._auto["stage"], "idle")
        self.feature.btn_enable.invoke()
        self.assertNotEqual(self.feature._auto["stage"], "idle")

    def test_enable_button_only_starts_when_service_is_off(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=False, busy=False)
        self.feature.drawn_line = ((0., 0.), (.3, 0.))
        with patch.object(self.feature, "_stop_vehicle") as stop, \
                patch.object(self.feature, "finish") as finish:
            self.feature.btn_enable.invoke()
            stop.assert_not_called()
            finish.assert_not_called()
        self.assertEqual(self.feature._auto["stage"], "load")
        self.assertEqual(self.feature.drawn_line, (), '服务没启用也要清空旧状态')

    def test_enable_button_restarts_full_chain_when_service_is_on(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True, ready=True,
                                          motion_active=False, busy=False)
        self.feature.engaged = True
        self.feature.drawn_line = ((0., 0.), (.3, 0.))
        self.feature.map_panel.set_drawn_line(self.feature.drawn_line)
        with patch.object(self.feature, "_stop_vehicle") as stop, \
                patch.object(self.feature, "finish") as finish:
            self.feature.btn_enable.invoke()
            stop.assert_called_once()
            finish.assert_called_once()
        self.assertEqual(self.feature._auto["stage"], "stopping")
        self.assertEqual(self.feature.drawn_line, ())
        self.assertEqual(self.feature.fitted_path, ())
        self.assertEqual(self.feature.map_panel.drawn, ())

    def test_enable_button_restarts_even_while_vehicle_is_moving(self):
        self.feature.session = Session()
        self.feature.session.state.update(running=True, motion_active=True, busy=False)
        with patch.object(self.feature, "_stop_vehicle") as stop:
            self.feature.btn_enable.invoke()
            stop.assert_called_once()
        self.assertEqual(self.feature._auto["stage"], "stopping")

    def test_fresh_start_clears_every_leftover_state(self):
        """点「启用导航」= 首次打开页面：上次会话的任何状态都不保留。"""
        self.feature.session = Session()
        self.feature.session.state.update(running=False, busy=False)
        self.feature.drawn_line = ((0., 0.), (.3, 0.))
        self.feature.engaged = True
        self.feature._last_goal_state = "succeeded"
        self.feature._last_frame = object()
        self.feature._reported_paths.add("old-path")
        self.feature._navigate_after_plan = (.1, .1, 0.)
        self.feature._motion_target = "old-vehicle"
        self.feature._was_connected = True
        self.feature.editor = object()
        self.feature.mode.set("network")
        self.feature._pending_after_stop = lambda: None
        self.feature._loads.put((1, None, None))
        self.feature.sandbox._blocked.add((1, 2))
        self.feature.sandbox.route = object()
        self.feature._notice("旧错误", True)
        self.feature._reset_for_fresh_start()
        self.assertEqual(self.feature.drawn_line, ())
        self.assertEqual(self.feature.fitted_path, ())
        self.assertIsNone(self.feature.start_pose, '不保留上次的定位种子')
        self.assertIsNone(self.feature.goal)
        self.assertFalse(self.feature.engaged)
        self.assertFalse(self.feature._stop_requested)
        self.assertIsNone(self.feature._navigate_after_plan)
        self.assertEqual(self.feature._motion_target, "")
        self.assertFalse(self.feature._was_connected)
        self.assertEqual(self.feature._last_goal_state, "")
        self.assertIsNone(self.feature._last_frame)
        self.assertFalse(self.feature._reported_paths)
        self.assertIsNone(self.feature.editor)
        self.assertEqual(self.feature.mode.get(), "draw")
        self.assertIsNone(self.feature.__dict__.get("_pending_after_stop"))
        self.assertTrue(self.feature._loads.empty())
        self.assertFalse(self.feature.sandbox._blocked)
        self.assertIsNone(self.feature.sandbox.route)
        self.assertEqual(self.feature._last_error, "")
        self.assertEqual(self.feature.map_panel.initial, None)

    def test_fresh_start_closes_the_previous_record(self):
        """「启用导航」要收尾上一次录像，否则新一次导航会写进旧目录。"""
        record = Mock()
        self.feature._record = record
        self.feature._reset_for_fresh_start()
        record.finish.assert_called_once()
        self.assertIsNone(self.feature._record)

    def test_auto_chain_loads_project_then_connects_then_starts(self):
        self.feature.bundle = types.SimpleNamespace()
        self.feature.session = Session()
        self.feature.session.state.update(running=False, ready=False)

        def install_project(path):
            # 模拟异步载入完成：wait_load 以「对象是否更换」判断这一项成功。
            self.feature.sandbox.project = types.SimpleNamespace(path=path)

        def start_service(*args, **kwargs):
            self.feature.session.state.update(running=True, ready=False)

        with patch.object(self.feature.sandbox, "import_project",
                          side_effect=install_project) as load, \
                patch.object(self.feature, "connect") as connect, \
                patch.object(self.feature, "start", side_effect=start_service) as start:
            self.feature._auto = dict(stage="load",
                                      vehicle_id=self.feature.ctx.active_vehicle_id,
                                      since=time.monotonic())
            self.feature._auto_start_step()
            load.assert_called_once()
            self.assertIn("sandbox_track_20261102", load.call_args.args[0])
            self.assertEqual(self.feature._auto["stage"], "wait_load")
            self.feature._auto_start_step()
            connect.assert_called_once()
            self.assertEqual(self.feature._auto["stage"], "wait_connect")
            self.feature._auto_start_step()
            start.assert_called_once()
            self.assertEqual(self.feature._auto["stage"], "wait_connect",
                             "车端还没回报 running，不能提前声称启动完成")
            self.feature._auto_start_step()
            self.assertEqual(self.feature._auto["stage"], "done")

    def test_wait_connect_retries_a_failed_connection_with_backoff(self):
        """连接失败不再干等到整体超时：按 5 s 退避自动重连。"""
        self.feature.session = Session()
        self.feature.session.state.update(connected=False, busy=False, running=False)
        auto = self.feature._auto = dict(stage="wait_connect",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "connect") as connect:
            self.feature._auto_step_for_task(auto)
            connect.assert_called_once()
            self.assertEqual(auto["tries"]["connect"], 1)
            self.feature._auto_step_for_task(auto)
            self.assertEqual(connect.call_count, 1, "退避期内不能连续重连")
            auto["retry_at"]["connect"] = 0.
            self.feature._auto_step_for_task(auto)
            self.assertEqual(connect.call_count, 2)

    def test_wait_connect_retries_start_until_the_service_runs(self):
        """start 被拒（如「地图与定位服务尚未激活」）要重试，且不能提前算完成。"""
        self.feature.session = Session()
        self.feature.session.state.update(connected=True, running=False, ready=False,
                                          busy=False)
        auto = self.feature._auto = dict(stage="wait_connect",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "start") as start:
            self.feature._auto_step_for_task(auto)
            start.assert_called_once()
            self.assertEqual(auto["stage"], "wait_connect")
            self.feature.session.state.update(running=True, ready=False)
            self.feature._auto_step_for_task(auto)
        self.assertEqual(auto["stage"], "done")

    def test_ready_hint_shows_progress_instead_of_failures_while_retrying(self):
        self.feature.fitted_path = ((0., 0., 0.), (.1, 0., 0.))
        self.feature._auto = dict(stage="wait_connect",
                                  vehicle_id=self.feature.ctx.active_vehicle_id,
                                  since=time.monotonic(), tries=dict(connect=2))
        self.feature._show_ready_hint()
        text = self.feature.ready_label.cget("text")
        self.assertIn("正在启用导航", text)
        self.assertIn("已自动重试 2 次", text)
        self.assertNotIn("暂不可用", text)

    def test_wait_connect_does_not_queue_start_while_the_session_is_busy(self):
        """会话忙时提交 start 只会被拒：那条「正在处理操作」的红字就是这么来的。"""
        self.feature.session = Session()
        self.feature.session.state.update(connected=True, running=False, busy=True)
        auto = self.feature._auto = dict(stage="wait_connect",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "start") as start:
            self.feature._auto_step_for_task(auto)
        start.assert_not_called()

    def test_wait_connect_submits_start_once_and_waits_for_the_result(self):
        self.feature.session = Session()
        self.feature.session.state.update(connected=True, running=False, busy=False)
        auto = self.feature._auto = dict(stage="wait_connect",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "start", return_value=True) as start:
            self.feature._auto_step_for_task(auto)
            start.assert_called_once()
            self.assertIn("start_at", auto)
            self.feature._auto_step_for_task(auto)
        self.assertEqual(start.call_count, 1, "已提交后不能再重复提交")

    def test_start_retries_stop_after_the_limit(self):
        """车端硬错误（例如 TF 没配好）不能无限重试，要把原话摆出来。"""
        self.feature.session = Session()
        self.feature.session.state.update(connected=True, running=False, busy=False)
        auto = self.feature._auto = dict(
            stage="wait_connect", vehicle_id=self.feature.ctx.active_vehicle_id,
            since=time.monotonic(),
            tries={"start": NavigationFeature.START_RETRY_LIMIT},
            start_error="无法读取雷达到车体的 TF，暂不启动导航")
        with patch.object(self.feature, "start") as start:
            self.feature._auto_step_for_task(auto)
        start.assert_not_called()
        self.assertEqual(auto["stage"], "failed")
        self.assertIn("无法读取雷达到车体的 TF", self.feature._status_text)

    def test_failed_duplicate_start_keeps_the_in_flight_record(self):
        """重试/连点 start 不能关掉在飞那次的录像，否则永远「录像未开始」。"""
        record = Mock()
        self.feature._record = record
        self.feature.bundle = types.SimpleNamespace(as_upload=lambda: {})
        self.feature.session = Session()
        self.feature.session.state.update(connected=True, running=False, busy=False)
        self.feature.session.submit = lambda *args, **kwargs: False
        with patch("carapp.features.navigation.save_preferences"):
            self.assertFalse(self.feature.start())
        self.assertIs(self.feature._record, record)
        record.finish.assert_not_called()

    def test_running_without_a_record_is_repaired(self):
        """服务在跑但录像没建起来时补一条，否则开始导航永远被挡住。"""
        self.feature.session = Session()
        self.feature.session.state.update(connected=True, running=True, busy=False)
        self.feature._record = None
        auto = self.feature._auto = dict(stage="wait_connect",
                                         vehicle_id=self.feature.ctx.active_vehicle_id,
                                         since=time.monotonic())
        with patch.object(self.feature, "_start_record") as start_record:
            self.feature._auto_step_for_task(auto)
        start_record.assert_called_once()
        self.assertEqual(auto["stage"], "done")

    def test_initial_pose_is_retried_after_a_transient_rejection(self):
        """车端「地图与定位服务尚未激活」是暂时的：退避重试而不是只报一次。"""
        self.feature.start_pose = (1., 2., .5)
        self.feature._initial_from_route = False
        with patch.object(self.feature, "_try_auto_initial_pose",
                          return_value=False) as attempt:
            self.feature._retry_auto_initial_pose()
            attempt.assert_called_once()
            self.feature._retry_auto_initial_pose()
            self.assertEqual(attempt.call_count, 1, "退避期内不能连续补交")
            self.feature._auto["pose_retry_at"] = 0.
            self.feature._retry_auto_initial_pose()
            self.assertEqual(attempt.call_count, 2)
        self.assertEqual(self.feature._auto["pose_tries"], 2)

    def test_initial_pose_retry_stops_at_the_limit(self):
        self.feature.start_pose = (1., 2., .5)
        self.feature._auto["pose_tries"] = NavigationFeature.POSE_RETRY_LIMIT
        with patch.object(self.feature, "_try_auto_initial_pose") as attempt:
            self.assertFalse(self.feature._retry_auto_initial_pose())
        attempt.assert_not_called()

    def test_queued_initial_pose_is_retried_instead_of_latched(self):
        """车端回 queued 只代表排队（30 s 会过期），不能当成已标定。"""
        self.feature._initial_from_route = True
        self.feature.start_pose = (1., 2., .5)
        self.feature.engaged = True
        self.feature._handle_event(dict(operation="initial_pose",
                                        result=dict(queued=True, running=True),
                                        error=None))
        self.assertFalse(self.feature._initial_from_route)
        self.assertEqual(self.feature._auto["pose_queued"], 1)
        self.assertIn("继续自动补交", self.feature._status_text)

    def test_applied_initial_pose_keeps_the_latch(self):
        self.feature._initial_from_route = True
        self.feature.start_pose = (1., 2., .5)
        self.feature._handle_event(dict(operation="initial_pose",
                                        result=dict(running=True), error=None))
        self.assertTrue(self.feature._initial_from_route)

    def test_queued_retry_stops_after_the_cap(self):
        self.feature.start_pose = (1., 2., .5)
        self.feature._initial_from_route = False
        self.feature._auto["pose_queued"] = NavigationFeature.POSE_QUEUE_LIMIT
        with patch.object(self.feature, "_try_auto_initial_pose") as attempt:
            self.assertFalse(self.feature._retry_auto_initial_pose())
        attempt.assert_not_called()

    def test_missing_project_fails_without_connecting(self):
        self.feature.ctx.cfg["navigation"]["startup"]["project_path"] = "no/such/sandbox.json"
        with patch.object(self.feature, "connect") as connect:
            self.feature._auto = dict(stage="load",
                                      vehicle_id=self.feature.ctx.active_vehicle_id,
                                      since=time.monotonic())
            self.feature._auto_start_step()
        self.assertEqual(self.feature._auto["stage"], "failed")
        connect.assert_not_called()

    def test_resolve_path_is_relative_to_app_dir(self):
        import os
        from carapp.config import APP_DIR
        self.assertEqual(self.feature._resolve_path(""), "")
        resolved = self.feature._resolve_path("savedMap/sandbox_track_20261102/sandbox.json")
        self.assertEqual(resolved, os.path.join(APP_DIR, "savedMap",
                                                "sandbox_track_20261102", "sandbox.json"))
        self.assertTrue(os.path.exists(resolved))
        absolute = os.path.abspath("x.json")
        self.assertEqual(self.feature._resolve_path(absolute), absolute)


class NavigationDrawnRouteTests(unittest.TestCase):
    """抬笔即拟合/规划、旧控件移除、再画替换旧线、发车使用规划结果。"""

    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.state = CarState()
        self.state.update(ws_connected=True, cam_connected=True)
        self.app = types.SimpleNamespace(
            cfg=copy.deepcopy(DEFAULTS), state=self.state, root=self.root,
            features=[], frame_listeners=[], log=lambda *_: None,
            camera=types.SimpleNamespace(recording=True, record_path="offline"),
            bridge=types.SimpleNamespace(publish=lambda topic, msg: True))
        self.feature = NavigationFeature(AppContext(self.app))
        with patch("carapp.features.navigation.VehicleVideo", Preview), \
                patch("carapp.features.navigation.local_password", return_value=""):
            self.feature.build(self.root)
        self.app.features = [self.feature]
        grid = dict(header=dict(frame_id="map"), data=[0] * 16,
            info=dict(width=4, height=4, resolution=.5,
                origin=dict(position=dict(x=0., y=0.),
                            orientation=dict(x=0., y=0., z=0., w=1.))))
        self.feature.bundle = types.SimpleNamespace(
            source_path=Path("offline.yaml"), grid_message=grid, width=4, height=4,
            grid=dict(width=4, height=4, resolution=.5, origin=(0., 0., 0.), data=grid['data']),
            resolution=.5, origin=(0., 0., 0.),
            as_upload=lambda: dict(yaml_text="image: map.pgm", image_bytes=b"P5"))
        self.session = Session()
        self.feature.session = self.session
        self.addCleanup(self._close)

    def _close(self):
        self.feature.on_close()
        self.root.destroy()

    @staticmethod
    def stroke():
        return ((.2, .2), (.5, .2), (.9, .2), (1.3, .2))

    def draw(self, points=None):
        with patch("carapp.features.navigation.valid_target", return_value=True):
            return self.feature.on_draw(self.stroke() if points is None else points)

    def test_drawing_is_blocked_while_the_enable_flow_is_running(self):
        """启用导航跑完之前不能绘制：画线会立刻提交初始位姿。"""
        self.feature._auto = dict(stage="wait_connect",
                                  vehicle_id=self.feature.ctx.active_vehicle_id,
                                  since=time.monotonic())
        self.assertFalse(self.draw())
        self.assertEqual(self.feature.drawn_line, ())
        self.assertEqual(self.feature.map_panel.drawn, ())
        self.assertIn("正在启用导航", self.feature._status_text)
        self.feature._auto["stage"] = "done"
        self.assertTrue(self.draw(), "链路走完后要恢复绘制")

    def saved_dir(self):
        """存档写进临时目录，别污染仓库里的 捕获/。"""
        tmp = tempfile.mkdtemp(prefix="routes-")
        self.addCleanup(shutil.rmtree, tmp, True)
        self.app.cfg["camera"]["save_dir"] = tmp
        return self.feature._routes_dir()

    def test_saved_route_round_trips_through_the_same_pipeline(self):
        self.saved_dir()
        self.assertTrue(self.draw())
        first = self.feature.drawn_line
        with patch("carapp.features.navigation.simpledialog.askstring", return_value="测试线"):
            self.assertTrue(self.feature.save_route())
        routes = self.feature.saved_routes()
        self.assertEqual([item["name"] for item in routes], ["测试线"])
        self.feature._clear_route()
        self.assertEqual(self.feature.drawn_line, ())
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.load_route(routes[0]["path"]))
        self.assertEqual(len(self.feature.drawn_line), len(first))
        self.assertAlmostEqual(self.feature.drawn_line[0][0], first[0][0], places=3)
        self.assertGreater(len(self.feature.fitted_path), 5)
        self.assertIsNotNone(self.feature.start_pose)
        self.assertIn("已加载", self.feature._status_text)

    def test_saved_route_uses_the_bundled_map_across_installations(self):
        folder = Path(self.saved_dir())
        relative = "savedMap/sandbox_track_20261102/map.yaml"
        self.feature.bundle.source_path = Path(self.feature._resolve_path(relative))
        self.assertTrue(self.draw())
        self.assertTrue(self.feature.save_route("portable"))
        route = folder / "portable.json"
        self.assertEqual(json.loads(route.read_text(encoding="utf8"))["map"], relative)
        self.feature._clear_route()
        with patch("carapp.features.navigation.APP_DIR", str(folder / "other-app")):
            self.feature.bundle.source_path = Path(self.feature._resolve_path(relative))
            self.assertEqual([r["name"] for r in self.feature.saved_routes()], ["portable"])
            with patch("carapp.features.navigation.valid_target", return_value=True):
                self.assertTrue(self.feature.load_route(route))
            self.feature.bundle.source_path = Path(self.feature._resolve_path("savedMap/other/map.yaml"))
            self.assertEqual(self.feature.saved_routes(), [])
            self.assertFalse(self.feature.load_route(route))
            self.assertIn("另一张地图", self.feature._status_text)

    def test_old_snap_flag_is_ignored_and_never_resnapped(self):
        """路网吸附已移除：旧存档的 snap 标记不再触发任何重规划。"""
        folder = self.saved_dir()
        path = os.path.join(folder, "直线.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(dict(version=1, name="直线", map=self.feature._route_map_key(),
                           snap=False, stroke=[[.2, .2], [.5, .2], [.9, .2]]), handle)
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.load_route(path))
        self.assertEqual(self.feature.snapped_path, ())
        self.assertEqual(self.feature.route_kind, "stroke")
        self.assertGreater(len(self.feature.fitted_path), 2)

    def test_archive_without_a_kind_never_snaps_to_the_network(self):
        folder = self.saved_dir()
        path = os.path.join(folder, "默认.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(dict(version=1, name="默认", map=self.feature._route_map_key(),
                           stroke=[[.2, .2], [.5, .2], [.9, .2]]), handle)
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.load_route(path))
        self.assertEqual(self.feature.snapped_path, ())
        self.assertEqual(self.feature.route_kind, "stroke")

    def test_dotted_archive_is_rebuilt_as_labelled_straight_segments(self):
        """打点存档存的是标号点，加载后仍是逐段直连，不能变成曲线拟合。"""
        folder = self.saved_dir()
        path = os.path.join(folder, "打点.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(dict(version=1, name="打点", map=self.feature._route_map_key(),
                           kind="dots", snap=False,
                           stroke=[[.2, .2], [.8, .2], [.8, .6]]), handle)
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.load_route(path))
        self.assertEqual(self.feature.route_kind, "dots")
        self.assertEqual(self.feature.drawn_line, ((.2, .2), (.8, .2), (.8, .6)))
        self.assertEqual(self.feature.map_panel.drawn, ())
        # 直连：第一段所有点的 yaw 都是 0，第二段都是 90 度。
        headings = tuple(round(point[2], 3) for point in self.feature.fitted_path)
        self.assertIn(0., headings)
        self.assertIn(round(math.pi / 2, 3), headings)

    def test_save_without_a_route_is_refused(self):
        self.saved_dir()
        self.assertFalse(self.feature.save_route("空"))
        self.assertIn("先画一条", self.feature._status_text)

    def test_route_from_another_map_is_refused(self):
        folder = self.saved_dir()
        path = os.path.join(folder, "other.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(dict(version=1, name="别的图", map="/tmp/other-map.yaml",
                           stroke=[[0., 0.], [.5, 0.]]), handle)
        self.assertFalse(self.feature.load_route(path))
        self.assertIn("另一张地图", self.feature._status_text)
        self.assertEqual(self.feature.drawn_line, ())

    def test_saved_routes_only_list_the_current_map(self):
        folder = self.saved_dir()
        current = self.feature._route_map_key()
        for name, map_path in (("本图", current), ("别图", "/tmp/other-map.yaml")):
            with open(os.path.join(folder, name + ".json"), "w", encoding="utf-8") as handle:
                json.dump(dict(version=1, name=name, map=map_path,
                               stroke=[[0., 0.], [.5, 0.]]), handle)
        names = [item["name"] for item in self.feature.saved_routes()]
        self.assertEqual(names, ["本图"])

    def test_selected_planned_route_is_applied_without_starting_navigation(self):
        folder = self.saved_dir()
        path = os.path.join(folder, "已规划路线.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(dict(
                version=1,
                name="已规划路线",
                map=self.feature._route_map_key(),
                kind="stroke",
                stroke=[[.2, .2], [.5, .2], [.9, .2]],
            ), handle)

        with patch("carapp.features.navigation.filedialog.askopenfilename",
                   return_value=path):
            self.assertTrue(self.feature.select_planned_route())
        self.assertEqual(self.feature.route_file_var.get(), "已规划路线.json")
        self.assertEqual(self.feature.fitted_path, (),
                         "仅选择文件时不能提前改动当前路线")

        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.apply_selected_route())
        self.assertGreater(len(self.feature.fitted_path), 2)
        self.assertIsNotNone(self.feature.start_pose)
        self.assertIn("点击「▶ 开始导航」", self.feature._status_text)
        self.assertFalse(
            any(call[0] == "follow_path" for call in self.session.calls),
            "应用路线只准备待发车状态，不能在用户点击开始导航前下发路径",
        )

    def test_apply_without_selected_route_is_refused(self):
        self.saved_dir()
        self.assertFalse(self.feature.apply_selected_route())
        self.assertIn("请先", self.feature._status_text)

    def test_release_fits_and_plans_immediately_without_confirmation(self):
        self.assertTrue(self.draw())
        self.assertEqual(len(self.feature.drawn_line), 4)
        self.assertGreater(len(self.feature.fitted_path), 5)
        self.assertEqual(tuple(self.feature.map_panel.drawn), self.feature.drawn_line)
        self.assertTrue(self.feature.map_panel.fitted)
        self.assertFalse(self.session.calls, '抬笔只做规划，不应下发发车指令')

    def test_old_controls_are_gone_from_main_panel(self):
        titles = NavigationStartupTests._buttons(self.feature.main_panel)
        for removed in ("仅规划路径", "标记起点（路网）", "标记目标", "重绘路径"):
            self.assertNotIn(removed, titles)
        self.assertIn("▶ 开始导航", titles)
        self.assertEqual(self.feature.mode.get(), "draw")

    def test_short_stroke_is_ignored_and_keeps_previous_result(self):
        self.draw()
        before = self.feature.drawn_line
        self.assertFalse(self.draw(((.2, .2), (.25, .2))))
        self.assertEqual(self.feature.drawn_line, before, '误触短线条不应毁掉已画好的路线')
        self.assertTrue(self.feature.map_panel.drawn)

    def test_invalid_stroke_over_obstacle_is_rejected(self):
        self.draw()
        before = self.feature.drawn_line
        with patch("carapp.features.navigation.valid_target", return_value=False):
            self.assertFalse(self.feature.on_draw(self.stroke()))
        self.assertEqual(self.feature.drawn_line, before)
        self.assertTrue(self.feature.map_panel.drawn)

    def test_second_draw_replaces_previous_route(self):
        self.draw()
        first = self.feature.drawn_line
        second = ((.2, 1.2), (.6, 1.2), (1.0, 1.2), (1.4, 1.2))
        self.assertTrue(self.draw(second))
        self.assertEqual(self.feature.drawn_line, second)
        self.assertNotEqual(self.feature.drawn_line, first, '再画一条应替换旧路线')
        self.assertEqual(len(self.feature.goal), 3)
        self.assertAlmostEqual(self.feature.goal[0], 1.4)
        self.assertEqual(tuple(self.feature.map_panel.drawn), second)

    def test_successful_draw_clears_the_pinned_error(self):
        self.feature._notice("上次发车失败", True)
        self.assertTrue(self.draw())
        self.assertEqual(self.feature._last_error, "")
        self.assertEqual(self.feature.error_label.cget("text"), "")

    def test_launch_uses_planned_points_and_requires_project(self):
        self.draw()
        with patch.object(self.feature, "ready_blockers", return_value=[]):
            self.assertFalse(self.feature.launch_route(), '没有工程时不能下发路径')
            self.feature.sandbox.project = types.SimpleNamespace(metadata={"id": "p1"})
            self.assertTrue(self.feature.launch_route())
        args, kwargs = self.session.calls[-1]
        self.assertEqual(args[0], "follow_path")
        self.assertEqual(args[1], self.feature.fitted_path)
        self.assertEqual(kwargs["project_id"], "p1")

    def test_no_route_blocks_launch(self):
        self.assertFalse(self.feature.launch_route())
        self.assertFalse(self.session.calls)

    def test_stroke_ends_become_start_and_goal_with_auto_heading(self):
        self.draw()
        first, second = self.feature.drawn_line[0], self.feature.drawn_line[1]
        last, before = self.feature.drawn_line[-1], self.feature.drawn_line[-2]
        self.assertAlmostEqual(self.feature.start_pose[0], first[0])
        self.assertAlmostEqual(self.feature.start_pose[1], first[1])
        self.assertAlmostEqual(self.feature.start_pose[2],
                               math.atan2(second[1] - first[1], second[0] - first[0]))
        self.assertAlmostEqual(self.feature.goal[0], last[0])
        self.assertAlmostEqual(self.feature.goal[1], last[1])
        self.assertAlmostEqual(self.feature.goal[2],
                               math.atan2(last[1] - before[1], last[0] - before[0]))

    def test_ready_hint_no_longer_asks_for_a_manual_goal(self):
        self.draw()
        self.feature._show_ready_hint()
        text = self.feature.ready_label.cget("text")
        self.assertNotIn("标记一个目标", text)
        self.assertNotIn("先在路网上标记", text)

    def test_start_button_enabled_after_drawing_when_ready(self):
        self.draw()
        with patch.object(self.feature, "ready_blockers", return_value=[]), \
                patch.object(self.feature, "_busy", return_value=False):
            self.feature.on_tick(self.state.snapshot())
        self.assertEqual(str(self.feature.btn_navigate.cget("state")), "normal")

    def test_single_status_timeout_keeps_navigation_alive(self):
        """弱网下一次状态轮询超时不该停车，也不该把整页置为未启用。"""
        self.feature.engaged = True
        stopped = []
        with patch.object(self.feature, "_stop_vehicle",
                          side_effect=lambda: stopped.append(True)):
            self.feature._handle_event(dict(operation="status", result={},
                                            error="建图远端操作超时；不会自动重启"))
        self.assertFalse(stopped, "单次超时不能停车")
        self.assertTrue(self.feature.engaged)
        self.assertEqual(self.feature._status_failures, 1)
        self.assertEqual(self.feature.error_label.cget("text"), "",
                         "单次超时不该占用固定错误条")

    def test_status_timeouts_stop_navigation_only_after_the_retry_limit(self):
        self.feature.engaged = True
        stopped = []
        with patch.object(self.feature, "_stop_vehicle",
                          side_effect=lambda: stopped.append(True)):
            for _ in range(self.feature.STATUS_RETRY_LIMIT):
                self.feature._handle_event(dict(operation="status", result={},
                                                error="建图远端操作超时；不会自动重启"))
        self.assertEqual(len(stopped), 1, "只有连续失败到上限才按断线处理")
        self.assertFalse(self.feature.engaged)
        self.assertIn("status 失败", self.feature.error_label.cget("text"))
        self.assertEqual(self.feature._status_failures, 0)

    def test_successful_interaction_clears_the_status_timeout_streak(self):
        self.feature._status_failures = 2
        self.feature._handle_event(dict(operation="status",
                                        result=dict(connected=True, running=True),
                                        error=None))
        self.assertEqual(self.feature._status_failures, 0)

    def test_drawing_auto_submits_initial_pose_from_stroke_start(self):
        self.feature.session.state.update(running=True, ready=False)
        self.feature.engaged = True
        with patch.object(self.feature, "motion_in_use_here", return_value=False):
            self.draw()
        calls = [args for args, _kwargs in self.session.calls if args[0] == "initial_pose"]
        self.assertEqual(len(calls), 1)
        self.assertAlmostEqual(calls[0][1], self.feature.start_pose[0])
        self.assertAlmostEqual(calls[0][2], self.feature.start_pose[1])
        self.assertAlmostEqual(calls[0][3], self.feature.start_pose[2])
        self.assertTrue(self.feature._initial_from_route)

    def test_auto_initial_pose_clears_the_old_trajectory(self):
        """重新标定后旧轨迹不能和新起点连成一条横穿地图的直线。"""
        now = time.monotonic()
        self.feature.model.accept_map(self.feature.bundle.grid_message, now)
        self.assertTrue(self.feature.model.accept_map_pose((1.5, 1.5, 0.), now))
        self.assertTrue(self.feature.model.snapshot(now)["trajectory"])
        self.feature.session.state.update(running=True, ready=False)
        self.feature.engaged = True
        with patch.object(self.feature, "motion_in_use_here", return_value=False):
            self.draw()
        self.assertEqual(self.feature.model.snapshot(now)["trajectory"], (),
                         '旧轨迹属于标定前的坐标系，必须清掉')

    def test_start_event_auto_submits_initial_pose_for_earlier_stroke(self):
        self.feature.session.state.update(running=False, ready=False)
        with patch.object(self.feature, "motion_in_use_here", return_value=False):
            self.draw()
        self.assertFalse(any(args[0] == "initial_pose" for args, _ in self.session.calls))
        self.feature.session.state.update(running=True)
        with patch.object(self.feature, "_accept_navigation_pose"), \
                patch.object(self.feature, "motion_in_use_here", return_value=False):
            self.feature._handle_event(dict(operation="start",
                                            result=dict(running=True), error=None))
        self.assertTrue(any(args[0] == "initial_pose" for args, _ in self.session.calls))

    def test_launch_logs_diagnostic_parameters(self):
        logs = []
        self.app.log = logs.append
        self.draw()
        with patch.object(self.feature, "ready_blockers", return_value=[]):
            self.feature.sandbox.project = types.SimpleNamespace(metadata={"id": "p1"})
            self.feature.launch_route()
        self.assertTrue(any("发车诊断" in line and "points=" in line and "project='p1'" in line
                            for line in logs))

    def test_launch_connects_route_to_current_pose(self):
        """车端 _check_road 要求首点与当前定位 ≤6 cm：偏移时自动加接入段。"""
        self.draw()
        pose = (self.feature.start_pose[0] + .30,
                self.feature.start_pose[1] + .10,
                self.feature.start_pose[2] + .4)
        with patch.object(self.feature.model, "snapshot",
                          return_value=dict(pose=pose, pose_stale=False)):
            points, note = self.feature._launch_points(self.feature.fitted_path)
        self.assertIn("接入", note)
        for actual, expected in zip(points[0], pose):
            self.assertAlmostEqual(actual, expected, places=6)
        self.assertTrue(all(math.dist(a[:2], b[:2]) <= .15
                            for a, b in zip(points, points[1:])))
        self.assertTupleEqual(points[-1], self.feature.fitted_path[-1])

    def test_launch_keeps_route_when_pose_already_matches(self):
        self.draw()
        with patch.object(self.feature.model, "snapshot",
                          return_value=dict(pose=self.feature.start_pose,
                                           pose_stale=False)):
            points, note = self.feature._launch_points(self.feature.fitted_path)
        self.assertIn("已对齐", note)
        self.assertEqual(points, self.feature.fitted_path)

    def test_status_path_still_drawn_while_route_exists(self):
        self.draw()
        self.feature._planned_goal = self.feature.goal
        path = ((.2, .2, 0.), (.6, .2, 0.), (1.3, .2, 0.))
        self.feature._handle_event(dict(operation="status",
                                        result=dict(running=True, path=path), error=None))
        self.assertEqual(tuple(self.feature.map_panel.plan),
                         tuple((p[0], p[1]) for p in path))

    def test_status_path_ignored_until_this_route_is_launched(self):
        """重画后车端还报 motion_active 时，上一次的 path 不得贴到新线旁边。"""
        self.draw()
        path = ((.2, .2, 0.), (.6, .2, 0.), (1.3, .2, 0.))
        with patch.object(self.feature, "_busy", return_value=True):
            self.feature._handle_event(dict(operation="status",
                                            result=dict(running=True, motion_active=True, path=path),
                                            error=None))
        self.assertEqual(self.feature.map_panel.plan, (),
                         '没发过车就不该把车端残留 path 画回地图')

    def test_follow_path_event_records_the_goal_for_path_refill(self):
        self.draw()
        self.feature._handle_event(dict(operation="follow_path", result={}, error=None))
        self.assertEqual(self.feature._planned_goal, self.feature.goal)
        path = ((.2, .2, 0.), (.6, .2, 0.), (1.3, .2, 0.))
        self.feature._handle_event(dict(operation="status",
                                        result=dict(running=True, path=path), error=None))
        self.assertTrue(self.feature.map_panel.plan)

    def test_clear_route_after_navigation_removes_overlays_and_blocks_refill(self):
        """画线→导航→停止→清路线，旧线与车端 path 不得残留或回填。"""
        self.draw()
        self.feature._planned_goal = self.feature.goal
        path = ((.2, .2, 0.), (.6, .2, 0.), (1.3, .2, 0.))
        self.feature._handle_event(dict(operation="status",
                                        result=dict(running=True, path=path), error=None))
        self.assertTrue(self.feature.map_panel.plan)
        self.feature._clear_route()
        for field in ("drawn", "fitted", "snapped", "plan", "route"):
            self.assertEqual(getattr(self.feature.map_panel, field), ())
        self.assertIsNone(self.feature.map_panel.initial)
        self.assertIsNone(self.feature.map_panel.goal)
        for tag in ("nav_drawn", "nav_fitted", "nav_snapped", "nav_path",
                    "nav_goal", "nav_start", "nav_initial", "nav_draw",
                    "nav_route"):
            self.assertFalse(self.feature.map_panel.canvas.find_withtag(tag))
        # 清掉路线后车端仍在回报旧 path，不得再画回来。
        self.feature._handle_event(dict(operation="status",
                                        result=dict(running=True, path=path), error=None))
        self.assertEqual(self.feature.map_panel.plan, ())
        self.assertFalse(self.feature.map_panel.canvas.find_withtag("nav_path"))

    def test_second_draw_after_navigation_leaves_no_stale_path(self):
        """再画一条替换旧线后，车端仍在回报的旧 path 不得回填。"""
        self.draw()
        self.feature._planned_goal = self.feature.goal
        path = ((.2, .2, 0.), (.6, .2, 0.), (1.3, .2, 0.))
        self.feature._handle_event(dict(operation="status",
                                        result=dict(running=True, path=path), error=None))
        self.assertTrue(self.feature.map_panel.plan)
        second = ((.2, 1.2), (.6, 1.2), (1.0, 1.2), (1.4, 1.2))
        self.assertTrue(self.draw(second))
        self.assertEqual(self.feature.map_panel.plan, ())
        self.assertEqual(tuple(self.feature.map_panel.drawn), second)
        self.feature._handle_event(dict(operation="status",
                                        result=dict(running=True, path=path), error=None))
        self.assertEqual(self.feature.map_panel.plan, ())
        self.assertFalse(self.feature.map_panel.canvas.find_withtag("nav_path"))

    def test_clear_route_removes_route_highlight_from_network_layer(self):
        """青色高亮线与路网底图共用 nav_network，必须能单独即时清掉。"""
        panel = self.feature.map_panel
        panel.canvas.create_line(0, 0, 20, 20, fill="#00cfe9", width=3,
                                 tags=("nav_network", "nav_route"))
        self.assertTrue(panel.canvas.find_withtag("nav_route"))
        self.feature._clear_route()
        self.assertFalse(panel.canvas.find_withtag("nav_route"))
        self.assertEqual(panel.route, ())


if __name__ == "__main__":
    unittest.main()
