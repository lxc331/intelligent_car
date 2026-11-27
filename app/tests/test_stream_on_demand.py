"""画面按需拉流：没人在看的车不建视频连接（多车省带宽）。

行为约定
--------
· 会话启动时**只有持有画面租约**才创建并启动 CameraStream；
· 租约是引用计数：两个持有者，撤掉一个不会断流；
· 最后一个租约撤销才断流，ROS 连接、数据订阅、指令通道都不受影响；
· 未拉流的车状态是 online（ROS 通即在线），不能因为"没有画面"被标成异常。
"""
import time
import unittest

from app_support import FakeBridge, FakeCamera, make_app, make_session
from carapp.core.vehicle_session import ONLINE, VehicleSession


def wait_until(check, timeout=2.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return True
        time.sleep(.01)
    return False


class StreamSessionTests(unittest.TestCase):
    def session(self, **kwargs):
        cameras = []

        def factory(*args, **kw):
            camera = FakeCamera(*args, **kw)
            cameras.append(camera)
            return camera

        session = VehicleSession("HW-A", "192.168.167.118", name="1 号车",
                                 bridge_factory=FakeBridge, camera_factory=factory,
                                 **kwargs)
        return session, cameras

    def test_start_without_lease_creates_no_camera(self):
        session, cameras = self.session()
        session.start()
        self.assertFalse(session.streaming)
        self.assertIsNone(session.camera)
        self.assertEqual(cameras, [], "没人看的时候不应该建视频连接")
        session.stop()

    def test_car_without_stream_is_online_once_ros_is_up(self):
        session, _ = self.session()
        session.start()
        session.bridge.on_status(True, "ws")
        snap = session.snapshot()
        self.assertTrue(snap["ws_connected"])
        self.assertFalse(snap["streaming"])
        self.assertFalse(snap["stream_expected"])
        self.assertEqual(snap["status"], ONLINE, "没拉画面不等于车辆异常")
        session.stop()

    def test_acquire_starts_camera_and_release_stops_it(self):
        session, cameras = self.session()
        session.start()
        self.assertTrue(session.acquire_stream("ui"))
        self.assertTrue(session.streaming)
        self.assertEqual(len(cameras), 1)
        self.assertTrue(cameras[0].started)
        self.assertFalse(session.acquire_stream("ui"), "重复申请同一个 owner 返回 False，且不重建流")

        self.assertTrue(session.release_stream("ui"))
        self.assertFalse(session.streaming)
        self.assertTrue(cameras[0].stopped)
        session.stop()

    def test_two_owners_keep_stream_alive_until_last_release(self):
        session, cameras = self.session()
        session.start()
        session.acquire_stream("page")
        session.acquire_stream("panel")
        self.assertFalse(session.release_stream("page"))
        self.assertTrue(session.streaming, "还有人在看，不能断流")
        self.assertTrue(session.release_stream("panel"))
        self.assertFalse(session.streaming)
        self.assertEqual(len(cameras), 1, "同一个租约周期内只应建一次流")
        session.stop()

    def test_lease_before_start_is_honoured(self):
        session, cameras = self.session()
        session.acquire_stream("ui")
        session.start()
        self.assertTrue(session.streaming)
        self.assertTrue(cameras[0].started)
        session.stop()

    def test_lease_survives_stop_and_restart(self):
        session, cameras = self.session()
        session.acquire_stream("ui")
        session.start()
        session.stop()
        self.assertFalse(session.streaming)
        session.start()
        self.assertTrue(session.streaming, "重新连接后显示方仍然在看，应自动恢复画面")
        self.assertEqual(len(cameras), 2)
        session.stop()

    def test_release_drops_stale_frames(self):
        session, _ = self.session()
        session.acquire_stream("ui")
        session.start()
        session.frames.put((time.time(), b"old-frame"))
        session.release_stream("ui")
        self.assertTrue(session.frames.empty(), "断流后不应留下旧帧给下次显示")

    def test_switch_topic_without_lease_only_records_it(self):
        session, cameras = self.session()
        session.start()
        self.assertTrue(session.restart_camera("/color_track_pick/image_result"))
        self.assertEqual(cameras, [], "没显示时切话题不应偷偷建流")
        self.assertEqual(session.camera_topic, "/color_track_pick/image_result")
        session.acquire_stream("ui")
        self.assertEqual(cameras[0].args[2], "/color_track_pick/image_result",
                         "真正显示时应使用记住的话题")
        session.stop()

    def test_set_frame_handler_without_stream_does_not_start_camera(self):
        session, cameras = self.session()
        session.start()
        session.set_frame_handler(lambda *a: None)
        self.assertEqual(cameras, [])
        session.stop()


class AppStreamPolicyTests(unittest.TestCase):
    def test_only_active_vehicle_streams(self):
        a = make_session("HW-A", "192.168.167.118", stream=False)
        b = make_session("HW-B", "192.168.167.136", stream=False)
        app = make_app(sessions=[a, b])
        app._sync_streams()
        self.assertTrue(a.streaming, "当前显示的车必须拉流")
        self.assertFalse(b.streaming, "没显示的车不应占带宽")

    def test_switching_active_moves_the_stream(self):
        a = make_session("HW-A", "192.168.167.118", stream=False)
        b = make_session("HW-B", "192.168.167.136", stream=False)
        app = make_app(sessions=[a, b])
        app._sync_streams()
        app.registry.set_active("HW-B")
        app._sync_streams()
        self.assertFalse(a.streaming, "切走的车应立即断流")
        self.assertTrue(b.streaming)
        self.assertTrue(a.started and a.bridge is not None, "断流不能影响 ROS 连接")

    def test_sync_is_idempotent(self):
        a = make_session("HW-A", "192.168.167.118", stream=False)
        app = make_app(sessions=[a])
        app._sync_streams()
        first = a.camera
        app._sync_streams()
        self.assertIs(a.camera, first, "重复同步不应重建视频流")

    def test_non_active_camera_error_says_not_displayed(self):
        a = make_session("HW-A", "192.168.167.118", stream=False)
        b = make_session("HW-B", "192.168.167.136", stream=False)
        app = make_app(sessions=[a, b])
        app._sync_streams()
        app._tick()
        self.assertIn("未显示", b.state.get("cam_error"))
        self.assertFalse(b.state.get("cam_connected"))


if __name__ == "__main__":
    unittest.main()
