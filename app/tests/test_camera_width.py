"""拉流分辨率：一个按钮同时作用所有车，且只重建视频流。"""
import copy
import unittest
from unittest.mock import patch

from app_support import make_app, make_session
from carapp.config import DEFAULTS
from carapp.core.camera import CameraStream


class CameraUrlTests(unittest.TestCase):
    def test_width_is_passed_to_web_video_server_by_width_only(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", None, width=640)
        self.assertTrue(stream.url.endswith("&width=640&height=-1"), stream.url)

    def test_original_resolution_adds_no_params(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", None)
        self.assertNotIn("width=", stream.url)


class CameraWidthTests(unittest.TestCase):
    def setUp(self):
        self.sessions = [make_session("HW-A", "192.168.167.118", stream=False),
                         make_session("HW-B", "192.168.167.136", stream=False)]
        self.app = make_app(cfg=copy.deepcopy(DEFAULTS), sessions=self.sessions)

    def tearDown(self):
        for session in self.sessions:
            session.stop()

    def test_one_click_updates_every_vehicle_and_the_factory(self):
        with patch("carapp.main.save_preferences"):
            self.assertTrue(self.app.set_camera_width(640))
        for session in self.sessions:
            self.assertEqual(session.camera_width, 640)
        self.assertEqual(self.app.cfg["camera"]["width"], 640)
        self.assertEqual(self.app.factory.camera_width, 640,
                         "之后新连上的车也要沿用这个分辨率")
        self.assertEqual(self.app.camera_width, 640)

    def test_same_width_is_a_no_op(self):
        self.app.cfg["camera"]["width"] = 480
        with patch("carapp.main.save_preferences"):
            self.assertFalse(self.app.set_camera_width(480))

    def test_invalid_width_is_rejected(self):
        with patch("carapp.main.save_preferences"):
            self.assertFalse(self.app.set_camera_width(99999))
        self.assertEqual(self.app.cfg["camera"]["width"], 0)

    def test_width_applies_to_sessions_created_later(self):
        with patch("carapp.main.save_preferences"):
            self.app.set_camera_width(320)
        session = make_session("HW-C", "192.168.167.140", stream=False,
                               camera_width=self.app.factory.camera_width)
        self.addCleanup(session.stop)
        self.assertEqual(session.camera_width, 320)


class SessionCameraWidthTests(unittest.TestCase):
    def test_set_camera_width_rebuilds_the_stream_with_the_new_width(self):
        session = make_session("HW-A", "192.168.167.118", stream=True)
        self.addCleanup(session.stop)
        session.start()
        before = session.camera
        self.assertIsNotNone(before)
        self.assertTrue(session.set_camera_width(640))
        self.assertIsNot(session.camera, before)
        self.assertTrue(before.stopped)
        self.assertEqual(session.camera.width, 640)
        self.assertEqual(session.camera_topic, "/image_raw", "只换分辨率，不换话题")
        self.assertFalse(session.set_camera_width(640), "同值不重建")


class CameraQualityTests(unittest.TestCase):
    """JPEG 拉流质量：默认 75，0/None 退回服务端默认，png 不带该参数。"""

    def test_default_url_carries_quality_75(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", None)
        self.assertIn("&quality=75", stream.url)
        self.assertEqual(stream.quality, 75)

    def test_zero_omits_quality(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", None, quality=0)
        self.assertNotIn("quality=", stream.url)
        self.assertEqual(stream.quality, 0)

    def test_none_omits_quality(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", None, quality=None)
        self.assertNotIn("quality=", stream.url)

    def test_png_never_carries_quality(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "png", None, quality=75)
        self.assertNotIn("quality=", stream.url)
        self.assertIn("type=png", stream.url)

    def test_quality_and_width_coexist(self):
        stream = CameraStream("127.0.0.1", 8080, "/image_raw", "jpeg", None,
                              width=480, quality=60)
        self.assertIn("&quality=60", stream.url)
        self.assertTrue(stream.url.endswith("&width=480&height=-1"), stream.url)

    def test_out_of_range_is_clamped(self):
        self.assertEqual(CameraStream("h", 1, "/t", "jpeg", None, quality=150).quality, 100)
        self.assertEqual(CameraStream("h", 1, "/t", "jpeg", None, quality=-5).quality, 0)
        self.assertEqual(CameraStream("h", 1, "/t", "jpeg", None, quality="abc").quality, 0)


class SessionCameraQualityTests(unittest.TestCase):
    def test_quality_reaches_the_stream_and_defaults_to_75(self):
        session = make_session("HW-A", "192.168.167.118", stream=True)
        self.addCleanup(session.stop)
        session.start()
        self.assertEqual(session.camera.quality, 75)
        session.stop()

        session = make_session("HW-Q", "192.168.167.118", stream=True, camera_quality=0)
        self.addCleanup(session.stop)
        session.start()
        self.assertEqual(session.camera.quality, 0)


if __name__ == "__main__":
    unittest.main()
