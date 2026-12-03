"""单帧快照抓取：地址、体积、格式与失败路径，都不真的连车。"""
import io
import unittest
from unittest.mock import Mock

from carapp.core import camera

JPEG = b"\xff\xd8" + b"x" * 200
PNG = b"\x89PNG\r\n\x1a\n" + b"x" * 200


class Reply:
    def __init__(self, payload):
        self.payload = payload

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def read(self, limit):
        return self.payload[:limit]


class SnapshotUrlTests(unittest.TestCase):
    def test_default_url_matches_the_documented_snapshot_form(self):
        self.assertEqual(camera.snapshot_url("192.168.150.2", 8080),
                         "http://192.168.150.2:8080/snapshot?topic=/image_raw")

    def test_topic_is_encoded_but_keeps_its_slashes_and_width_is_optional(self):
        url = camera.snapshot_url("127.0.0.1", 8080, "/color_track_pick/image_result", 640)
        self.assertIn("topic=/color_track_pick/image_result", url)
        self.assertTrue(url.endswith("&width=640"))


class FetchSnapshotTests(unittest.TestCase):
    def setUp(self):
        self.opener = Mock()

    def test_jpeg_and_png_are_returned_untouched(self):
        for payload in (JPEG, PNG):
            with self.subTest(kind=payload[:4]):
                self.opener.open.return_value = Reply(payload)
                self.assertEqual(camera.fetch_snapshot("127.0.0.1", 8080, opener=self.opener), payload)
                request = self.opener.open.call_args.args[0]
                self.assertIn("/snapshot?topic=/image_raw", request.full_url)
                self.assertNotIn("Authorization", request.headers)

    def test_bad_inputs_are_rejected_before_any_request(self):
        for host, topic in (("", "/image_raw"), (None, "/image_raw"),
                            ("127.0.0.1", "image_raw"), ("127.0.0.1", "/image raw")):
            with self.subTest(host=host, topic=topic), self.assertRaises(ValueError):
                camera.fetch_snapshot(host, 8080, topic, opener=self.opener)
        self.opener.open.assert_not_called()

    def test_empty_oversized_and_non_image_bodies_are_rejected(self):
        for payload, message in ((b"", "画面为空"),
                                 (b"GIF89a" + b"x" * 200, "既不是 JPEG"),
                                 (JPEG, "画面过大")):
            with self.subTest(message=message):
                self.opener.open.return_value = Reply(payload)
                with self.assertRaises(ValueError) as caught:
                    camera.fetch_snapshot("127.0.0.1", 8080, opener=self.opener,
                                          max_bytes=len(payload) - 1 if message == "画面过大" else 1 << 20)
                self.assertIn(message, str(caught.exception))

    def test_transport_errors_become_short_user_text(self):
        self.opener.open.side_effect = OSError("timeout " + "x" * 500)
        with self.assertRaises(ValueError) as caught:
            camera.fetch_snapshot("127.0.0.1", 8080, opener=self.opener)
        self.assertIn("取画面失败", str(caught.exception))
        self.assertLessEqual(len(str(caught.exception)), 100)


if __name__ == '__main__':
    unittest.main()
