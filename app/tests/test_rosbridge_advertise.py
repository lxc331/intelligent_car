"""只有订阅者的话题（如屏幕表情）要先声明类型再发布，重连后还要补发。"""
import json
import time
import types
import unittest
from unittest.mock import patch

from carapp.core.rosbridge import RosBridge

TOPIC = "/lcd_display/emotion"
MESSAGE_TYPE = "std_msgs/msg/String"


class AdvertiseTests(unittest.TestCase):
    def test_type_is_cached_even_when_offline_and_payload_is_explicit(self):
        bridge = RosBridge("offline")
        self.assertFalse(bridge.advertise(TOPIC, MESSAGE_TYPE))
        with patch.object(bridge, "_send", return_value=True) as send:
            self.assertTrue(bridge.advertise(TOPIC, MESSAGE_TYPE))
        self.assertEqual(send.call_args.args[0],
                         dict(op="advertise", topic=TOPIC, type=MESSAGE_TYPE))

    def test_empty_topic_or_type_is_ignored(self):
        bridge = RosBridge("car")
        with patch.object(bridge, "_send") as send:
            self.assertFalse(bridge.advertise("", MESSAGE_TYPE))
            self.assertFalse(bridge.advertise(TOPIC, ""))
        send.assert_not_called()

    def test_reconnect_replays_advertised_types_without_losing_them(self):
        bridge = RosBridge("car")
        bridge.advertise(TOPIC, MESSAGE_TYPE)
        requests = []

        class Socket:
            last_received = time.monotonic()
            sock = types.SimpleNamespace(settimeout=lambda _: None)

            def send_text(self, raw):
                requests.append(json.loads(raw))

            def recv_text(self):
                bridge._stop.set()
                return ""

            def close(self):
                pass

        with patch("carapp.core.rosbridge.WebSocket", return_value=Socket()):
            bridge._run()
        self.assertIn(dict(op="advertise", topic=TOPIC, type=MESSAGE_TYPE), requests)

    def test_clearing_a_dead_session_forgets_advertised_types(self):
        bridge = RosBridge("car")
        bridge.advertise(TOPIC, MESSAGE_TYPE)
        bridge.clear_subscriptions()
        self.assertEqual(bridge._pub_types, {})


if __name__ == "__main__":
    unittest.main()
