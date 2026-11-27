"""L1 协议层：连接质量指标、线程命名、退出时 join（全部离线）。"""
import json
import threading
import time
import unittest

from carapp.core.rosbridge import RosBridge

PUBLISH = json.dumps({"op": "publish", "topic": "/odom", "msg": {"pose": {}}})


def wait_until(check, timeout=3.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return True
        time.sleep(.01)
    return False


class StatsTests(unittest.TestCase):
    def setUp(self):
        self.logs = []
        self.bridge = RosBridge("192.168.167.118", 9090, log=self.logs.append,
                                label="HW-10CCA58E")

    def test_initial_snapshot(self):
        stats = self.bridge.stats()
        self.assertEqual(stats["label"], "HW-10CCA58E")
        self.assertEqual(stats["host"], "192.168.167.118")
        self.assertFalse(stats["connected"])
        self.assertEqual(stats["messages"], 0)
        self.assertEqual(stats["reconnects"], 0)
        self.assertIsNone(stats["last_message_age"])
        self.assertEqual(stats["topics"], {})

    def test_label_defaults_to_host(self):
        self.assertEqual(RosBridge("10.0.0.1").stats()["label"], "10.0.0.1")

    def test_publish_messages_are_counted_per_topic(self):
        self.bridge._dispatch(PUBLISH)
        self.bridge._dispatch(PUBLISH)
        self.bridge._dispatch(json.dumps({"op": "publish", "topic": "/scan_raw", "msg": {}}))
        stats = self.bridge.stats()
        self.assertEqual(stats["messages"], 3)
        self.assertEqual(stats["topics"]["/odom"], 2)
        self.assertEqual(stats["topics"]["/scan_raw"], 1)
        self.assertIsNotNone(stats["last_message_age"])
        self.assertLess(stats["last_message_age"], 1.0)

    def test_non_publish_ops_are_not_counted(self):
        self.bridge._dispatch(json.dumps({"op": "status", "level": "error", "msg": "x"}))
        self.bridge._dispatch(json.dumps({"op": "service_response", "id": "srv-1", "values": {}}))
        self.assertEqual(self.bridge.stats()["messages"], 0)

    def test_broken_json_is_ignored(self):
        self.bridge._dispatch("{not json")
        self.assertEqual(self.bridge.stats()["messages"], 0)

    def test_callback_exception_does_not_escape(self):
        def boom(topic, msg):
            raise RuntimeError("消息处理炸了")

        bridge = RosBridge("10.0.0.2", log=self.logs.append, on_message=boom)
        bridge._dispatch(PUBLISH)          # 不应抛出，否则接收线程会断开重连
        self.assertEqual(bridge.stats()["messages"], 1)
        self.assertTrue(any("消息处理炸了" in line for line in self.logs))

    def test_reconnect_counter_tracks_connections(self):
        self.bridge._set_connected(True, "ws")
        self.assertEqual(self.bridge.stats()["reconnects"], 0)
        self.bridge._set_connected(False, "断开")
        self.bridge._set_connected(True, "ws")
        time.sleep(.02)
        stats = self.bridge.stats()
        self.assertEqual(stats["reconnects"], 1)
        self.assertTrue(stats["connected"])
        self.assertGreater(stats["connected_for"], 0.0)

    def test_snapshot_is_a_copy(self):
        self.bridge._dispatch(PUBLISH)
        stats = self.bridge.stats()
        stats["topics"]["/odom"] = 999
        self.assertEqual(self.bridge.stats()["topics"]["/odom"], 1)


class LifecycleTests(unittest.TestCase):
    def test_thread_is_named_and_joined_on_stop(self):
        bridge = RosBridge("127.0.0.1", 1, label="HW-A0857935")
        bridge.RETRY_SECONDS = .05
        bridge.start()
        self.assertEqual(bridge._thread.name, "rosbridge:HW-A0857935")
        bridge.stop()
        # stop() 的 join 是尽力而为：线程若正卡在 6 秒的 TCP 连接超时里，
        # 会等连接失败后自行退出，不能假设立刻结束。
        self.assertTrue(wait_until(lambda: not bridge._thread.is_alive(), timeout=10),
                        "stop() 之后接收线程应最终退出")
        self.assertFalse(bridge.connected)

    def test_start_is_idempotent(self):
        bridge = RosBridge("127.0.0.1", 1)
        bridge.RETRY_SECONDS = .05
        bridge.start()
        thread = bridge._thread
        bridge.start()
        self.assertIs(bridge._thread, thread)
        bridge.stop()

    def test_stop_without_start_is_safe(self):
        RosBridge("127.0.0.1", 1).stop()

    def test_inflight_publish_after_stop_returns_false(self):
        bridge = RosBridge("127.0.0.1", 1)
        bridge.start()
        bridge.stop()
        self.assertFalse(bridge.publish("/controller/cmd_vel", {"linear": {"x": .1}}))


if __name__ == "__main__":
    unittest.main()
