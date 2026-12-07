# -*- coding: utf-8 -*-
"""重连节奏与自愈：车端服务晚于 app 启动时，不能停在"连接中"不动。"""
import threading
import time
import unittest

from carapp.core.rosbridge import RosBridge


class _IdleBridge(RosBridge):
    """不真的连网络：只验证线程生命周期与退避计算。"""

    def _run(self):
        while not self._stop.is_set():
            self._attempts += 1
            self._last_attempt_at = time.monotonic()
            self._stop.wait(.01)


class RetryDelayTests(unittest.TestCase):
    def setUp(self):
        self.bridge = RosBridge("127.0.0.1", 1)

    def test_first_attempts_retry_fast(self):
        self.bridge._attempts = 1
        self.assertEqual(self.bridge.retry_delay(), self.bridge.FAST_RETRY_SECONDS)

    def test_many_failures_fall_back_to_normal_delay(self):
        self.bridge._attempts = self.bridge.FAST_RETRY_ATTEMPTS + 1
        self.assertEqual(self.bridge.retry_delay(), self.bridge.RETRY_SECONDS)

    def test_disconnect_after_success_is_not_hammered(self):
        self.bridge._attempts = 0
        self.assertEqual(self.bridge.retry_delay(was_connected=True),
                         self.bridge.RETRY_SECONDS)

    def test_retry_text_matches_delay(self):
        self.bridge._attempts = 1
        self.assertIn("秒", self.bridge.retry_delay_text())


class StallTests(unittest.TestCase):
    def test_stalled_when_thread_is_gone(self):
        bridge = RosBridge("127.0.0.1", 1)
        thread = threading.Thread(target=lambda: None)
        thread.start()
        thread.join()
        bridge._thread = thread
        self.assertTrue(bridge.stalled())

    def test_not_stalled_right_after_an_attempt(self):
        bridge = RosBridge("127.0.0.1", 1)
        bridge._last_attempt_at = time.monotonic()
        self.assertFalse(bridge.stalled())

    def test_stalled_when_no_attempt_for_a_while(self):
        bridge = RosBridge("127.0.0.1", 1)
        bridge._last_attempt_at = time.monotonic() - 30
        bridge._thread = threading.current_thread()
        self.assertTrue(bridge.stalled())


class RestartTests(unittest.TestCase):
    def test_restart_spawns_a_fresh_thread(self):
        bridge = _IdleBridge("127.0.0.1", 1)
        bridge.start()
        first = bridge._thread
        bridge.restart()
        self.assertIsNot(bridge._thread, first)
        self.assertTrue(bridge._thread.is_alive())
        bridge.stop()


class SessionRestartTests(unittest.TestCase):
    def test_restart_bridge_is_a_noop_when_connected(self):
        from app_support import make_session
        session = make_session("HW-A", "127.0.0.1", stream=False)
        self.addCleanup(session.stop)
        session.start()
        self.assertTrue(session.bridge.connected, "替身桥接启动即视为已连接")
        self.assertFalse(session.restart_bridge(), "已连接时不应打断正在工作的连接")

    def test_restart_bridge_needs_a_started_session(self):
        from app_support import make_session
        session = make_session("HW-B", "127.0.0.1", stream=False, started=False)
        self.assertFalse(session.restart_bridge())

    def test_restart_bridge_revives_a_dead_retry_thread(self):
        """重试线程死掉后，再点这台车能重新开始连——否则界面会永远停在连接中。"""
        from app_support import make_session
        session = make_session("HW-C", "127.0.0.1", stream=False,
                               bridge_factory=RosBridge, ws_port=1)
        self.addCleanup(session.stop)
        session.start()
        bridge = session.bridge
        bridge.stop()              # 模拟线程异常退出（已断开且线程不再重试）
        bridge._thread.join(6)     # stop() 只等 2 秒，这里等它真的退出
        self.assertFalse(bridge.connected)
        self.assertTrue(bridge.stalled(), "线程退出后必须能被看门狗识别")
        self.assertTrue(session.restart_bridge())
        self.assertTrue(bridge._thread.is_alive(), "重建后应重新开始尝试连接")


if __name__ == "__main__":
    unittest.main()
