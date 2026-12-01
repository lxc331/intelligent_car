"""巡航中断状态机：状态迁移、优先级仲裁、恢复握手与中断归属。"""
import unittest

from carapp.core.cruise_state import (CruiseStateMachine, IDLE, INTERRUPTED, RESUMING, RUNNING,
                                      PRIORITY_MANUAL, PRIORITY_MEETING, PRIORITY_TRAFFIC_LIGHT)


class CruiseStateMachineTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.gate = CruiseStateMachine(clock=lambda: self.now)

    def test_idle_until_begin_and_back_to_idle_after_end(self):
        self.assertEqual(self.gate.phase, IDLE)
        self.assertFalse(self.gate.blocked)
        self.gate.begin()
        self.assertEqual(self.gate.phase, RUNNING)
        self.gate.end()
        self.assertEqual(self.gate.phase, IDLE)

    def test_request_blocks_on_the_same_cycle_without_waiting_for_a_step(self):
        # 红灯请求到达的那一周期就必须停，不能等状态机下一次 tick。
        self.gate.begin()
        self.assertTrue(self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT))
        self.assertTrue(self.gate.blocked)
        self.assertEqual(self.gate.phase, RUNNING)
        self.assertEqual(self.gate.step(), INTERRUPTED)

    def test_release_moves_to_resuming_and_needs_ready_before_running(self):
        self.gate.begin()
        self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT)
        self.gate.step()
        self.assertTrue(self.gate.release("traffic_light"))
        self.assertFalse(self.gate.blocked)
        self.assertEqual(self.gate.step(), RESUMING)
        self.assertIn("等待控制数据", self.gate.reason)
        self.assertEqual(self.gate.observe(False), RESUMING)   # 旧数据不放行
        self.assertEqual(self.gate.observe(True), RUNNING)

    def test_gate_entered_while_resuming_goes_back_to_interrupted(self):
        self.gate.begin()
        self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT)
        self.gate.step()
        self.gate.release("traffic_light")
        self.assertEqual(self.gate.step(), RESUMING)
        self.gate.request("meeting", "对面来车", PRIORITY_MEETING)
        self.assertEqual(self.gate.step(), INTERRUPTED)
        self.assertEqual(self.gate.observe(True), INTERRUPTED)  # 有新中断就不恢复

    def test_lowest_priority_number_wins_and_hands_over_on_release(self):
        self.gate.begin()
        self.gate.request("meeting", "对面来车，靠边等待", PRIORITY_MEETING)
        self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT)
        self.assertEqual(self.gate.owner, "traffic_light")
        self.assertEqual(self.gate.reason, "红灯停车")
        self.gate.release("traffic_light")
        self.assertEqual(self.gate.owner, "meeting")
        self.assertEqual(self.gate.reason, "对面来车，靠边等待")

    def test_manual_hold_overrides_every_feature_hold(self):
        self.gate.begin()
        self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT)
        self.gate.request("manual", "人工让行", PRIORITY_MANUAL)
        self.assertEqual(self.gate.owner, "manual")
        self.assertEqual(self.gate.notice, "手动打断巡航：人工让行（解除后自动继续）")

    def test_sync_is_idempotent_and_self_healing(self):
        self.gate.begin()
        self.assertTrue(self.gate.sync("traffic_light", True, "红灯停车", PRIORITY_TRAFFIC_LIGHT))
        self.assertFalse(self.gate.sync("traffic_light", True, "红灯停车", PRIORITY_TRAFFIC_LIGHT))
        self.assertTrue(self.gate.sync("traffic_light", True, "画面超时，停车", PRIORITY_TRAFFIC_LIGHT))
        self.assertEqual(self.gate.reason, "画面超时，停车")
        self.assertTrue(self.gate.sync("traffic_light", False))
        self.assertFalse(self.gate.sync("traffic_light", False))
        self.assertFalse(self.gate.blocked)

    def test_blank_source_is_refused_and_unknown_release_is_harmless(self):
        for bad in ("", "   ", None):
            with self.assertRaises(ValueError):
                self.gate.request(bad, "红灯停车")
        self.assertFalse(self.gate.release("traffic_light"))
        self.assertEqual(self.gate.holds, {})

    def test_holds_belong_to_their_source_not_to_the_cruise(self):
        self.gate.begin()
        self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT)
        self.gate.step()
        self.gate.end()
        # 巡航停止不替中断源撤销：红灯没变，重新启动依然要停。
        self.assertTrue(self.gate.holding("traffic_light"))
        self.gate.begin()
        self.assertTrue(self.gate.blocked)
        self.assertEqual(self.gate.step(), INTERRUPTED)

    def test_reason_is_reported_per_source_and_kept_for_the_log(self):
        self.gate.begin()
        self.gate.request("traffic_light", "红灯停车", PRIORITY_TRAFFIC_LIGHT)
        self.assertEqual(self.gate.notice, "红绿灯打断巡航：红灯停车（解除后自动继续）")
        self.now = 112.5
        self.assertAlmostEqual(self.gate.held_seconds(), 12.5)
        self.gate.release("traffic_light")
        self.assertAlmostEqual(self.gate.held_seconds(), 0.)


if __name__ == '__main__':
    unittest.main()
