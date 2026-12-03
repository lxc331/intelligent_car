"""工具调用循环与三个只读工具的执行边界（不连 ROS、不发网络请求）。"""
import json
import math
import threading
import unittest

from carapp.core.ai_client import AICancelled
from carapp.core.ai_session import AIToolbox, ToolCallingPlanner
from carapp.core.ai_tools import ToolError

PLAN = '{"actions":[],"response":"看好了"}'
EMOTION_CALL = '{"tool":"show_emotion","arguments":{"emotion":"开心","seconds":3}}'
LIDAR_CALL = '{"tool":"get_lidar_distances","arguments":{"direction":"front"}}'


class FakeClient:
    def __init__(self, replies, chat_replies=None):
        self.replies = list(replies)
        self.chat_replies = list(chat_replies or [])
        self.plan_calls, self.chat_calls = [], []

    def plan(self, text, prompt, cancel_event=None):
        self.plan_calls.append((text, prompt))
        return self.replies.pop(0)

    def chat(self, messages, max_tokens=2048, cancel_event=None):
        self.chat_calls.append(messages)
        return self.chat_replies.pop(0)


class PlanOnlyClient:
    """只有 plan() 的旧客户端/测试替身，用来验证退化路径。"""

    def __init__(self, replies):
        self.replies = list(replies)
        self.plan_calls = []

    def plan(self, text, prompt, cancel_event=None):
        self.plan_calls.append((text, prompt))
        return self.replies.pop(0)


class FakeToolbox:
    def __init__(self, results=None, error=None):
        self.results = results or {}
        self.error = error
        self.calls = []

    def run(self, name, arguments, cancel_event=None):
        self.calls.append((name, arguments))
        if self.error is not None:
            raise self.error
        return self.results.get(name, "完成")


class PlannerTests(unittest.TestCase):
    def make(self, replies, chat_replies=None, toolbox=None, **kwargs):
        client = FakeClient(replies, chat_replies)
        notes = []
        planner = ToolCallingPlanner(client, toolbox or FakeToolbox(),
                                     notify=notes.append, **kwargs)
        return client, planner, notes

    def test_plain_plan_reply_passes_through_untouched(self):
        client, planner, notes = self.make([PLAN])
        self.assertEqual(planner.plan("前进", "PROMPT"), PLAN)
        self.assertEqual(planner.trace, [])
        self.assertEqual(client.chat_calls, [])
        self.assertEqual(notes, [])

    def test_tool_runs_first_and_its_result_is_sent_back_before_the_plan(self):
        toolbox = FakeToolbox({"show_emotion": "屏幕显示「开心」，约 3 秒。"})
        client, planner, notes = self.make([EMOTION_CALL, PLAN], [PLAN], toolbox=toolbox)
        self.assertEqual(planner.plan("做个开心的表情", "PROMPT"), PLAN)
        self.assertEqual(toolbox.calls, [("show_emotion", {"emotion": "开心", "seconds": 3.})])
        history = client.chat_calls[0]
        self.assertEqual([item["role"] for item in history], ["system", "user", "assistant", "user"])
        self.assertIn("屏幕显示「开心」", history[-1]["content"])
        self.assertIn("不要再调用工具", history[-1]["content"])
        self.assertEqual(planner.trace, ["show_emotion → 屏幕显示「开心」，约 3 秒。"])
        self.assertTrue(notes and "show_emotion" in notes[0])

    def test_tool_failure_is_reported_back_instead_of_aborting_the_request(self):
        toolbox = FakeToolbox(error=ToolError("雷达没有新数据"))
        client, planner, _notes = self.make([LIDAR_CALL, PLAN], [PLAN], toolbox=toolbox)
        self.assertEqual(planner.plan("离障碍多远", "PROMPT"), PLAN)
        self.assertIn("失败：雷达没有新数据", client.chat_calls[0][-1]["content"])
        self.assertIn("失败", planner.trace[0])

    def test_unknown_tool_is_corrected_without_running_anything(self):
        toolbox = FakeToolbox()
        bad = '{"tool":"drive_forward","arguments":{}}'
        client, planner, _notes = self.make([bad, PLAN], [PLAN], toolbox=toolbox)
        self.assertEqual(planner.plan("开过去", "PROMPT"), PLAN)
        self.assertEqual(toolbox.calls, [])
        self.assertIn("没有这个工具", client.chat_calls[0][-1]["content"])

    def test_repeated_tool_requests_stop_at_the_round_limit(self):
        toolbox = FakeToolbox()
        client, planner, _notes = self.make([EMOTION_CALL] * 3, [EMOTION_CALL] * 3,
                                            toolbox=toolbox, max_rounds=2)
        with self.assertRaises(ToolError) as caught:
            planner.plan("一直做个表情", "PROMPT")
        self.assertIn("连续要求调用工具", str(caught.exception))
        self.assertEqual(len(toolbox.calls), 2)
        self.assertEqual(len(client.plan_calls), 1)

    def test_cancellation_is_checked_between_rounds(self):
        cancel = threading.Event()
        toolbox = FakeToolbox()
        client = FakeClient([EMOTION_CALL])
        def plan(text, prompt, cancel_event=None):
            cancel.set()
            return EMOTION_CALL
        client.plan = plan
        planner = ToolCallingPlanner(client, toolbox)
        with self.assertRaises(AICancelled):
            planner.plan("做个表情", "PROMPT", cancel_event=cancel)
        self.assertEqual(toolbox.calls, [])

    def test_client_without_chat_falls_back_to_a_second_plan_call(self):
        client = PlanOnlyClient([EMOTION_CALL, PLAN])
        planner = ToolCallingPlanner(client, FakeToolbox())
        self.assertEqual(planner.plan("做个表情", "PROMPT"), PLAN)
        self.assertEqual(len(client.plan_calls), 2)
        self.assertIn("工具 show_emotion 的结果", client.plan_calls[1][0])
        self.assertEqual(client.plan_calls[1][1], "PROMPT")


class FakeTime:
    def __init__(self, now=100.):
        self.now = now

    def clock(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def a_scan(received_at=100., front=2.):
    ranges = [None] * 360
    for index in range(360):
        degree = -180 + index
        if abs(degree) <= 2:
            ranges[index] = front
        elif 30 <= degree <= 150:
            ranges[index] = .5
        elif -150 <= degree <= -30:
            ranges[index] = .9
    return dict(ranges=tuple(ranges), angle_min=-math.pi,
                angle_increment=math.radians(1), received_at=received_at, error="")


class ToolboxTests(unittest.TestCase):
    def make(self, **kwargs):
        published, described = [], []
        def publish_emotion(emotion, seconds):
            published.append((emotion, seconds))
            return True
        def describe(image, question, cancel_event):
            described.append((image, question))
            return "  前方有一把椅子  "
        # 默认用假时钟：a_scan() 的 received_at 是按同一个基准造的，才不会过期。
        time_source = kwargs.pop("time_source", None) or FakeTime()
        kwargs.setdefault("clock", time_source.clock)
        kwargs.setdefault("sleep", time_source.sleep)
        toolbox = AIToolbox(publish_emotion=publish_emotion,
                            scan=kwargs.pop("scan", lambda: a_scan()),
                            snapshot=kwargs.pop("snapshot", lambda: b"\xff\xd8" + b"x" * 200),
                            describe=describe, **kwargs)
        return toolbox, published, described

    def test_emotion_is_published_and_reported(self):
        toolbox, published, _described = self.make()
        text = toolbox.run("show_emotion", {"emotion": "开心", "seconds": 3.})
        self.assertEqual(published, [("开心", 3.)])
        self.assertIn("开心", text)

    def test_failed_publish_is_a_tool_error_not_a_silent_success(self):
        toolbox = AIToolbox(publish_emotion=lambda emotion, seconds: False,
                            scan=lambda: a_scan(), snapshot=lambda: b"", describe=lambda *a: "")
        with self.assertRaises(ToolError):
            toolbox.run("show_emotion", {"emotion": "开心", "seconds": 3.})

    def test_distances_use_a_fresh_frame_and_can_target_one_side(self):
        toolbox, _published, _described = self.make()
        self.assertIn("前方 200.0 cm", toolbox.run("get_lidar_distances", {"direction": "all"}))
        self.assertEqual(toolbox.run("get_lidar_distances", {"direction": "front"}), "前方 200.0 cm")

    def test_stale_frames_are_waited_for_then_replaced(self):
        time_source = FakeTime()
        frames = [a_scan(received_at=0.), a_scan(received_at=95.), a_scan(received_at=100.)]
        toolbox, _p, _d = self.make(scan=lambda: frames.pop(0), clock=time_source.clock,
                                    sleep=time_source.sleep, scan_wait=1., scan_fresh=.9)
        self.assertIn("200.0 cm", toolbox.run("get_lidar_distances", {}))

    def test_no_fresh_frame_ends_in_a_clear_tool_error(self):
        time_source = FakeTime()
        toolbox, _p, _d = self.make(scan=lambda: a_scan(received_at=0.),
                                    clock=time_source.clock, sleep=time_source.sleep, scan_wait=.2)
        with self.assertRaises(ToolError) as caught:
            toolbox.run("get_lidar_distances", {})
        self.assertIn("雷达没有新数据", str(caught.exception))

    def test_description_is_trimmed_and_empty_frames_are_rejected(self):
        toolbox, _p, described = self.make()
        self.assertEqual(toolbox.run("describe_current_view", {"question": "前面有什么"}), "前方有一把椅子")
        self.assertEqual(described[0][1], "前面有什么")
        empty = AIToolbox(publish_emotion=lambda *a: True, scan=lambda: a_scan(),
                          snapshot=lambda: b"", describe=lambda *a: "x")
        with self.assertRaises(ToolError):
            empty.run("describe_current_view", {"question": "前面有什么"})

    def test_snapshot_transport_errors_become_tool_errors(self):
        def broken():
            raise ValueError("取画面失败：连接超时")
        toolbox, _p, _d = self.make(snapshot=broken)
        with self.assertRaises(ToolError) as caught:
            toolbox.run("describe_current_view", {"question": "前面有什么"})
        self.assertIn("取画面失败", str(caught.exception))

    def test_unknown_tool_name_is_rejected(self):
        toolbox, _p, _d = self.make()
        with self.assertRaises(ToolError):
            toolbox.run("move", {})


if __name__ == '__main__':
    unittest.main()
