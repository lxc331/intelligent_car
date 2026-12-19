"""Desktop AI coordination: canceled work cannot execute after reconnect."""
import copy
import json
import math
import threading
import time
import tkinter as tk
import types
import unittest
from unittest.mock import Mock, patch

from carapp.config import DEFAULTS
from carapp.core.ai_actions import parse_plan
from carapp.features.ai_assistant import AIAssistantFeature
from carapp.features.base import AppContext
from carapp.model.state import CarState


PLAN = json.dumps(dict(actions=[dict(type="move", vx=.06, seconds=.03)], response="前进"))
IDLE_PLAN = json.dumps(dict(actions=[], response="看好了"))
EMOTION_CALL = json.dumps(dict(tool="show_emotion", arguments=dict(emotion="开心", seconds=3)))
DESCRIBE_CALL = json.dumps(dict(tool="describe_current_view", arguments=dict(question="前面有人吗")))
LIDAR_CALL = json.dumps(dict(tool="get_lidar_distances", arguments=dict(direction="front")))
TEXT_CALL = json.dumps(dict(tool="show_text", arguments=dict(text="前方安全，可以走")))
BATTERY_CALL = json.dumps(dict(tool="get_battery", arguments={}))
SERVO_CALL = json.dumps(dict(tool="get_servo_state", arguments={}))


def scan_message():
    """一帧合法 /scan_raw：360 点、1° 步进、前方 1.2 m。"""
    ranges = [1.2 if abs(-180 + index) <= 2 else 4.0 for index in range(360)]
    return dict(header=dict(frame_id="lidar_frame", stamp=dict(sec=1, nanosec=0)),
                angle_min=-math.pi, angle_increment=math.radians(1),
                range_min=.05, range_max=12., ranges=ranges)


def wait_until(predicate, seconds=1.5):
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        time.sleep(.005)
    if not predicate():
        raise AssertionError("AI feature worker did not finish")


class CameraStub(tk.Frame):
    def __init__(self, parent, ctx):
        super().__init__(parent)
        self.on_tick = Mock()

    def on_close(self):
        pass


class AIFeatureTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.features = []
        self.sent, self.global_stops = [], []
        self.patch_env = patch.dict('os.environ', {'DEEPSEEK_API_KEY': ''})
        self.patch_env.start()
        self.camera_patch = patch('carapp.features.ai_assistant.VehicleVideo', CameraStub)
        self.camera_patch.start()
        self.prefs_patch = patch('carapp.features.ai_assistant.save_preferences')
        self.save_prefs = self.prefs_patch.start()
        self.feature = self.make_feature()

    def tearDown(self):
        for feature in self.features:
            feature.on_close()
        self.prefs_patch.stop()
        self.camera_patch.stop()
        self.patch_env.stop()
        self.root.destroy()

    def make_feature(self, connected=True):
        state = CarState()
        state.update(ws_connected=connected, cam_connected=connected)
        app = types.SimpleNamespace(cfg=copy.deepcopy(DEFAULTS), root=self.root, state=state,
            features=[], _connection_generation=1, frame_listeners=[], log=lambda message: None,
            camera=object(), bridge=types.SimpleNamespace(connected=connected,
                publish=lambda topic, message: self.sent.append(message) or True))
        app.stop_all_motion = lambda: self.global_stops.append(True)
        feature = AIAssistantFeature(AppContext(app))
        app.features = [feature]
        feature.build(self.root)
        feature.api_key.set('unit-test-key')
        feature.on_activate()
        self.features.append(feature)
        return feature

    def tick(self, feature=None):
        feature = feature or self.feature
        feature.on_background_tick(feature.ctx.state.snapshot())

    def pending_plan(self, feature=None, execute=True):
        feature = feature or self.feature
        entered, release = threading.Event(), threading.Event()
        def plan(text, prompt, cancel_event=None):
            entered.set()
            release.wait(1.)
            return PLAN
        client = types.SimpleNamespace(plan=plan)
        with patch('carapp.features.ai_assistant.AIClient', return_value=client):
            feature.submit_command(execute, text="前进一秒")
        self.assertTrue(entered.wait(.5))
        return release

    def finish_pending(self, release, feature=None):
        feature = feature or self.feature
        release.set()
        wait_until(lambda: not feature._events.empty())
        self.tick(feature)

    def test_global_stop_words_bypass_api_key_and_current_busy_state(self):
        self.feature.api_key.set('')
        self.feature.busy = True
        with patch('carapp.features.ai_assistant.AIClient') as client:
            self.feature.submit_command(True, text="停车！")
            client.assert_not_called()
        self.assertEqual(len(self.global_stops), 1)

    def test_idle_ai_stop_never_sends_zero_to_another_feature(self):
        other = types.SimpleNamespace(motion_active=True)
        self.feature.ctx.app.features.append(other)
        self.feature.stop_all()
        self.assertEqual(self.sent, [])
        self.assertEqual(self.global_stops, [])

    def test_global_cancellation_discards_late_model_response(self):
        release = self.pending_plan()
        self.feature.stop_all()
        self.finish_pending(release)
        self.assertIsNone(self.feature._plan)
        self.assertFalse(self.feature.motion_active)
        self.assertEqual(self.sent, [])

    def test_deactivate_discards_pending_execute_and_clears_permission(self):
        release = self.pending_plan()
        self.feature.on_deactivate()
        self.finish_pending(release)
        self.assertFalse(self.feature._permit.is_set())
        self.assertIsNone(self.feature._plan)
        self.assertEqual(self.sent, [])

    def test_changed_api_configuration_discards_pending_execution(self):
        release = self.pending_plan()
        self.feature.api_key.set('replacement-key')
        self.finish_pending(release)
        self.assertIsNone(self.feature._plan)
        self.assertFalse(self.feature.motion_active)
        self.assertEqual(self.sent, [])

    def test_car_or_ros_session_change_discards_old_api_results(self):
        for condition in ('car', 'bridge', 'generation'):
            with self.subTest(condition=condition):
                feature = self.make_feature()
                release = self.pending_plan(feature)
                if condition == 'car':
                    feature.ctx.cfg['car']['host'] = '192.0.2.11'
                elif condition == 'bridge':
                    feature.ctx.app.bridge = types.SimpleNamespace(connected=True, publish=Mock(return_value=True))
                else:
                    feature.ctx.app._connection_generation += 1
                self.tick(feature)
                self.finish_pending(release, feature)
                self.assertIsNone(feature._plan)
                self.assertFalse(feature.motion_active)
        self.assertEqual(self.sent, [])

    def test_disconnect_then_reconnect_does_not_authorize_inflight_plan(self):
        release = self.pending_plan()
        self.feature.ctx.state.update(ws_connected=False)
        self.tick()
        self.feature.ctx.state.update(ws_connected=True)
        self.finish_pending(release)
        self.assertIsNone(self.feature._plan)
        self.assertEqual(self.sent, [])

    def test_initially_offline_readonly_connection_test_and_planning_still_work(self):
        feature = self.make_feature(connected=False)
        client = types.SimpleNamespace(check_connection=lambda: 'OK', plan=lambda *args, **kwargs: PLAN)
        with patch('carapp.features.ai_assistant.AIClient', return_value=client):
            feature.test_connection()
            wait_until(lambda: not feature._events.empty())
            self.tick(feature)
            self.assertIn('API 已连接', feature._status)
            feature.submit_command(False, text="前进一秒")
        wait_until(lambda: not feature._events.empty())
        self.tick(feature)
        self.assertIsNotNone(feature._plan)
        self.assertFalse(feature.motion_active)
        feature.execute_plan()
        self.assertFalse(feature.motion_active)
        self.assertEqual(self.sent, [])

    def test_background_results_do_not_refresh_hidden_controls_or_camera(self):
        before = self.feature.status.cget('text')
        self.feature._events.put((self.feature._generation, 'test', ('OK', None), None))
        self.tick()
        self.assertEqual(self.feature.status.cget('text'), before)
        self.feature.cam.on_tick.assert_not_called()
        self.feature.on_tick(self.feature.ctx.state.snapshot())
        self.assertIn('API 已连接', self.feature.status.cget('text'))
        self.feature.cam.on_tick.assert_called_once()

    def test_enable_saves_only_non_secret_config_and_display_redacts_key(self):
        self.feature.api_key.set('unit-test-key')
        self.feature._enable_deepseek()
        values = self.save_prefs.call_args.args[1]
        self.assertFalse(any('key' in name.lower() for name in values))
        self.assertNotIn('unit-test-key', str(values))
        self.assertEqual(values['base_url'], 'https://api.deepseek.com')
        self.assertEqual(values['model'], 'deepseek-flash')
        self.assertEqual(values['vision_model'], 'deepseek-flash')
        self.assertEqual(values['asr_mode'], 'deepseek')
        self.assertEqual(values['asr_model'], 'deepseek-asr')
        self.assertIn('API 已连接', self.feature._status)
        self.feature._append('错误', 'unit-test-key')
        self.assertNotIn('unit-test-key', str(self.feature._history))

    def test_deepseek_environment_key_is_prefilled(self):
        with patch.dict('os.environ', {'DEEPSEEK_API_KEY': 'private-deepseek-test-key'}):
            feature = AIAssistantFeature(self.feature.ctx)
            feature.build(self.root)
            self.features.append(feature)
            self.assertEqual(feature.api_key.get(), 'private-deepseek-test-key')
            self.assertEqual(feature._settings().base_url, 'https://api.deepseek.com')
            self.assertEqual(feature._settings().model, 'deepseek-flash')

    def test_recording_start_stop_and_transcription_use_workers(self):
        main_thread = threading.get_ident()
        calls = []
        class Recorder:
            recording = False
            def start(self):
                calls.append(('start', threading.get_ident()))
                self.recording = True
            def stop(self):
                calls.append(('stop', threading.get_ident()))
                self.recording = False
                return b'wav-test'
            def cancel(self):
                calls.append(('cancel', threading.get_ident()))
                self.recording = False
        def transcribe(audio, model, **kwargs):
            calls.append(('transcribe', threading.get_ident()))
            self.assertEqual(audio, b'wav-test')
            return '停车'
        client = types.SimpleNamespace(transcribe=transcribe)
        with patch('carapp.features.ai_assistant.MicrophoneRecorder', Recorder), \
             patch('carapp.features.ai_assistant.AIClient', return_value=client):
            self.feature.toggle_recording()
            wait_until(lambda: not self.feature._events.empty())
            self.tick()
            self.assertTrue(self.feature._recording)
            self.assertFalse(self.feature._voice_opening)
            self.feature.toggle_recording()
            wait_until(lambda: not self.feature._events.empty())
            self.tick()
        self.assertEqual([name for name, _ in calls], ['start', 'stop', 'transcribe'])
        self.assertTrue(all(thread != main_thread for _, thread in calls))
        self.assertEqual(len(self.global_stops), 1)
        self.assertEqual(self.sent, [])

    def test_cancel_microphone_closes_off_the_ui_thread(self):
        closed = threading.Event()
        thread_ids = []
        def cancel():
            thread_ids.append(threading.get_ident())
            closed.set()
        self.feature._recorder = types.SimpleNamespace(cancel=cancel)
        self.feature._recording = True
        self.feature.stop_all()
        self.assertTrue(closed.wait(.5))
        self.assertNotEqual(thread_ids[0], threading.get_ident())
        self.assertIsNone(self.feature._recorder)

    def test_changed_servo_calibration_rejects_retained_plan_without_callback_error(self):
        self.feature._plan = parse_plan(dict(actions=[dict(type="servo", targets={"pitch": 2000})]),
                                        self.feature.ctx.cfg)
        self.feature._plan_identity = self.feature._car_identity()
        self.feature.ctx.cfg['servo']['limits']['pitch'] = [1150, 1800]
        self.feature.execute_plan()
        self.assertIsNone(self.feature._plan)
        self.assertIn('超出', self.feature._status)
        self.assertFalse(self.feature.motion_active)
        self.assertEqual(self.sent, [])

    def test_canceled_dictation_callback_cannot_open_system_input_later(self):
        with patch.object(self.root, 'after') as after, \
             patch('carapp.features.ai_assistant.start_system_dictation') as start:
            self.feature.system_dictation()
            callback = after.call_args.args[1]
            self.feature.stop_all()
            callback()
            start.assert_not_called()

    def finish_command(self, replies, text, execute=True, client=None):
        """跑一条完整指令：工具轮 + 最终动作，直到计划落到本车。"""
        replies = iter(replies)
        client = client or types.SimpleNamespace(plan=lambda *a, **k: next(replies),
                                                 chat=lambda *a, **k: next(replies))
        with patch('carapp.features.ai_assistant.AIClient', return_value=client):
            self.feature.submit_command(execute, text=text)
        self.wait_plan()

    def wait_plan(self, seconds=2.):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.tick()
            if self.feature._plan is not None:
                return
            time.sleep(.005)
        self.fail("AI worker did not finish：%s" % self.feature._status)

    def test_tool_call_publishes_emotion_and_never_moves_the_car(self):
        self.finish_command([EMOTION_CALL, IDLE_PLAN], "做个开心的表情")
        self.assertEqual(len(self.sent), 1, "只应发布表情，不应下发底盘速度")
        self.assertEqual(json.loads(self.sent[0]["data"])["emotion"], "开心")
        self.assertEqual(self.feature._plan.actions, ())
        self.assertFalse(self.feature.motion_active)
        self.assertIn("show_emotion", "\n".join(self.feature._history))

    def test_tool_result_reaches_the_model_before_the_final_plan(self):
        seen = []
        replies = iter([LIDAR_CALL, IDLE_PLAN])
        def chat(messages, **kwargs):
            seen.append(messages)
            return next(replies)
        client = types.SimpleNamespace(plan=lambda *a, **k: next(replies), chat=chat)
        self.feature.monitor_for(self.feature.ctx.active_vehicle_id).update(
            scan_message(), time.monotonic())
        self.finish_command([LIDAR_CALL, IDLE_PLAN], "离前面多远",
                            execute=False, client=client)
        self.assertIn("120.0 cm", seen[0][-1]["content"])
        self.assertEqual(self.feature._plan.actions, ())
        self.assertEqual(self.sent, [], "测距不应产生任何下发")

    def test_describe_without_vision_configuration_tells_the_model_instead_of_crashing(self):
        with patch.object(self.feature, '_vision_settings', return_value=None):
            self.finish_command([DESCRIBE_CALL, IDLE_PLAN], "前面有人吗")
        self.assertIn("没有配置视觉模型", "\n".join(self.feature._history))
        self.assertIn("工具调用失败：没有配置视觉模型", self.feature._status)
        self.assertEqual(self.feature._plan.actions, ())
        self.assertEqual(self.sent, [])

    def test_show_text_publishes_a_subtitle_and_never_moves_the_car(self):
        self.finish_command([TEXT_CALL, IDLE_PLAN], "把提示打到屏幕上")
        self.assertEqual(len(self.sent), 1, "只应发布字幕，不应下发底盘速度")
        payload = json.loads(self.sent[0]["data"])
        self.assertEqual(payload["text"], "前方安全，可以走")
        self.assertEqual(payload["duration_seconds"], 5.)
        self.assertEqual(self.feature._plan.actions, ())
        self.assertIn("show_text", "\n".join(self.feature._history))

    def test_battery_reading_is_sent_back_to_the_model(self):
        seen = []
        replies = iter([BATTERY_CALL, IDLE_PLAN])
        def chat(messages, **kwargs):
            seen.append(messages)
            return next(replies)
        client = types.SimpleNamespace(plan=lambda *a, **k: next(replies), chat=chat)
        self.feature.ctx.state.update(battery_mv=7836)
        self.finish_command([BATTERY_CALL, IDLE_PLAN], "现在电量多少",
                            execute=False, client=client)
        self.assertIn("7.84 V", seen[0][-1]["content"])
        self.assertEqual(self.sent, [])

    def test_servo_state_uses_the_vehicle_calibration_names(self):
        seen = []
        replies = iter([SERVO_CALL, IDLE_PLAN])
        def chat(messages, **kwargs):
            seen.append(messages)
            return next(replies)
        client = types.SimpleNamespace(plan=lambda *a, **k: next(replies), chat=chat)
        self.feature.ctx.state.update(servo_targets={"pitch": 1300, "yaw": 1500,
                                                    "arm": 1700, "gripper": 2000})
        self.finish_command([SERVO_CALL, IDLE_PLAN], "夹爪现在张开吗",
                            execute=False, client=client)
        self.assertIn("夹爪 2000（张开）", seen[0][-1]["content"])
        self.assertIn("云台俯仰 1300", seen[0][-1]["content"])

    def test_history_button_recalls_text_without_resending(self):
        self.finish_command([IDLE_PLAN], "现在电量多少")
        self.assertEqual(self.feature._recent_commands, ["现在电量多少"])
        self.assertEqual(len(self.feature.history_buttons), 1)
        self.feature.command.delete("1.0", "end")
        self.feature.history_buttons[0].invoke()
        self.assertEqual(self.feature.command.get("1.0", "end").strip(), "现在电量多少")
        self.assertEqual(self.sent, [], "点历史只回填，不自动发送")
        self.assertIn("已填入历史指令", self.feature._status)

    def test_history_row_keeps_one_line_and_dedupes_recent_commands(self):
        import carapp.features.ai_assistant as ai
        replies = iter([IDLE_PLAN] * 30)
        client = types.SimpleNamespace(plan=lambda *a, **k: next(replies))
        texts = ["很长很长的第一条指令内容超过八个字%d" % i for i in range(ai.HISTORY_SIZE + 5)]
        with patch('carapp.features.ai_assistant.AIClient', return_value=client):
            for text in texts + ["重复指令", "重复指令"]:
                self.feature.submit_command(False, text=text)
                self.wait_plan()
        self.assertEqual(len(self.feature._recent_commands), ai.HISTORY_SIZE)
        self.assertEqual(self.feature._recent_commands[-1], "重复指令")
        self.assertEqual(self.feature._recent_commands.count("重复指令"), 1)
        self.assertLessEqual(len(self.feature.history_buttons), ai.HISTORY_MAX_SHOWN)
        self.assertEqual(self.feature.history_row.cget("height"), ai.HISTORY_ROW_HEIGHT)
        labels = [button.cget("text") for button in self.feature.history_buttons]
        self.assertIn("重复指令", labels, "最新的指令排在最前")
        for button, label in zip(self.feature.history_buttons, labels):
            self.assertIs(button.master, self.feature.history_row)
            self.assertEqual(button.pack_info()["side"], "left")
            self.assertLessEqual(len(label), ai.HISTORY_LABEL_CHARS + 1)
        self.assertTrue(any(label.endswith("…") for label in labels))

    def test_reply_is_spoken_only_when_toggle_on_and_stops_on_cancel(self):
        speech = Mock()
        speech.supported.return_value = True
        self.feature._speech = speech
        self.assertFalse(self.feature.speak_reply.get(), "默认不自动出声")
        self.finish_command([IDLE_PLAN], "前面有什么")
        speech.speak.assert_not_called()
        self.feature.speak_reply.set(True)
        self.finish_command([IDLE_PLAN], "前面有什么")
        speech.speak.assert_called_with("看好了")
        speech.stop.reset_mock()
        self.feature.stop_all()
        speech.stop.assert_called()
        speech.stop.reset_mock()
        self.feature.speak_reply.set(False)
        self.feature._speech_toggled()
        speech.stop.assert_called()
        speech.supported.return_value = False
        self.feature.speak_reply.set(True)
        self.feature._speech_toggled()
        self.assertIn("不支持本机播报", self.feature._status)

    def test_follow_up_command_carries_previous_turn_to_the_model(self):
        seen = []
        replies = iter([json.dumps(dict(actions=[], response="前方安全")),
                        json.dumps(dict(actions=[], response="约 120 厘米"))])
        def plan(text, prompt, cancel_event=None):
            seen.append([{"role": "user", "content": text}])
            return next(replies)
        def chat(messages, **kwargs):
            seen.append(messages)
            return next(replies)
        client = types.SimpleNamespace(plan=plan, chat=chat)
        self.finish_command([], "前面有什么", execute=False, client=client)
        self.assertEqual(len(self.feature._conversation), 2)
        self.finish_command([], "离前面多远", execute=False, client=client)
        messages = seen[-1]
        self.assertEqual([item["role"] for item in messages],
                         ["system", "user", "assistant", "user"])
        self.assertEqual(messages[1]["content"], "前面有什么")
        self.assertEqual(messages[2]["content"], "前方安全")
        self.assertEqual(messages[3]["content"], "离前面多远")
        self.assertEqual(len(self.feature._conversation), 4)

    def test_model_reply_failing_validation_is_repaired_then_executed(self):
        seen = []
        replies = iter(["好的，我马上前进", PLAN])
        def plan(text, prompt, cancel_event=None):
            seen.append(("plan", text))
            return next(replies)
        def chat(messages, **kwargs):
            seen.append(("chat", messages))
            return next(replies)
        client = types.SimpleNamespace(plan=plan, chat=chat)
        with patch('carapp.features.ai_assistant.AIClient', return_value=client):
            self.feature.submit_command(False, text="前进一秒")
        self.wait_plan()
        self.assertEqual(self.feature._plan.actions[0].vx, .06, "修正后的动作应落地")
        self.assertEqual(seen[0][0], "plan")
        self.assertEqual(seen[1][0], "chat")
        repair_note = seen[1][1][-1]["content"]
        self.assertIn("没有通过程序校验", repair_note)
        self.assertEqual(seen[1][1][-2]["content"], "好的，我马上前进")
        self.assertEqual(self.feature._status, "动作已生成。")

    def test_repeating_same_action_passes_the_previous_action_to_the_model(self):
        self.finish_command([PLAN], "原地转一圈", execute=False)
        stored = self.feature._conversation[1]["content"]
        self.assertIn("上轮动作", stored)
        self.assertIn("vx=0.060", stored)
        seen = []
        def chat(messages, **kwargs):
            seen.append(messages)
            return PLAN
        client = types.SimpleNamespace(plan=lambda *a, **k: PLAN, chat=chat)
        with patch('carapp.features.ai_assistant.AIClient', return_value=client):
            self.feature.submit_command(False, text="原地转一圈")
        self.wait_plan()
        messages = seen[-1]
        self.assertEqual([item["role"] for item in messages],
                         ["system", "user", "assistant", "user"])
        self.assertEqual(messages[1]["content"], "原地转一圈")
        self.assertIn("上轮动作", messages[2]["content"])
        self.assertEqual(messages[3]["content"], "原地转一圈")
        self.assertIn("重复同一句话", messages[0]["content"])
        self.assertEqual(self.feature._plan.actions[0].vx, .06)

    def test_reply_only_answer_tells_the_user_no_action_was_generated(self):
        self.finish_command([IDLE_PLAN], "讲个笑话", execute=False)
        self.assertIn("只回复了文字，没有生成动作", self.feature._status)
        self.assertEqual(self.feature._plan.actions, ())

    def test_conversation_clears_on_disconnect_config_change_and_button(self):
        def run(text):
            self.finish_command([IDLE_PLAN], text, execute=False)
        run("第一句")
        self.assertEqual(len(self.feature._conversation), 2)
        self.feature.ctx.state.update(ws_connected=False)
        self.tick()
        self.assertEqual(self.feature._conversation, [])
        self.assertIn("连接已断开", "\n".join(self.feature._history))
        self.feature.ctx.state.update(ws_connected=True)
        self.tick()
        run("第二句")
        self.assertEqual(len(self.feature._conversation), 2)
        self.feature.api_key.set("another-key")
        self.assertEqual(self.feature._conversation, [])
        run("第三句")
        self.assertEqual(len(self.feature._conversation), 2)
        self.feature.clear_conversation()
        self.assertEqual(self.feature._conversation, [])
        self.assertEqual(self.feature._history, [])
        self.assertIn("对话已清空", self.feature._status)

    def test_recording_uses_single_deepseek_config_without_extra_switches(self):
        captured = {}
        fake_client = Mock()
        def make_client(settings, *args, **kwargs):
            captured["settings"] = settings
            return fake_client
        with patch('carapp.features.ai_assistant.AIClient', side_effect=make_client), \
             patch('carapp.features.ai_assistant.MicrophoneRecorder') as recorder:
            self.feature.toggle_recording()
            wait_until(lambda: recorder.return_value.start.called)
        settings = captured["settings"]
        self.assertEqual(settings.base_url, "https://api.deepseek.com")
        self.assertEqual(settings.model, "deepseek-flash")
        self.assertEqual(settings.api_key, "unit-test-key")
        self.assertEqual((self.feature._asr_model, self.feature._asr_mode),
                         ("deepseek-asr", "deepseek"))
        self.feature.stop_all()

    def test_one_key_configures_text_vision_and_speech(self):
        settings = self.feature._settings()
        self.assertEqual(settings.base_url, "https://api.deepseek.com")
        self.assertEqual(settings.model, "deepseek-flash")
        vision = self.feature._vision_settings()
        self.assertEqual(vision.model, "deepseek-flash")
        self.assertEqual(vision.base_url, "https://api.deepseek.com")
        self.assertEqual(vision.api_key, "unit-test-key")
        self.feature.api_key.set("")
        self.assertIsNone(self.feature._vision_settings(), "没有 Key 时不构造视觉客户端")


class FleetContext:
    """两台车的最小上下文：所有按车查询都返回该车自己的对象。"""

    def __init__(self, ids, cfg):
        self.ids = list(ids)
        self.active_vehicle_id = self.ids[0]
        self.cfg = cfg
        self._states, self._bridges, self._cameras = {}, {}, {}
        for vid in self.ids:
            state = CarState()
            state.update(ws_connected=True, cam_connected=True)
            self._states[vid] = state
            self._bridges[vid] = types.SimpleNamespace(connected=True, publish=lambda t, m: True)
            self._cameras[vid] = object()
        self.sent = []
        self.app = types.SimpleNamespace(_connection_generation=1, features=[],
                                         camera=self._cameras[self.ids[0]],
                                         bridge=self._bridges[self.ids[0]])

    @property
    def state(self):
        return self._states[self.active_vehicle_id]

    @property
    def bridge(self):
        return self._bridges[self.active_vehicle_id]

    def state_for(self, vehicle_id=None):
        return self._states.get(vehicle_id or self.active_vehicle_id, self.state)

    def bridge_for(self, vehicle_id=None):
        return self._bridges.get(vehicle_id or self.active_vehicle_id, self.bridge)

    def camera_for(self, vehicle_id=None):
        return self._cameras.get(vehicle_id or self.active_vehicle_id)

    def config_for(self, vehicle_id=None):
        return self.cfg

    def motion_target(self):
        return self.active_vehicle_id

    def target_active(self, vehicle_id):
        return not vehicle_id or vehicle_id in self.ids

    def motion_in_use(self, exclude=None, vehicle_id=None):
        return False

    def motion_interlock(self):
        return dict(enabled=False, blocked=False)

    def publish_twist(self, vx=0., wz=0., quiet=False, *, vy=0., vehicle_id=None):
        self.sent.append((vehicle_id, "move", (vx, vy, wz)))
        return True

    def publish_servo(self, targets, duration, *, vehicle_id=None):
        self.sent.append((vehicle_id, "servo", dict(targets)))
        return True

    def stop_base(self, vehicle_id=None):
        self.sent.append((vehicle_id, "move", (0., 0., 0.)))

    def log(self, message):
        pass


ID_A, ID_B = DEFAULTS["cars"][0]["id"], DEFAULTS["cars"][1]["id"]


class AIPerVehicleTests(unittest.TestCase):
    """AI 执行器与计划按车存放：切车不再互相打断、也不串计划。"""

    def setUp(self):
        self.ctx = FleetContext([ID_A, ID_B], copy.deepcopy(DEFAULTS))
        self.feature = AIAssistantFeature(self.ctx)
        self.ctx.app.features = [self.feature]
        self.feature.on_activate()
        self.addCleanup(self.feature.stop_all)

    def plan(self, seconds=.06):
        return parse_plan(dict(actions=[dict(type="move", vx=.06, seconds=seconds)]), self.ctx.cfg)

    def switch(self, vehicle_id):
        self.ctx.active_vehicle_id = vehicle_id
        self.feature.on_background_tick(self.ctx.state_for(vehicle_id).snapshot())

    def start_on(self, vehicle_id, seconds=.06):
        self.ctx.active_vehicle_id = vehicle_id
        self.feature._plan = self.plan(seconds)
        self.feature._plan_identity = self.feature._car_identity()
        self.feature.execute_plan()

    def test_each_vehicle_owns_its_runner_and_plan(self):
        a, b = self.feature._ai.get(ID_A), self.feature._ai.get(ID_B)
        self.assertIsNot(a.runner, b.runner, "一车一个执行器")
        self.start_on(ID_A)
        self.assertIsNotNone(self.feature._plan)
        self.switch(ID_B)
        self.assertIsNone(self.feature._plan, "2 号车看不到 1 号车的计划")
        self.assertIs(self.feature.runner, b.runner)
        self.assertIsNotNone(a.plan, "1 号车的计划仍留在它自己那边")
        self.feature.stop_all()

    def test_running_action_keeps_its_vehicle_after_switch(self):
        self.start_on(ID_A, seconds=1.)
        self.assertTrue(self.feature.motion_active)
        wait_until(lambda: any(item[1] == "move" and any(item[2]) for item in self.ctx.sent))
        self.switch(ID_B)
        self.assertTrue(self.feature._ai.get(ID_A).active(), "切到 2 号车不应打断 1 号车")
        sent = [item for item in self.ctx.sent if item[1] == "move" and any(item[2])]
        self.assertTrue(sent)
        self.assertTrue(all(vid == ID_A for vid, _kind, _payload in sent),
                        "1 号车的动作只能发给 1 号车")
        self.feature.stop_all()
        self.assertFalse(self.feature.motion_active)

    def test_stop_current_leaves_other_vehicle_running(self):
        self.start_on(ID_A, seconds=1.)
        self.start_on(ID_B, seconds=1.)
        self.assertEqual(self.feature.motion_vehicle_ids, {ID_A, ID_B})
        self.feature.stop_current(ID_B)
        self.assertTrue(self.feature._ai.get(ID_A).active(), "只停 2 号车")
        self.assertFalse(self.feature._ai.get(ID_B).active())
        self.feature.stop_all()
        self.assertFalse(self.feature.motion_active)

    def test_late_plan_is_stored_for_the_requesting_vehicle(self):
        self.feature._request_vehicle = ID_A
        self.feature._events.put((self.feature._generation, "plan",
            (json.dumps(dict(actions=[dict(type="move", vx=.06, seconds=.06)],
                             response="前进")), False), None))
        self.switch(ID_B)
        self.assertIsNotNone(self.feature._ai.get(ID_A).plan, "计划要留给生成它的车")
        self.assertIsNone(self.feature._plan, "2 号车不该看到 1 号车的计划")

    def test_connection_change_only_drops_that_vehicle(self):
        a = self.feature._ai.get(ID_A)
        a.plan = self.plan()
        self.switch(ID_B)
        b = self.feature._ai.get(ID_B)
        b.plan = self.plan()
        self.ctx._cameras[ID_B] = object()          # 2 号车换了相机
        self.feature.on_background_tick(self.ctx.state_for(ID_B).snapshot())
        self.assertIsNone(b.plan, "2 号车的计划应作废")
        self.assertIsNotNone(a.plan, "1 号车的计划不受影响")

    def test_lidar_frames_are_kept_per_vehicle_and_can_be_reset(self):
        handlers = self.feature.realtime_ros_handlers_for(ID_A)
        self.assertIn("/scan_raw", handlers)
        self.assertEqual(self.feature.realtime_ros_handlers(), {},
                         "active 会话已由 realtime_ros_handlers_for 覆盖，不能重复注册")
        self.assertEqual(self.feature.ros_subscriptions(), {"/scan_raw": 100})
        handlers["/scan_raw"](scan_message(), 1.)
        self.assertTrue(self.feature.monitor_for(ID_A).snapshot()["ranges"])
        self.assertFalse(self.feature.monitor_for(ID_B).snapshot()["ranges"],
                         "一台车的雷达帧不能写进另一台车")
        self.feature.reset_realtime_ros_for(ID_A)
        self.assertFalse(self.feature.monitor_for(ID_A).snapshot()["ranges"])


if __name__ == '__main__':
    unittest.main()
