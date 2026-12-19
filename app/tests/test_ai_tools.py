"""只读工具的纯数据校验：表情名、工具调用解析、雷达扇区换算。"""
import json
import math
import unittest

from carapp.core import ai_tools as tools


def scan_of(values, start=-math.pi, step=math.radians(1)):
    return dict(ranges=tuple(values), angle_min=start, angle_increment=step,
                received_at=1., error="")


def full_scan(front=2., left=.5, right=.9):
    """360 点、每点 1°：前方 ±2°、左右各 30°–150° 给固定距离。"""
    ranges = [None] * 360
    for index in range(360):
        degree = -180 + index
        if abs(degree) <= 2:
            ranges[index] = front
        elif 30 <= degree <= 150:
            ranges[index] = left
        elif -150 <= degree <= -30:
            ranges[index] = right
    return scan_of(ranges)


class EmotionTests(unittest.TestCase):
    def test_catalog_stays_inside_the_factory_emotion_list(self):
        names = [zh for _id, zh, _en in tools.EMOTIONS]
        self.assertEqual(len(names), 37)
        self.assertEqual(len(set(names)), 37)
        self.assertEqual(len({item[0] for item in tools.EMOTIONS}), 37)
        # 原厂在大模型侧禁用的两个表情不应出现在候选里。
        self.assertNotIn("疑惑", names)
        self.assertNotIn("震惊", names)
        self.assertIn("开心", names)

    def test_chinese_english_id_and_modifiers_resolve_to_the_same_name(self):
        for value in ("开心", " happy ", "HAPPY", 7, "7", "很开心呀"):
            with self.subTest(value=value):
                self.assertEqual(tools.normalize_emotion(value), "开心")

    def test_unknown_or_empty_emotion_explains_available_names(self):
        for value in ("", None, {}, "不存在的表情", True):
            with self.subTest(value=value), self.assertRaises(tools.ToolError) as caught:
                tools.normalize_emotion(value)
            self.assertIn("可用", str(caught.exception))

    def test_catalog_text_lists_every_tool_with_its_parameter_shape(self):
        text = tools.tool_catalog_text()
        for name in tools.TOOL_NAMES:
            self.assertIn(name, text)
        self.assertIn("direction?=front|left|right|all", text)


class ToolSpecTests(unittest.TestCase):
    def test_only_read_only_tools_and_none_can_move_the_base(self):
        names = [spec["function"]["name"] for spec in tools.TOOL_SPECS]
        self.assertEqual(sorted(names), sorted(tools.TOOL_NAMES))
        self.assertEqual(set(names), {"show_emotion", "show_text", "describe_current_view",
                                      "get_lidar_distances", "get_battery", "get_servo_state"})
        blob = json.dumps(tools.TOOL_SPECS, ensure_ascii=False)
        for forbidden in ("vx", "vy", "wz", "linear", "angular", "cmd_vel", "targets"):
            self.assertNotIn(forbidden, blob)

    def test_specs_are_strict_json_objects(self):
        for spec in tools.TOOL_SPECS:
            with self.subTest(name=spec["function"]["name"]):
                self.assertEqual(spec["type"], "function")
                self.assertIsInstance(spec["function"]["description"], str)
                self.assertEqual(spec["function"]["parameters"]["type"], "object")


class ToolCallParsingTests(unittest.TestCase):
    def test_plain_plan_and_prose_are_not_tool_calls(self):
        for raw in ('{"actions":[],"response":"好"}', '{"tool":', "我理解你的意思", "", "[]"):
            with self.subTest(raw=raw):
                self.assertIsNone(tools.parse_tool_call(raw))

    def test_fenced_tool_call_is_accepted_and_arguments_defaulted(self):
        raw = '```json\n{"tool":"get_lidar_distances"}\n```'
        self.assertEqual(tools.parse_tool_call(raw),
                         {"name": "get_lidar_distances", "arguments": {"direction": "all"}})

    def test_unknown_tool_and_smuggled_fields_are_rejected(self):
        cases = ('{"tool":"move","arguments":{"vx":1}}',
                 '{"tool":"show_emotion","arguments":{"emotion":"开心"},"actions":[]}',
                 '{"tool":null}')
        for raw in cases:
            with self.subTest(raw=raw), self.assertRaises(tools.ToolError):
                tools.parse_tool_call(raw)

    def test_non_string_reply_and_nan_are_rejected(self):
        with self.assertRaises(tools.ToolError):
            tools.parse_tool_call(None)
        self.assertIsNone(tools.parse_tool_call('{"tool":NaN}'))


class ArgumentTests(unittest.TestCase):
    def test_emotion_seconds_are_clamped_and_bad_values_rejected(self):
        self.assertEqual(tools.validate_arguments("show_emotion", {"emotion": "开心"}),
                         {"emotion": "开心", "seconds": 4.})
        self.assertEqual(tools.validate_arguments("show_emotion",
                                                 {"emotion": "开心", "seconds": 99})["seconds"], 5.)
        self.assertEqual(tools.validate_arguments("show_emotion",
                                                 {"emotion": "开心", "seconds": 0})["seconds"], 1.)
        for value in ("long", float("nan"), True):
            with self.subTest(value=value), self.assertRaises(tools.ToolError):
                tools.validate_arguments("show_emotion", {"emotion": "开心", "seconds": value})

    def test_missing_extra_or_unknown_arguments_are_rejected(self):
        cases = (("show_emotion", {}), ("show_emotion", None),
                 ("show_emotion", {"emotion": "开心", "vx": .1}),
                 ("get_lidar_distances", {"direction": "up"}),
                 ("get_lidar_distances", {"angle": 30}),
                 ("describe_current_view", {}),
                 ("describe_current_view", {"question": "x" * (tools.MAX_QUESTION_CHARS + 1)}),
                 ("describe_current_view", {"question": 42}))
        for name, arguments in cases:
            with self.subTest(name=name, arguments=arguments), self.assertRaises(tools.ToolError):
                tools.validate_arguments(name, arguments)

    def test_question_is_whitespace_normalized(self):
        self.assertEqual(tools.validate_arguments("describe_current_view",
                                                 {"question": "  前面  有人吗? "}),
                         {"question": "前面 有人吗?"})


class ScanTests(unittest.TestCase):
    def test_front_mean_and_side_nearest_ignore_invalid_points(self):
        view = full_scan(front=2.)
        ranges = list(view["ranges"])
        ranges[180] = 3.        # 正前方（0°）加一个点
        ranges[181] = None      # 1° 处给一个无效点
        view["ranges"] = tuple(ranges)
        reading = tools.scan_distances(view)
        self.assertAlmostEqual(reading["front"], 9. / 4., places=6)
        self.assertEqual(reading["left"], .5)
        self.assertEqual(reading["right"], .9)

    def test_scan_starting_at_zero_uses_real_angles_not_array_order(self):
        ranges = [None] * 360
        ranges[0] = 1.     # 0°  前方
        ranges[90] = .5    # +90° 左侧
        ranges[270] = .9   # +270° = -90° 右侧
        reading = tools.scan_distances(scan_of(ranges, start=0.))
        self.assertEqual((reading["front"], reading["left"], reading["right"]), (1., .5, .9))

    def test_unavailable_or_empty_scans_raise_tool_error(self):
        for view in (None, {}, dict(error="等待 /scan_raw 雷达数据"),
                     dict(ranges=(), angle_min=0., angle_increment=.1),
                     scan_of([None] * 360)):
            with self.subTest(view=view), self.assertRaises(tools.ToolError):
                tools.scan_distances(view)

    def test_text_uses_centimeters_and_marks_missing_sectors(self):
        text = tools.format_distances({"front": 2., "left": None, "right": .9})
        self.assertIn("前方 200.0 cm", text)
        self.assertIn("左侧 未测到", text)
        self.assertIn("最近 90.0 cm", text)


if __name__ == '__main__':
    unittest.main()


class ShowTextTests(unittest.TestCase):
    def test_text_is_normalized_and_seconds_are_clamped(self):
        self.assertEqual(tools.validate_arguments("show_text", {"text": "  前面  有人  "}),
                         {"text": "前面 有人", "seconds": 5.})
        self.assertEqual(tools.validate_arguments("show_text", {"text": "好", "seconds": 99})["seconds"], 6.)
        self.assertEqual(tools.validate_arguments("show_text", {"text": "好", "seconds": 0})["seconds"], 2.)

    def test_empty_or_overlong_text_and_extra_fields_are_rejected(self):
        cases = ({}, {"text": "   "}, {"text": "字" * (tools.MAX_TEXT_CHARS + 1)},
                 {"text": 42}, {"text": "好", "emotion": "开心"},
                 {"text": "好", "seconds": "long"})
        for arguments in cases:
            with self.subTest(arguments=str(arguments)[:40]), self.assertRaises(tools.ToolError):
                tools.validate_arguments("show_text", arguments)

    def test_parsed_tool_call_uses_the_same_validation(self):
        call = tools.parse_tool_call('{"tool":"show_text","arguments":{"text":"前方安全"}}')
        self.assertEqual(call, {"name": "show_text", "arguments": {"text": "前方安全", "seconds": 5.}})


class BatteryTextTests(unittest.TestCase):
    def test_voltage_is_reported_in_volts_and_millivolts(self):
        text = tools.format_battery(7836)
        self.assertIn("7.84 V", text)
        self.assertIn("7836 mV", text)
        self.assertNotIn("偏低", text)

    def test_low_voltage_adds_a_warning_without_inventing_a_percentage(self):
        text = tools.format_battery(6500)
        self.assertIn("偏低", text)
        self.assertNotIn("%", text)

    def test_missing_or_broken_battery_values_raise_tool_error(self):
        for value in (None, 0, -1, float("nan"), "7836", True):
            with self.subTest(value=value), self.assertRaises(tools.ToolError):
                tools.format_battery(value)

    def test_state_tools_reject_any_argument(self):
        for name in ("get_battery", "get_servo_state"):
            with self.subTest(name=name), self.assertRaises(tools.ToolError):
                tools.validate_arguments(name, {"anything": 1})
            self.assertEqual(tools.validate_arguments(name, {}), {})


class ServoTextTests(unittest.TestCase):
    NAMES = {"pitch": "云台俯仰", "yaw": "云台水平", "arm": "升降臂", "gripper": "夹爪"}
    ACTIONS = {"open": 2000, "close": 1500, "half_open": 1750}

    def test_targets_are_labelled_with_calibration_names_and_gripper_state(self):
        text = tools.format_servo_state({"pitch": 1300, "yaw": 1500, "arm": 1700, "gripper": 2000},
                                        self.NAMES, self.ACTIONS)
        for expected in ("云台俯仰 1300", "云台水平 1500", "升降臂 1700", "夹爪 2000（张开）"):
            self.assertIn(expected, text)
        closed = tools.format_servo_state({"gripper": 1500}, self.NAMES, self.ACTIONS)
        self.assertIn("夹爪 1500（闭合）", closed)
        between = tools.format_servo_state({"gripper": 1900}, self.NAMES, self.ACTIONS)
        self.assertIn("夹爪 1900（中间位置）", between)

    def test_empty_or_non_numeric_targets_raise_tool_error(self):
        for targets in ({}, None, [], {"pitch": "1300"}, {"pitch": True}):
            with self.subTest(targets=targets), self.assertRaises(tools.ToolError):
                tools.format_servo_state(targets, self.NAMES, self.ACTIONS)

    def test_missing_calibration_falls_back_to_raw_keys(self):
        text = tools.format_servo_state({"pitch": 1300})
        self.assertIn("pitch 1300", text)
