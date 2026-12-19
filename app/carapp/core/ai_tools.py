# -*- coding: utf-8 -*-
"""模型可调用的只读/表达工具：表情、字幕、画面描述、雷达测距、电量与舵机状态。

本模块只做数据与文本：不导入 Tk、不碰 ROS、不发网络请求。真正的发布、
取流与请求由 ``ai_session.AIToolbox`` 注入，方便离线验证。

这些工具都不下发底盘速度、不写舵机，所以不需要走 ``motion_in_use`` 互斥，
也不会与正在执行的巡航/导航/夹取抢底盘。
"""
import json
import math

MAX_QUESTION_CHARS = 200
MAX_EMOTION_SECONDS = 5.     # 超过 5 秒要靠持续心跳维持，这里只做一次性显示
DEFAULT_EMOTION_SECONDS = 4.
MAX_TEXT_CHARS = 60          # 屏幕字幕一行，超过 60 字会滚得看不清
MAX_TEXT_SECONDS = 6.
DEFAULT_TEXT_SECONDS = 5.
LOW_BATTERY_MV = 7000.       # 2S 锂电池 3.5 V/节 的提醒线，仅提示不参与控制
FRONT_HALF_ANGLE = math.radians(2.)
SIDE_MIN_ANGLE = math.radians(30.)
SIDE_MAX_ANGLE = math.radians(150.)

# 原厂 ``lcd_display_pkg/config/emotions.yaml`` 的 39 个表情，去掉原厂在
# 大模型侧禁用的「疑惑/震惊」（图标缺失，发了只会被节点忽略）。
EMOTIONS = (
    (1, "wink开口笑", "wink"),
    (2, "得意", "proud"),
    (3, "邪恶", "evil"),
    (4, "不满", "dissatisfied"),
    (5, "淘气", "playful"),
    (6, "财迷", "money"),
    (7, "开心", "happy"),
    (8, "难过", "sad"),
    (9, "傲娇", "tsundere"),
    (10, "可爱", "cute"),
    (11, "委屈", "wronged"),
    (12, "尴尬", "awkward"),
    (13, "痛哭", "crying"),
    (15, "不服气", "defiant"),
    (17, "呆滞", "blank"),
    (18, "兴奋", "excited"),
    (19, "晕", "dizzy"),
    (20, "可怕", "scared"),
    (21, "哇", "wow"),
    (22, "哼", "humph"),
    (23, "得瑟", "showoff"),
    (24, "无语", "speechless"),
    (25, "犯困", "sleepy"),
    (26, "愤怒", "angry"),
    (27, "闭嘴", "shutup"),
    (28, "飞吻", "kiss"),
    (29, "充满爱意", "love"),
    (30, "笑哭了", "laughcry"),
    (31, "充电中", "charging"),
    (32, "美味", "delicious"),
    (33, "说话", "talking"),
    (34, "聆听", "listening"),
    (35, "思考", "thinking"),
    (36, "搞怪", "funny"),
    (37, "自信", "confident"),
    (38, "空闲状态", "idle"),
    (0, "启动", "boot"),
)

SHOW_EMOTION = "show_emotion"
SHOW_TEXT = "show_text"
DESCRIBE_VIEW = "describe_current_view"
LIDAR_DISTANCES = "get_lidar_distances"
GET_BATTERY = "get_battery"
GET_SERVO_STATE = "get_servo_state"
TOOL_NAMES = frozenset((SHOW_EMOTION, SHOW_TEXT, DESCRIBE_VIEW, LIDAR_DISTANCES,
                        GET_BATTERY, GET_SERVO_STATE))

TOOL_SPECS = (
    {
        "type": "function",
        "function": {
            "name": SHOW_EMOTION,
            "description": "在小车屏幕上显示一个表情，用于回应情绪或给用户反馈；只显示表情，不移动底盘、不改舵机。",
            "parameters": {
                "type": "object",
                "properties": {
                    "emotion": {"type": "string",
                                "description": "表情名称，例如 开心、难过、得意、疑惑；也可用英文名或 ID。"},
                    "seconds": {"type": "number", "minimum": 1, "maximum": MAX_EMOTION_SECONDS,
                                "description": "显示时长，1–5 秒，默认 4 秒。"},
                },
                "required": ["emotion"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": DESCRIBE_VIEW,
            "description": "拍一张摄像头当前画面，交给视觉模型回答关于画面的问题（看到什么、有没有人、什么颜色、在不在桌前等）；只读，不移动底盘。需要确认环境时先调用它，再决定动作。",
            "parameters": {
                "type": "object",
                "properties": {
                    "question": {"type": "string",
                                 "description": "关于当前画面的具体问题，例如「前方有没有人」「地上是什么颜色的方块」。"},
                },
                "required": ["question"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": LIDAR_DISTANCES,
            "description": "读一帧激光雷达，返回前方/左侧/右侧的最近距离（厘米）；只读，不移动底盘。判断能不能前进、离障碍多远时使用。",
            "parameters": {
                "type": "object",
                "properties": {
                    "direction": {"type": "string", "enum": ["front", "left", "right", "all"],
                                  "description": "测距方向；all 表示三个方向都返回，默认 all。"},
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": SHOW_TEXT,
            "description": "在小车屏幕显示一行文字字幕，把回答或提示直接打到屏幕上；只显示文字，不移动底盘、不改舵机。",
            "parameters": {
                "type": "object",
                "properties": {
                    "text": {"type": "string",
                             "description": "要显示的文字，不超过 60 字；尽量简短，不要换行。"},
                    "seconds": {"type": "number", "minimum": 2, "maximum": MAX_TEXT_SECONDS,
                                "description": "显示时长，2–6 秒，默认 5 秒。"},
                },
                "required": ["text"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": GET_BATTERY,
            "description": "读取电池电压（伏），用于回答还有多少电、还能不能继续跑；只读，不移动底盘。只有电压，没有精确电量百分比。",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": GET_SERVO_STATE,
            "description": "读取云台俯仰、云台水平、升降臂、夹爪最近一次下发的目标值（不是编码器回读），用于回答夹爪是张开还是闭合、机械臂抬没抬；只读，不移动底盘。",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
)


class ToolError(RuntimeError):
    """工具不可用或参数不合法；文字可直接展示给用户。"""


def _emotion_index():
    by_key = {}
    for emotion_id, zh, en in EMOTIONS:
        by_key[zh] = (emotion_id, zh)
        by_key[en.lower()] = (emotion_id, zh)
        by_key[str(emotion_id)] = (emotion_id, zh)
    return by_key


_EMOTION_INDEX = _emotion_index()


def emotion_names(limit=6):
    """给模型和用户的候选示例，避免把 39 个名字全塞进提示词。"""
    names = [zh for _id, zh, _en in EMOTIONS]
    return "、".join(names[:limit]) + ("…" if len(names) > limit else "")


def normalize_emotion(value):
    """把中文名、英文名或 ID 统一成车上使用的表情名。"""
    if isinstance(value, bool):
        raise ToolError("表情名称不能是布尔值。可用：" + emotion_names())
    if isinstance(value, (int, float)):
        value = str(int(value))
    if not isinstance(value, str) or not value.strip():
        raise ToolError("没有给出表情名称。可用：" + emotion_names())
    key = value.strip()
    found = _EMOTION_INDEX.get(key) or _EMOTION_INDEX.get(key.lower())
    if found is None:
        # 「很开心」这类带修饰的说法按唯一包含关系再匹配一次。
        hits = {(eid, zh) for zh_key, (eid, zh) in _EMOTION_INDEX.items()
                if zh_key and zh_key in key and not zh_key.isdigit()}
        if len(hits) == 1:
            found = hits.pop()
    if found is None:
        raise ToolError("屏幕没有「%s」这个表情。可用：%s" % (key[:20], emotion_names()))
    return found[1]


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ToolError("%s 必须是有限数值" % label)
    return float(value)


def validate_arguments(name, arguments):
    """按工具名收敛参数；多余字段直接拒绝，避免模型夹带运动指令。"""
    if name not in TOOL_NAMES:
        raise ToolError("没有这个工具：%s。可用：%s" % (str(name)[:32], "、".join(sorted(TOOL_NAMES))))
    if arguments is None:
        arguments = {}
    if not isinstance(arguments, dict):
        raise ToolError("工具参数必须是对象")
    if name == SHOW_EMOTION:
        unknown = set(arguments) - {"emotion", "seconds"}
        if unknown:
            raise ToolError("show_emotion 不支持参数：%s" % "、".join(sorted(unknown)))
        emotion = normalize_emotion(arguments.get("emotion"))
        seconds = arguments.get("seconds", DEFAULT_EMOTION_SECONDS)
        seconds = _number(seconds, "显示时长") if seconds is not None else DEFAULT_EMOTION_SECONDS
        if not 1. <= seconds <= MAX_EMOTION_SECONDS:
            seconds = min(MAX_EMOTION_SECONDS, max(1., seconds))
        return {"emotion": emotion, "seconds": round(seconds, 1)}
    if name == SHOW_TEXT:
        unknown = set(arguments) - {"text", "seconds"}
        if unknown:
            raise ToolError("show_text 不支持参数：%s" % "、".join(sorted(unknown)))
        text = arguments.get("text")
        if not isinstance(text, str):
            raise ToolError("字幕内容必须是文字")
        text = " ".join(text.split())
        if not text:
            raise ToolError("字幕内容不能为空")
        if len(text) > MAX_TEXT_CHARS:
            raise ToolError("字幕不能超过 %d 字，请说短一点" % MAX_TEXT_CHARS)
        seconds = arguments.get("seconds", DEFAULT_TEXT_SECONDS)
        seconds = _number(seconds, "显示时长") if seconds is not None else DEFAULT_TEXT_SECONDS
        if not 2. <= seconds <= MAX_TEXT_SECONDS:
            seconds = min(MAX_TEXT_SECONDS, max(2., seconds))
        return {"text": text, "seconds": round(seconds, 1)}
    if name in (GET_BATTERY, GET_SERVO_STATE):
        if arguments:
            raise ToolError("%s 不接受参数：%s" % (name, "、".join(sorted(arguments))))
        return {}
    if name == DESCRIBE_VIEW:
        unknown = set(arguments) - {"question"}
        if unknown:
            raise ToolError("describe_current_view 不支持参数：%s" % "、".join(sorted(unknown)))
        question = arguments.get("question", "")
        if question is None:
            question = ""
        if not isinstance(question, str):
            raise ToolError("问题必须是文字")
        question = " ".join(question.split())
        if not question:
            raise ToolError("需要说明想问画面的什么问题")
        if len(question) > MAX_QUESTION_CHARS:
            raise ToolError("问题不能超过 %d 字" % MAX_QUESTION_CHARS)
        return {"question": question}
    unknown = set(arguments) - {"direction"}
    if unknown:
        raise ToolError("get_lidar_distances 不支持参数：%s" % "、".join(sorted(unknown)))
    direction = arguments.get("direction") or "all"
    if direction not in ("front", "left", "right", "all"):
        raise ToolError("direction 只能是 front/left/right/all")
    return {"direction": direction}


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _sector(scan, low, high):
    """按真实角度挑出扇区内的有效距离，不依赖数组下标方向。

    角度由 ``angle_min + i * increment`` 累积而来，正好落在边界上的点会带
    浮点误差，这里给 1e-9 的余量，避免 ±2° 这类整度边界被误判出界。
    """
    ranges = scan["ranges"]
    start, step = scan["start"], scan["step"]
    values = []
    for index, distance in enumerate(ranges):
        if distance is None:
            continue
        angle = _wrap(start + index * step)
        if low - 1e-9 <= angle <= high + 1e-9:
            values.append(distance)
    return values


def scan_distances(view):
    """把 LaserMonitor 的快照换算成前方均值与左右最近距离（米）。

    ``view`` 由 ``core.laser_scan.LaserMonitor.snapshot()`` 提供：ranges 里
    无效点是 None，方向由 angle_min/angle_increment 给出。
    """
    if not isinstance(view, dict):
        raise ToolError("雷达数据尚未就绪")
    error = view.get("error")
    if error:
        raise ToolError("雷达：%s" % error)
    ranges = view.get("ranges") or ()
    start = view.get("angle_min")
    step = view.get("angle_increment")
    if not ranges or not isinstance(start, (int, float)) or not isinstance(step, (int, float)) or step <= 0:
        raise ToolError("雷达数据尚未就绪，请稍后再试")
    scan = {"ranges": ranges, "start": float(start), "step": float(step)}
    front_values = _sector(scan, -FRONT_HALF_ANGLE, FRONT_HALF_ANGLE)
    left_values = _sector(scan, SIDE_MIN_ANGLE, SIDE_MAX_ANGLE)
    right_values = _sector(scan, -SIDE_MAX_ANGLE, -SIDE_MIN_ANGLE)
    reading = dict(
        front=(sum(front_values) / len(front_values)) if front_values else None,
        left=min(left_values) if left_values else None,
        right=min(right_values) if right_values else None,
    )
    if all(value is None for value in reading.values()):
        raise ToolError("雷达这一帧没有有效距离")
    return reading


def format_centimeters(value):
    return "未测到" if value is None else "%.1f cm" % (value * 100.)


def format_distances(reading):
    """中文播报文本；数值保留到厘米，避免模型自己换算。"""
    parts = ["前方 %s" % format_centimeters(reading.get("front")),
             "左侧 %s" % format_centimeters(reading.get("left")),
             "右侧 %s" % format_centimeters(reading.get("right"))]
    best = [value for value in reading.values() if value is not None]
    text = "，".join(parts)
    if best:
        text += "（最近 %.1f cm）" % (min(best) * 100.)
    return text


def format_battery(millivolts):
    """电池电压转中文；只报电压，不编造百分比。"""
    if millivolts is None:
        raise ToolError("还没有收到电池数据，请确认小车已连接")
    if isinstance(millivolts, bool) or not isinstance(millivolts, (int, float)):
        raise ToolError("电池数据格式无效")
    value = float(millivolts)
    if not math.isfinite(value) or value <= 0:
        raise ToolError("电池数据无效：%s" % str(millivolts)[:20])
    text = "电池 %.2f V（%d mV）" % (value / 1000., round(value))
    if value < LOW_BATTERY_MV:
        text += "，电压偏低，建议尽快充电"
    return text


def _gripper_label(value, actions):
    """按标定动作判断夹爪开合；差值 20 以内算同一个姿态。"""
    for key, label in (("open", "张开"), ("close", "闭合"), ("half_open", "半开")):
        target = actions.get(key)
        if isinstance(target, (int, float)) and abs(value - target) <= 20:
            return label
    return "中间位置"


def format_servo_state(targets, names=None, actions=None):
    """舵机最近一次下发的目标值；``names``/``actions`` 来自本车 servo 配置。"""
    if not isinstance(targets, dict) or not targets:
        raise ToolError("还没有舵机目标记录（本次连接还没下发过舵机动作）")
    names, actions = names or {}, actions or {}
    parts = []
    for key in ("pitch", "yaw", "arm", "gripper"):
        value = targets.get(key)
        if value is None:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            continue
        label = str(names.get(key, key))
        if key == "gripper":
            parts.append("%s %d（%s）" % (label, int(value), _gripper_label(value, actions)))
        else:
            parts.append("%s %d" % (label, int(value)))
    if not parts:
        raise ToolError("舵机目标记录里没有可用数值")
    return "最近下发的舵机目标：" + "，".join(parts)


def tool_catalog_text():
    """写进系统提示词的工具目录：只给名称、用途和参数，不给 JSON Schema。"""
    rows = []
    for spec in TOOL_SPECS:
        function = spec["function"]
        parameters = function["parameters"].get("properties", {})
        required = set(function["parameters"].get("required", ()))
        fields = []
        for key, meta in parameters.items():
            field = key if key in required else key + "?"
            if meta.get("enum"):
                field += "=" + "|".join(meta["enum"])
            fields.append(field)
        rows.append("- %s(%s)：%s" % (function["name"], "，".join(fields), function["description"]))
    return "\n".join(rows)


def _strip_fence(text):
    text = text.strip()
    if text.startswith("```"):
        newline = text.find("\n")
        if newline > 0:
            body = text[newline + 1:].rstrip()
            if body.endswith("```"):
                body = body[:-3].rstrip()
            return body
    return text


def parse_tool_call(raw):
    """识别「一次工具调用」；不是工具调用时返回 None（交给动作校验处理）。"""
    if not isinstance(raw, str):
        raise ToolError("模型回复不是文字")
    text = _strip_fence(raw)
    if len(text) > 65536 or not text.startswith("{"):
        return None
    try:
        data = json.loads(text, parse_constant=lambda value: (_ for _ in ()).throw(ValueError()))
    except (ValueError, RecursionError):
        return None
    if not isinstance(data, dict) or "tool" not in data:
        return None
    unknown = set(data) - {"tool", "arguments"}
    if unknown:
        raise ToolError("工具调用只能包含 tool 与 arguments，多了：%s" % "、".join(sorted(unknown)))
    name = data.get("tool")
    if not isinstance(name, str) or name not in TOOL_NAMES:
        raise ToolError("没有这个工具：%s。可用：%s" % (str(name)[:32], "、".join(sorted(TOOL_NAMES))))
    return {"name": name, "arguments": validate_arguments(name, data.get("arguments"))}
