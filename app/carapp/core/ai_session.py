# -*- coding: utf-8 -*-
"""把「工具调用」接进 AI 规划：先观察/表达，再给动作。

模型第一轮可以只返回一次工具调用；工具结果作为下一条消息回给模型，由它
决定继续调用工具还是给出动作。动作仍由 ``ai_actions.parse_plan`` 严格校验，
本模块不下发任何速度、不碰舵机、不改变动作执行链路。

依赖全部由构造参数注入（发布、取帧、描述、雷达快照），可以脱网验证。
"""
import time

from carapp.core.ai_client import AICancelled
from carapp.core.ai_tools import (
    DESCRIBE_VIEW, LIDAR_DISTANCES, SHOW_EMOTION, ToolError, format_centimeters,
    format_distances, parse_tool_call, scan_distances,
)

FINAL_HINT = "如果信息已经足够，请不要再调用工具，直接按原格式返回 actions 与 response。"
PLAN_REPAIR_HINT = (
    "上一条回复没有通过程序校验：%s\n"
    "请只返回一个 JSON 对象，格式为 {\"actions\":[...],\"response\":\"简短说明\"}，"
    "不要输出解释、Markdown 或其它文字。若确实没有可执行动作，actions 返回 []。"
)
MAX_ROUNDS = 2
# 对话上下文只保留用户原话与 AI 回复，不存工具细节；超出轮数/字数从最早的丢弃。
CONTEXT_TURNS = 6
CONTEXT_CHARS = 3000
CONTEXT_REPLY_CHARS = 500
CONTEXT_USER_CHARS = 500


def _clean_line(value, limit):
    return " ".join(str(value or "").split())[:limit]


def remember_turn(history, user_text, reply, *, turns=CONTEXT_TURNS, total=CONTEXT_CHARS):
    """把一轮问答追加进上下文，返回新列表（不改原列表）。"""
    user_text, reply = _clean_line(user_text, CONTEXT_USER_CHARS), _clean_line(reply, CONTEXT_REPLY_CHARS)
    result = [dict(item) for item in (history or ())]
    if not user_text or not reply:
        return result
    result.append({"role": "user", "content": user_text})
    result.append({"role": "assistant", "content": reply})
    result = result[-turns * 2:] if turns > 0 else []
    while len(result) > 2 and sum(len(item["content"]) for item in result) > total:
        del result[:2]
    return result


def _cancelled(cancel_event):
    if cancel_event is not None and cancel_event.is_set():
        raise AICancelled("请求已取消")


class AIToolbox:
    """三个只读/表达工具的实现，宿主只提供底层动作。"""

    def __init__(self, *, publish_emotion, scan, snapshot, describe,
                 clock=time.monotonic, sleep=time.sleep,
                 scan_wait=2.0, scan_fresh=.9, log=None):
        self.publish_emotion = publish_emotion
        self.scan = scan
        self.snapshot = snapshot
        self.describe = describe
        self.clock = clock
        self.sleep = sleep
        self.scan_wait = max(.0, float(scan_wait))
        self.scan_fresh = max(.0, float(scan_fresh))
        self.log = log or (lambda text: None)

    def run(self, name, arguments, cancel_event=None):
        """执行一个工具，返回可以原样回给模型的文字。

        只有 ToolError 会被当作「工具失败」回给模型；取消与 HTTP 层以外的
        异常继续上抛，避免把真正的故障伪装成一次正常的观察结果。
        """
        try:
            if name == SHOW_EMOTION:
                return self._emotion(arguments)
            if name == LIDAR_DISTANCES:
                return self._distances(arguments, cancel_event)
            if name == DESCRIBE_VIEW:
                return self._describe(arguments, cancel_event)
            raise ToolError("没有这个工具：%s" % str(name)[:32])
        except ToolError:
            raise
        except (ValueError, TypeError, OSError) as exc:
            raise ToolError(str(exc) or "工具执行失败") from None

    def _emotion(self, arguments):
        emotion, seconds = arguments["emotion"], arguments["seconds"]
        sent = self.publish_emotion(emotion, seconds)
        if sent is False:
            raise ToolError("ROS 未连接，表情没有发出去")
        return "屏幕显示「%s」，约 %.0f 秒。" % (emotion, seconds)

    def _distances(self, arguments, cancel_event):
        reading = scan_distances(self._fresh_scan(cancel_event))
        direction = arguments.get("direction", "all")
        if direction == "all":
            return format_distances(reading)
        labels = {"front": "前方", "left": "左侧", "right": "右侧"}
        return "%s %s" % (labels[direction], format_centimeters(reading.get(direction)))

    def _fresh_scan(self, cancel_event):
        """等到一帧新雷达；超时就说清楚，绝不返回过期距离当成结论。"""
        deadline = self.clock() + self.scan_wait
        while True:
            _cancelled(cancel_event)
            view = self.scan() or {}
            received = view.get("received_at") or 0.
            if received and self.clock() - received <= self.scan_fresh:
                return view
            if self.clock() >= deadline:
                raise ToolError("雷达没有新数据（检查 /scan_raw 是否在线）")
            self.sleep(.05)

    def _describe(self, arguments, cancel_event):
        _cancelled(cancel_event)
        image = self.snapshot()
        if not image:
            raise ToolError("没有取到画面")
        _cancelled(cancel_event)
        text = self.describe(image, arguments["question"], cancel_event)
        text = " ".join(str(text).split())
        if not text:
            raise ToolError("视觉模型没有返回内容")
        return text[:600]


class ToolCallingPlanner:
    """模型可以先用工具看清情况，再给动作；最多 MAX_ROUNDS 轮。"""

    def __init__(self, client, toolbox, *, max_rounds=MAX_ROUNDS, repair_rounds=1, notify=None):
        self.client = client
        self.toolbox = toolbox
        self.max_rounds = max(0, int(max_rounds))
        self.repair_rounds = max(0, int(repair_rounds))
        self.notify = notify or (lambda text: None)
        self.trace = []

    def plan(self, text, prompt, cancel_event=None, history=None, validate=None):
        """返回最终的动作 JSON 文本；有历史时把前几轮问答一起带给模型。

        ``validate`` 是可选的结果校验（如 ``parse_plan``）：模型给出非工具
        回复但校验不通过时，把错误原因回给模型让它自行修正，最多
        ``repair_rounds`` 次；未提供时行为与旧版一致。
        """
        self.trace = []
        messages = [{"role": "system", "content": prompt}]
        for item in history or ():
            if (isinstance(item, dict) and item.get("role") in ("user", "assistant")
                    and isinstance(item.get("content"), str) and item["content"].strip()):
                messages.append({"role": item["role"], "content": item["content"]})
        messages.append({"role": "user", "content": text})
        chat = getattr(self.client, "chat", None)
        if len(messages) > 2 and callable(chat):
            raw = chat(list(messages), cancel_event=cancel_event)
        else:
            raw = self.client.plan(self._dialog_text(messages), prompt, cancel_event=cancel_event)
        used = 0
        repairs = 0
        while True:
            _cancelled(cancel_event)
            try:
                call = parse_tool_call(raw)
            except ToolError as exc:
                if used >= self.max_rounds:
                    raise
                used += 1
                raw = self._ask_again(messages, raw, "工具用法有误：%s" % exc, cancel_event)
                continue
            if call is None:
                if not callable(validate):
                    return raw
                try:
                    validate(raw)
                    return raw
                except (ValueError, TypeError) as exc:
                    if repairs >= self.repair_rounds:
                        raise
                    repairs += 1
                    raw = self._ask_again(messages, raw, PLAN_REPAIR_HINT % exc, cancel_event)
                    continue
            if used >= self.max_rounds:
                raise ToolError("模型连续要求调用工具 %d 次，已停止；请直接用文字描述要做的动作。" % used)
            used += 1
            name, arguments = call["name"], call["arguments"]
            self.notify("正在执行 %s%s…" % (name, _brief(arguments)))
            try:
                result = self.toolbox.run(name, arguments, cancel_event)
            except ToolError as exc:
                result = "失败：%s" % exc
            self.trace.append("%s → %s" % (name, result[:200]))
            raw = self._ask_again(messages, raw,
                                  "工具 %s 的结果：%s\n%s" % (name, result, FINAL_HINT),
                                  cancel_event)

    @staticmethod
    def _dialog_text(messages):
        """没有 chat() 的旧客户端：把历史拼成一段文字交给 plan()。"""
        parts = messages[1:]
        if len(parts) == 1:
            return parts[0]["content"]
        lines = ["%s：%s" % ("用户" if item["role"] == "user" else "助手", item["content"])
                 for item in parts]
        return "\n".join(lines)[-3900:]

    def _ask_again(self, messages, raw, note, cancel_event):
        """把模型这次回复与校正说明接进对话，再问一次。"""
        messages.extend([{"role": "assistant", "content": raw},
                         {"role": "user", "content": note}])
        chat = getattr(self.client, "chat", None)
        if callable(chat):
            return chat(list(messages), cancel_event=cancel_event)
        prompt = messages[0]["content"]
        return self.client.plan(self._dialog_text(messages), prompt, cancel_event=cancel_event)


def _brief(arguments):
    if not arguments:
        return ""
    parts = []
    for key in ("emotion", "direction", "question"):
        value = arguments.get(key)
        if value:
            parts.append(str(value)[:24])
    return "（%s）" % "，".join(parts) if parts else ""
