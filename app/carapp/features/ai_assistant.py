"""API text/voice commands, coordinated through the existing motion controls."""
import json
import os
from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import font as tkfont, ttk

from carapp.config import APP_DIR
from carapp.core.ai_actions import AIActionRunner, build_system_prompt, parse_plan
from carapp.core.ai_client import AICancelled, AIClient, AIError, AISettings, save_preferences
from carapp.core.ai_session import AIToolbox, ToolCallingPlanner, remember_turn
from carapp.core.ai_tools import (
    GET_BATTERY, GET_SERVO_STATE, SHOW_TEXT, ToolError, format_battery,
    format_servo_state, tool_catalog_text,
)
from carapp.core.ai_tts import LocalSpeech
from carapp.core.ai_voice import MicrophoneRecorder, start_system_dictation
from carapp.core.camera import fetch_snapshot
from carapp.core.laser_scan import LaserMonitor
from carapp.core.vehicle_tasks import VehicleTask
from carapp.features.base import Feature
from carapp.ui import theme
from carapp.ui.videoscreen import VehicleVideo
from carapp.ui.focus import widget_has_focus

PREFERENCES = Path(APP_DIR) / "config" / "ai_settings.json"
EMOTION_TOPIC = "/lcd_display/emotion"
TEXT_TOPIC = "/lcd_display/emotion_text"
EMOTION_TYPE = "std_msgs/msg/String"
NO_VISION = "没有配置视觉模型：请先填写 DeepSeek API Key（deepseek-flash 同时用于看图）"
TOOL_ROUNDS = 2            # 一次指令里最多先看/先测两次，防止模型来回打转
VISION_TIMEOUT = 30
# 历史指令：一行只显示最近几条，点一下填回输入框；绝不折行。
HISTORY_SIZE = 12            # 内存里保留最近多少条
HISTORY_MAX_SHOWN = 5        # 一行最多显示几个按钮
HISTORY_LABEL_CHARS = 8      # 单个按钮最多显示的字数
HISTORY_ROW_HEIGHT = 34      # 固定行高：内容再多也只在同一行内裁剪
# 只用一个 DeepSeek Key：文本、看图、语音识别全部走 DeepSeek 同一套接口。
DEEPSEEK_BASE_URL = "https://api.deepseek.com"
DEEPSEEK_MODEL = "deepseek-flash"      # 同时支持文本与图片输入
DEEPSEEK_ASR_MODEL = "deepseek-asr"    # /v1/tools/asr 不接收 model，仅作占位
STOP_WORDS = frozenset(("停止", "停车", "停下", "停止全部", "急停", "紧急停止", "取消", "stop", "stop all"))


class AITask(VehicleTask):
    """一台车的 AI 动作任务：执行器 + 这台车待执行的动作计划。

    动作计划是用生成它那一刻的系统提示词（就是那台车的标定/型号）校验出来
    的，所以计划必须跟车走：切车不作废另一台车的计划，也不会把一台车的计划
    执行到另一台车上。
    """

    def __init__(self, feature, vehicle_id):
        self.feature = feature
        self.vehicle_id = vehicle_id
        self.plan = None
        self.plan_identity = None
        self.runner = AIActionRunner(
            feature.ctx,
            allowed=lambda: feature._allowed(vehicle_id),
            notify=lambda text: feature._note(text, vehicle_id))

    def active(self):
        return self.runner.motion_active

    def stop(self):
        self.runner.stop()
        self.plan = self.plan_identity = None

    def close(self):
        self.runner.close()
        self.plan = self.plan_identity = None


class _AIToolbox(AIToolbox):
    """在原有三个工具上追加字幕与状态查询。

    只在 AI 页内扩展调度，不改 ``ai_session.AIToolbox``；新工具同样不下发
    底盘速度、不写舵机，也不读其它功能的私有状态（只读共享 CarState 快照）。
    """

    def __init__(self, *, publish_text, state, config, **kwargs):
        super().__init__(**kwargs)
        self.publish_text = publish_text
        self.state = state
        self.config = config or {}

    def run(self, name, arguments, cancel_event=None):
        if name == SHOW_TEXT:
            sent = self.publish_text(arguments["text"], arguments["seconds"])
            if sent is False:
                raise ToolError("ROS 未连接，字幕没有发出去")
            return "屏幕显示字幕「%s」，约 %.0f 秒。" % (arguments["text"], arguments["seconds"])
        if name == GET_BATTERY:
            return format_battery(self.state().get("battery_mv"))
        if name == GET_SERVO_STATE:
            servo = self.config.get("servo") or {}
            return format_servo_state(self.state().get("servo_targets"),
                                      servo.get("names"), servo.get("actions"))
        return super().run(name, arguments, cancel_event)


class AIAssistantFeature(Feature):
    key = "ai"
    title = "AI 大模型接入"
    # AI 动作启动时锁定了目标车，链路秒级；切车不再打断它。停止由
    # 「停止全部」、离开本页、失焦与目标车掉线负责。
    keep_task_on_vehicle_change = True

    def __init__(self, ctx):
        super().__init__(ctx)
        self.closed = self.active = False
        self.busy = False
        self._events = queue.Queue()
        self._generation = 0
        self._cancel = threading.Event()
        self._permit = threading.Event()
        # 每台车一个 AI 任务（执行器 + 该车待执行计划）；一车一实例。
        self._ai = self.tasks("ai", lambda vid: AITask(self, vid))
        self._identity_vid = ctx.active_vehicle_id
        self._identity = self._car_identity()
        self._request_vehicle = None          # 正在生成计划/录音的目标车
        self._was_connected = bool(ctx.state.get("ws_connected"))
        self._recording = self._voice_opening = False
        self._recorder = self._asr_client = None
        self._asr_model = self._asr_mode = None
        self._speech = LocalSpeech()          # 本机播报：懒启动，不阻塞界面线程
        # 多轮对话上下文：只存用户原话与 AI 回复，断线/改配置/清空对话时清掉。
        self._conversation = []
        self._pending_text = None
        # 雷达按车各存一份最新帧：AI 只读快照，不绘制、不进界面队列。
        self._monitors = {}
        self._history = []
        self._recent_commands = []          # 最近提交过的指令文本，供历史按钮回填
        self._history_width = 0
        self._dirty = True
        self._status = "填写 DeepSeek API Key，点「测试连接并启用」；之后文字、语音、看图都用它。"

    # ---------- 计划归属：计划属于生成它的那台车 ----------
    @property
    def runner(self):
        """当前被控车的 AI 执行器（一车一个实例）。"""
        return self._ai.get(self.ctx.active_vehicle_id).runner

    @property
    def _plan(self):
        task = self._ai.peek(self.ctx.active_vehicle_id)
        return task.plan if task is not None else None

    @_plan.setter
    def _plan(self, value):
        self._ai.get(self.ctx.active_vehicle_id).plan = value

    @property
    def _plan_identity(self):
        task = self._ai.peek(self.ctx.active_vehicle_id)
        return task.plan_identity if task is not None else None

    @_plan_identity.setter
    def _plan_identity(self, value):
        self._ai.get(self.ctx.active_vehicle_id).plan_identity = value

    def _car_identity(self, vehicle_id=None):
        """这台车的连接/相机/标定身份；任何一项变了，为它生成的计划都作废。"""
        ctx = self.ctx
        vid = ctx.active_vehicle_id if vehicle_id is None else vehicle_id
        config_for = getattr(ctx, "config_for", None)
        car = (config_for(vid) if callable(config_for) else ctx.cfg).get("car", {})
        camera_for = getattr(ctx, "camera_for", None)
        camera = camera_for(vid) if callable(camera_for) else getattr(ctx.app, "camera", None)
        bridge_for = getattr(ctx, "bridge_for", None)
        bridge = bridge_for(vid) if callable(bridge_for) else ctx.bridge
        return (car.get("profile_id"), car.get("host"), car.get("transport"),
                id(camera), id(bridge),
                getattr(ctx.app, "_connection_generation", 0))

    def _allowed(self, vehicle_id=None):
        """该车是否允许执行：页面激活，且这台车的底盘没被其它功能占用。"""
        return (not self.closed and self._permit.is_set()
                and not self.motion_in_use_for(vehicle_id))

    def _note(self, text, vehicle_id):
        """执行器进度：带上所属车，切车后不覆盖另一台车的状态栏。"""
        self._events.put((None, "runner", (text, vehicle_id), None))

    def _cancel_request(self):
        """取消正在进行的 API 请求；执行器由 _drop_vehicle 单独处理。"""
        self._cancel.set()
        self._generation += 1
        self.busy = False
        self._recording = self._voice_opening = False
        self._cancel_recording()

    def _drop_vehicle(self, vehicle_id, cancel_request=False):
        """作废这台车的待执行计划并停下它的动作；别的车不受影响。"""
        task = self._ai.peek(vehicle_id)
        if task is not None and (task.active() or task.plan is not None):
            task.stop()
        if cancel_request and self._request_vehicle == vehicle_id:
            self._cancel_request()

    @staticmethod
    def _button(parent, text, command, color=None):
        button = tk.Button(parent, text=text, command=command, bg=theme.PANEL_2,
            fg=color or theme.ACCENT, relief="flat", activebackground=theme.BORDER,
            font=theme.FONT_SMALL, padx=8, pady=5)
        button.pack(side="left", padx=3, pady=3)
        return button

    def _entry(self, parent, label, variable, column, width=26, secret=False):
        tk.Label(parent, text=label, bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).grid(row=0, column=column, sticky="w", padx=4)
        entry = tk.Entry(parent, textvariable=variable, width=width, show="●" if secret else "",
                         bg=theme.PANEL_2, fg=theme.TEXT, insertbackground=theme.TEXT,
                         relief="flat", font=theme.FONT_SMALL)
        entry.grid(row=1, column=column, sticky="ew", padx=4, pady=(2, 5))
        parent.columnconfigure(column, weight=1)
        return entry

    def build(self, parent):
        self.parent = parent
        ttk.Style(parent).map("AI.TCombobox",
            fieldbackground=[("readonly",theme.PANEL_2)], foreground=[("readonly",theme.TEXT)],
            selectbackground=[("readonly",theme.PANEL_2)], selectforeground=[("readonly",theme.TEXT)])
        # 只保留一个输入项：DeepSeek API Key。文本/看图/语音识别的地址与模型全部内置。
        self.api_key = tk.StringVar(value=os.environ.get("DEEPSEEK_API_KEY", ""))
        panel = tk.Frame(parent, bg=theme.PANEL, padx=7, pady=5)
        panel.pack(fill="x", padx=5, pady=4)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        tk.Label(row, text="DeepSeek API Key", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=4)
        tk.Entry(row, textvariable=self.api_key, show="●", bg=theme.PANEL_2, fg=theme.TEXT,
                 insertbackground=theme.TEXT, relief="flat", font=theme.FONT_SMALL).pack(
                     side="left", fill="x", expand=True, padx=4, ipady=4)
        self.btn_connect = self._button(row, "测试连接并启用", self.test_connection)
        tk.Label(panel, text="只填 DeepSeek API Key：测试连接成功后，文本对话、看图（deepseek-flash）和语音识别（/v1/tools/asr）统一使用它；Key 仅本次使用，不保存、不写日志。",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                 anchor="w", justify="left", wraplength=900).pack(fill="x", padx=4, pady=(2, 0))
        split = ttk.Panedwindow(parent,orient="horizontal")
        split.pack(fill="both",expand=True,padx=5,pady=3)
        left = tk.Frame(split,bg=theme.PANEL,padx=7,pady=5)
        right = tk.Frame(split,bg=theme.BG)
        split.add(left,weight=3);split.add(right,weight=3)
        self.peer = tk.Label(left,text="",bg=theme.PANEL,fg=theme.ACCENT,font=theme.FONT_SMALL,anchor="w")
        self.peer.pack(side="top",fill="x")
        # 底部输入区先按 side="bottom" 由下往上打包，窗口再小也不会被裁掉；
        # 对话记录最后打包并 expand，占满中间剩余空间。
        tk.Label(left,text="录音最长15秒，转写后自动发送；支持多轮对话，断线、改配置或点「清空对话」会清空上下文。\n"
            "支持前后/平移/转向、云台和夹爪；还可先看图、测雷达、显示表情/字幕、查电量和夹爪状态再动作（这些工具不移动底盘）。",
            bg=theme.PANEL,fg=theme.TEXT_DIM,font=theme.FONT_SMALL,justify="left",wraplength=510).pack(side="bottom",fill="x",pady=(2,0))
        self.status = tk.Label(left,text=self._status,bg=theme.PANEL,fg=theme.ACCENT,font=theme.FONT_SMALL,
                               justify="left",anchor="w",wraplength=510)
        self.status.pack(side="bottom",fill="x",pady=(2,2))
        self.speak_reply = tk.BooleanVar(value=False)
        tk.Checkbutton(left,text="语音播报 AI 回复（本机扬声器）",variable=self.speak_reply,
            command=self._speech_toggled,bg=theme.PANEL,fg=theme.TEXT_DIM,selectcolor=theme.BG,
            activebackground=theme.PANEL,activeforeground=theme.TEXT,
            font=theme.FONT_SMALL).pack(side="bottom",anchor="w")
        row = tk.Frame(left,bg=theme.PANEL);row.pack(side="bottom",fill="x")
        self._button(row,"系统语音输入（Win+H）",self.system_dictation)
        self.btn_record = self._button(row,"录音并执行",self.toggle_recording)
        self._button(row,"取消 AI 请求",self.stop_all,theme.WARN)
        self._button(row,"清空对话",self.clear_conversation)
        row = tk.Frame(left,bg=theme.PANEL);row.pack(side="bottom",fill="x")
        self.btn_send = self._button(row,"发送并执行",lambda:self.submit_command(True),theme.OK)
        self.btn_plan = self._button(row,"仅生成动作",lambda:self.submit_command(False))
        self.btn_execute = self._button(row,"执行已生成动作",self.execute_plan)
        self.btn_stop = self._button(row,"■ 停止全部",self.ctx.stop_all_motion,theme.ERR)
        self.command = tk.Text(left,height=3,bg=theme.BG,fg=theme.TEXT,insertbackground=theme.TEXT,
                               relief="flat",font=theme.FONT,wrap="word")
        self.command.pack(side="bottom",fill="x",pady=3)
        self.command.bind("<Control-Return>",lambda event:self.submit_command(True) or "break")
        # 历史指令栏：固定单行高度、不随内容增高；按钮超宽就裁剪或隐藏，绝不换行。
        self.history_row = tk.Frame(left,bg=theme.PANEL,height=HISTORY_ROW_HEIGHT)
        self.history_row.pack(side="bottom",fill="x")
        self.history_row.pack_propagate(False)
        self.history_row.bind("<Configure>",self._history_resized)
        self.history_buttons = []
        self._render_history()
        tk.Label(left,text="输入指令，例如：前进1秒，然后右转1秒；也可以问：前面有人吗、离障碍多远。",
                 bg=theme.PANEL,fg=theme.TEXT_DIM,font=theme.FONT_SMALL,anchor="w",wraplength=500).pack(side="bottom",fill="x",pady=(2,2))
        # 对话记录放中间并占满：多轮对话一眼能看到。
        result_frame = tk.Frame(left,bg=theme.BG);result_frame.pack(side="top",fill="both",expand=True,pady=(4,2))
        self.result = tk.Text(result_frame,height=14,bg=theme.BG,fg=theme.TEXT,relief="flat",
                              font=theme.FONT_SMALL,wrap="word",state="disabled")
        scroll = ttk.Scrollbar(result_frame,command=self.result.yview)
        scroll.pack(side="right",fill="y");self.result.pack(side="left",fill="both",expand=True)
        self.result.config(yscrollcommand=scroll.set)
        self.cam = VehicleVideo(right,self.ctx)
        self.cam.pack(fill="both",expand=True)
        self.api_key.trace_add("write",self._configuration_changed)

    def _configuration_changed(self,*_args):
        # 改配置等同换上下文：清掉之前的对话，避免把旧 Key 的问答带进新配置。
        self._clear_conversation()
        if not self.closed and (self.busy or self._recording or self.motion_active or self._plan is not None):
            self.stop_all()
            self._set_status("API 配置已更改，旧请求与动作已取消，请重新发送。")

    # ---------- 多轮对话上下文 ----------
    def _clear_conversation(self):
        self._conversation = []
        self._pending_text = None

    def clear_conversation(self):
        """按钮「清空对话」：清掉多轮上下文与结果框；历史输入栏保留。"""
        if self.closed: return
        if self.busy or self._recording or self.runner.motion_active:
            self.stop_all()          # 在途请求/动作一并取消，避免清空后又冒出旧回复
        self._clear_conversation()
        self._history = []
        self._speech.stop()
        self._set_status("对话已清空，下一条指令将开始新对话。")

    def _remember_turn(self, user_text, reply):
        self._conversation = remember_turn(self._conversation, user_text, reply)

    def _safe(self, text):
        text = str(text)
        variable = getattr(self,"api_key",None)
        key = variable.get() if variable is not None else ""
        if key:
            text = text.replace(key,"[已隐藏]")
        return text[:16000]

    def _append(self, label, text):
        self._history.append(label + "：" + self._safe(text))
        self._history = self._history[-50:]
        self._dirty = True

    def _set_status(self,text):
        self._status = self._safe(text)
        self._dirty = True

    def _settings(self):
        return AISettings(DEEPSEEK_BASE_URL,DEEPSEEK_MODEL,self.api_key.get().strip())

    def _vision_settings(self):
        """看图用同一把 DeepSeek Key 与 deepseek-flash；Key 为空时返回 None。"""
        key = self.api_key.get().strip()
        if not key:
            return None
        return AISettings(DEEPSEEK_BASE_URL,DEEPSEEK_MODEL,key)

    def _can_request(self):
        if self.closed or self.busy or self.runner.motion_active or self._recording:
            self._set_status("请先等待当前任务完成，或点击停止/取消。")
            return False
        return True

    def _new_request(self):
        self._cancel.set()
        self._speech.stop()          # 新请求开始时打断上一条回复的播报
        self._generation += 1
        self._cancel = threading.Event()
        self.busy = True
        self._request_vehicle = self.ctx.active_vehicle_id
        self._plan = self._plan_identity = None
        self._dirty = True
        return self._generation,self._cancel

    def _launch(self,kind,work,extra=None):
        generation = self._generation
        def worker():
            try:
                value,error = work(),None
            except Exception as exc:
                value,error = None,str(exc)
            self._events.put((generation,kind,(value,extra),error))
        threading.Thread(target=worker,name="ai-"+kind,daemon=True).start()

    def _enable_deepseek(self):
        """连接测试通过后：把文本/看图/语音的固定配置落盘（不含 Key），并提示已启用。"""
        try:
            save_preferences(PREFERENCES,dict(provider="DeepSeek",base_url=DEEPSEEK_BASE_URL,
                model=DEEPSEEK_MODEL,vision_model=DEEPSEEK_MODEL,
                asr_mode="deepseek",asr_base_url=DEEPSEEK_BASE_URL,asr_model=DEEPSEEK_ASR_MODEL))
        except (OSError,ValueError):
            pass
        self._set_status("API 已连接：文本对话、看图与语音识别都将使用这个 DeepSeek Key。")

    def test_connection(self):
        if not self._can_request():return
        try:client=AIClient(self._settings())
        except ValueError as exc:self._set_status(str(exc));return
        self._new_request();self._set_status("正在测试 DeepSeek API 连接…")
        self._launch("test",client.check_connection)

    def recall_command(self, text):
        """点历史按钮：把这条指令填回输入框，不自动发送，避免误触发动作。"""
        if self.closed: return
        self.command.delete("1.0","end");self.command.insert("1.0",text)
        self.command.focus_set()
        self._set_status("已填入历史指令，可修改后发送。")

    def _remember_command(self, text):
        """记下刚提交的指令；重复的移到最前，只保留最近若干条。"""
        text = text.strip()
        if not text: return
        if text in self._recent_commands:
            self._recent_commands.remove(text)
        self._recent_commands.append(text)
        del self._recent_commands[:-HISTORY_SIZE]
        self._render_history()

    def _history_resized(self, event):
        if abs(event.width - self._history_width) < 2: return
        self._history_width = event.width
        self._render_history()

    def _render_history(self):
        """重画历史按钮。只创建一行按钮：放不下的直接不显示，绝不折到第二行。"""
        row = self.history_row
        for child in row.winfo_children(): child.destroy()
        self.history_buttons = []
        if not self._recent_commands:
            tk.Label(row,text="发送过的指令会显示在这里，点一下可填回输入框。",
                     bg=theme.PANEL,fg=theme.TEXT_DIM,font=theme.FONT_SMALL).pack(side="left",padx=3)
            return
        width = row.winfo_width()
        if width <= 1: width = 420
        measure = tkfont.Font(font=theme.FONT_SMALL).measure
        used = 0
        for text in reversed(self._recent_commands):
            if len(self.history_buttons) >= HISTORY_MAX_SHOWN: break
            label = " ".join(text.split())
            if len(label) > HISTORY_LABEL_CHARS:
                label = label[:HISTORY_LABEL_CHARS] + "…"
            need = measure(label) + 22            # padx=8*2 + 间距 3*2
            if used + need > width: break
            used += need
            # 只回填不发送，所以忙时也保持可点；能否发送仍由 submit_command 把关。
            self.history_buttons.append(
                self._button(row,label,lambda t=text:self.recall_command(t)))

    def submit_command(self,execute=True,text=None):
        text = (self.command.get("1.0","end").strip() if text is None else text.strip())
        if text.lower().strip("。！! ") in STOP_WORDS:
            self.ctx.stop_all_motion()
            return
        if not text:self._set_status("请输入文字指令或使用语音输入。 ");return
        if not self._can_request():return
        if execute and self.motion_in_use_here():
            self._set_status("其他功能正在执行动作，请先停止后再发送 AI 控制。 ");return
        if execute and (not self.ctx.state.get("ws_connected") or not self.ctx.state.get("cam_connected")):
            self._set_status("请先连接小车并等待实时画面；离线时可用“仅生成动作”。");return
        try:
            client=AIClient(self._settings())
            vision=self._vision_settings()
            prompt=build_system_prompt(self.task_config(),tools=tool_catalog_text(),rounds=TOOL_ROUNDS)
        except (ValueError,TypeError) as exc:self._set_status(str(exc));return
        self._new_request();cancel=self._cancel
        vehicle=self._request_vehicle
        planner=ToolCallingPlanner(client,self._toolbox(vehicle,vision),max_rounds=TOOL_ROUNDS,
                                   notify=lambda note:self._note(note,vehicle))
        # 后台线程不能读 Tk 变量/可变列表：提交时在界面线程取一份上下文快照。
        history=tuple(self._conversation)
        cfg=self.ctx.config_for(vehicle)
        self._pending_text=text
        self._remember_command(text)
        self._append("你",text);self._set_status("正在理解指令并生成动作…")
        def work():
            # 模型格式/参数不合规时，带着校验错误让它自己改一次，而不是直接放弃执行。
            raw=planner.plan(text,prompt,cancel_event=cancel,history=history,
                             validate=lambda reply:parse_plan(reply,cfg))
            return raw,tuple(planner.trace)
        self._launch("plan",work,execute)

    # ---------- 只读/表达工具：表情、字幕、画面、雷达、电量与舵机（都不动底盘）----------
    def monitor_for(self,vehicle_id):
        """该车专属的雷达快照容器；切车后各自保留自己的最新帧。"""
        vid=vehicle_id or self.ctx.active_vehicle_id or ""
        monitor=self._monitors.get(vid)
        if monitor is None:
            monitor=self._monitors[vid]=LaserMonitor()
        return monitor

    def ros_subscriptions(self):
        # 与巡航共用同一条实时通路；AI 只读快照，不绘制、不进界面队列。
        return {"/scan_raw":100}

    def realtime_ros_handlers_for(self,vehicle_id):
        return {"/scan_raw":self.monitor_for(vehicle_id).update}

    def reset_realtime_ros_for(self,vehicle_id):
        monitor=self._monitors.get(vehicle_id)
        if monitor is not None: monitor.reset()

    def _toolbox(self,vehicle_id,vision=None):
        """把三个工具接到这台车的实际通路上。

        发布表情走 rosbridge；雷达读上面那份快照；画面直接向车端
        web_video_server 取一帧快照，不复用界面解码队列。

        ``vision`` 是提交指令时在界面线程取好的视觉模型配置（None 表示未配置）。
        工具在后台线程执行，不能再读 Tk 变量。
        """
        bridge=self.ctx.bridge_for(vehicle_id)
        config=self.ctx.config_for(vehicle_id)
        car=config.get("car") or {}
        topic=(config.get("camera") or {}).get("default_topic","/image_raw")
        monitor=self.monitor_for(vehicle_id)   # 在界面线程先建好，回调已有绑定的那一份
        def publish_emotion(emotion,seconds):
            advertise=getattr(bridge,"advertise",None)
            if callable(advertise):
                try: advertise(EMOTION_TOPIC,EMOTION_TYPE)
                except Exception: pass
            payload={"emotion":emotion,"duration_seconds":float(seconds),"loop_count":1}
            return bridge.publish(EMOTION_TOPIC,{"data":json.dumps(payload,ensure_ascii=False)})
        def snapshot():
            # 先看配置再取流：没有视觉模型就不必去车端要这一帧。
            if vision is None:
                raise ToolError(NO_VISION)
            if not car.get("host"):
                raise ToolError("没有车辆地址，取不到画面")
            return fetch_snapshot(car["host"],int(car.get("http_port",8080) or 8080),topic)
        def describe(image,question,cancel_event):
            if vision is None:
                raise ToolError(NO_VISION)
            try:
                return AIClient(vision,VISION_TIMEOUT).describe_image(image,question,cancel_event=cancel_event)
            except AICancelled: raise
            except (AIError,ValueError) as exc:
                raise ToolError("视觉模型调用失败：%s"%exc) from None
        def publish_text(text,seconds):
            advertise=getattr(bridge,"advertise",None)
            if callable(advertise):
                try: advertise(TEXT_TOPIC,EMOTION_TYPE)
                except Exception: pass
            payload={"text":text,"duration_seconds":float(seconds),"role":"assistant"}
            return bridge.publish(TEXT_TOPIC,{"data":json.dumps(payload,ensure_ascii=False)})
        return _AIToolbox(publish_emotion=publish_emotion,publish_text=publish_text,
                          scan=monitor.snapshot,
                          snapshot=snapshot,describe=describe,
                          state=self.ctx.state_for(vehicle_id).snapshot,
                          config=config,log=self.ctx.log)

    def execute_plan(self):
        task = self._ai.peek(self.ctx.active_vehicle_id)
        if self.closed or self.busy or task is None or task.plan is None:
            self._set_status("请先生成有效动作。 ");return
        if task.plan_identity != self._car_identity():
            task.plan = task.plan_identity = None
            self._set_status("车辆或摄像头已更换，请重新生成动作。");return
        if not self._allowed():
            self._set_status("本页未激活，或其他功能正在使用小车。");return
        try:started=task.runner.start(task.plan)
        except (ValueError,TypeError) as exc:
            task.plan=None;self._set_status("动作未启动，请重新生成："+str(exc));return
        if started:
            self._set_status("AI 动作已启动；可随时点击停止全部。")
        else:self._set_status(task.runner.phase)

    def system_dictation(self):
        if self.closed:return
        self.command.focus_set()
        generation=self._generation
        def open_dictation():
            if self.closed or not self.active or generation!=self._generation or not widget_has_focus(self.command):return
            try:
                start_system_dictation()
                self._set_status("系统听写会输入到文本框；检查文字后点击发送。")
            except RuntimeError as exc:self._set_status(str(exc))
        self.ctx.root.after(150,open_dictation)

    def toggle_recording(self):
        if self._recording:
            if not self._voice_opening:self._end_recording()
            return
        if not self._can_request():return
        if self.motion_in_use_here():
            self._set_status("其他功能正在执行动作，请先停止后再录音控制。 ");return
        if not self.ctx.state.get("ws_connected") or not self.ctx.state.get("cam_connected"):
            self._set_status("请先连接小车并等待画面；离线时可使用系统听写和仅生成动作。");return
        try:
            settings=self._settings()
            self._asr_client = AIClient(settings)
        except ValueError as exc:self._set_status("语音识别配置："+str(exc));return
        self._new_request();self._recording=self._voice_opening=True
        self._asr_model,self._asr_mode=DEEPSEEK_ASR_MODEL,"deepseek"
        recorder = MicrophoneRecorder();self._recorder=recorder;cancel=self._cancel
        def start():
            recorder.start()
            if cancel.is_set():recorder.cancel()
        self._set_status("正在打开电脑默认麦克风…")
        self._launch("record",start)

    def _end_recording(self):
        recorder,client=self._recorder,self._asr_client
        self._recording=False;self._voice_opening=False;self.busy=True
        cancel,model,mode=self._cancel,self._asr_model,self._asr_mode
        self._set_status("正在结束录音并转写…")
        def transcribe():
            audio=recorder.stop()
            if cancel.is_set():return ""
            return client.transcribe(audio,model,mode=mode,cancel_event=cancel)
        self._launch("transcribe",transcribe)

    def on_background_tick(self, st):
        if self.closed:return
        vid=self.ctx.active_vehicle_id
        identity=self._car_identity(vid)
        if vid != self._identity_vid:
            # 换了一台车：只换界面上下文。每台车的计划与动作留在它自己那边，
            # 另一台车正在执行的 AI 动作继续跑完。
            self._identity_vid,self._identity=vid,identity
            self._was_connected=bool(st.get("ws_connected"))
            self._dirty=True
        elif identity != self._identity:
            # 同一台车的连接/相机/标定换了：只作废这一台车的计划与动作，上下文也清掉。
            self._identity=identity
            self._clear_conversation()
            self._drop_vehicle(vid,cancel_request=True)
            self._dirty=True
        connected=bool(st.get("ws_connected"))
        if self._was_connected and not connected:
            self._drop_vehicle(vid,cancel_request=True)
            self._clear_conversation()
            self._append("系统","连接已断开，对话上下文已清空。")
            self._dirty=True
        self._was_connected=connected
        task=self._ai.peek(vid)
        if task is not None and task.active() and not connected:
            self._drop_vehicle(vid,cancel_request=True)
        while True:
            try:generation,kind,data,error=self._events.get_nowait()
            except queue.Empty:break
            if generation is not None and generation != self._generation:continue
            if kind=="runner":
                text,target=data
                if target == self.ctx.active_vehicle_id:self._set_status(text)
                continue
            self.busy=False
            if error:
                self._pending_text=None
                self._set_status("AI 操作失败："+error);self._append("错误",error)
                if kind in ("record","transcribe"):
                    self._recording=self._voice_opening=False
                    self._cancel_recording()
                continue
            value,extra=data
            if kind=="test":
                self._enable_deepseek();self._append("连接测试",value)
            elif kind=="plan":
                target=self._request_vehicle if self._request_vehicle is not None else self.ctx.active_vehicle_id
                raw,trace=value if isinstance(value,tuple) else (value,())
                try:plan=parse_plan(raw,self.ctx.config_for(target))
                except (ValueError,TypeError) as exc:
                    self._pending_text=None
                    self._set_status("动作未执行："+str(exc));self._append("动作校验",str(exc));continue
                # 只把「用户原话 + AI 回复」记进上下文，工具细节不入长期记忆。
                # 有动作时把上一轮动作摘要一起记下：用户说「再来一次」时模型才知道
                # 该重复什么，而不是凭印象回答“已经做过了”。
                user_text,self._pending_text=self._pending_text,None
                if user_text:
                    reply=plan.response if not plan.actions else (
                        plan.response+"\n上轮动作："+plan.summary.replace("\n","；"))
                    self._remember_turn(user_text,reply)
                # 计划写到它所属的车，而不是「收到回复时正被选中的车」。
                owner=self._ai.get(target)
                owner.plan,owner.plan_identity=plan,self._car_identity(target)
                if target != self.ctx.active_vehicle_id:
                    continue
                for line in trace:self._append("工具",line)
                self._append("AI",plan.response+"\n"+plan.summary)
                if self.speak_reply.get():
                    self._speech.speak(plan.response)
                failed=next((line.split("→",1)[1].strip() for line in trace if "→ 失败：" in line),"")
                if failed.startswith("失败："): failed=failed[3:].strip()
                if plan.actions:
                    self._set_status("动作已生成。")
                elif failed:
                    # 模型常把工具失败概括成一句空话；状态栏直接给出真实原因，方便排查。
                    self._set_status("工具调用失败："+failed[:120])
                else:
                    self._set_status("AI 只回复了文字，没有生成动作；若这是动作指令，请把动作和时长说得更具体后重发。")
                if extra and plan.actions:self.execute_plan()
            elif kind=="record":
                self._voice_opening=False;self._set_status("正在录音（最长15秒）；再次点击结束并执行。")
            elif kind=="transcribe":
                self._recorder=None
                if value:
                    self._append("语音识别",value)
                    self._voice_text=value
                    self.submit_command(True,text=value)
        if self._recording and not self._voice_opening and self._recorder and not self._recorder.recording:
            self._end_recording()

    def on_tick(self,st):
        if self.closed:return
        self.peer.config(text="当前车：%s · %s"%(self.task_config()['car'].get('profile_id',''),self.task_config()['car'].get('host','')))
        if hasattr(self,"_voice_text"):
            self.command.delete("1.0","end");self.command.insert("1.0",self._voice_text);del self._voice_text
        if self._dirty:
            self.status.config(text=self._status)
            self.result.config(state="normal");self.result.delete("1.0","end")
            self.result.insert("1.0","\n\n".join(self._history));self.result.see("end");self.result.config(state="disabled")
            busy=self.busy or self.runner.motion_active or self._recording
            for button in (self.btn_send,self.btn_plan,self.btn_connect):button.config(state="disabled" if busy else "normal")
            self.btn_execute.config(state="normal" if self._plan and not busy else "disabled")
            self.btn_record.config(text="麦克风打开中…" if self._voice_opening else "结束录音并执行" if self._recording else "录音并执行",
                                   state="disabled" if self._voice_opening or self.busy and not self._recording or self.runner.motion_active else "normal")
            self._dirty=False
        self.cam.on_tick(st)

    def _cancel_recording(self):
        recorder,self._recorder=self._recorder,None
        if recorder:threading.Thread(target=recorder.cancel,name="ai-audio-cancel",daemon=True).start()

    def _speech_toggled(self):
        """开关本机播报：关掉时立刻停声；系统不支持时提示一次。"""
        if not self.speak_reply.get():
            self._speech.stop()
        elif not self._speech.supported():
            self._set_status("当前系统不支持本机播报（仅支持 Windows 自带语音）。")

    def stop_all(self):
        """停所有车的 AI 请求与动作（顶部「停止全部」、离开本页、关闭程序）。"""
        self._cancel.set();self._generation+=1
        self._speech.stop()
        self.busy=False;self._recording=self._voice_opening=False
        self._cancel_recording()
        super().stop_all()
        self._set_status("AI 请求与动作已取消；新指令需重新发送。")

    def stop_current(self, vehicle_id=None):
        """只停这一台车；别的车正在执行的 AI 动作继续。"""
        vid=vehicle_id if vehicle_id is not None else self.ctx.active_vehicle_id
        self._drop_vehicle(vid,cancel_request=True)

    def on_activate(self):
        self.active=True;self._permit.set()

    def on_deactivate(self):
        self.active=False;self._permit.clear();self.stop_all()

    def on_vehicle_change(self):
        """切车只换界面上下文：另一台车的计划与动作留在它自己那边。"""
        self._identity_vid=self.ctx.active_vehicle_id
        self._identity=self._car_identity()
        self._was_connected=bool(self.ctx.state.get("ws_connected"))
        self._dirty=True

    def on_close(self):
        self.closed=True;self._permit.clear();self.stop_all();self._speech.close();self._ai.close()
        self.api_key.set("")
        self.cam.on_close()
