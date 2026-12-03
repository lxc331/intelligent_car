"""API text/voice commands, coordinated through the existing motion controls."""
import json
import os
from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import ttk

from carapp.config import APP_DIR
from carapp.core.ai_actions import AIActionRunner, build_system_prompt, parse_plan
from carapp.core.ai_client import AICancelled, AIClient, AIError, AISettings, load_preferences, save_preferences
from carapp.core.ai_session import AIToolbox, ToolCallingPlanner
from carapp.core.ai_tools import ToolError, tool_catalog_text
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
EMOTION_TYPE = "std_msgs/msg/String"
NO_VISION = "没有配置视觉模型，看不到画面；请先在页面上填写视觉模型"
TOOL_ROUNDS = 2            # 一次指令里最多先看/先测两次，防止模型来回打转
VISION_TIMEOUT = 30
# 服务商 -> (Base URL, 文本模型, 视觉模型)；视觉模型留空表示该服务商不能看图。
PROVIDERS = {
    "DeepSeek": ("https://api.deepseek.com", "deepseek-flash", ""),
    "通义千问": ("https://dashscope.aliyuncs.com/compatible-mode/v1", "qwen-plus", "qwen-vl-plus"),
    "自定义兼容接口": ("", "", ""),
}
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
        # 雷达按车各存一份最新帧：AI 只读快照，不绘制、不进界面队列。
        self._monitors = {}
        self._history = []
        self._dirty = True
        self._status = "填写 API Key 后连接测试；可发送文字，或使用系统听写。"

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
        try:
            prefs = load_preferences(PREFERENCES)
        except (ValueError, OSError):
            prefs = {}
        self.provider = tk.StringVar(value=prefs.get("provider", "DeepSeek"))
        default_base,default_model,default_vision=PROVIDERS.get(self.provider.get(),("","",""))
        self.base_url = tk.StringVar(value=prefs.get("base_url", default_base))
        self.model = tk.StringVar(value=prefs.get("model", default_model))
        self.vision_model = tk.StringVar(value=prefs.get("vision_model", default_vision))
        self.api_key = tk.StringVar(value=os.environ.get("DEEPSEEK_API_KEY", "") if self.provider.get()=="DeepSeek" else "")
        self.asr_mode = tk.StringVar(value=prefs.get("asr_mode", "dashscope"))
        self.asr_url = tk.StringVar(value=prefs.get("asr_base_url", "https://dashscope.aliyuncs.com/compatible-mode/v1"))
        self.asr_model = tk.StringVar(value=prefs.get("asr_model", "qwen3-asr-flash"))
        self.asr_key = tk.StringVar()
        self.cloud_voice = tk.BooleanVar(value=False)
        panel = tk.Frame(parent, bg=theme.PANEL, padx=7, pady=5)
        panel.pack(fill="x", padx=5, pady=4)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        self._entry(row, "模型名称", self.model, 1, 22)
        self._entry(row, "API Key（仅本次使用）", self.api_key, 2, 34, True)
        tk.Label(row, text="服务商", bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL).grid(row=0,column=0,sticky="w",padx=4)
        selector = ttk.Combobox(row, textvariable=self.provider, values=list(PROVIDERS), state="readonly", width=20,style="AI.TCombobox")
        selector.grid(row=1,column=0,sticky="ew",padx=4,pady=(2,5))
        selector.bind("<<ComboboxSelected>>", self._provider_changed)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        tk.Label(row, text="Base URL", bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL).pack(side="left",padx=4)
        tk.Entry(row, textvariable=self.base_url, bg=theme.PANEL_2, fg=theme.TEXT,
                 insertbackground=theme.TEXT, relief="flat",font=theme.FONT_SMALL).pack(side="left",fill="x",expand=True,padx=4,ipady=4)
        self.btn_connect = self._button(row, "连接测试", self.test_connection)
        self._button(row, "保存地址与模型", self.save_settings)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        self._entry(row, "视觉模型（留空则不能看图）", self.vision_model, 0, 26)
        tk.Label(row, text="与上面的 Base URL / API Key 共用；DeepSeek 没有图像接口，可改填通义 qwen-vl-plus。",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                 anchor="w", justify="left").grid(row=1, column=1, sticky="w", padx=(10, 4), pady=(2, 6))
        row.columnconfigure(1, weight=1)
        tk.Checkbutton(panel, text="录音转写 API（独立语音服务，可选）", variable=self.cloud_voice,
            command=self._toggle_voice_config, bg=theme.PANEL, fg=theme.TEXT_DIM, selectcolor=theme.BG,
            activebackground=theme.PANEL, font=theme.FONT_SMALL).pack(anchor="w")
        self.asr_panel = tk.Frame(panel,bg=theme.PANEL)
        self._entry(self.asr_panel,"语音 Base URL",self.asr_url,0,35)
        self._entry(self.asr_panel,"语音模型",self.asr_model,1,22)
        self._entry(self.asr_panel,"语音 API Key（独立填写）",self.asr_key,2,26,True)
        ttk.Combobox(self.asr_panel,textvariable=self.asr_mode,values=("dashscope","openai"),state="readonly",width=12,style="AI.TCombobox").grid(row=2,column=0,sticky="w",padx=4)
        tk.Label(self.asr_panel,text="dashscope：千问语音；openai：兼容音频转写接口。语音 Key 不会自动沿用 DeepSeek Key。",
                 bg=theme.PANEL,fg=theme.TEXT_DIM,font=theme.FONT_SMALL).grid(row=2,column=1,columnspan=2,sticky="w")
        split = ttk.Panedwindow(parent,orient="horizontal")
        split.pack(fill="both",expand=True,padx=5,pady=3)
        left = tk.Frame(split,bg=theme.PANEL,padx=7,pady=5)
        right = tk.Frame(split,bg=theme.BG)
        split.add(left,weight=3);split.add(right,weight=3)
        self.peer = tk.Label(left,text="",bg=theme.PANEL,fg=theme.ACCENT,font=theme.FONT_SMALL,anchor="w")
        self.peer.pack(fill="x")
        tk.Label(left,text="输入指令，例如：前进1秒，然后右转1秒，最后张开夹爪；"
                 "也可以问：前面有人吗、离障碍多远、做个开心的表情。",
                 bg=theme.PANEL,fg=theme.TEXT_DIM,font=theme.FONT_SMALL,anchor="w",wraplength=500).pack(fill="x",pady=4)
        self.command = tk.Text(left,height=4,bg=theme.BG,fg=theme.TEXT,insertbackground=theme.TEXT,
                               relief="flat",font=theme.FONT,wrap="word")
        self.command.pack(fill="x",pady=3)
        self.command.bind("<Control-Return>",lambda event:self.submit_command(True) or "break")
        row = tk.Frame(left,bg=theme.PANEL);row.pack(fill="x")
        self.btn_send = self._button(row,"发送并执行",lambda:self.submit_command(True),theme.OK)
        self.btn_plan = self._button(row,"仅生成动作",lambda:self.submit_command(False))
        self.btn_execute = self._button(row,"执行已生成动作",self.execute_plan)
        self.btn_stop = self._button(row,"■ 停止全部",self.ctx.stop_all_motion,theme.ERR)
        row = tk.Frame(left,bg=theme.PANEL);row.pack(fill="x")
        self._button(row,"系统语音输入（Win+H）",self.system_dictation)
        self.btn_record = self._button(row,"录音并执行",self.toggle_recording)
        self._button(row,"取消 AI 请求",self.stop_all,theme.WARN)
        tk.Label(left,text="系统听写会填入文本，点击发送后执行。录音按钮需配置独立语音 API；最长15秒。\n"
            "支持前后/平移/转向、云台和夹爪动作；距离与角度按速度时间估算。\n"
            "还可先看图、测雷达、显示表情再动作：三个工具都不移动底盘，需要「视觉模型」有值才能看图。\n"
            "切页、失焦或断线会取消 AI 任务。",
            bg=theme.PANEL,fg=theme.TEXT_DIM,font=theme.FONT_SMALL,justify="left",wraplength=510).pack(fill="x",pady=4)
        self.status = tk.Label(left,text=self._status,bg=theme.PANEL,fg=theme.ACCENT,font=theme.FONT_SMALL,
                               justify="left",anchor="w",wraplength=510)
        self.status.pack(fill="x",pady=4)
        result_frame = tk.Frame(left,bg=theme.BG);result_frame.pack(fill="both",expand=True)
        self.result = tk.Text(result_frame,height=8,bg=theme.BG,fg=theme.TEXT,relief="flat",
                              font=theme.FONT_SMALL,wrap="word",state="disabled")
        scroll = ttk.Scrollbar(result_frame,command=self.result.yview)
        scroll.pack(side="right",fill="y");self.result.pack(side="left",fill="both",expand=True)
        self.result.config(yscrollcommand=scroll.set)
        self.cam = VehicleVideo(right,self.ctx)
        self.cam.pack(fill="both",expand=True)
        for variable in (self.provider,self.base_url,self.model,self.vision_model,self.api_key,
                         self.asr_mode,self.asr_url,self.asr_model,self.asr_key):
            variable.trace_add("write",self._configuration_changed)

    def _configuration_changed(self,*_args):
        if not self.closed and (self.busy or self._recording or self.motion_active or self._plan is not None):
            self.stop_all()
            self._set_status("API 配置已更改，旧请求与动作已取消，请重新发送。")

    def _safe(self, text):
        text = str(text)
        for name in ("api_key", "asr_key"):
            variable = getattr(self,name,None)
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

    def _provider_changed(self,_event=None):
        self.stop_all()
        base,model,vision = PROVIDERS.get(self.provider.get(),("","",""))
        self.base_url.set(base);self.model.set(model);self.api_key.set("")
        self.vision_model.set(vision)

    def _toggle_voice_config(self):
        if self.cloud_voice.get():
            self.asr_panel.pack(fill="x",pady=3)
        else:
            self.asr_panel.pack_forget()

    def save_settings(self):
        try:
            save_preferences(PREFERENCES,dict(provider=self.provider.get(),base_url=self.base_url.get(),model=self.model.get(),
                vision_model=self.vision_model.get(),
                asr_base_url=self.asr_url.get(),asr_model=self.asr_model.get(),asr_mode=self.asr_mode.get()))
            self._set_status("已保存地址与模型；API Key 不写入配置或日志。")
        except (OSError,ValueError) as exc:
            self._set_status("保存失败："+str(exc))

    def _settings(self):
        return AISettings(self.base_url.get().strip(),self.model.get().strip(),self.api_key.get().strip())

    def _vision_settings(self):
        """看图用的模型配置；没填视觉模型就返回 None（工具会说明原因）。"""
        model = self.vision_model.get().strip()
        if not model:
            return None
        return AISettings(self.base_url.get().strip(), model, self.api_key.get().strip())

    def _can_request(self):
        if self.closed or self.busy or self.runner.motion_active or self._recording:
            self._set_status("请先等待当前任务完成，或点击停止/取消。")
            return False
        return True

    def _new_request(self):
        self._cancel.set()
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

    def test_connection(self):
        if not self._can_request():return
        try:client=AIClient(self._settings())
        except ValueError as exc:self._set_status(str(exc));return
        self._new_request();self._set_status("正在测试 API 连接…")
        self._launch("test",client.check_connection)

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
        self._append("你",text);self._set_status("正在理解指令并生成动作…")
        def work():
            raw=planner.plan(text,prompt,cancel_event=cancel)
            return raw,tuple(planner.trace)
        self._launch("plan",work,execute)

    # ---------- 只读/表达工具：表情、画面、雷达（都不动底盘）----------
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
        return AIToolbox(publish_emotion=publish_emotion,
                         scan=monitor.snapshot,
                         snapshot=snapshot,describe=describe,log=self.ctx.log)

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
        if not self.cloud_voice.get():
            self._set_status("请展开并填写录音转写 API，或使用系统语音输入。 ");return
        if self.motion_in_use_here():
            self._set_status("其他功能正在执行动作，请先停止后再录音控制。 ");return
        if not self.ctx.state.get("ws_connected") or not self.ctx.state.get("cam_connected"):
            self._set_status("请先连接小车并等待画面；离线时可使用系统听写和仅生成动作。");return
        try:
            self._settings()
            settings=AISettings(self.asr_url.get().strip(),self.asr_model.get().strip(),self.asr_key.get().strip())
            self._asr_client = AIClient(settings)
        except ValueError as exc:self._set_status("语音配置："+str(exc));return
        self._new_request();self._recording=self._voice_opening=True
        self._asr_model,self._asr_mode=self.asr_model.get().strip(),self.asr_mode.get()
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
            # 同一台车的连接/相机/标定换了：只作废这一台车的计划与动作。
            self._identity=identity
            self._drop_vehicle(vid,cancel_request=True)
            self._dirty=True
        connected=bool(st.get("ws_connected"))
        if self._was_connected and not connected:
            self._drop_vehicle(vid,cancel_request=True)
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
                self._set_status("AI 操作失败："+error);self._append("错误",error)
                if kind in ("record","transcribe"):
                    self._recording=self._voice_opening=False
                    self._cancel_recording()
                continue
            value,extra=data
            if kind=="test":self._set_status("API 已连接，可发送指令。");self._append("连接测试",value)
            elif kind=="plan":
                target=self._request_vehicle if self._request_vehicle is not None else self.ctx.active_vehicle_id
                raw,trace=value if isinstance(value,tuple) else (value,())
                try:plan=parse_plan(raw,self.ctx.config_for(target))
                except (ValueError,TypeError) as exc:
                    self._set_status("动作未执行："+str(exc));self._append("动作校验",str(exc));continue
                # 计划写到它所属的车，而不是「收到回复时正被选中的车」。
                owner=self._ai.get(target)
                owner.plan,owner.plan_identity=plan,self._car_identity(target)
                if target != self.ctx.active_vehicle_id:
                    continue
                for line in trace:self._append("工具",line)
                self._append("AI",plan.response+"\n"+plan.summary)
                self._set_status("动作已生成。" if plan.actions else "AI 回复完成，无可执行动作。")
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

    def stop_all(self):
        """停所有车的 AI 请求与动作（顶部「停止全部」、离开本页、关闭程序）。"""
        self._cancel.set();self._generation+=1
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
        self.closed=True;self._permit.clear();self.stop_all();self._ai.close()
        self.api_key.set("");self.asr_key.set("")
        self.cam.on_close()
