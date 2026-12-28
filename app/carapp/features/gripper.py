# -*- coding: utf-8 -*-
"""功能：夹取（含底盘配合 + 底部实时画面）。

页面结构：
    上排  车轮 | 夹取动作
    下排  预设姿态 / 一键序列 | 视觉追踪夹取
    右侧  四路舵机滑杆微调
    底部  实时画面（CameraPanel），边夹边看

所有指令：
    舵机 → /ros_robot_controller/pwm_servo/set_state
    车轮 → /controller/cmd_vel   (geometry_msgs/Twist)
与在车上直接 ros2 topic pub 等价，不往车上写任何文件。
"""

import threading
import time
import tkinter as tk

from carapp.config import save_preferences
from carapp.core.motion_target import capture_target, target_is_current
from carapp.core.vehicle_tasks import VehicleTask
from carapp.features.base import Feature
from carapp.ui import theme
from carapp.ui.videoscreen import VehicleVideo
from carapp.ui.speedpicker import SpeedPicker
from carapp.features.tracking_pick import TrackingPickControls


class GripperTask(VehicleTask):
    """一台车的夹取动作状态：点动/序列/中止标志与当前运动线程。"""

    def __init__(self, feature, vehicle_id):
        self.feature = feature
        self.ctx = feature.ctx
        self.vehicle_id = vehicle_id
        self.busy = False          # 舵机动作 / 序列占用中
        self.abort = False         # 序列中断标志
        self.jog_evt = None        # 当前点动线程停止事件
        self.thread = None         # 当前运动线程
        self.target = ""           # 运动线程锁定的控制目标

    def active(self):
        return bool(self.busy or self.target
                    or (self.thread and self.thread.is_alive()))

    def stop(self):
        self.abort = True
        feature = self.feature
        if feature.tracking:
            feature.tracking.cancel(self.vehicle_id)
        feature.stop_wheels(self.vehicle_id)


class GripperFeature(Feature):
    key = "gripper"
    title = "夹取 + 实时画面"
    # 点动 / 一键夹取 / 视觉追踪按启动时的 vehicle_id 继续跑，切车不打断。
    keep_task_on_vehicle_change = True

    def __init__(self, ctx):
        super().__init__(ctx)
        self.sliders = {}
        self.var_labels = {}
        # 每台车一份动作状态：busy / abort / jog_evt / thread / target。
        # 旧实现是页面级单例：1 号车在执行动作时切到 2 号车，2 号车的手动
        # 移动会被 _busy 挡住，「中止」也只停 1 号车。
        self._gripper = self.tasks("gripper", lambda vid: GripperTask(self, vid))
        self.tracking = None
        self._layout_timer = None
        self._layout_closed = False
        self.custom_speed = None

    # ---------- 按车的动作状态 ----------
    def _task_for(self, vehicle_id=None):
        """按车取动作状态；registry 在首次使用时创建。"""
        registry = getattr(self, "_gripper", None)
        if registry is None:
            registry = self._gripper = self.tasks(
                "gripper", lambda vid: GripperTask(self, vid))
        return registry.get(vehicle_id)

    @property
    def _busy(self):
        return self._task_for().busy

    @_busy.setter
    def _busy(self, value):
        self._task_for().busy = bool(value)

    @property
    def _abort(self):
        return self._task_for().abort

    @_abort.setter
    def _abort(self, value):
        self._task_for().abort = bool(value)

    @property
    def _jog_evt(self):
        return self._task_for().jog_evt

    @_jog_evt.setter
    def _jog_evt(self, value):
        self._task_for().jog_evt = value

    @property
    def _motion_thread(self):
        return self._task_for().thread

    @_motion_thread.setter
    def _motion_thread(self, value):
        self._task_for().thread = value

    @property
    def _motion_target(self):
        return self._task_for().target

    @_motion_target.setter
    def _motion_target(self, value):
        self._task_for().target = value or ""

    @property
    def motion_vehicle_id(self):
        """兼容单值查询：优先当前车，否则任意一台在动的。"""
        ids = self.motion_vehicle_ids
        if not ids:
            return None
        active = getattr(self.ctx, "active_vehicle_id", "") or ""
        return active if active in ids else next(iter(ids))

    @property
    def task_vehicle_id(self):
        # 当前按钮、视觉准备与标定只使用选中车；后台动作已独立锁定 target。
        return getattr(self.ctx, "active_vehicle_id", "") or ""

    # ---------- 界面 ----------
    def build(self, parent):
        cfg = self.task_config()["servo"]
        self._shown_servo = cfg
        self._slider_widgets = {}
        self.ids = cfg["ids"]
        self.names = cfg["names"]
        self.limits = cfg["limits"]
        self.base_cfg = self.ctx.cfg.get("base", {})

        top = tk.Frame(parent, bg=theme.BG)
        top.pack(fill="x")

        left = tk.Frame(top, bg=theme.BG)
        left.pack(side="left", fill="both", expand=True)

        right = tk.Frame(top, bg=theme.BG, width=410)
        right.pack(side="right", fill="y", padx=(6, 0))
        right.pack_propagate(False)

        # 每个区块独立占一格；固定区块的请求宽度，让列宽由窗口分配。
        self.control_cells = []
        for column in range(2):
            left.columnconfigure(column, weight=1, uniform="control_columns")
        for row, column in ((0, 0), (0, 1), (1, 0), (1, 1)):
            cell = tk.Frame(left, bg=theme.BG, width=1, height=1)
            cell.grid(row=row, column=column, sticky="nsew")
            cell.pack_propagate(False)
            self.control_cells.append(cell)

        self._build_wheels(self.control_cells[0])
        self._build_actions(self.control_cells[1])
        self._build_presets(self.control_cells[2])
        self.tracking = TrackingPickControls(self.control_cells[3], self)
        self._control_rows = []
        self._control_labels = []
        for cell in self.control_cells:
            cell.winfo_children()[0].pack_configure(fill="both", expand=True)
            self._collect_control_layout(cell)
            cell.bind("<Configure>", self._queue_control_layout)
        self._build_sliders(right)

        self.cam = VehicleVideo(parent, self.ctx)
        self.cam.pack(fill="both", expand=True, padx=0, pady=(6, 6))

    def _collect_control_layout(self, parent):
        """保留原控件，只收集横排控件供窄列时换行。"""
        children = parent.winfo_children()
        if children and all(child.winfo_manager() == "pack" and
                            child.pack_info()["side"] == "left" for child in children):
            items = [(child, child.pack_info()) for child in children]
            for child, _ in items:
                child.pack_forget()
            self._control_rows.append((parent, items))
            parent.bind("<Configure>", self._queue_control_layout)
        for child in children:
            if isinstance(child, tk.Frame):
                self._collect_control_layout(child)
            elif isinstance(child, tk.Label) and child.winfo_manager() == "pack":
                self._control_labels.append(child)

    def _queue_control_layout(self, _event=None):
        if not self._layout_closed and self._layout_timer is None:
            self._layout_timer = self.ctx.root.after_idle(self._layout_controls)

    def _layout_controls(self):
        self._layout_timer = None
        if self._layout_closed:
            return
        def padding(value):
            return tuple(int(p) for p in value) if isinstance(value, tuple) else (int(value), int(value))

        for label in self._control_labels:
            width = max(80, label.master.winfo_width() - 16)
            if int(label.cget("wraplength")) != width:
                label.configure(wraplength=width)
        for row, items in self._control_rows:
            available = row.winfo_width()
            if available < 2:
                continue
            x, y, line_height = 0, 0, 0
            for child, options in items:
                padx, pady = padding(options.get("padx", 0)), padding(options.get("pady", 0))
                width = child.winfo_reqwidth() + 2 * int(options.get("ipadx", 0))
                height = child.winfo_reqheight() + 2 * int(options.get("ipady", 0))
                if x and x + width + sum(padx) > available:
                    x, y, line_height = 0, y + line_height, 0
                child.place(x=x + padx[0], y=y + pady[0], width=width, height=height)
                x += width + sum(padx)
                line_height = max(line_height, height + sum(pady))
            height = y + line_height
            if int(row.cget("height")) != height:
                row.configure(height=height)
        for cell in self.control_cells:
            height = cell.winfo_children()[0].winfo_reqheight() + 6
            if int(cell.cget("height")) != height:
                cell.configure(height=height)

    # ---- 车轮 ----
    def _build_wheels(self, parent):
        box = self._section(parent, "车轮（按住持续移动，松开即停）")
        controls = tk.Frame(box, bg=theme.PANEL)
        controls.pack(fill="x")
        extras = tk.Frame(box, bg=theme.PANEL)
        extras.pack(fill="x")

        levels = list(self.base_cfg.get("speed_levels", {"慢": 0.06, "中": 0.10, "快": 0.15}))
        default = self.base_cfg.get("default_level", "慢")
        self.var_level = tk.StringVar(value=default if default in levels else levels[0])
        self.custom_speed = None
        level_values = self.base_cfg.get("speed_levels", {"慢": 0.06, "中": 0.10, "快": 0.15})
        initial = self.base_cfg.get("speed", level_values.get(self.var_level.get(), 0.06))
        self.speed_picker = SpeedPicker(controls, label="速度（m/s）", low=.02, high=.15,
                                        value=float(initial),
                                        presets=tuple(float(v) for v in level_values.values()),
                                        on_apply=self.speed_changed)
        self.speed_picker.pack(side="left", padx=(0, 10))
        # 遥控可保存更高的 base.speed；夹取点动和序列只使用本页显示的限速。
        self.custom_speed = self.speed_picker.value() if "speed" in self.base_cfg else None

        self.hold_btns = []
        for text, vx, wz in (("↑ 前进", 1, 0), ("↓ 后退", -1, 0),
                             ("← 左转", 0, 1), ("→ 右转", 0, -1)):
            b = self._hold_btn(controls, text, vx, wz)
            self.hold_btns.append(b)

        self._btn(controls, "■ 停止", self.ctx.stop_all_motion, fg=theme.ERR)
        for text, sy in (("⇤ 平移左转", 1), ("平移右转 ⇥", -1)):
            self.hold_btns.append(self._hold_btn(extras, text, 0, 0, sy=sy))

        tk.Label(extras, text="点动", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(12, 4))
        self._btn(extras, "前 0.3s", lambda: self.nudge(1, 0, 0.3))
        self._btn(extras, "后 0.3s", lambda: self.nudge(-1, 0, 0.3))

    def _hold_btn(self, parent, text, vx, wz, sy=0):
        b = tk.Button(parent, text=text, bg=theme.PANEL_2, fg=theme.TEXT,
                      relief="flat", font=theme.FONT_SMALL,
                      activebackground=theme.ACCENT, activeforeground="#101010",
                      padx=10, pady=3)
        b.pack(side="left", padx=3, pady=2)
        b.bind("<ButtonPress-1>", lambda e, a=vx, c=wz, y=sy: self.jog(a, c, sy=y))
        b.bind("<ButtonRelease-1>", lambda e: self.stop_wheels())
        b.bind("<Leave>", lambda e: self.stop_wheels())
        return b

    # ---- 夹取动作 ----
    def _build_actions(self, parent):
        box = self._section(parent, "夹取动作（只动对应关节）")
        self._action_buttons = {}
        rows = [tk.Frame(box, bg=theme.PANEL), tk.Frame(box, bg=theme.PANEL)]
        for row in rows:
            row.pack(fill="x")
        for index, (label, key, action, duration) in enumerate((
            ("张开夹爪", "gripper", "open", 0.8),
            ("闭合夹爪", "gripper", "close", 0.8),
            ("半开夹爪", "gripper", "half_open", 0.8),
            ("升降臂抬起", "arm", "arm_up", 1.0),
            ("升降臂降下", "arm", "arm_down", 1.0),
            ("云台俯视", "pitch", "look_down", 1.0),
            ("云台前视", "pitch", "look_forward", 1.0),
        )):
            value = self._shown_servo["actions"][action]
            button = self._btn(rows[0 if index < 3 else 1], "%s %d" % (label, value),
                               lambda k=key, a=action, d=duration:
                               self.send({k: self.task_config()["servo"]["actions"][a]}, d))
            self._action_buttons[action] = (button, label)

    # ---- 预设 + 序列 ----
    def _build_presets(self, parent):
        cfg = self.task_config()["servo"]
        box = self._section(parent, "预设姿态 / 一键序列（车轮 + 夹爪）")

        row1 = tk.Frame(box, bg=theme.PANEL)
        row1.pack(fill="x")
        for name in cfg.get("presets", {}):
            self._btn(row1, name, lambda n=name: self._current_preset(n))

        row = tk.Frame(box, bg=theme.PANEL)
        row.pack(fill="x", pady=(4, 0))

        tk.Label(row, text="前进", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(8, 2))
        self.var_fwd = tk.StringVar(value=str(self.base_cfg.get("pick_forward_sec", 0.6)))
        tk.Entry(row, textvariable=self.var_fwd, width=5, bg=theme.PANEL_2,
                 fg=theme.TEXT, insertbackground=theme.TEXT, relief="flat",
                 justify="center", font=theme.FONT_MONO).pack(side="left", ipady=2)
        tk.Label(row, text="秒  后退", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(8, 2))
        self.var_back = tk.StringVar(value=str(self.base_cfg.get("pick_backward_sec", 0.4)))
        tk.Entry(row, textvariable=self.var_back, width=5, bg=theme.PANEL_2,
                 fg=theme.TEXT, insertbackground=theme.TEXT, relief="flat",
                 justify="center", font=theme.FONT_MONO).pack(side="left", ipady=2)
        tk.Label(row, text="秒", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(2, 10))

        self._btn(row, "定时夹取（原模式）", self.run_pick_sequence, fg=theme.ACCENT)
        self._btn(row, "中止", self.abort_sequence, fg=theme.ERR)

    # ---- 滑杆 ----
    def _build_sliders(self, parent):
        cfg = self.task_config()["servo"]
        box = self._section(parent, "手动微调（拖动后点「应用」）")
        tk.Label(box, text="按当前车辆限位；数值为目标指令，非位置回读",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL).pack(anchor="w")
        standby = cfg.get("presets", {}).get("待机（张爪）", {})
        for key in ("pitch", "yaw", "arm", "gripper"):
            self._slider_row(box, key, standby.get(key))

        row = tk.Frame(box, bg=theme.PANEL)
        row.pack(anchor="w", pady=(6, 2))
        self._btn(row, "应用全部", self.apply_sliders, fg=theme.ACCENT)
        self._btn(row, "恢复待机", lambda: self._current_preset("待机（张爪）"))

        self.lbl_now = tk.Label(parent, text="当前目标：--", bg=theme.BG,
                                fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                                wraplength=340, justify="left")
        self.lbl_now.pack(anchor="w", padx=6, pady=(4, 0))

    def _section(self, parent, title):
        box = tk.Frame(parent, bg=theme.PANEL)
        box.pack(fill="x", padx=6, pady=(6, 0))
        tk.Label(box, text=title, bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(anchor="w", padx=8, pady=(5, 0))
        inner = tk.Frame(box, bg=theme.PANEL)
        inner.pack(fill="x", padx=8, pady=(2, 6))
        return inner

    def _btn(self, parent, text, cmd, fg=None):
        b = tk.Button(parent, text=text, command=cmd, bg=theme.PANEL_2,
                      fg=fg or theme.TEXT, relief="flat", font=theme.FONT_SMALL,
                      activebackground=theme.BORDER, padx=9, pady=3)
        b.pack(side="left", padx=3, pady=2)
        return b

    def _slider_row(self, parent, key, default=None):
        lo, hi = self.limits[key]
        line = tk.Frame(parent, bg=theme.PANEL)
        line.pack(fill="x", pady=1)

        title = tk.Label(line, text="CH%d %s [%d–%d]" % (self.ids[key], self.names[key], lo, hi),
                         width=29, anchor="w", bg=theme.PANEL,
                         fg=theme.TEXT, font=theme.FONT_SMALL)
        title.pack(side="left")

        init = int(default) if default is not None else (lo + hi) // 2
        init = max(lo, min(hi, init))
        var = tk.IntVar(value=init)
        val = tk.Label(line, text=str(var.get()), width=5, bg=theme.PANEL,
                       fg=theme.ACCENT, font=theme.FONT_MONO)
        val.pack(side="right")

        sc = tk.Scale(line, from_=lo, to=hi, orient="horizontal", variable=var,
                      showvalue=0, bg=theme.PANEL, fg=theme.TEXT, relief="flat",
                      highlightthickness=0, troughcolor=theme.PANEL_2,
                      activebackground=theme.ACCENT, sliderlength=14,
                      command=lambda v, k=key: self._on_slide(k, v))
        sc.pack(side="left", fill="x", expand=True, padx=4)
        self.sliders[key] = var
        self.var_labels[key] = val
        self._slider_widgets[key] = (title, sc)

    def _refresh_servo_controls(self):
        cfg = self.task_config()["servo"]
        if cfg is self._shown_servo:
            return
        self.ids, self.names, self.limits = cfg["ids"], cfg["names"], cfg["limits"]
        for action, (button, label) in self._action_buttons.items():
            button.config(text="%s %d" % (label, cfg["actions"][action]))
        standby = cfg.get("presets", {}).get("待机（张爪）", {})
        for key, (title, scale) in self._slider_widgets.items():
            lo, hi = self.limits[key]
            title.config(text="CH%d %s [%d–%d]" % (self.ids[key], self.names[key], lo, hi))
            scale.config(from_=lo, to=hi)
            self.sliders[key].set(standby.get(key, (lo + hi) // 2))
            self._on_slide(key, self.sliders[key].get())
        self.lbl_now.config(text="当前目标：--")
        self._shown_servo = cfg

    def _on_slide(self, key, value):
        self.var_labels[key].config(text=str(int(float(value))))

    # ---------- 底盘 ----------
    def _speed(self):
        if self.custom_speed is not None:
            return float(self.custom_speed)
        levels = self.base_cfg.get("speed_levels", {"慢": 0.06, "中": 0.10, "快": 0.15})
        return float(levels.get(self.var_level.get(), 0.06))

    def speed_changed(self, value=None):
        """Pick the jog speed in the page; keep the choice across restarts."""
        if value is None:
            value = self.speed_picker.value()
        value = float(value)
        self.custom_speed = value
        base = self.ctx.cfg.get("base", {})
        if base.get("speed") == value:
            return
        base["speed"] = value
        try:
            save_preferences(self.ctx.cfg, ("base",))
            self.ctx.log("夹取页速度已保存：%.2f m/s" % value)
        except Exception:  # persistence must never break driving
            self.ctx.log("夹取页速度已生效，但保存到配置失败")

    def _turn(self):
        return float(self.base_cfg.get("turn_speed", 0.40))

    def jog(self, sx, sz, *, sy=0):
        """按住方向键：起一条发布线程，直到松开、主动停止或发送失败。"""
        if not self._motion_available():
            return
        if self._busy:
            self.ctx.log("序列执行中，先「中止」才能手动移动")
            return
        self.stop_wheels()
        if self._motion_thread and self._motion_thread.is_alive():
            self.ctx.log("上个运动线程尚未退出，请稍后再试")
            return
        ev = threading.Event()
        self._jog_evt = ev
        self._motion_target = capture_target(self.ctx)
        target = self._motion_target
        vx = sx * self._speed()
        vy = sy * self._speed()
        wz = sz * self._turn()
        hz = int(self.base_cfg.get("publish_hz", 10))

        def worker():
            try:
                while not ev.is_set() and target_is_current(self.ctx, target):
                    if not self.ctx.publish_twist(vx, wz, quiet=True, vy=vy,
                                                  vehicle_id=target):
                        break
                    ev.wait(1.0 / hz)
            finally:
                self.ctx.stop_base(target)
                self._task_for(target).target = ""

        self._motion_thread = threading.Thread(target=worker, daemon=True)
        self._motion_thread.start()
        self.ctx.log("车轮：vx=%.2f vy=%.2f m/s，wz=%.2f rad/s" % (vx, vy, wz))

    def stop_wheels(self, vehicle_id=None):
        vid = vehicle_id or getattr(self.ctx, "active_vehicle_id", "") or ""
        task = self._task_for(vid)
        owned_motion = bool(task.busy or task.target
                            or (task.thread and task.thread.is_alive()))
        if task.jog_evt is not None:
            task.jog_evt.set()
            task.jog_evt = None
        thread = task.thread
        if thread and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=0.3)
        if owned_motion or not self.motion_in_use_for(vid):
            self.ctx.stop_base(task.target or vid)
        task.target = ""

    def nudge(self, sx, sz, seconds):
        """点动：走固定时长后自动停，便于精确对位。"""
        if not self._motion_available():
            return
        if self._busy:
            self.ctx.log("序列执行中，先「中止」才能手动移动")
            return
        self.stop_wheels()
        if self._motion_thread and self._motion_thread.is_alive():
            self.ctx.log("上个运动线程尚未退出，请稍后再试")
            return
        self._abort = False
        cancel = threading.Event()
        self._jog_evt = cancel
        self._motion_target = capture_target(self.ctx)
        target = self._motion_target
        task = self._task_for(target)
        # Tk 变量同样只能在主线程读
        vx = sx * self._speed()
        wz = sz * self._turn()

        def worker():
            try:
                self._move_for(vx, wz, seconds, cancel, vehicle_id=target,
                               abort=lambda: task.abort)
            except Exception as exc:
                self.ctx.log("点动中断：%s" % exc)
            finally:
                task.target = ""

        self._motion_thread = threading.Thread(target=worker, daemon=True)
        self._motion_thread.start()
        self.ctx.log("点动 %.1f 秒" % seconds)

    def _move_for(self, vx, wz, seconds, cancel=None, *, vehicle_id=None, abort=None):
        cancel = cancel or threading.Event()
        abort = abort or (lambda: self._abort)
        deadline = time.monotonic() + seconds
        try:
            while (time.monotonic() < deadline and not abort()
                   and not cancel.is_set()
                   and target_is_current(self.ctx, vehicle_id)):
                if not self.ctx.publish_twist(vx, wz, quiet=True,
                                              vehicle_id=vehicle_id):
                    raise RuntimeError("底盘指令发送失败")
                cancel.wait(min(0.05, max(0, deadline - time.monotonic())))
        finally:
            self.ctx.stop_base(vehicle_id)

    # ---------- 舵机 ----------
    def send(self, targets, duration=0.8):
        if self._busy:
            self.ctx.log("动作执行中，请稍候…")
            return
        self.ctx.publish_servo(targets, duration)

    def _current_preset(self, name):
        self.apply_preset(name, self.task_config()["servo"]["presets"].get(name))

    def apply_preset(self, name, pose):
        if self._busy:
            self.ctx.log("序列执行中，请先中止")
            return
        if not pose:
            return
        self.ctx.log("应用预设：%s" % name)
        self.ctx.publish_servo(pose, 1.0)

    def apply_sliders(self):
        if self.task_config()["servo"] is not self._shown_servo:
            self.ctx.log("已切车，请核对新车滑杆数值后再应用")
            return
        if self._busy:
            self.ctx.log("序列执行中，请先中止")
            return
        targets = {k: v.get() for k, v in self.sliders.items()}
        self.ctx.publish_servo(targets, 1.0)

    # ---------- 序列 ----------
    def abort_sequence(self):
        vid = getattr(self.ctx, "active_vehicle_id", "") or ""
        self._task_for(vid).abort = True
        if self.tracking:
            self.tracking.cancel(vid)
        self.stop_wheels(vid)
        self.ctx.log("已发出中止，车轮已停")

    def run_pick_sequence(self):
        """张爪 → 降臂 → 前进靠近 → 合爪 → 抬臂 → 后退。车轮参与对位。"""
        if not self._motion_available():
            return
        if self._busy:
            self.ctx.log("已有动作在执行")
            return
        self.stop_wheels()
        if self._motion_thread and self._motion_thread.is_alive():
            self.ctx.log("请等待当前运动停止")
            return
        try:
            fwd = max(0.0, min(5.0, float(self.var_fwd.get())))
        except Exception:
            fwd = 0.6
        try:
            back = max(0.0, min(5.0, float(self.var_back.get())))
        except Exception:
            back = 0.4

        target = capture_target(self.ctx)
        task = self._task_for(target)
        task.busy = True
        task.abort = False
        task.target = target
        # 注意：Tk 变量只能在主线程读，这里先取出，别丢进后台线程里 get()
        level_name = self.var_level.get()
        slow = self._speed()
        actions = self.task_config()["servo"]["actions"]
        self.ctx.log("=== 一键夹取：前进 %.1fs / 后退 %.1fs（速度 %s）==="
                     % (fwd, back, level_name))

        def worker():
            steps = [
                ("张爪", lambda: self.ctx.publish_servo({"gripper": actions["open"]}, 0.8,
                                                        vehicle_id=target), 0.9),
                ("降臂", lambda: self.ctx.publish_servo({"arm": actions["arm_down"]}, 0.8,
                                                        vehicle_id=target), 1.1),
                ("前进靠近", lambda: self._move_for(slow, 0, fwd, vehicle_id=target,
                                                   abort=lambda: task.abort), 0.2),
                ("合爪", lambda: self.ctx.publish_servo({"gripper": actions["close"]}, 0.8,
                                                        vehicle_id=target), 1.2),
                ("抬臂", lambda: self.ctx.publish_servo({"arm": actions["arm_up"]}, 1.0,
                                                        vehicle_id=target), 1.4),
                ("后退", lambda: self._move_for(-slow, 0, back, vehicle_id=target,
                                                abort=lambda: task.abort), 0.2),
            ]
            try:
                for name, act, wait in steps:
                    if task.abort or not target_is_current(self.ctx, target):
                        self.ctx.log("序列在中途被中止（%s 之后）" % name)
                        break
                    self.ctx.log("  → %s" % name)
                    if act() is False:
                        raise RuntimeError("%s 指令发送失败，终止序列" % name)
                    deadline = time.monotonic() + wait
                    while (not task.abort and target_is_current(self.ctx, target)
                           and time.monotonic() < deadline):
                        time.sleep(min(0.05, max(0, deadline - time.monotonic())))
                if not task.abort and target_is_current(self.ctx, target):
                    self.ctx.log("=== 序列完成 ===")
            except Exception as exc:
                self.ctx.log("序列中断：%s" % exc)
            finally:
                self.ctx.stop_base(target)
                task.busy = False
                task.target = ""

        threading.Thread(target=worker, daemon=True).start()

    # ---------- 刷新 ----------
    def on_background_tick(self, st):
        if self.tracking:
            self.tracking.background_tick(st)

    def on_tick(self, st):
        self._refresh_servo_controls()
        if self.tracking:
            self.tracking.tick(st, refresh=False)
        targets = st.get("servo_targets") or {}
        if targets:
            text = "  ".join("%s=%s" % (self.names.get(k, k), v)
                             for k, v in targets.items() if k in self.names)
            self.lbl_now.config(text="当前目标：" + (text or "--"))
        self.cam.on_tick(st)

    def on_deactivate(self):
        if self.motion_active:
            self.stop_current()
        if self.tracking:
            # 离开夹取页即关闭颜色分析，避免共享画面继续被后台解析。
            self.tracking.set_analysis_enabled(False)

    def _motion_available(self):
        if self.motion_in_use_here():
            self.ctx.log("这台车上有其他功能正在占用底盘，请先点击顶部「停止全部」")
            return False
        return True

    def on_vehicle_change(self):
        # 切车不再停后台动作（change_host 也会跳过 keep_task 页面）。
        # 手动按键类动作由遥控页自己收尾。
        return

    def on_close(self):
        self._layout_closed = True
        if self._layout_timer is not None:
            self.ctx.root.after_cancel(self._layout_timer)
            self._layout_timer = None
        if self.tracking:
            self.tracking.close()
        try:
            self.stop_all()
        except Exception:
            pass
        self.cam.on_close()
