"""Mouse/keyboard teleoperation with a shared live camera stream."""
import tkinter as tk

from carapp.core.teleop import CONTROL_KEYS, TeleopController
from carapp.config import save_preferences
from carapp.features.base import Feature
from carapp.ui import theme
from carapp.ui.videoscreen import VehicleVideo
from carapp.ui.focus import widget_has_focus
from carapp.ui.speedpicker import SpeedPicker


class RemoteFeature(Feature):
    key = "remote"
    title = "远程遥控 + 实时画面"

    def __init__(self, ctx):
        super().__init__(ctx)
        self._active = False
        self._armed = False
        self._mouse_key = None
        self._releases = {}
        self.controller = None
        # 共享 ROS 域的一次性确认：确认前不驱动，避免"以为在开一台，其实两台都动"。
        self._domain_ack = False

    def build(self, parent):
        self.controller = TeleopController(self.ctx)
        mode = tk.Frame(parent, bg=theme.PANEL)
        mode.pack(fill="x", padx=6, pady=6)
        tk.Label(mode, text="操控模式", bg=theme.PANEL, fg=theme.TEXT,
                 font=theme.FONT_BOLD).pack(side="left", padx=10)
        self.var_mode = tk.StringVar(value="mouse")
        for name, value in (("鼠标点击操控", "mouse"), ("键盘操控", "keyboard")):
            tk.Radiobutton(mode, text=name, variable=self.var_mode, value=value,
                           command=self.change_mode, bg=theme.PANEL, fg=theme.TEXT,
                           selectcolor=theme.BG, activebackground=theme.PANEL,
                           activeforeground=theme.ACCENT, font=theme.FONT).pack(side="left", padx=8)
        tk.Label(mode, text="速度", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(18, 4))
        base = self.ctx.cfg.get("base", {})
        level_values = base.get("speed_levels", {"慢": .06, "中": .1, "快": .15})
        levels = list(level_values)
        default = base.get("default_level", "慢")
        self.var_level = tk.StringVar(value=default if default in levels else levels[0])
        self.custom_speed = None
        initial = base.get("speed", level_values.get(self.var_level.get(), .06))
        self.speed_picker = SpeedPicker(mode, label="速度（m/s）", low=.02, high=.15,
                                        value=float(initial),
                                        presets=tuple(float(v) for v in level_values.values()),
                                        on_apply=self.speed_changed)
        self.speed_picker.pack(side="left", padx=(4, 0))
        self._button(mode, "■ 停止 / 退出键盘", self.stop_all, theme.ERR).pack(side="right", padx=8)

        self.mouse_panel = tk.Frame(parent, bg=theme.BG)
        self._build_mouse(self.mouse_panel)
        self.keyboard_panel = tk.Frame(parent, bg=theme.BG)
        self._build_keyboard(self.keyboard_panel)
        self.mouse_panel.pack(fill="x", padx=6)

        self.status = tk.Label(parent, text="鼠标模式：按住方向按钮移动，松开或移出按钮即停。",
                               bg=theme.BG, fg=theme.ACCENT, anchor="w", font=theme.FONT_SMALL)
        self.status.pack(fill="x", padx=12, pady=(5, 0))
        # 明确显示"现在控制的是哪台车"：切车失败时这里不会变，用户立刻能发现。
        self.lbl_target = tk.Label(parent, text="控制目标：--", bg=theme.BG,
                                   fg=theme.TEXT_DIM, anchor="w", font=theme.FONT_SMALL)
        self.lbl_target.pack(fill="x", padx=12)
        self.targets = tk.Label(parent, text="舵机目标：--（非位置回读）", bg=theme.BG,
                                fg=theme.TEXT_DIM, anchor="w", font=theme.FONT_SMALL)
        self.targets.pack(fill="x", padx=12, pady=(2, 0))
        self.cam = VehicleVideo(parent, self.ctx)
        self.cam.pack(fill="both", expand=True, pady=(6, 6))
        self.speed_changed(persist=False)

    def _button(self, parent, label, command=None, color=None):
        return tk.Button(parent, text=label, command=command, bg=theme.PANEL_2,
                         fg=color or theme.TEXT, activebackground=theme.BORDER,
                         activeforeground=theme.TEXT, relief="flat", font=theme.FONT_SMALL,
                         padx=10, pady=6)

    def _build_mouse(self, parent):
        left = tk.LabelFrame(parent, text="车轮 · 按住持续移动，松开停止",
                             bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                             padx=8, pady=6)
        left.pack(side="left", fill="both", expand=True, padx=(0, 6))
        for label, key, row, col in (
            ("⇤ 平移左转", "q", 0, 0), ("↑ 前进", "w", 0, 1), ("平移右转 ⇥", "e", 0, 2),
            ("↶ 左转", "a", 1, 0), ("↓ 后退", "s", 1, 1), ("右转 ↷", "d", 1, 2),
        ):
            self._hold(left, label, key).grid(row=row, column=col, sticky="ew", padx=3, pady=3)
        for col in range(3):
            left.columnconfigure(col, weight=1)
        tk.Label(left, text="平移为横向移动，车头朝向保持不变。", bg=theme.PANEL,
                 fg=theme.TEXT_DIM, font=theme.FONT_SMALL).grid(row=2, column=0, columnspan=3, pady=4)

        right = tk.LabelFrame(parent, text="云台 / 升降臂 / 夹爪",
                              bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                              padx=8, pady=6)
        right.pack(side="left", fill="both", expand=True)
        for label, key, row, col in (
            ("云台仰视", "i", 0, 0), ("云台俯视", "k", 0, 1),
            ("云台水平左转", "j", 0, 2), ("云台水平右转", "l", 0, 3),
            ("升降臂抬起", "t", 1, 0), ("升降臂降下", "g", 1, 1),
            ("张开夹爪", "f", 1, 2), ("闭合夹爪", "h", 1, 3),
        ):
            self._hold(right, label, key).grid(row=row, column=col, sticky="ew", padx=3, pady=3)
        for col in range(4):
            right.columnconfigure(col, weight=1)
        tk.Label(right, text="云台按住微调；升降臂、夹爪单击执行。", bg=theme.PANEL,
                 fg=theme.TEXT_DIM, font=theme.FONT_SMALL).grid(row=2, column=0, columnspan=4, pady=4)

    def _hold(self, parent, text, key):
        button = self._button(parent, text)
        button.bind("<ButtonPress-1>", lambda event: self.mouse_press(key))
        button.bind("<ButtonRelease-1>", lambda event: self.mouse_release())
        button.bind("<Leave>", lambda event: self.mouse_release())
        return button

    def _build_keyboard(self, parent):
        header = tk.Frame(parent, bg=theme.BG)
        header.pack(fill="x")
        self._button(header, "点击启用键盘操控", self.enable_keyboard, theme.ACCENT).pack(side="left")
        tk.Label(header, text="启用后按住控制键；空格 / Esc 停止。点击其他输入框即退出键盘操控。",
                 bg=theme.BG, fg=theme.TEXT_DIM, font=theme.FONT_SMALL).pack(side="left", padx=10)
        self.key_surface = tk.Frame(parent, bg=theme.PANEL, takefocus=True,
                                    highlightthickness=2, highlightbackground=theme.BORDER,
                                    highlightcolor=theme.ACCENT, padx=12, pady=8)
        self.key_surface.pack(fill="x", pady=(6, 0))
        for text in (
            "W 前进    S 后退    A 左转    D 右转    Q 平移左转    E 平移右转",
            "I 云台仰视    K 云台俯视    J 云台水平左转    L 云台水平右转",
            "T 升降臂抬起    G 升降臂降下    F 张开夹爪    H 闭合夹爪",
        ):
            tk.Label(self.key_surface, text=text, bg=theme.PANEL, fg=theme.TEXT,
                     font=theme.FONT, anchor="w").pack(fill="x", pady=3)
        self.key_surface.bind("<KeyPress>", self.key_press)
        self.key_surface.bind("<KeyRelease>", self.key_release)
        self.key_surface.bind("<FocusOut>", self.focus_lost)

    def focus_lost(self, _event=None):
        # FocusOut is queued: a preceding event can arrive after re-arming has
        # already returned focus to this surface. Only a current loss stops it.
        if _event is not None and widget_has_focus(self.key_surface):
            return
        if self._armed or self.motion_active:
            self.stop_all()

    @property
    def motion_active(self):
        if not self.controller:
            return False
        with self.controller.lock:
            return bool(self.controller.pressed or any(self.controller.last_twist))

    def _confirm_shared_domain(self):
        """两台车在同一个 ROS 域时，指令会同时到达两台车，先让用户确认。"""
        if self._domain_ack or not self.ctx.state.get("shared_graph"):
            return True
        message = ("检测到两台车共用同一个 ROS 域：\n"
                   "你的操作会同时驱动两台车。\n\n"
                   "建议先在车端设置不同的 ROS_DOMAIN_ID，"
                   "或设置 ROS_LOCALHOST_ONLY=1 后重启节点。\n\n仍要继续吗？")
        if not getattr(self.ctx.app, "_ui_ready", False):
            self.ctx.log("⚠ 共享 ROS 域：" + message.replace("\n", " "))
            self._domain_ack = True
            return True
        try:
            from tkinter import messagebox
            if messagebox.askyesno("ROS 域共享", message, parent=self.ctx.root):
                self._domain_ack = True
                return True
        except Exception:
            self._domain_ack = True
            return True
        self.ctx.log("已取消：共享 ROS 域下不建议行驶，请先隔离两台车的 ROS 域")
        return False

    def _ready(self):
        if not self._active or not self.ctx.state.get("ws_connected"):
            self.ctx.log("请进入遥控页并等待 ROS 连接后再操作")
            return False
        if not self._confirm_shared_domain():
            return False
        if self.motion_in_use_here():
            self.ctx.log("请等待其他底盘或夹取动作停止后再遥控")
            return False
        return True

    def speed_changed(self, value=None, persist=True):
        cfg = self.ctx.cfg.get("base", {})
        if value is None:
            value = self.speed_picker.value()
        value = float(value)
        self.custom_speed = value
        self.controller.set_speed(value, cfg.get("turn_speed", .4))
        if not persist or cfg.get("speed") == value:
            return
        cfg["speed"] = value
        try:
            save_preferences(self.ctx.cfg, ("base",))
            self.ctx.log("遥控速度已保存：%.2f m/s" % value)
        except Exception:  # persistence must never break driving
            self.ctx.log("遥控速度已生效，但保存到配置失败")

    def change_mode(self):
        self.stop_all()
        self.mouse_panel.pack_forget()
        self.keyboard_panel.pack_forget()
        panel = self.keyboard_panel if self.var_mode.get() == "keyboard" else self.mouse_panel
        panel.pack(fill="x", padx=6, before=self.status)

    def enable_keyboard(self):
        if self.var_mode.get() != "keyboard" or not self._ready():
            return
        self.stop_all()
        with self.controller.lock:
            self.controller.blocked.clear()
        self._armed = True
        self.key_surface.focus_set()

    def key_press(self, event):
        key = event.keysym.lower()
        if key in ("space", "escape"):
            self.stop_all()
            return "break"
        if not self._active or not self._armed or self.var_mode.get() != "keyboard":
            return
        # Ctrl/Alt combinations belong to the desktop, never to vehicle motion.
        if event.state & (0x0004 | 0x0008 | 0x20000):
            self.stop_all()
            return
        if key not in CONTROL_KEYS:
            return
        pending = self._releases.pop(key, None)
        if pending:
            self.ctx.root.after_cancel(pending)
        elif self._ready():
            self.controller.press(key)
        return "break"

    def key_release(self, event):
        key = event.keysym.lower()
        if key in CONTROL_KEYS:
            if key in self._releases:
                self.ctx.root.after_cancel(self._releases[key])
            # X11/Tk may emit a release/press pair for OS repeat; debounce the pair.
            self._releases[key] = self.ctx.root.after(20, lambda: self._release_key(key))
            return "break"

    def _release_key(self, key):
        self._releases.pop(key, None)
        self.controller.release(key)

    def mouse_press(self, key):
        if self.var_mode.get() != "mouse" or not self._ready():
            return
        self.mouse_release()
        self._mouse_key = key
        self.controller.press(key)

    def mouse_release(self):
        if self._mouse_key:
            self.controller.release(self._mouse_key)
            self._mouse_key = None

    def stop_all(self):
        self._armed = False
        for timer in self._releases.values():
            self.ctx.root.after_cancel(timer)
        self._releases.clear()
        if self.controller:
            self.controller.stop()
        self.mouse_release()

    def on_activate(self):
        self._active = True

    def on_deactivate(self):
        self._active = False
        if self._armed or self.motion_active:
            self.stop_all()

    def on_vehicle_change(self):
        self.stop_all()

    def on_tick(self, st):
        with self.controller.lock:
            keys = " / ".join(sorted(self.controller.pressed)).upper()
        if self.var_mode.get() == "keyboard":
            text = "键盘已启用：%s" % (keys or "等待按键，空格 / Esc 停止") if self._armed else "键盘未启用，请点击「点击启用键盘操控」。"
        else:
            text = "鼠标模式：按住方向按钮持续移动，松开或移出按钮即停；连续操控无时长限制。"
        self.status.config(text=text, fg=theme.OK if self._armed else theme.ACCENT)
        self._update_target_label()
        values = st.get("servo_targets") or {}
        names = self.task_config()["servo"]["names"]
        self.targets.config(text="舵机目标：%s（非位置回读；云台首次以俯视 %d / 水平 1500 为基准）" %
                            ("  ".join("%s %s" % (names[k], v) for k, v in values.items() if k in names) or "--",
                             self.task_config()["servo"]["actions"]["look_down"]))
        self.cam.on_tick(st)

    def _update_target_label(self):
        registry = getattr(self.ctx.app, "registry", None)
        session = registry.active if registry is not None else None
        if session is None:
            self.lbl_target.config(text="控制目标：未连接任何车辆", fg=theme.WARN)
            return
        connected = bool(self.ctx.state.get("ws_connected"))
        shared = bool(self.ctx.state.get("shared_graph"))
        if shared:
            text = ("控制目标：%s · %s · ⚠ ROS 域与其它车共享（指令会同时到达两台车）"
                    % (session.name, session.host))
        else:
            text = "控制目标：%s · %s · %s" % (
                session.name, session.host,
                "ROS 已连接" if connected else "ROS 未连接，操作会被拒绝")
        self.lbl_target.config(text=text,
                               fg=theme.ERR if shared else (theme.OK if connected else theme.WARN))

    def on_close(self):
        self.stop_all()
        if self.controller:
            self.controller.close()
        self.cam.on_close()
