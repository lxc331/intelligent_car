# -*- coding: utf-8 -*-
"""路侧红绿灯广播展示页，同时控制导航是否启用红绿灯检查点。

收包逻辑在 ``carapp.core.signal_receiver``；只有本页开关打开后才启动监听。
导航检查点读取同一个共享快照，因此关闭开关也会立即解除检查点的限速和停车约束。
"""
import math
import tkinter as tk

from carapp.core.signal_receiver import (DEFAULT_PORT, SignalReceiver,
                                         corrected_lamp_message, lamp_state)
from carapp.features.base import Feature
from carapp.ui import theme

LAMPS = ("red", "yellow", "green")
LAMP_COLORS = {"red": theme.ERR, "yellow": theme.WARN, "green": theme.OK}
LAMP_CAPTIONS = {"red": "红", "yellow": "黄", "green": "绿"}
LAMP_NAMES = {"red": "红灯", "yellow": "黄灯", "green": "绿灯"}
OFF_COLOR = "#3a3a3a"
RED_COUNTDOWN_OFFSET = 3


def format_countdown(value, stale=False, offset=0):
    """Format the broadcast countdown in seconds without inventing a value."""
    try:
        seconds = float(value)
    except (TypeError, ValueError, OverflowError):
        return "--", stale
    if isinstance(value, bool) or not math.isfinite(seconds) or seconds < 0.:
        return "--", stale
    amount = str(int(math.ceil(seconds)) + int(offset))
    suffix = "（已超时）" if stale else ""
    return "%s 秒%s" % (amount, suffix), stale


class TrafficBroadcastFeature(Feature):
    key = "signal"
    title = "广播灯态"

    def __init__(self, ctx):
        super().__init__(ctx)
        self.receiver = None
        self._signature = None
        self._detail_text = None
        self._lamp_ids = {"h": (), "v": ()}
        self._value_ids = {"h": None, "v": None}
        self._countdown_ids = {"h": None, "v": None}
        self._message = {}
        self._stale = True
        self._listening = False

    # ---------- 界面 ----------
    def build(self, parent):
        bar = tk.Frame(parent, bg=theme.PANEL)
        bar.pack(fill="x", padx=6, pady=(6, 0))
        self.status = tk.Label(bar, text="未监听", bg=theme.PANEL, fg=theme.TEXT_DIM,
                               anchor="w", font=theme.FONT_SMALL)
        self.status.pack(side="left", padx=10, pady=7)
        self.listen_var = tk.BooleanVar(value=self._listening_enabled())
        self.listen_toggle = tk.Checkbutton(
            bar, text="监听广播（启用红绿灯检查点）", variable=self.listen_var,
            command=self.toggle, bg=theme.PANEL, fg=theme.TEXT,
            activebackground=theme.PANEL, activeforeground=theme.ACCENT,
            selectcolor=theme.PANEL_2, font=theme.FONT_SMALL,
            highlightthickness=0, padx=8, pady=4)
        self.listen_toggle.pack(side="right", padx=8, pady=4)

        panel = tk.Frame(parent, bg=theme.PANEL)
        panel.pack(fill="both", expand=True, padx=6, pady=6)
        self.canvas = tk.Canvas(panel, bg=theme.PANEL, highlightthickness=0, height=260)
        self.canvas.pack(fill="both", expand=True, padx=10, pady=(8, 0))
        self.canvas.bind("<Configure>", lambda _event: self._layout())
        self.detail = tk.Label(panel, text="等待路侧广播…", bg=theme.PANEL, fg=theme.TEXT_DIM,
                               anchor="w", justify="left", font=theme.FONT_SMALL,
                               padx=12, pady=8)
        self.detail.pack(fill="x")
        tk.Label(parent, text="打开监听后，沙盘导航检查点会读取同一份广播，"
                              "用于红灯/黄灯停车和绿灯放行；关闭后检查点不执行。",
                 bg=theme.BG, fg=theme.TEXT_DIM, anchor="w",
                 font=theme.FONT_SMALL).pack(fill="x", padx=12, pady=(0, 4))
        self._layout()

    def _layout(self):
        """按当前画布尺寸重画两组灯头；窗口缩放时由 <Configure> 再次调用。"""
        self.canvas.delete("all")
        width = max(self.canvas.winfo_width(), 640)
        height = max(self.canvas.winfo_height(), 260)
        left = max(24., (width - 500) / 2)
        middle = height / 2
        for row, (key, label) in enumerate((("h", "横向"), ("v", "纵向"))):
            y = middle + (row - .5) * 124
            self.canvas.create_text(left, y, text=label, anchor="w",
                                    fill=theme.TEXT_DIM, font=theme.FONT_BOLD)
            lamps = []
            for index, name in enumerate(LAMPS):
                x = left + 120 + index * 92
                lamps.append(self.canvas.create_oval(x - 30, y - 30, x + 30, y + 30,
                                                     fill=OFF_COLOR, outline=theme.BORDER,
                                                     width=2))
                self.canvas.create_text(x, y + 48, text=LAMP_CAPTIONS[name],
                                        fill=theme.TEXT_DIM, font=theme.FONT_SMALL)
            self._lamp_ids[key] = tuple(lamps)
            self._value_ids[key] = self.canvas.create_text(left + 400, y, text="未知", anchor="w",
                                                           fill=theme.TEXT_DIM,
                                                           font=theme.FONT_TITLE)
            self._countdown_ids[key] = self.canvas.create_text(
                left + 460, y, text="", anchor="w",
                fill=theme.TEXT_DIM, font=theme.FONT_TITLE)
        self._paint(self._message, self._stale)

    def _paint(self, message, stale):
        """亮起报文里给出的灯；超时只提示，不抹掉最后一次收到的灯态。"""
        states = {key: lamp_state(message.get(key)) for key in ("h", "v")}
        for key in ("h", "v"):
            name = states[key]
            other = states["v" if key == "h" else "h"]
            extra = RED_COUNTDOWN_OFFSET if name == "red" and other == "green" else 0
            countdown, _warn = format_countdown(
                message.get("countdown"), stale, offset=extra)
            for lamp, item in zip(LAMPS, self._lamp_ids[key]):
                self.canvas.itemconfigure(item, fill=LAMP_COLORS[lamp] if lamp == name else OFF_COLOR)
            item = self._value_ids[key]
            if item is None:
                continue
            text = LAMP_NAMES.get(name, "未知")
            color = LAMP_COLORS.get(name, theme.TEXT_DIM)
            if message and stale:
                text += "（超时）"
                color = theme.WARN
            self.canvas.itemconfigure(item, text=text, fill=color)
            countdown_item = self._countdown_ids[key]
            if countdown_item is not None:
                self.canvas.itemconfigure(
                    countdown_item,
                    text=countdown if name and countdown != "--" else "",
                    fill=LAMP_COLORS.get(name, theme.TEXT_DIM))

    # ---------- 监听 ----------
    def _listening_enabled(self):
        getter = getattr(self.ctx, "signal_listening_enabled", None)
        if callable(getter):
            self._listening = bool(getter())
        return self._listening

    def _set_listening_enabled(self, enabled):
        self._listening = bool(enabled)
        setter = getattr(self.ctx, "set_signal_listening_enabled", None)
        if callable(setter):
            setter(self._listening)
        return self._listening

    def _make_receiver(self):
        shared = getattr(self.ctx, "signal_receiver", None)
        if callable(shared):
            return shared()
        settings = self.ctx.cfg.get("signal") or {}
        port, timeout = settings.get("port", DEFAULT_PORT), settings.get("timeout", 3.0)
        try:
            port, timeout = int(port), float(timeout)
        except (TypeError, ValueError):
            port, timeout = DEFAULT_PORT, 3.0
        return SignalReceiver(port, timeout=timeout)

    def _listen(self):
        if self.receiver is None:
            self.receiver = self._make_receiver()
        if self.receiver.start():
            self._set_listening_enabled(True)
            self.ctx.log("红绿灯广播：监听 UDP %s，只做展示" % self.receiver.port)
            self._render(force=True)
            return True
        else:
            self._set_listening_enabled(False)
            self.ctx.log("红绿灯广播：%s" % self.receiver.last_error)
        self._render(force=True)
        return False

    def toggle(self):
        if bool(self.listen_var.get()):
            if not self._listen():
                self.listen_var.set(False)
            return
        self._set_listening_enabled(False)
        if self.receiver is not None and self.receiver.running:
            self.receiver.stop()
        self.ctx.log("红绿灯广播：已停止监听，红绿灯检查点不执行")
        self._render(force=True)

    # ---------- 页面生命周期 ----------
    def on_activate(self):
        enabled = self._listening_enabled()
        self.listen_var.set(enabled)
        if enabled and (self.receiver is None or not self.receiver.running):
            if not self._listen():
                self.listen_var.set(False)
        elif not enabled and self.receiver is not None and self.receiver.running:
            self.receiver.stop()
            self._render(force=True)

    def on_tick(self, st):
        self._render()

    def on_close(self):
        if self.receiver is not None:
            self.receiver.stop()
        self._set_listening_enabled(False)

    # ---------- 刷新 ----------
    def _render(self, force=False):
        receiver = self.receiver
        if receiver is None:
            return
        state = receiver.snapshot()
        message = state["state"] or {}
        view = corrected_lamp_message(message)
        signature = (receiver.running, state["stale"], state["error"], state["packets"],
                     state["bad"], state["peer"], view.get("h"), view.get("v"),
                     view.get("seq"), view.get("phase"), view.get("mask_hex"),
                     view.get("countdown"))
        if force or signature != self._signature:
            self._signature = signature
            self._message, self._stale = view, state["stale"]
            self._paint(view, state["stale"])
            self._show_status(receiver, state)
        self._show_detail(receiver, state)

    def _show_status(self, receiver, state):
        if receiver.running:
            text = "监听 UDP %s · 已收 %d 包 · 坏包 %d" % (receiver.port, state["packets"], state["bad"])
            if state["peer"]:
                text += " · 对端 " + state["peer"]
            self.status.configure(text=text, fg=theme.WARN if state["stale"] else theme.OK)
        elif state["error"]:
            self.status.configure(text="监听失败：" + state["error"], fg=theme.ERR)
        else:
            self.status.configure(text="未监听 UDP %s" % receiver.port, fg=theme.TEXT_DIM)

    def _show_detail(self, receiver, state):
        message = self._message or {}
        if not message:
            text = "等待路侧广播（UDP %s）…" % receiver.port
        else:
            age = state["age"]
            text = "序号 %s · 掩码 %s · 阶段 %s · 最后更新 %s" % (
                message.get("seq", "—"), message.get("mask_hex") or "—",
                message.get("phase") or "—",
                "—" if age is None else "%.1f s 前" % age)
            if state["stale"]:
                text += " · 广播已超时，显示最后一次收到的灯态"
        if text != self._detail_text:
            self._detail_text = text
            self.detail.configure(text=text,
                                  fg=theme.WARN if message and state["stale"] else theme.TEXT_DIM)
