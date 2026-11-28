# -*- coding: utf-8 -*-
"""车辆画面模块：把"显示哪几台车的画面"收在一个地方。

两种显示模式（全局变量 ``App.video_mode``，顶栏右上角按钮切换）：

· ``active`` —— 只显示顶栏当前选中的那台车（默认，省带宽）；
· ``all``    —— 并排显示所有已连接的车辆，每台一格。

页面只依赖本模块的 ``on_tick`` / ``on_close``，不需要知道有几台车、怎么排布。
车辆增删或模式切换后，模块在下一次 ``on_tick`` 自动重建面板，不打断页面其它逻辑。
"""

import tkinter as tk

from carapp.ui import theme
from carapp.ui.camerapanel import CameraPanel

MODE_ACTIVE = "active"
MODE_ALL = "all"
MODES = (MODE_ACTIVE, MODE_ALL)


def normalize_mode(value):
    return value if value in MODES else MODE_ACTIVE


class VehicleVideo(tk.Frame):
    """按全局显示模式自动排布 1..N 路车辆画面。"""

    # 多路时工具栏要收窄，否则在半宽面板里会被挤掉
    NARROW_TOPIC_WIDTH = 16

    def __init__(self, parent, ctx, compact=True, panel_factory=None):
        super().__init__(parent, bg=theme.BG)
        self.ctx = ctx
        self.compact = compact
        # 建图 / 导航页需要带话题选择与抓帧 / 录制工具条的面板；其余页面用
        # 默认 CameraPanel。工厂签名与 CameraPanel 一致，便于逐格绑定车辆。
        self._panel_factory = panel_factory or CameraPanel
        self._panels = {}          # vehicle_id -> CameraPanel
        self._signature = None
        self._body = tk.Frame(self, bg=theme.BG)
        self._body.pack(fill="both", expand=True)

    # ---------- 目标 ----------
    @property
    def mode(self):
        return normalize_mode(getattr(self.ctx.app, "video_mode", MODE_ACTIVE))

    def targets(self):
        """当前应该显示的会话列表。"""
        registry = getattr(self.ctx.app, "registry", None)
        if registry is None:
            return []
        if self.mode == MODE_ALL:
            sessions = [s for s in registry.all() if s.started]
            return sessions or registry.all()
        active = registry.active
        return [active] if active is not None else []

    def _signature_of(self, sessions):
        return (self.mode, tuple(s.id for s in sessions))

    # ---------- 布局 ----------
    def _grid_shape(self, count):
        if count <= 1:
            return 1, 1
        if count == 2:
            return 1, 2
        return 2, 2

    def _rebuild(self, sessions):
        for panel in self._panels.values():
            panel.destroy()
        self._panels.clear()
        for column in range(2):
            self._body.grid_columnconfigure(column, weight=0, uniform="")
        for row in range(2):
            self._body.grid_rowconfigure(row, weight=0, uniform="")

        rows, columns = self._grid_shape(len(sessions))
        for index in range(columns):
            self._body.grid_columnconfigure(index, weight=1, uniform="video")
        for index in range(rows):
            self._body.grid_rowconfigure(index, weight=1, uniform="video")

        single = len(sessions) == 1
        topic_width = 30 if single else self.NARROW_TOPIC_WIDTH
        for position, session in enumerate(sessions):
            row, column = divmod(position, columns)
            # 半宽面板只留车名，地址在顶栏已经有了，省下来的宽度给工具条。
            title = "实时画面" if single else session.name
            panel = self._panel_factory(
                self._body, self.ctx, compact=self.compact,
                vehicle_id=session.id, title=title, topic_width=topic_width)
            panel.grid(row=row, column=column, sticky="nsew",
                       padx=(0 if column == 0 else 3, 0),
                       pady=(0 if row == 0 else 3, 0))
            self._panels[session.id] = panel
        self._signature = self._signature_of(sessions)

    def _sync_layout(self):
        sessions = self.targets()
        if self._signature_of(sessions) == self._signature:
            return sessions
        self._rebuild(sessions)
        return sessions

    # ---------- 生命周期 ----------
    def on_tick(self, st):
        sessions = self._sync_layout()
        registry = getattr(self.ctx.app, "registry", None)
        for session in sessions:
            panel = self._panels.get(session.id)
            if panel is None:
                continue
            # 每格喂自己那台车的状态；只有当前车才带追踪/识别叠加层。
            state = session.state.snapshot()
            if registry is not None and session is registry.active:
                for key in ("tracking_target", "tracking_calibration", "vision_boxes"):
                    if key in st:
                        state[key] = st[key]
            panel.on_tick(state)

    def on_close(self):
        for panel in self._panels.values():
            panel.on_close()

    # ---------- 只读信息 ----------
    def visible_ids(self):
        return list(self._panels)
