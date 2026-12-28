"""Shared tools for the standalone road editor and the navigation page."""
import tkinter as tk

from carapp.ui import theme


def _button(parent, text, command, color=theme.TEXT):
    return tk.Button(parent, text=text, command=command, bg=theme.PANEL_2,
                     fg=color, activebackground=theme.BORDER, activeforeground=color,
                     relief="flat", font=theme.FONT_SMALL, padx=6, pady=3)


class NetworkToolbar(tk.Frame):
    def __init__(self, parent, *, save, undo_edge, remove_edge, delete_node,
                 clear_selection, traffic_light, pickup, dropoff,
                 open_project=None, clear_network=None):
        super().__init__(parent, bg=theme.PANEL)
        # Reserve space for project commands before giving the path/statistics
        # the remaining width. A long file name cannot displace any buttons.
        header = tk.Frame(self, bg=theme.PANEL)
        header.pack(fill="x", padx=4, pady=2)
        if open_project:
            _button(header, "打开工程…", open_project, theme.ACCENT).pack(side="left", padx=2)
        _button(header, "保存路网", save, theme.OK).pack(side="left", padx=2)
        _button(header, "删除选中节点", delete_node, theme.WARN).pack(side="left", padx=(10, 2))
        self.summary = tk.Label(header, width=1, anchor="e" if open_project else "w",
                                justify="left", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                font=theme.FONT_SMALL)
        self.summary.pack(side="left", fill="x", expand=True, padx=6)
        if not open_project:
            self.summary.bind("<Configure>", lambda e: self.summary.config(wraplength=max(1, e.width - 4)))

        tools = tk.Frame(self, bg=theme.PANEL)
        tools.pack(fill="x", padx=6, pady=(0, 3))
        curve = tk.Frame(tools, bg=theme.PANEL)
        tk.Label(curve, text="连边方式", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(0, 4))
        self.curve_mode = tk.StringVar(self, value="直线")
        self.curve_menu = tk.OptionMenu(curve, self.curve_mode, "直线", "左弯", "右弯")
        self.curve_menu.config(bg=theme.PANEL_2, fg=theme.TEXT, highlightthickness=0,
                               font=theme.FONT_SMALL, anchor="w", width=6)
        self.curve_menu.pack(side="left")
        self._groups = (
            (curve, _button(tools, "撤销上一条边", undo_edge),
             _button(tools, "清除两点连线", remove_edge)),
            (_button(tools, "取消选中", clear_selection),),
            (_button(tools, "红绿灯检查点（设/取消）", traffic_light),
             _button(tools, "取货点（设/取消）", pickup),
             _button(tools, "放货点（设/取消）", dropoff)),
        )
        if clear_network:
            self._groups += ((_button(tools, "清空网络", clear_network, theme.WARN),),)
        tools.bind("<Configure>", self._layout)

    def _layout(self, event):
        """Wrap related actions together when possible, using actual Tk font sizes."""
        gap = 4
        height = max(item.winfo_reqheight() for group in self._groups for item in group)
        x = y = 0
        for group in self._groups:
            width = sum(item.winfo_reqwidth() + gap for item in group) - gap
            if x and x + 2*gap + width > event.width:
                x, y = 0, y + height + gap
            elif x:
                x += 2*gap
            for item in group:
                if x and x + item.winfo_reqwidth() > event.width:
                    x, y = 0, y + height + gap
                item.place(x=x, y=y, height=height)
                x += item.winfo_reqwidth() + gap
        if event.height != y + height:
            event.widget.configure(height=y + height)
