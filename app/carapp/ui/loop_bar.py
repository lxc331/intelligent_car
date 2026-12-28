"""Compact loop controls and a read-only route closure preview."""
import math
import tkinter as tk
from tkinter import ttk

from carapp.core.loop_route import MAX_LAPS, LoopRoute
from carapp.ui import theme


class LoopBar(tk.Frame):
    def __init__(self, parent, close_route):
        super().__init__(parent, bg=theme.PANEL)
        self.task = None
        self.mode = tk.StringVar(self)
        self.count = tk.StringVar(self)
        self.buttons = []
        for value, text in (("once", "单次行驶"), ("count", "指定圈数"), ("forever", "无限循环")):
            btn = tk.Radiobutton(self, text=text, variable=self.mode, value=value,
                                 bg=theme.PANEL, fg=theme.TEXT, selectcolor=theme.PANEL_2,
                                 activebackground=theme.PANEL, activeforeground=theme.TEXT,
                                 font=theme.FONT_SMALL, highlightthickness=0)
            btn.pack(side="left")
            self.buttons.append(btn)
            if value == "count":
                self.spin = tk.Spinbox(self, textvariable=self.count, from_=1, to=MAX_LAPS,
                                       width=5, font=theme.FONT_SMALL, bg=theme.PANEL_2,
                                       fg=theme.TEXT, insertbackground=theme.TEXT,
                                       disabledbackground=theme.PANEL_2, relief="flat")
                self.spin.pack(side="left", padx=(0, 5))
        close = tk.Button(self, text="闭合路线…", command=close_route,
                          bg=theme.PANEL_2, fg=theme.ACCENT, activebackground=theme.BORDER,
                          activeforeground=theme.TEXT, font=theme.FONT_SMALL, relief="flat")
        close.pack(side="left", padx=6)
        self.close = close
        self.summary = tk.Label(self, text="", width=1, anchor="w", bg=theme.PANEL,
                                fg=theme.ACCENT, font=theme.FONT_SMALL)
        self.summary.pack(side="left", fill="x", expand=True)
        self._traces = [(var, var.trace_add("write", self._changed))
                        for var in (self.mode, self.count)]
        self._state = None

    def destroy(self):
        self.task = None
        for var, token in self._traces:
            var.trace_remove("write", token)
        self._traces.clear()
        super().destroy()
        self.mode = self.count = None

    def _changed(self, *_):
        if self.task is not None:
            self.task.loop_mode = self.mode.get()
            self.task.loop_count = self.count.get()
            self.refresh(self.task.active())

    def show(self, task):
        self.task = None
        self.mode.set(task.loop_mode)
        self.count.set(task.loop_count)
        self.task = task
        self.refresh(task.active())

    def refresh(self, busy):
        task = self.task
        state = (busy, task.loop_mode, bool(task.fitted_path))
        if self._state != state:
            self._state = state
            for btn in self.buttons:
                btn.config(state="disabled" if busy else "normal")
            self.spin.config(state="normal" if not busy and task.loop_mode == "count" else "disabled")
            self.close.config(state="normal" if task.fitted_path and not busy else "disabled")
        info = task.loop_progress
        if info and task.loop_mode != "once":
            text = ("第 %d 圈  ·  已完成 %d  ·  本圈 %.0f%%  ·  累计 %.2f m" %
                    (info["current"], info["completed"], info["progress"] * 100., info["distance"]))
        elif task.loop_length:
            text = "已闭合  ·  计圈 #%s  ·  单圈 %.2f m" % (task.route_labels[0], task.loop_length)
        else:
            text = "路线未闭合" if task.loop_mode != "once" else ""
        if self.summary.cget("text") != text:
            self.summary.config(text=text)


def confirm_closure(parent, closure, preferred, build_path):
    """Return the inspected node sequence only after explicit confirmation."""
    dialog = tk.Toplevel(parent)
    dialog.title("闭合路线预览")
    dialog.transient(parent)
    dialog.config(bg=theme.PANEL, padx=12, pady=10)
    top = tk.Frame(dialog, bg=theme.PANEL)
    top.pack(fill="x")
    tk.Label(top, text="发车与计圈节点", bg=theme.PANEL, fg=theme.TEXT).pack(side="left")
    gate = tk.StringVar(dialog, str(preferred))
    choice = ttk.Combobox(top, textvariable=gate, width=8, state="readonly", values=closure.gates)
    choice.pack(side="left", padx=6)
    status = tk.Label(top, bg=theme.PANEL, fg=theme.ACCENT)
    status.pack(side="right")
    canvas = tk.Canvas(dialog, width=480, height=280, bg=theme.PANEL_2, highlightthickness=0)
    canvas.pack(pady=8)
    returning = " → ".join(map(str, closure.returning))
    lines = ["回程：" + returning if len(closure.returning) > 1 else "原路线已闭合"]
    for a, b, c in closure.changes:
        lines.append("按有向路网调整：%d → %d → %d  改为  %d → %d" % (a, b, c, a, c))
    tk.Label(dialog, text="\n".join(lines), wraplength=475, anchor="w", justify="left",
             bg=theme.PANEL, fg=theme.WARN if closure.changes else theme.TEXT).pack(fill="x")
    result = []

    def accept():
        result.append(closure.rotate(int(gate.get())))
        dialog.destroy()

    apply = tk.Button(dialog, text="确认应用", command=accept, bg=theme.ACCENT,
                      fg=theme.PANEL, relief="flat", padx=14)
    apply.pack(side="right", pady=(8, 0))
    tk.Button(dialog, text="取消", bg=theme.PANEL_2, fg=theme.TEXT, relief="flat",
              command=dialog.destroy, padx=14).pack(side="right", padx=6, pady=(8, 0))

    def draw(*_):
        canvas.delete("all")
        apply.config(state="disabled")
        try:
            labels = closure.rotate(int(gate.get()))
            path = build_path(labels)
            loop = LoopRoute(path, None, 1)
        except ValueError as exc:
            status.config(text="无法应用", fg=theme.ERR)
            canvas.create_text(240, 140, text=str(exc), width=440, fill=theme.ERR)
            return
        xs, ys, _angles = zip(*path)
        left, right, bottom, top_y = min(xs), max(xs), min(ys), max(ys)
        scale = min(408 / max(.01, right-left), 228 / max(.01, top_y-bottom))
        pixels = [(240+(x-(left+right)/2)*scale, 140-(y-(top_y+bottom)/2)*scale)
                  for x, y, _ in path]
        canvas.create_line(*pixels, width=3, fill=theme.ACCENT)
        for i in range(0, len(path)-1, max(1, len(path)//10)):
            x, y = pixels[i]
            angle = path[i][2]
            canvas.create_line(x, y, x+12*math.cos(angle), y-12*math.sin(angle),
                               fill=theme.TEXT, arrow="last", width=2)
        x, y = pixels[0]
        canvas.create_oval(x-5, y-5, x+5, y+5, fill=theme.OK, outline=theme.TEXT)
        canvas.create_text(x, y-14, text="#" + gate.get(), fill=theme.OK)
        status.config(text="单圈 %.2f m" % loop.length, fg=theme.OK)
        apply.config(state="normal")

    choice.bind("<<ComboboxSelected>>", draw)
    draw()
    dialog.bind("<Escape>", lambda _: dialog.destroy())
    dialog.grab_set()
    parent.wait_window(dialog)
    return result[0] if result else None
