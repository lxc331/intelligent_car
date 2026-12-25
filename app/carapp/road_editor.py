"""Standalone window for hand-annotating a sandbox road network.

    py -3 -m carapp.road_editor [path/to/sandbox.json]

Loads the project's localization map and keep-out mask, lets you place nodes and
connect edges with the mouse, validates every edge against the project's own
mask, and writes the result back into ``road_network.yaml`` inside the project.
The main App is not required; the navigation page can open this window too.
"""
import os
import sys
import tkinter as tk
from tkinter import filedialog, messagebox

from carapp.config import APP_DIR, load_config, sandbox_footprint
from carapp.core.map_data import MapModel
from carapp.core.network_editor import NetworkEditor
from carapp.core.sandbox_project import load_project
from carapp.ui import theme
from carapp.ui.navigation_map import NavigationMapPanel

TICK_MS = 120
HINT = ("左键点空处＝新增节点；点一个节点＝选中（黄圈），再点另一个＝按点击顺序连单向边，点自己＝取消。"
        "按住节点拖动，松开确认；Esc 取消，Ctrl+Z 撤销移动，微调可先滚轮放大。"
        "需要反向边时，按相反顺序再点一次两个节点。"
        "连边方式可选直线、左弯或右弯；曲线只作为边的平滑形状，不新增节点。"
        "「清除两点连线」模式中点两个已有节点，会删除它们之间的直线或曲线。"
        "选中已有节点后可设置取货点或放货点；两类点各只保留一个，重新设置会替换旧点。"
        "右键拖动平移，滚轮缩放。节点到障碍最短距离为 0 m、彼此 ≥8 cm、"
        "单段 ≤2.0 m；连线不得穿过未知区域或地图外。")


class RoadEditorWindow(tk.Toplevel):
    """One sandbox project's graph, editable and saveable."""

    def __init__(self, master, on_saved=None):
        super().__init__(master)
        self.title("沙盘路网标注")
        self.geometry("1120x780")
        self.configure(bg=theme.BG)
        self.on_saved = on_saved
        self.project = None
        self.editor = None
        self.selected = None
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self.model = MapModel()
        bar = tk.Frame(self, bg=theme.PANEL)
        bar.pack(fill="x")
        self.path_label = tk.Label(bar, text="未打开工程", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                   anchor="w", font=theme.FONT_SMALL)
        self.path_label.pack(side="left", fill="x", expand=True, padx=6)
        self._button(bar, "打开工程…", self.ask_open)
        tk.Label(bar, text="连边", bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side="left", padx=(6, 2))
        self.curve_mode = tk.StringVar(value="直线")
        self.curve_menu = tk.OptionMenu(bar, self.curve_mode, "直线", "左弯", "右弯")
        self.curve_menu.config(bg=theme.PANEL_2, fg=theme.TEXT, highlightthickness=0,
                               font=theme.FONT_SMALL, anchor="w", width=6)
        self.curve_menu.pack(side="left", padx=(0, 4))
        self._button(bar, "清空网络", self.clear_network, theme.WARN)
        self._button(bar, "保存路网", self.save, theme.OK)
        self._button(bar, "红绿灯检查点（设/取消）", self.toggle_traffic_light)
        self._button(bar, "取货点（设/取消）", self.toggle_pickup_point)
        self._button(bar, "放货点（设/取消）", self.toggle_dropoff_point)
        self._button(bar, "清除两点连线", self.begin_delete_edge)
        self._button(bar, "删除选中节点", self.delete_node)
        self._button(bar, "撤销上一条边", self.undo_edge)
        self._button(bar, "取消选中", self.clear_selection)
        self.info = tk.Label(self, text=HINT, bg=theme.PANEL, fg=theme.WARN, anchor="w",
                             justify="left", wraplength=1100, font=theme.FONT_SMALL)
        self.info.pack(fill="x")
        self.map_panel = NavigationMapPanel(self, self.model, on_pose=self._click)
        self.map_panel.enable_node_drag(
            lambda: None if self.edge_delete_mode else self.editor, self._moved, self._status)
        self.map_panel.pack(fill="both", expand=True)
        self.map_panel.set_mode("network")
        self.after(TICK_MS, self._tick)

    # -- helpers -----------------------------------------------------------------
    @staticmethod
    def _button(parent, text, command, color=None):
        button = tk.Button(parent, text=text, command=command, bg=theme.PANEL_2,
                           fg=color or theme.TEXT, relief="flat", activebackground=theme.BORDER,
                           font=theme.FONT_SMALL, padx=7, pady=4)
        button.pack(side="left", padx=3, pady=2)
        return button

    def _status(self, text, error=False):
        self.info.config(text=str(text), fg=theme.ERR if error else theme.TEXT)

    def _tick(self):
        if not self.winfo_exists():
            return
        self.map_panel.on_tick()
        self.after(TICK_MS, self._tick)

    # -- loading -----------------------------------------------------------------
    def ask_open(self):
        path = filedialog.askopenfilename(parent=self, title="选择沙盘工程 sandbox.json",
            initialdir=os.path.join(APP_DIR, "savedMap"), filetypes=[("沙盘工程", "sandbox.json")])
        if path:
            self.load(path)

    def load(self, target):
        try:
            project = target if hasattr(target, "network") else load_project(target)
            self.model.reset()
            self.model.accept_map(project.localization.grid_message, 0.)
            editor = NetworkEditor(project, footprint=sandbox_footprint(load_config()))
        except Exception as exc:  # noqa: BLE001 - the window reports instead of crashing
            self._status("打开工程失败：" + str(exc), True)
            return False
        self.project, self.editor, self.selected = project, editor, None
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self.map_panel.set_model(self.model)
        self.map_panel.set_mode("network")
        self.map_panel.set_network(project.network)
        self.map_panel.set_route(())
        self.map_panel.set_plan([])
        self.map_panel.set_selection(None)
        self.path_label.config(text=str(project.path))
        self._status("已载入 %s：%d 节点 / %d 边，红绿灯节点 %d 个，取货点 %s，放货点 %s。%s" % (
            project.path.parent.name, len(editor.nodes), len(editor.edges),
            len(editor.traffic_lights),
            next(iter(editor.pickup_points), "未设置"),
            next(iter(editor.dropoff_points), "未设置"), HINT))
        return True

    # -- editing -----------------------------------------------------------------
    def _moved(self, node_id):
        self.selected = node_id
        self._refresh()

    def _refresh(self):
        self.map_panel.set_network(self.editor.network())
        self.map_panel.set_selection(self.selected)
        self.map_panel.set_route(())
        self.map_panel.set_plan([])

    def _click(self, _mode, x, y, _yaw):
        if self.editor is None:
            return self._status("请先点「打开工程…」选择 sandbox.json。", True)
        node = self.editor.node_near(x, y)
        if self.edge_delete_mode:
            if node is None:
                return self._status("清除两点连线：请点已有的路网节点，不会在这里新增节点。", True)
            return self._delete_edge_click(node)
        if node is None:
            node, error = self.editor.add_node(x, y)
            if error:
                return self._status("新增节点失败：" + error, True)
            self.selected = node
            self._refresh()
            return self._status("新增节点 %d（%.2f, %.2f）；再点另一个节点按点击顺序连一段。"
                                % (node, x, y))
        if self.selected is None:
            self.selected = node
            self._refresh()
            return self._status("选中节点 %d；再点另一个节点连成 %d→目标 的单向边。" % (node, node))
        if self.selected == node:
            self.selected = None
            self._refresh()
            return self._status("已取消选中。")
        mode = self.curve_mode.get()
        if mode == "左弯":
            ok, message = self.editor.connect_curve(self.selected, node, 1)
        elif mode == "右弯":
            ok, message = self.editor.connect_curve(self.selected, node, -1)
        else:
            ok, message = self.editor.connect(self.selected, node)
        if not ok:
            self._refresh()
            return self._status("连线失败：" + message, True)
        self.selected = node
        self._refresh()
        return self._status(message)

    def begin_delete_edge(self):
        if self.editor is None:
            return self._status("请先点「打开工程…」选择 sandbox.json。", True)
        self.edge_delete_mode = True
        self.edge_delete_first = None
        self.selected = None
        self._refresh()
        return self._status("清除两点连线：请依次选择两个已有节点；直线和曲线都会删除。")

    def _delete_edge_click(self, node):
        if self.edge_delete_first is None:
            self.edge_delete_first = node
            self.selected = node
            self._refresh()
            return self._status("已选节点 %d；请再选另一个节点清除它们之间的连线。" % node)
        if node == self.edge_delete_first:
            return self._status("请选择另一个不同节点。", True)
        first = self.edge_delete_first
        error = self.editor.remove_edge(first, node)
        if error:
            self.edge_delete_first = None
            self.selected = None
            self._refresh()
            return self._status("清除失败：" + error + "；请重新选择两个节点。", True)
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self.selected = None
        self._refresh()
        return self._status("已清除节点 %d–%d 之间的连线（含直线或曲线）；改动还没保存。"
                            % (first, node))

    def save(self):
        if self.editor is None:
            return self._status("还没有打开工程。", True)
        try:
            project = self.editor.save()
        except (OSError, ValueError) as exc:
            return self._status("保存失败：" + str(exc), True)
        self.project = project
        self.editor = NetworkEditor(project, footprint=sandbox_footprint(load_config()))
        self.selected = None
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self.map_panel.set_network(project.network)
        self.map_panel.set_selection(None)
        if self.on_saved:
            self.on_saved(project)
        return self._status("已保存到 %s：%d 节点 / %d 条有向边，工程校验通过。" % (
            project.path.parent.name, len(project.network),
            len(project.metadata.get("edge_widths") or {})))

    def clear_network(self):
        if self.editor is None:
            return self._status("请先点「打开工程…」选择 sandbox.json。", True)
        if not messagebox.askyesno("清空网络", "把当前编辑里的所有节点和连线清空，从空白开始画？\n"
                                              "（磁盘上的工程要等你点「保存路网」才会变，"
                                              "清空后也可以重新打开工程恢复。）", parent=self):
            return
        message = self.editor.clear()
        self.selected = None
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self._refresh()
        self.map_panel.set_selection(None)
        return self._status(message)

    def delete_node(self):
        if self.editor is None or self.selected is None:
            return self._status("先点一个节点把它选中，再删除。", True)
        node = self.selected
        self.editor.remove_node(node)
        self.selected = None
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self._refresh()
        return self._status("已删除节点 %d 和它相连的边；改动还没保存。" % node)

    def toggle_traffic_light(self):
        if self.editor is None or self.selected is None:
            return self._status("先点一个节点把它选中，再设置红绿灯检查点。", True)
        node = self.selected
        enabled, error = self.editor.toggle_traffic_light(node)
        if error:
            return self._status(error, True)
        self._refresh()
        return self._status("节点 %d %s红绿灯检查点；改动还没保存。" % (
            node, "已设为" if enabled else "已取消"))

    def toggle_pickup_point(self):
        if self.editor is None or self.selected is None:
            return self._status("先点一个节点把它选中，再设置取货点。", True)
        node = self.selected
        was = set(self.editor.pickup_points)
        enabled, error = self.editor.toggle_pickup_point(node)
        if error:
            return self._status(error, True)
        self._refresh()
        if enabled and was and node not in was:
            return self._status("已将取货点改为节点 %d（原节点 %d 已取消）；改动还没保存。" %
                                (node, next(iter(was))))
        return self._status("节点 %d %s取货点；改动还没保存。" % (
            node, "已设为" if enabled else "已取消"))

    def toggle_dropoff_point(self):
        if self.editor is None or self.selected is None:
            return self._status("先点一个节点把它选中，再设置放货点。", True)
        node = self.selected
        was = set(self.editor.dropoff_points)
        enabled, error = self.editor.toggle_dropoff_point(node)
        if error:
            return self._status(error, True)
        self._refresh()
        if enabled and was and node not in was:
            return self._status("已将放货点改为节点 %d（原节点 %d 已取消）；改动还没保存。" %
                                (node, next(iter(was))))
        return self._status("节点 %d %s放货点；改动还没保存。" % (
            node, "已设为" if enabled else "已取消"))

    def undo_edge(self):
        if self.editor is None or not self.editor.edges:
            return self._status("还没有连线可撤销。", True)
        edge = sorted(self.editor.edges)[-1]
        self.editor.remove_edge(*edge)
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self.selected = None
        self._refresh()
        return self._status("已撤销连线 %d–%d；改动还没保存。" % edge)

    def clear_selection(self):
        if self.editor is None:
            return False
        self.selected = None
        self.edge_delete_mode = False
        self.edge_delete_first = None
        self._refresh()
        return self._status("已取消选中。")


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    root = tk.Tk()
    root.withdraw()
    root.title("沙盘路网标注")
    window = RoadEditorWindow(root)
    if argv:
        window.load(argv[0])

    def close():
        window.destroy()
        root.destroy()

    window.protocol("WM_DELETE_WINDOW", close)
    window.mainloop()


if __name__ == "__main__":
    main()
