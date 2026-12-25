"""Shared, canvas-local gesture for both road editors."""
import math


class NetworkDrag:
    def __init__(self, panel, get_editor, changed, notice):
        self.panel = panel
        self.get_editor = get_editor
        self.changed = changed
        self.notice = notice
        self.reset()
        panel.canvas.bind("<Escape>", self.cancel)
        panel.canvas.bind("<Control-z>", self.undo)
        panel.canvas.bind("<FocusOut>", self.cancel)
        panel.canvas.bind("<Unmap>", self.cancel)

    def reset(self):
        self.press = self.node = self.editor = None
        self.target = self.preview = None
        self.dragged = False

    def start(self, event):
        self.reset()
        self.panel.canvas.focus_set()
        self.press = event.x, event.y
        self.anchor = self.panel.canvas_to_world(*self.press)
        self.revision = self.panel._grid["revision"]
        graph = self.panel.network
        if graph:
            node, distance = graph.nearest_node(*self.anchor)
            # Use a screen-space target even after zooming in or out.
            scale = self.panel._geometry()[0] / self.panel._grid["resolution"]
            if distance * scale <= 9:
                self.node = node

    def move(self, event):
        if self.press is None:
            return
        if not self.panel._grid or self.panel._grid["revision"] != self.revision:
            self.reset()
            return
        if not self.dragged:
            if math.dist(self.press, (event.x, event.y)) < 4:
                return
            self.dragged = True
            if self.node is not None:
                self.editor = self.get_editor()
        if self.editor is not None:
            x, y = self.panel.canvas_to_world(event.x, event.y)
            self.target = (self.node.x + (x - self.anchor[0]),
                           self.node.y + (y - self.anchor[1]))
            self.preview = None

    def current_preview(self):
        """Validate at most once per rendered position, not per mouse event."""
        if self.target is not None:
            if (not self.panel._grid or self.panel._grid["revision"] != self.revision
                    or self.get_editor() is not self.editor):
                self.reset()
            elif self.preview is None:
                self.preview = self.editor.preview_move(self.node.id, *self.target)
        return self.preview

    def finish(self, event):
        self.move(event)
        if self.press is None:
            return
        if not self.dragged:
            anchor = self.anchor
            self.reset()
            if self.panel.on_pose:
                self.panel.on_pose("network", *anchor, 0.)
            return
        editor, node, target = self.editor, self.node, self.target
        self.reset()
        if editor is None or self.get_editor() is not editor:
            return
        if math.dist(node.pose[:2], target) < 1e-9:
            self.notice(f"节点 {node.id} 位置未改变。")
            return
        error = editor.move_node(node.id, *target)
        if error:
            self.notice(f"移动节点 {node.id} 失败：{error}，已保留原位置。", True)
            return
        self.changed(node.id)
        self.notice(f"节点 {node.id} 已移到（{target[0]:.3f}, {target[1]:.3f}）m，"
                    "连线已跟随。Ctrl+Z 撤销，保存路网后生效。")

    def cancel(self, _event=None):
        if self.press is not None:
            self.reset()
            return "break"

    def undo(self, _event=None):
        if self.panel.mode != "network":
            return
        if self.press is not None:
            return self.cancel()
        editor = self.get_editor()
        if editor is None:
            return "break"
        node_id = editor.undo_move()
        if node_id is None:
            self.notice("没有可撤销的节点移动。")
        else:
            self.changed(node_id)
            self.notice(f"已撤销节点 {node_id} 的移动，连线已恢复。")
        return "break"
