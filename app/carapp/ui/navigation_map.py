"""Navigation map selection and overlays built on the shared occupancy viewer."""
import math
import tkinter as tk

from carapp.core.navigation_map import valid_target
from carapp.core.autonomous_planner import PLANNER_KEYS
from carapp.core.route_chain import dotted_path_on_network
from carapp.ui import theme
from carapp.ui.mappanel import MapPanel
from carapp.ui.network_drag import NetworkDrag


class NavigationMapPanel(MapPanel):
    """Click a free cell; dragging sets heading. Right-drag always pans.

    ``on_pose(mode, x, y, yaw)`` runs on Tk's thread after a complete selection.
    Setters store display data only; drawing is deferred to visible on_tick.
    """
    def __init__(self, parent, model, on_pose=None, on_draw=None, can_draw=None,
                 on_point=None, on_auto_point=None):
        self.on_pose = on_pose
        self.on_draw = on_draw
        self.on_point = on_point
        self.on_auto_point = on_auto_point
        # 返回 False 时左键不再开始画线（例如「启用导航」还没跑完）。
        self.can_draw = can_draw
        # 左键绑定走 _draw_*（不看 mode）；这里的 mode 只服务仍被底层调用的
        # _select_*，保留原默认值以免改变它们的既有语义。
        self.mode = "goal"
        self.goal = None
        self.start = None
        self.initial = None
        self.plan = ()
        self.network = None
        self.node_drag = None
        self.route = ()
        self.selection = None
        self._start_id = None
        self._selection = None
        self._selection_error = ""
        self._localized = None
        self._localization_detail = ""
        # 绘制线路 / 拟合线 / 贴路网线三层各自保留；_drawing 是抬笔前的实时轨迹。
        self.drawn = ()
        self.fitted = ()
        self.snapped = ()
        self._drawing = ()
        # 打点法：单链表的点列（由 NavigationFeature 维护），这里只负责显示。
        self.dots = ()
        self._dots_final = False
        # 自主规划：三条候选线同时保留，selected 只控制线宽和颜色。
        self.auto_candidates = {}
        self.auto_selected = None
        super().__init__(parent, model)
        pose_bar = tk.Frame(self, bg=theme.PANEL)
        pose_bar.pack(fill="x", before=self.canvas)
        self.pose_label = tk.Label(pose_bar, text="当前位置：未定位", anchor="w", justify="left",
                                   bg=theme.PANEL, fg=theme.WARN, font=theme.FONT_BOLD)
        self.pose_label.pack(side="left", fill="x", expand=True, padx=6, pady=4)
        self.center_button = tk.Button(pose_bar, text="定位小车", command=self.center_vehicle,
            bg=theme.PANEL_2, fg=theme.ACCENT, relief="flat", font=theme.FONT_SMALL)
        self.center_button.pack(side="right", padx=4)
        # 左键恒定绘制路线；右键/中键拖动平移默认启用、无需切换模式；
        # 滚轮缩放由 MapPanel 基类提供。旧 _select_* 保留供底层调用。
        self.canvas.bind("<ButtonPress-1>", self._draw_start)
        self.canvas.bind("<B1-Motion>", self._draw_move)
        self.canvas.bind("<ButtonRelease-1>", self._draw_finish)
        for button in (2, 3):
            self.canvas.bind("<ButtonPress-%d>" % button, self._drag_start)
            self.canvas.bind("<B%d-Motion>" % button, self._drag_move)
            self.canvas.bind("<ButtonRelease-%d>" % button, self._pan_finish)
        for widget in self.winfo_children():
            if widget.winfo_class() == "Label" and "浅色" in widget.cget("text"):
                widget.configure(text="浅色：空闲　深色：占用　灰色：未知　左键按住绘制路线　右键拖动平移　滚轮缩放")

    def set_mode(self, mode):
        if mode not in ("draw", "dots", "auto", "goal", "start", "initial", "pan", "network"):
            raise ValueError("地图操作模式无效")
        if self.node_drag:
            self.node_drag.reset()
        self.mode = mode
        self._selection = None
        self._selection_error = ""
        self.canvas.configure(cursor="fleur" if mode == "pan" else "crosshair")

    def set_selection(self, node_id=None):
        """Highlight the road node the editor is currently holding."""
        self.selection = None if node_id is None else int(node_id)

    def enable_node_drag(self, get_editor, changed, notice):
        self.node_drag = NetworkDrag(self, get_editor, changed, notice)

    def set_model(self, model):
        """Switch a worker-prepared map even when its revision matches the old one."""
        if self.node_drag:
            self.node_drag.reset()
        self.model = model
        self._grid = self._source = self._photo = None
        self._source_revision = self._render_key = self._last_state = None
        self._selection = None
        self._selection_error = ""
        self.goal = self.initial = self.start = None
        self.plan = ()
        self.route = ()
        self._start_id = None
        self.drawn = self.fitted = self.snapped = ()
        self._drawing = ()
        self.dots = ()
        self._dots_final = False
        self.auto_candidates = {}
        self.auto_selected = None
        self.set_localization(False, "请启动导航定位，并标定实际位置与朝向")
        self.reset_view()

    def set_localization(self, localized, detail=""):
        """Data only: an initial-pose click is not a localization confirmation."""
        self._localized = bool(localized)
        self._localization_detail = str(detail)

    def center_vehicle(self):
        snapshot = self.model.snapshot()
        pose = snapshot.get("pose")
        if self._localized is False or not pose or not snapshot.get("grid"):
            return False
        self._grid = snapshot["grid"]
        x, y = self._point(pose[0], pose[1], self._geometry())
        self._pan = (self._pan[0] + self.canvas.winfo_width() / 2 - x,
                     self._pan[1] + self.canvas.winfo_height() / 2 - y)
        self._render_key = None
        return True

    @staticmethod
    def _pose(value):
        if value is None:
            return None
        if len(value) != 3 or not all(math.isfinite(v) for v in value):
            raise ValueError("地图标记需要有限的 x/y/yaw")
        return tuple(float(v) for v in value)

    def set_goal(self, pose):
        self.goal = self._pose(pose)

    def set_initial(self, pose):
        self.initial = self._pose(pose)

    def set_plan(self, points):
        if len(points) > 100_000:
            raise ValueError("路径点过多")
        self.plan = tuple((float(p[0]), float(p[1])) for p in points)
        if not all(math.isfinite(v) for p in self.plan for v in p):
            self.plan = ()
            raise ValueError("路径点需要有限坐标")

    def set_network(self, network):
        """Overlay a road network loaded beside the map; ``None`` clears it."""
        if self.node_drag:
            self.node_drag.reset()
        self.network = network
        self.route = ()
        self.start = None
        self._start_id = None

    def set_start(self, pose, node_id=None):
        self.start = self._pose(pose)
        self._start_id = None if node_id is None else int(node_id)

    def set_route(self, ids):
        self.route = tuple(int(node_id) for node_id in ids)

    @staticmethod
    def _xy(points):
        """统一 ``(x, y)`` / ``(x, y, yaw)`` 为可画线的二维点。"""
        result = []
        for point in points or ():
            if not isinstance(point, (list, tuple)) or len(point) < 2:
                continue
            try:
                x, y = float(point[0]), float(point[1])
            except (TypeError, ValueError):
                continue
            if math.isfinite(x) and math.isfinite(y):
                result.append((x, y))
        return tuple(result)

    def set_drawn_line(self, points):
        self.drawn = self._xy(points)
        self._render_key = None

    def set_fitted(self, points):
        self.fitted = self._xy(points)
        self._render_key = None

    def set_snapped(self, points):
        self.snapped = self._xy(points)
        self._render_key = None

    def set_dots(self, points, *, final=False):
        """打点链表的点列（可带路网节点号和红绿灯标记）。"""
        result = []
        for point in points or ():
            if not isinstance(point, (list, tuple)) or len(point) < 2:
                continue
            try:
                x, y = float(point[0]), float(point[1])
            except (TypeError, ValueError):
                continue
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            node_id = point[2] if len(point) > 2 else None
            if len(point) > 3:
                result.append((x, y, node_id, bool(point[3])))
            else:
                result.append((x, y, node_id))
        self.dots = tuple(result)
        self._dots_final = bool(final and result)
        self._render_key = None

    def set_auto_candidates(self, candidates, selected=None):
        """Store autonomous candidates; rendering remains deferred."""
        normalized = {}
        for key in PLANNER_KEYS:
            path = self._xy((candidates or {}).get(key, ()))
            normalized[key] = path
        self.auto_candidates = normalized
        self.auto_selected = selected if selected in normalized and normalized[selected] else None
        self._render_key = None

    def _draw_start(self, event):
        if self.mode == "auto":
            if self.can_draw is not None and not self.can_draw():
                return "break"
            point = self.canvas_to_world(event.x, event.y) if self._grid else None
            if point is None:
                return "break"
            self._selection_error = ""
            if self.on_auto_point is not None:
                self.on_auto_point(point)
            return "break"
        if self.mode == "dots":
            # 打点法：一次点击选中一个路网节点，不拖动、不抬笔成线。
            if self.can_draw is not None and not self.can_draw():
                return "break"
            point = self.canvas_to_world(event.x, event.y) if self._grid else None
            if point is not None and self.on_point is not None:
                node, distance = None, None
                if self.network is not None:
                    try:
                        node, distance = self.network.nearest_node(*point)
                    except (ValueError, TypeError):
                        node = None
                self.on_point(point, node, distance)
            return "break"
        # 弹框把模式切成 initial / network 时，左键临时回到旧的点选逻辑。
        if self.mode != "draw":
            return self._select_start(event)
        if self.can_draw is not None and not self.can_draw():
            # 不允许画的阶段（启用导航进行中）连实时轨迹都不要起，
            # 否则会留下一条随后被 on_draw 拒掉的灰线。
            self._drawing = ()
            self._render_key = None
            return "break"
        point = self.canvas_to_world(event.x, event.y) if self._grid else None
        self._drawing = (point,) if point else ()
        self._render_key = None
        return "break"

    def _draw_move(self, event):
        if self.mode in ("dots", "auto"):
            return "break"
        if self.mode != "draw":
            return self._select_move(event)
        if not self._drawing or not self._grid:
            return "break"
        point = self.canvas_to_world(event.x, event.y)
        if point and math.dist(point, self._drawing[-1]) >= .02:
            self._drawing += (point,)
            self._render_key = None
        return "break"

    def _draw_finish(self, event):
        if self.mode in ("dots", "auto"):
            return "break"
        if self.mode != "draw":
            return self._select_finish(event)
        stroke, self._drawing = self._drawing, ()
        self._render_key = None
        if not stroke or not self._grid:
            return "break"
        point = self.canvas_to_world(event.x, event.y)
        if point and math.dist(point, stroke[-1]) > 1e-6:
            stroke += (point,)
        if self.on_draw:
            self.on_draw(stroke)
        return "break"

    def canvas_to_world(self, x, y):
        if not self._grid:
            return None
        scale, left, top = self._geometry()
        gx = (x - left) / scale
        gy = self._grid["height"] - (y - top) / scale
        ox, oy, yaw = self._grid["origin"]
        dx, dy = gx * self._grid["resolution"], gy * self._grid["resolution"]
        c, s = math.cos(yaw), math.sin(yaw)
        return ox + c * dx - s * dy, oy + s * dx + c * dy

    def _select_start(self, event):
        if self.mode == "pan":
            self._drag_start(event)
        elif self.mode == "network" and self.node_drag and self._grid:
            self.node_drag.start(event)
        elif self._grid:
            self._selection_error = ""
            self._selection = (self._grid["revision"], event.x, event.y, event.x, event.y)
        return "break"

    def _select_move(self, event):
        if self.mode == "pan":
            self._drag_move(event)
        elif self.mode == "network" and self.node_drag:
            self.node_drag.move(event)
        elif self._selection:
            revision, x, y, _, _ = self._selection
            self._selection = revision, x, y, event.x, event.y
        return "break"

    def _pan_finish(self, _event):
        self._drag = None

    def _select_finish(self, event):
        if self.mode == "pan":
            self._pan_finish(event)
            return "break"
        if self.mode == "network" and self.node_drag:
            self.node_drag.finish(event)
            return "break"
        selection, self._selection = self._selection, None
        if not selection or not self._grid or selection[0] != self._grid["revision"]:
            return "break"
        point = self.canvas_to_world(selection[1], selection[2])
        if point is None:
            return "break"
        finish = self.canvas_to_world(event.x, event.y)
        moved = math.hypot(event.x - selection[1], event.y - selection[2]) >= 4
        if self.mode == "network":
            # The editor validates the point itself and explains what is wrong.
            if self.on_pose:
                self.on_pose("network", *point, 0.)
            return "break"
        if not valid_target(self._grid, *point):
            self._selection_error = "请选择地图内的已知空闲区域；障碍物和未知区域不能作为目标或初始位置。"
            return "break"
        yaw = math.atan2(finish[1] - point[1], finish[0] - point[0]) if moved else 0.
        if self.on_pose:
            self.on_pose(self.mode, *point, yaw)
        return "break"

    def clear_route_overlays(self):
        """立即清掉本次绘制/规划的全部覆盖层，不等下一帧重绘。

        路网底图（nav_network）与小车位姿（vehicle）保留。
        """
        self.drawn = self.fitted = self.snapped = ()
        self._drawing = ()
        self.plan = ()
        self.dots = ()
        self._dots_final = False
        self.auto_candidates = {}
        self.auto_selected = None
        self.route = ()
        self.goal = self.start = self.initial = None
        self._start_id = None
        self._selection = None
        self._selection_error = ""
        self._render_key = None
        for tag in ("nav_drawn", "nav_fitted", "nav_snapped", "nav_auto", "nav_path",
                    "nav_goal", "nav_start", "nav_initial", "nav_draw",
                    "nav_select", "nav_route", "nav_network", "nav_dots"):
            self.canvas.delete(tag)
        # 路网底图与高亮共用 nav_network；删完立即按空 route 重画底图，
        # 既不残留青色高亮线，也不让底图出现一帧空白。
        if self._grid and self.network is not None:
            self._draw_network(self._geometry())

    def _stroke(self, points, color, width, tag, geometry):
        if len(points) < 2:
            return
        flat = [v for point in points for v in self._point(point[0], point[1], geometry)]
        self.canvas.create_line(*flat, fill=color, width=width, tags=tag)

    def _marker(self, pose, color, label, tag, geometry):
        if pose is None:
            return
        x, y = self._point(pose[0], pose[1], geometry)
        angle = pose[2] - self._grid["origin"][2]
        self.canvas.create_oval(x - 6, y - 6, x + 6, y + 6, outline=color, width=2, tags=tag)
        self.canvas.create_line(x, y, x + 22 * math.cos(angle), y - 22 * math.sin(angle),
                                arrow="last", fill=color, width=2, tags=tag)
        self.canvas.create_text(x + 8, y - 12, text=label, anchor="w", fill=color, tags=tag)

    def _draw_network(self, geometry):
        """Road graph under the markers; the selected route is drawn brighter."""
        preview = self.node_drag.current_preview() if self.node_drag else None
        network = preview.network if preview else self.network
        moving = self.node_drag.node.id if preview else None
        highlight = theme.ERR if preview and preview.error else theme.ACCENT
        points = {node.id: self._point(node.x, node.y, geometry) for node in network}
        route = set(zip(self.route, self.route[1:]))
        dot_ids = tuple(int(point[2]) for point in self.dots
                        if len(point) > 2 and point[2] is not None)
        route.update(zip(dot_ids, dot_ids[1:]))
        if self.mode == "network":
            route.clear()
        for source, target, _metres in network.edges():
            if (source, target) in route or source not in points or target not in points:
                continue
            samples = network.edge_points(source, target, step=.03)
            flat = [value for x, y, _yaw in samples for value in self._point(x, y, geometry)]
            follows = moving in (source, target)
            self.canvas.create_line(*flat,
                                    fill=highlight if follows else "#3d6b73", width=3 if follows else 1,
                                    arrow="last", arrowshape=(8, 10, 4),
                                    tags="nav_network")
        # A final route has its own validated geometry. Do not superimpose
        # sharp graph edges on the rounded preview, even after switching cars.
        show_edges = not (self.auto_selected or (self._dots_final and self.fitted))
        for source, target in (route if show_edges else ()):
            if source in points and target in points:
                samples = network.edge_points(source, target, step=.03)
                flat = [value for x, y, _yaw in samples for value in self._point(x, y, geometry)]
                self.canvas.create_line(*flat,
                                        fill=theme.ACCENT, width=3,
                                        arrow="last", arrowshape=(10, 12, 5),
                                        tags=("nav_network", "nav_route"))
        on_route = set(self.route)
        for node in network:
            x, y = points[node.id]
            color = "#5ad1a5" if node.id == self._start_id else (
                theme.ACCENT if node.id in on_route else "#8aa0a6")
            self.canvas.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline="",
                                    tags="nav_network")
            if node.traffic_light:
                self.canvas.create_oval(x - 8, y - 8, x + 8, y + 8,
                                        outline="#ff4f58", width=2,
                                        tags=("nav_network", "nav_traffic"))
            self.canvas.create_text(x + 5, y + 5, text=str(node.id), anchor="nw",
                                    fill="#a9c3c8", font=theme.FONT_SMALL, tags="nav_network")
            if node.traffic_light:
                self.canvas.create_text(x + 8, y - 9, text="灯", anchor="sw",
                                        fill="#ff7b82", font=theme.FONT_SMALL,
                                        tags=("nav_network", "nav_traffic"))
            if getattr(node, "pickup_point", False):
                self.canvas.create_oval(x - 11, y - 11, x + 11, y + 11,
                                        outline="#43d17a", width=2,
                                        tags=("nav_network", "nav_pickup"))
                self.canvas.create_text(x + 8, y - 23, text="取", anchor="sw",
                                        fill="#43d17a", font=theme.FONT_SMALL,
                                        tags=("nav_network", "nav_pickup"))
            if getattr(node, "dropoff_point", False):
                self.canvas.create_oval(x - 14, y - 14, x + 14, y + 14,
                                        outline="#c084fc", width=2,
                                        tags=("nav_network", "nav_dropoff"))
                self.canvas.create_text(x + 8, y - 37, text="放", anchor="sw",
                                        fill="#c084fc", font=theme.FONT_SMALL,
                                        tags=("nav_network", "nav_dropoff"))
        if preview:
            x, y = points[moving]
            self.canvas.create_oval(x - 9, y - 9, x + 9, y + 9, outline=highlight,
                                    width=3, tags=("nav_network", "nav_node_drag"))
        elif self.selection in points:
            x, y = points[self.selection]
            self.canvas.create_oval(x - 8, y - 8, x + 8, y + 8, outline="#ffd166", width=2,
                                    tags="nav_network")

    def _draw(self, snapshot):
        visible = snapshot
        if self._localized is False:
            visible = dict(snapshot, pose=None, trajectory=())
        super()._draw(visible)
        self.canvas.delete("nav_path", "nav_goal", "nav_initial", "nav_select",
                           "nav_network", "nav_route", "nav_start", "nav_drawn",
                           "nav_fitted", "nav_snapped", "nav_auto", "nav_draw", "nav_dots",
                           "nav_traffic", "nav_pickup", "nav_dropoff")
        if not self._grid:
            return
        geometry = self._geometry()
        if self.network is not None:
            self._draw_network(geometry)
        if self.mode != "network":
            self._draw_routes(geometry)
        self._draw_vehicle_and_selection(visible, snapshot, geometry)

    def _draw_routes(self, geometry):
        loop = (self._dots_final and len(self.dots) > 3 and self.dots[0][2] is not None
                and self.dots[0] == self.dots[-1])
        # 打点链：虚线逐段连接，节点带序号；绿色是起始点，红色是最新点。
        if self.dots:
            pixels = [self._point(point[0], point[1], geometry) for point in self.dots]
            if len(pixels) > 1 and not self._dots_final:
                path = dotted_path_on_network(
                    [(point[0], point[1]) for point in self.dots],
                    [point[2] for point in self.dots], self.network)
                flat = [value for x, y, _yaw in path
                        for value in self._point(x, y, geometry)]
                self.canvas.create_line(*flat, fill="#f0a52b", width=2,
                                        dash=(5, 3), tags="nav_dots")
            for index, (x, y) in enumerate(pixels):
                if loop and index in (0, len(pixels)-1):
                    continue
                color = ("#5ad1a5" if index == 0 else
                         "#ed6670" if index == len(pixels) - 1 else "#ffd166")
                self.canvas.create_oval(x - 6, y - 6, x + 6, y + 6,
                                        fill=color, outline="#ffffff", width=1,
                                        tags="nav_dots")
                node_id = self.dots[index][2]
                label = "%d·#%s" % (index + 1, node_id) if node_id is not None else str(index + 1)
                self.canvas.create_text(x + 10, y - 10, text=label,
                                        fill=color, tags="nav_dots")
        # 原始绘制（细灰）→ 曲线拟合（橙）→ 贴路网规划（青色加粗）三层都在；
        # nav_draw 是抬笔前的实时轨迹。
        auto_colors = {
            "hybrid": "#45c6d6",
            "bfs": "#a98bff",
            "astar": "#5ad1a5",
        }
        for key in sorted(PLANNER_KEYS, key=lambda name: name == self.auto_selected):
            path = self.auto_candidates.get(key, ())
            if len(path) < 2:
                continue
            selected = key == self.auto_selected
            self._stroke(path, auto_colors[key], 4 if selected else 2,
                         ("nav_auto", "nav_auto_selected") if selected else "nav_auto",
                         geometry)
        self._stroke(self.drawn, "#8aa0a6", 2, "nav_drawn", geometry)
        self._stroke(self.fitted, "#f0a52b", 2, "nav_fitted", geometry)
        self._stroke(self.snapped, theme.ACCENT, 3, "nav_snapped", geometry)
        self._stroke(self._drawing, theme.WARN, 2, "nav_draw", geometry)
        if len(self.plan) > 1:
            points = [v for point in self.plan for v in self._point(*point, geometry)]
            self.canvas.create_line(*points, fill="#f0a52b", width=3, tags="nav_path")
            if self.canvas.find_withtag("vehicle"):
                self.canvas.tag_lower("nav_path", "vehicle")
        if not loop:
            self._marker(self.goal, "#ed6670", "目标", "nav_goal", geometry)
        if not loop or self.initial != self.start:
            self._marker(self.initial, "#a98bff", "初始位姿", "nav_initial", geometry)
        if self.start is not None:
            label = "计圈 #%s" % self.dots[0][2] if loop else "起点"
            self._marker(self.start, "#5ad1a5", label, "nav_start", geometry)

    def _draw_vehicle_and_selection(self, visible, snapshot, geometry):
        pose = visible.get("pose")
        if pose is not None:
            self.canvas.delete("vehicle")
            x, y = self._point(pose[0], pose[1], geometry)
            color = theme.WARN if snapshot.get("pose_stale") else "#00cfe9"
            angle = pose[2] - self._grid["origin"][2]
            self.canvas.create_oval(x-13, y-13, x+13, y+13, outline=color, width=3, tags="vehicle")
            self.canvas.create_oval(x-6, y-6, x+6, y+6, fill=color, outline="#ffffff", tags="vehicle")
            self.canvas.create_line(x, y, x+29*math.cos(angle), y-29*math.sin(angle),
                                    arrow="last", fill=color, width=4, tags="vehicle")
            label = "上次位置（已过期）" if snapshot.get("pose_stale") else "当前小车"
            text = self.canvas.create_text(x+19, y-17, anchor="sw", fill="#ffffff", font=theme.FONT_SMALL,
                text="%s\nx=%.2f  y=%.2f m  %.0f°" % (label, pose[0], pose[1], math.degrees(pose[2])),
                tags=("vehicle", "nav_vehicle_text"))
            bounds = self.canvas.bbox(text)
            if bounds:
                # Keep the coordinate callout inside the viewport at map edges.
                dx = max(0, 4-bounds[0]) - max(0, bounds[2]-self.canvas.winfo_width()+4)
                dy = max(0, 4-bounds[1]) - max(0, bounds[3]-self.canvas.winfo_height()+4)
                self.canvas.move(text, dx, dy)
                left, top, right, bottom = self.canvas.bbox(text)
                background = self.canvas.create_rectangle(left-3, top-2, right+3, bottom+2,
                    fill="#172128", outline=color, tags="vehicle")
                self.canvas.tag_lower(background, text)
        if self._selection and self._selection[0] == self._grid["revision"]:
            _, x, y, end_x, end_y = self._selection
            self.canvas.create_line(x, y, end_x, end_y, fill=theme.ACCENT, width=2,
                                    arrow="last", tags="nav_select")

    def on_tick(self, state=None):
        super().on_tick(state)
        snapshot = self._last_state
        pose = snapshot.get("pose") if self._localized is not False else None
        self.center_button.config(state="normal" if pose is not None else "disabled")
        if pose is not None:
            prefix = "上次位置（定位过期）" if snapshot.get("pose_stale") else "当前位置"
            self.pose_label.config(text="%s：x=%.2f m  y=%.2f m  朝向=%.0f°" %
                (prefix, pose[0], pose[1], math.degrees(pose[2])),
                fg=theme.WARN if snapshot.get("pose_stale") else theme.ACCENT)
        else:
            detail = self._localization_detail or "请启动导航定位，并标定实际位置与朝向"
            self.pose_label.config(text="当前位置：未定位；"+detail, fg=theme.WARN,
                                   wraplength=max(200, self.canvas.winfo_width()-100))
            if self._localized is False:
                self.info.config(text="尚无已确认的地图坐标；紫色初始位姿是手动标定点。", fg=theme.WARN)
        if self._selection_error:
            self.info.configure(text=self._selection_error, fg=theme.WARN)
        if self.mode == "network" and self.node_drag and self.node_drag.preview:
            drag = self.node_drag
            error = drag.preview.error
            self.info.configure(
                text="移动节点 %d（%.3f, %.3f）m · %s" % (
                    drag.node.id, *drag.target, error or "松开确认，Esc 取消"),
                fg=theme.ERR if error else theme.ACCENT)
