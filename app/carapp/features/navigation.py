"""Import a saved map, localize, preview a path and explicitly navigate to a goal."""
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, ttk

from carapp.config import APP_DIR, avoid_settings, save_preferences
from carapp.core.credentials import local_password
from carapp.core.laser_scan import LaserMonitor
from carapp.core.map_data import MapModel
from carapp.core.network_editor import NetworkEditor
from carapp.core.navigation_map import load_navigation_map, valid_target
from carapp.core.navigation_record import NavigationRecord
from carapp.core.navigation_remote import NavigationRemote
from carapp.core.navigation_session import NavigationSession
from carapp.core.road_network import find_road_network, load_road_network
from carapp.core.motion_target import capture_target
from carapp.features.base import Feature
from carapp.features.sandbox_navigation import SandboxNavigation
from carapp.ui import theme
from carapp.ui.mapping_camera import MappingCamera
from carapp.ui.videoscreen import VehicleVideo
from carapp.ui.navigation_map import NavigationMapPanel
from carapp.ui.speedpicker import SpeedPicker

ROAD_SNAP = .5   # metres: click-to-node tolerance when picking road nodes


class NavigationFeature(Feature):
    key = "navigation"
    title = "沙盘导航 + 实时展示"
    stop_on_focus_loss = False

    def __init__(self, ctx):
        super().__init__(ctx)
        self.model = MapModel()
        self.monitor = LaserMonitor()
        self.session = None
        self._retired_sessions = []
        self.bundle = None
        self.goal = None
        self.active = self.closed = self.engaged = False
        self._identity = self._car_identity()
        # 连接时锁定的控制目标：stop_all() 可能在切车之后由后台 tick 再次
        # 触发，带旧目标才能给旧车补零速，而不是停到新车上。
        self._motion_target = ""
        self._was_connected = False
        self._loads = queue.Queue()
        self._load_generation = 0
        self._loading = False
        self._navigate_after_plan = None
        self._planned_goal = None
        self.network = None
        self.network_path = None
        self.start_pose = None
        self.start_node = self.goal_node = None
        self.route = ()
        self._record = None
        self._last_frame = None
        self._last_goal_state = ""
        self._reported_paths = set()
        self._stop_requested = False
        self._map_label_text = "未导入地图"
        self._status_text = "导入已保存的 map.yaml，再连接并启动定位；点选目标后开始导航。"
        self._status_error = False
        self.sandbox = SandboxNavigation(self)
        self.editor = None
        self._edit_selected = None

    @property
    def motion_active(self):
        return bool(self._navigate_after_plan is not None or
                    self.sandbox.motion_active or
                    (self.session and self.session.snapshot().get("motion_active")) or
                    any(session.snapshot().get("motion_active") for session in self._retired_sessions))

    @property
    def motion_vehicle_id(self):
        """导航启动时锁定的车，供按车互斥与后台画面租约使用。"""
        return self._motion_target or None

    def _car_identity(self):
        """当前界面车的身份；必须读 active，不能读被 _motion_target 锁定那台。

        旧实现用 ``self.car_config()``，而它跟着 ``_motion_target`` 走，切车后
        身份永远不变，``on_vehicle_change`` 也就不触发，于是 SSH 一直连旧车。
        """
        getter = getattr(self.ctx, "car_config", None)
        car = getter() if callable(getter) else self.car_config()
        return car.get("profile_id"), car.get("host"), car.get("transport")

    def build(self, parent):
        self.parent = parent
        panel = tk.Frame(parent, bg=theme.PANEL, padx=8, pady=4)
        panel.pack(fill="x", padx=6, pady=4)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        self.btn_import = self._button(row, "导入地图（YAML）", self.import_map, theme.ACCENT)
        self.map_label = tk.Label(row, text="未导入地图", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                  anchor="w", font=theme.FONT_SMALL)
        self.map_label.pack(side="left", fill="x", expand=True, padx=6)
        self.sandbox.build(panel)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        self.peer = tk.Label(row, text="当前车：%s" % self.car_config()["host"],
                             bg=theme.PANEL, fg=theme.ACCENT, font=theme.FONT_SMALL)
        self.peer.pack(side="left", padx=4)
        self.username = tk.StringVar(value=self.ctx.cfg.get("terminal", {}).get("username", "pi"))
        self.password = tk.StringVar(value=local_password())
        for label, variable, width, show in (("SSH 用户", self.username, 8, ""),
                                              ("密码", self.password, 12, "●")):
            tk.Label(row, text=label, bg=theme.PANEL, fg=theme.TEXT_DIM).pack(side="left")
            tk.Entry(row, textvariable=variable, width=width, show=show, bg=theme.PANEL_2,
                     fg=theme.TEXT, insertbackground=theme.TEXT, relief="flat").pack(side="left", padx=4)
        self.btn_connect = self._button(row, "连接 / 检查", self.connect)
        self._button(row, "断开", self.disconnect)
        self.btn_start = self._button(row, "启动导航定位", self.start, theme.OK)
        self._button(row, "结束导航服务", self.finish)
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x", pady=2)
        self.mode = tk.StringVar(value="goal")
        for label, value in (("标记起点（路网）", "start"), ("标记目标", "goal"),
                             ("标定当前位置 / 朝向", "initial"), ("平移地图", "pan"),
                             ("人工路网（点节点+连线）", "network")):
            tk.Radiobutton(row, text=label, variable=self.mode, value=value,
                           command=self._mode_changed,
                           bg=theme.PANEL, fg=theme.TEXT, selectcolor=theme.BG,
                           activebackground=theme.PANEL, font=theme.FONT_SMALL).pack(side="left")
        self._button(row, "导入路网（YAML）", self.import_road_network)
        self._button(row, "路网标注器…", self.open_road_editor)
        # 运动相关控件单独一行：模式/工程按钮再多，也不会把「开始导航」挤出窗口。
        actions = tk.Frame(panel, bg=theme.PANEL)
        actions.pack(fill="x", pady=(2, 0))
        self.speed_picker = SpeedPicker(actions, label="速度（m/s）", low=.02, high=.15,
                                        value=float(self.ctx.cfg.get("navigation", {}).get("speed", .06)),
                                        presets=(.03, .06, .10, .15))
        self.speed_picker.pack(side="left", padx=(0, 6))
        self.speed = self.speed_picker.var
        self.btn_plan = self._button(actions, "仅规划路径", self.plan)
        self.btn_navigate = self._button(actions, "▶ 开始导航", self.navigate, theme.OK)
        self._button(actions, "■ 停止导航", self.stop_all, theme.ERR)
        self.hint = tk.Label(panel, text="先结束建图。标定或目标模式：左键点选位置，按住拖动设置朝向；右键拖动平移，滚轮缩放。"
                 "“人工路网”模式：左键点空处加节点、点两个节点连边；改完点“保存路网”写回工程。"
                 "导航期间切页可继续；顶部“停止全部”随时取消。速度在启动服务时生效。",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, anchor="w", justify="left", wraplength=1100, font=theme.FONT_SMALL)
        self.hint.pack(fill="x")
        self.status = tk.Label(panel, text=self._status_text, anchor="w", justify="left",
                               bg=theme.PANEL, fg=theme.ACCENT, font=theme.FONT_SMALL)
        self.status.pack(fill="x", pady=(3, 0))
        self.ready_label = tk.Label(panel, text="", anchor="w", justify="left",
                                    bg=theme.PANEL, fg=theme.WARN, font=theme.FONT_SMALL)
        self.ready_label.pack(fill="x")
        self.edit_bar = tk.Frame(panel, bg=theme.PANEL)
        self.edit_label = tk.Label(self.edit_bar, text="", bg=theme.PANEL, fg=theme.TEXT_DIM,
                                   anchor="w", font=theme.FONT_SMALL)
        self.edit_label.pack(side="left", padx=4)
        self._edit_button(self.edit_bar, "保存路网", self.save_edit_network, theme.OK)
        self._edit_button(self.edit_bar, "删除选中节点", self.delete_edit_node)
        self._edit_button(self.edit_bar, "撤销上一条边", self.undo_edit_edge)
        self._edit_button(self.edit_bar, "取消选中", self.clear_edit_selection)
        split = ttk.Panedwindow(parent, orient="horizontal")
        split.pack(fill="both", expand=True, padx=6, pady=(0, 4))
        self.map_panel = NavigationMapPanel(split, self.model, on_pose=self.select_pose)
        self.map_panel.set_localization(False, "请启动导航定位，并标定实际位置与朝向")
        self.cam = VehicleVideo(split, self.ctx, panel_factory=MappingCamera)
        split.add(self.map_panel, weight=1)
        split.add(self.cam, weight=1)
        self.ctx.add_frame_listener(self._on_frame)

    @staticmethod
    def _button(parent, text, command, color=None):
        button = tk.Button(parent, text=text, command=command, bg=theme.PANEL_2,
                           fg=color or theme.TEXT, relief="flat", activebackground=theme.BORDER,
                           font=theme.FONT_SMALL, padx=7, pady=4)
        button.pack(side="left", padx=3, pady=2)
        return button

    @staticmethod
    def _edit_button(parent, text, command, color=None):
        button = tk.Button(parent, text=text, command=command, bg=theme.PANEL_2,
                           fg=color or theme.TEXT, relief="flat", activebackground=theme.BORDER,
                           font=theme.FONT_SMALL, padx=6, pady=3)
        button.pack(side="left", padx=2, pady=2)
        return button

    # -- hand-built road graph ---------------------------------------------------
    def _mode_changed(self):
        self.map_panel.set_mode(self.mode.get())
        if self.mode.get() != "network" and self.editor is not None:
            # Unsaved hand edits are dropped; the saved project stays authoritative.
            self.editor = None
            self._edit_selected = None
            self.map_panel.set_network(self.network)
            self.map_panel.set_selection(None)
            self.map_panel.set_route(())
        self._update_edit_bar()

    def _ensure_editor(self):
        project = self.sandbox.project if self.sandbox else None
        if project is None:
            return None
        if self.editor is None or self.editor.project.path != project.path:
            self.editor = NetworkEditor(project)
            self._edit_selected = None
        return self.editor

    def _update_edit_bar(self):
        if not hasattr(self, "edit_bar"):
            return
        if self.mode.get() == "network" and self.sandbox and self.sandbox.project:
            self.edit_bar.pack(fill="x")
            if self.editor is None:
                self.edit_label.config(
                    text="人工路网：点地图放第一个节点（首次会读取道路范围，稍等约 1 s）；"
                         "再点另一个节点连线，点自己取消选中。")
            else:
                self.edit_label.config(text="人工路网：%d 节点 / %d 边%s" % (
                    len(self.editor.nodes), len(self.editor.edges),
                    "" if self._edit_selected is None else "，选中 %d" % self._edit_selected))
        else:
            self.edit_bar.pack_forget()
            self._edit_selected = None

    def _refresh_edit_overlay(self):
        self.map_panel.set_network(self.editor.network())
        self.map_panel.set_selection(self._edit_selected)
        self.map_panel.set_route(())
        self.map_panel.set_plan([])
        self._update_edit_bar()

    def _network_click(self, x, y):
        editor = self._ensure_editor()
        if editor is None:
            return self._notice("请先导入沙盘工程，再人工编辑路网。", True)
        node_id = editor.node_near(x, y)
        if node_id is None:
            node_id, error = editor.add_node(x, y)
            if error:
                return self._notice("新增节点失败：" + error, True)
            self._edit_selected = node_id
            self._refresh_edit_overlay()
            return self._notice("新增节点 %d；再点另一个节点就连成一段。" % node_id)
        if self._edit_selected is None:
            self._edit_selected = node_id
            self._refresh_edit_overlay()
            return self._notice("选中节点 %d；再点另一个节点连线，点自己取消。" % node_id)
        if self._edit_selected == node_id:
            self._edit_selected = None
            self._refresh_edit_overlay()
            return self._notice("已取消选中。")
        ok, message = editor.connect(self._edit_selected, node_id)
        if not ok:
            self._refresh_edit_overlay()
            return self._notice("连线失败：" + message, True)
        self._edit_selected = node_id
        self._refresh_edit_overlay()
        return self._notice(message)

    def open_road_editor(self):
        """Open the standalone annotation window on the imported sandbox project."""
        project = self.sandbox.project if self.sandbox else None
        if project is None:
            return self._notice("先导入沙盘工程，再打开路网标注器。", True)
        app_dir = Path(__file__).resolve().parents[2]
        try:
            subprocess.Popen([sys.executable, "-m", "carapp.road_editor", str(project.path)],
                             cwd=str(app_dir))
        except OSError as exc:
            return self._notice("打开路网标注器失败：" + str(exc), True)
        return self._notice("已打开独立的「沙盘路网标注」窗口；保存后回到本页点「导入沙盘工程」"
                            "重新载入，就能用新路网规划。")

    def save_edit_network(self):
        if self.motion_active:
            return self._notice("请先停止导航，再保存路网。", True)
        editor = self.editor
        if editor is None:
            return self._notice("还没有手工改动；先点几个节点再连线。", True)
        try:
            project = editor.save()
        except (OSError, ValueError) as exc:
            return self._notice("保存失败：" + str(exc), True)
        self.sandbox.project = project
        self.network = project.network
        self.network_path = project.path
        self.route = ()
        self.goal = self.goal_node = None
        self.map_panel.set_network(self.network)
        self.map_panel.set_route(())
        self.map_panel.set_plan([])
        self.map_panel.set_selection(None)
        self.editor = None
        self._edit_selected = None
        self._update_edit_bar()
        return self._notice("路网已保存到工程：%d 节点 / %d 条边（含反向），可直接规划。" % (
            len(self.network), len(project.metadata.get("edge_widths") or {})))

    def delete_edit_node(self):
        if self.editor is None or self._edit_selected is None:
            return self._notice("先点一个节点把它选中，再删除。", True)
        node_id = self._edit_selected
        error = self.editor.remove_node(node_id)
        if error:
            return self._notice(error, True)
        self._edit_selected = None
        self._refresh_edit_overlay()
        return self._notice("已删除节点 %d 和它相连的边；改动还没保存。" % node_id)

    def undo_edit_edge(self):
        if self.editor is None or not self.editor.edges:
            return self._notice("还没有连线可撤销。", True)
        edge = sorted(self.editor.edges)[-1]
        self.editor.remove_edge(*edge)
        self._refresh_edit_overlay()
        return self._notice("已撤销连线 %d–%d；改动还没保存。" % edge)

    def clear_edit_selection(self):
        self._edit_selected = None
        self._refresh_edit_overlay()
        return self._notice("已取消选中。")

    def _notice(self, text, error=False):
        self._status_text, self._status_error = str(text), bool(error)
        self.ctx.log("沙盘导航：" + str(text))
        if self._record:
            try:
                self._record.event(str(text))
            except OSError as exc:
                self.ctx.log("导航记录写入失败：" + str(exc))
                # 记录写不进去就不再继续开车，但必须把原因留在界面上，
                # 否则表现成“点开始导航后自己取消”，现场无从判断。
                self._status_text, self._status_error = "导航记录写入失败，已停止导航：%s" % exc, True
                self.stop_all()

    def import_map(self, path=None):
        remote = self.session.snapshot() if self.session else {}
        if self.motion_active or remote.get("running") or remote.get("busy"):
            self._notice("请先停止导航并结束导航服务，再更换地图。", True)
            return False
        if not path:
            path = filedialog.askopenfilename(parent=self.ctx.root, title="选择已保存的地图 YAML",
                initialdir=str(Path(APP_DIR) / "savedMap"), filetypes=[("ROS 地图", "*.yaml *.yml")])
        if not path:
            return False
        self._load_generation += 1
        generation = self._load_generation
        self._loading = True
        def work():
            try:
                bundle = load_navigation_map(path)
                model = MapModel()
                if not model.accept_map(bundle.grid_message, time.monotonic()):
                    raise ValueError(model.snapshot().get("error"))
                result, error = (bundle, model), None
            except Exception as exc:
                result, error = None, str(exc)
            self._loads.put((generation, result, error))
        threading.Thread(target=work, name="navigation-map-import", daemon=True).start()
        self._notice("正在读取地图…")
        return True

    def _install_map(self, bundle, model):
        self.sandbox.reset()
        self.bundle, self.goal = bundle, None
        self._planned_goal = None
        self.start_pose = None
        self.start_node = self.goal_node = None
        self.route = ()
        self.model = model
        self.map_panel.set_model(model)
        self.map_panel.set_goal(None)
        self.map_panel.set_plan([])
        self.map_panel.set_initial(None)
        self.map_panel.set_network(None)
        self.map_panel.reset_view()
        self._map_label_text = "%s | %d × %d | %.3f m/格" % (
            bundle.source_path.name, bundle.width, bundle.height, bundle.resolution)
        beside_map = find_road_network(bundle.source_path) if bundle.source_path else None
        if beside_map:
            try:
                self._install_network(load_road_network(beside_map), beside_map)
                return
            except ValueError as exc:
                self.network, self.network_path = None, None
                self._notice("地图已导入；同目录路网无法读取：%s" % exc, True)
                return
        self.network, self.network_path = None, None
        self._notice("地图已导入；连接并启动导航定位后，先标定小车实际位置和朝向。")

    def _install_network(self, network, path=None):
        self.network, self.network_path = network, path
        self.start_pose = None
        self.start_node = self.goal_node = None
        self.route = ()
        self.map_panel.set_network(network)
        self.map_panel.set_route(())
        self.map_panel.set_plan([])
        if not network:
            return self._notice("已清除路网。")
        grid = getattr(self.bundle, "grid", None) if self.bundle else None
        problems = network.check_map(grid) if grid else ()
        text = "路网已载入：%d 个节点 / %d 条有向边。" % (len(network), len(network.edges()))
        if problems:
            text += " 其中 %d 处与当前地图不一致（节点或边落在障碍/未知区域）。" % len(problems)
        text += "选“标记起点（路网）”后点节点，再点目标节点即可推演路径。"
        self._notice(text, bool(problems))

    def import_road_network(self, path=None):
        if self._loading or self.motion_active:
            return self._notice("请等待地图导入或停车完成，再载入路网。", True)
        if not self.bundle:
            return self._notice("请先导入地图，再导入路网。", True)
        if path is None:
            path = filedialog.askopenfilename(title="导入路网 YAML",
                initialdir=str(Path(APP_DIR) / "savedMap"),
                filetypes=[("路网 YAML", "*.yaml *.yml"), ("所有文件", "*.*")])
            if not path:
                return False
        try:
            network = load_road_network(path)
        except (ValueError, OSError) as exc:
            return self._notice("路网读取失败：%s" % exc, True)
        self.sandbox.reset()
        self._install_network(network, Path(path))
        return True

    def _road_node(self, x, y, what):
        if self.network is None:
            self._notice("当前地图没有路网：点“导入路网（YAML）”，或把 road_network.yaml 放在地图同目录后重新导入地图。", True)
            return None
        node, metres = self.network.nearest_node(x, y)
        if metres > ROAD_SNAP:
            self._notice("%s离最近节点 %d 有 %.2f m（上限 %.2f m），请点在路网节点上。" % (
                what, node.id, metres, ROAD_SNAP), True)
            return None
        return node

    def _route_goal_pose(self, ids):
        last = self.network.node(ids[-1])
        if last.yaw is not None:
            yaw = last.yaw
        elif len(ids) > 1:
            before = self.network.node(ids[-2])
            yaw = math.atan2(last.y - before.y, last.x - before.x)
        else:
            yaw = 0.
        return float(last.x), float(last.y), float(yaw)

    def _preview_route(self):
        """Pure offline planning: no car, ROS or SSH involved."""
        if self.sandbox.project:
            return self.sandbox.plan(preview_start=self.start_pose)
        if self.network is None:
            return False
        if self.start_node is None or self.goal_node is None:
            self.route = ()
            self.map_panel.set_route(())
            self.map_panel.set_plan([])
            self._planned_goal = None
            if self.start_node is not None:
                self._notice("起点：节点 %d；再点一个目标节点即可推演路径。" % self.start_node.id)
            elif self.goal_node is not None:
                self._notice("目标：节点 %d；再点一个标记起点节点即可推演路径。" % self.goal_node.id)
            return False
        try:
            ids = self.network.shortest_path(self.start_node.id, self.goal_node.id)
            points = self.network.dense_path(ids)
        except ValueError as exc:
            self.route = ()
            self.map_panel.set_route(())
            self.map_panel.set_plan([])
            self._notice("路网推演失败：%s" % exc, True)
            return False
        self.route = ids
        self.goal = self._route_goal_pose(ids)
        self.goal_node = self.network.node(ids[-1])
        self._planned_goal = None
        self.map_panel.set_goal(self.goal)
        self.map_panel.set_route(ids)
        self.map_panel.set_plan(points)
        self._notice("路网路径：%s；%.2f m / %d 个插值点。%s" % (
            " → ".join(str(node_id) for node_id in ids), self.network.path_length(ids), len(points),
            "旧路网仅作预览；实车沿道路行驶请先配准并导入沙盘工程。"))
        return True

    def connect(self):
        if self._loading or self.motion_active or self.motion_in_use_here():
            self._notice("请等待地图导入或停车完成，并停止其他运动后再连接。", True)
            return
        self.disconnect()
        car = self.car_config()
        guard = None
        if car.get("transport") == "wifi":
            from carapp.core.connection import require_wifi
            profile = next((p for p in self.ctx.cfg.get("cars", []) if p.get("id") == car.get("profile_id")), {})
            guard = lambda: require_wifi(profile.get("ssid"))
        try:
            remote = NavigationRemote(car["host"], self.username.get().strip(), self.password.get(),
                port=int(self.ctx.cfg.get("terminal", {}).get("port", 22)), profile_id=car.get("profile_id", ""),
                known_hosts=os.path.join(APP_DIR, "config", "ssh_known_hosts"), connection_guard=guard,
                motion_interlock=getattr(self.ctx, "motion_interlock", None))
            self.session = NavigationSession(remote)
            self._motion_target = capture_target(self.ctx)
            self.session.submit("connect")
            self._notice("正在检查车端 Nav2、定位和传感器…")
        except Exception as exc:
            self._notice(str(exc), True)

    def _reset_pose(self):
        self.model.reset(keep_map=True)
        if hasattr(self, "map_panel"):
            self.map_panel.set_localization(False, "请启动导航定位，并标定实际位置与朝向")

    def disconnect(self):
        self.stop_all()
        if self.session:
            retired = self.session
            # 旧会话不能只关连接：Nav2 目标仍在车端跑，必须显式撤销并停车，
            # 否则从本页再也停不掉那台车。
            retired.request_cancel(stop=True)
            retired.close_async()
            self._retired_sessions.append(retired)
            self.session = None
        self.engaged = False
        self._motion_target = ""
        self._last_frame = None
        self._reset_pose()
        self.monitor.reset()
        if not self.motion_active:
            self._finish_record()

    def start(self):
        remote = self.session.snapshot() if self.session else {}
        st = self.task_state().snapshot()
        if not self.bundle or self._loading:
            return self._notice("请先导入地图。", True)
        if not remote.get("connected") or not st.get("ws_connected"):
            return self._notice("请先连接 ROS 和导航服务。", True)
        if remote.get("running") or self.motion_active or self.motion_in_use_here():
            return self._notice("请先停止其他运动；导航服务已启动时请先结束服务。", True)
        if not st.get("cam_connected"):
            return self._notice("请等待实时画面恢复，以便直接在电脑记录导航。", True)
        try:
            speed = float(self.speed.get())
            if not math.isfinite(speed) or not .02 <= speed <= .15:
                raise ValueError("导航速度需在 0.02–0.15 m/s")
            self.ctx.cfg.setdefault("navigation", {})["speed"] = speed
            save_preferences(self.ctx.cfg, ("navigation",))
            upload = self.sandbox.project.upload() if self.sandbox.project else self.bundle.as_upload()
            self._start_record()
            if not self.session.submit("start", upload, speed=speed,
                                       avoid=avoid_settings(self.task_config())):
                self._finish_record()
                return self._notice("导航服务正在处理操作，请稍后重试。", True)
            self._reset_pose()
            self._notice("正在上传地图并启动定位；此步骤不会驱动车轮。")
        except Exception as exc:
            self._finish_record()
            self._notice(str(exc), True)

    def finish(self):
        target = self._motion_target
        self.engaged = False
        self._navigate_after_plan = None
        if self.session:
            self.session.request_cancel(stop=True)
        self.ctx.stop_base(target)
        self._motion_target = ""
        self._notice("已请求结束导航服务，等待车端确认停止。")

    def select_pose(self, mode, x, y, yaw):
        if self.motion_active:
            return self._notice("请先停止当前导航，再修改目标或定位。", True)
        if mode == "network":
            return self._network_click(float(x), float(y))
        if not self.bundle or not valid_target(self.bundle, x, y) or not math.isfinite(yaw):
            return self._notice("请选择地图内的空闲区域；障碍物和未知区域不能作为位置。", True)
        pose = float(x), float(y), float(yaw)
        if mode == "start":
            node = self._road_node(x, y, "起点")
            if node is None:
                return
            pose = (float(node.x), float(node.y), 0. if node.yaw is None else float(node.yaw))
            self.start_pose, self.start_node = pose, node
            self.map_panel.set_start(pose, node.id)
            self._preview_route()
            return
        if mode == "initial":
            remote = self.session.snapshot() if self.session else {}
            if not self.engaged or not remote.get("running") or self.motion_in_use_here():
                return self._notice("先启动导航定位，并停止其他运动，再标定当前位置。", True)
            if self.session.submit("initial_pose", *pose):
                self._reset_pose()
                self.map_panel.set_initial(pose)
                self.map_panel.set_plan([])
                self._notice("已发送当前位置和朝向，等待雷达定位确认。")
        else:
            if self.network is not None:
                node = self._road_node(x, y, "目标")
                if node is None:
                    return
                self.goal_node = node
                if self.start_node is None:
                    self.map_panel.set_goal((node.x, node.y,
                                             0. if node.yaw is None else float(node.yaw)))
                    if self.sandbox.project:
                        self.sandbox.plan()
                        return
                    self._notice("目标：节点 %d；再点一个标记起点节点即可推演路网路径。" % node.id)
                    return
                self.route = ()
                self.map_panel.set_plan([])
                self._preview_route()
                return
            self.goal_node = None
            self.goal = pose
            self._planned_goal = None
            self.map_panel.set_goal(pose)
            self.map_panel.set_plan([])
            self._notice("目标：%.2f, %.2f m / %.0f°；可预览路径或点击开始导航。" %
                         (pose[0], pose[1], math.degrees(pose[2])))
            if self._ready():
                self.plan()

    def ready_blockers(self):
        """Return the human-readable reasons the start button cannot run yet."""
        reasons = []
        remote = self.session.snapshot() if self.session else {}
        scan, now = self.monitor.snapshot(), time.monotonic()
        state = self.task_state().snapshot()
        if not self.session:
            reasons.append("尚未连接导航服务（点“连接 / 检查”）")
        elif not remote.get("connected"):
            reasons.append("SSH 已断开，请重新连接")
        if not remote.get("running"):
            reasons.append("导航定位未启动（点“启动导航定位”）")
        elif not remote.get("ready"):
            reasons.append("车端定位未就绪（等待雷达定位确认，或先标定当前位置）")
        if not state.get("ws_connected"):
            reasons.append("ROS 未连接")
        if not state.get("cam_connected"):
            reasons.append("实时画面未连接")
        record = self._record
        if record is None:
            reasons.append("导航录像未开始（启动导航定位后自动开始）")
        elif record.camera is not self.task_camera() or not record.camera.recording:
            reasons.append("实时画面未在录制")
        if scan.get("error") or now - scan.get("received_at", 0) >= .8:
            reasons.append("雷达数据未就绪")
        if self.motion_in_use_here():
            reasons.append("其他功能正在占用底盘")
        return reasons

    def _ready(self):
        return not self.ready_blockers()

    def plan(self):
        if self.sandbox.project is not None:
            return self.sandbox.plan(preview_start=self.start_pose)
        if not self.goal or not self._ready() or self.motion_active:
            self._notice("规划未就绪：请先导入地图、启动服务、确认定位并标记空闲目标。", True)
            return False
        if self.route:
            # Preview the planner's own path from the chosen road node: plan only
            # computes a path and never grants motion.
            accepted = self.session.submit("plan", *self.goal, start=self.start_pose)
        else:
            accepted = self.session.submit("plan", *self.goal)
        if accepted:
            self._notice("正在计算可通行路径…")
        return accepted

    def navigate(self):
        if self.network is not None:
            return self.sandbox.plan(launch=True)
        if not self.plan():
            return False
        self._stop_requested = False
        self._navigate_after_plan = self.goal
        return True

    def stop_all(self):
        self.sandbox.stop()
        self._navigate_after_plan = None
        self._stop_requested = True
        if self.session:
            self.session.request_cancel()
        self.ctx.stop_base(self._motion_target)

    def ros_subscriptions(self):
        return {"/tf": 100, "/tf_static": 0, "/scan_raw": 100}

    def realtime_ros_handlers(self):
        return {"/scan_raw": self._accept_scan}

    def _accept_scan(self, msg, received_at):
        if not self.closed:
            self.monitor.update(msg, received_at)

    def reset_realtime_ros(self):
        self.monitor.reset()

    def on_ros_message(self, topic, msg, received_at):
        if self.closed or not self.engaged:
            return
        if topic in ("/tf", "/tf_static"):
            self.model.accept_tf(msg, received_at, static=topic == "/tf_static")
        elif topic == "/odom":
            self.model.accept_odom(msg, received_at)

    def on_activate(self):
        self.active = True

    def on_deactivate(self):
        self.active = False

    def on_vehicle_change(self):
        self.disconnect()
        self.goal = None
        self.map_panel.set_goal(None)
        self.map_panel.set_plan([])
        self.map_panel.set_initial(None)
        self._identity = self._car_identity()

    def on_background_tick(self, st):
        if self.closed:
            return
        self._retired_sessions = [session for session in self._retired_sessions
                                  if session.snapshot().get("busy") or session.snapshot().get("motion_active")]
        if self._identity != self._car_identity():
            self.on_vehicle_change()
        connected = bool(st.get("ws_connected"))
        if self._was_connected and not connected:
            self.disconnect()
            self._notice("ROS 已断开，导航已取消；恢复连接后需重新手动启动。", True)
        self._was_connected = connected
        while True:
            try:
                generation, bundle, error = self._loads.get_nowait()
            except queue.Empty:
                break
            if generation != self._load_generation:
                continue
            self._loading = False
            if error:
                self._notice("地图导入失败：" + error, True)
            else:
                self._install_map(*bundle)
        if self.session:
            for event in self.session.drain():
                self._handle_event(event)
        self.sandbox.on_background_tick()
        if self._record and self._record.camera is not self.task_camera():
            self.finish()
            self._finish_record()
            self._notice("摄像头连接已更换，已结束本次导航；请等待新画面后重新启动定位。", True)
        if self.motion_active and not self._stop_requested and not self._ready():
            self.stop_all()
            self._notice("定位、雷达、画面或运动许可失效，已请求取消导航。", True)
        remote = self.session.snapshot() if self.session else {}
        status = dict(navigation_running=self.motion_active,
                      navigation_status=remote.get("goal_state", "未启动") if self.engaged else "未启动")
        st.update(status)
        self.task_state().update(**status)
        if self._record and (not self.engaged and not remote.get("busy") and not remote.get("running")):
            self._finish_record()

    def _show_ready_hint(self):
        """Explain why the start button is grey, so the page never fails silently."""
        label = getattr(self, "ready_label", None)
        if label is None:
            return
        if self.motion_active:
            text = ""
        elif self.goal is None:
            text = "开始导航不可用：先在路网上标记一个目标。"
        else:
            reasons = self.ready_blockers()
            text = ("开始导航暂不可用：" + "；".join(reasons) + "。") if reasons else ""
        if label.cget("text") != text:
            label.config(text=text)

    def _handle_event(self, event):
        if event.get("stale") or event.get("canceled"):
            return
        op, result, error = event["operation"], event.get("result") or {}, event.get("error")
        if error:
            if op == "initial_pose":
                # A rejected initial pose never justifies cancelling a healthy
                # session: the user only needs to click again once AMCL is up.
                self._notice("标定位置未提交：%s；请稍候再点一次“标定当前位置 / 朝向”。" % error, True)
                return
            self.stop_all()
            self._notice("%s 失败：%s" % (op, error), True)
            if op in ("start", "connect", "status"):
                self.engaged = False
                self.model.clear_map_pose()
                self.map_panel.set_localization(False, "定位服务未启动或连接失效，请查看上方状态")
            return
        if self._record:
            paths = result.get("temporary_paths") or result.get("remote_files") or []
            paths = [path for path in paths if path not in self._reported_paths]
            if paths:
                try:
                    self._record.event("车端导航临时文件", remote_paths=paths)
                    self._reported_paths.update(paths)
                    for path in paths:
                        self.ctx.log("车端导航临时文件：" + path)
                except OSError:
                    self.stop_all()
        if op == "start":
            self.engaged = bool(result.get("running"))
            self._stop_requested = False
            self._notice("导航定位已启动；请选择“标定当前位置 / 朝向”，在地图上按住拖出车头方向。")
        elif op == "connect":
            self._notice(result.get("detail", "检查完成，请导入地图并启动导航定位。"))
        elif op == "plan":
            target = event.get("target")
            if target is None or tuple(target) != self.goal:
                return
            path = result.get("path", [])
            self.map_panel.set_plan(path)
            self._planned_goal = self.goal if path else None
            pending, self._navigate_after_plan = self._navigate_after_plan, None
            self._notice("路径已规划，长度约 %.2f m。" % float(result.get("length", 0)))
            if pending and pending == self.goal and path and self._ready():
                if not self.session.submit("navigate", *pending):
                    self._notice("导航请求未提交，服务正在处理操作；请再次点击开始导航。", True)
        elif op == "initial_pose":
            if result.get("queued"):
                self._notice("定位服务还在激活；初始位置已排队，激活后会自动提交，请稍等。")
            else:
                self._notice("当前位置已提交；等待定位就绪后，标记目标。")
        elif op == "stop":
            self.engaged = False
            self._notice("导航服务已结束。")
        elif op == "cancel":
            self._notice("导航已取消；再次移动需点击开始导航。")
        elif op == "status" and not result.get("running", True):
            self.engaged = False
            self._notice("导航服务已停止；需手动重新启动定位。", True)
        if result.get("connected") is False:
            self.engaged = False
            self.stop_all()
        if op in ("start", "status", "initial_pose", "stop"):
            self._accept_navigation_pose(event)
        if op == "status":
            self.sandbox.on_status(result)
        if "path" in result and op == "status" and (self.motion_active or self._planned_goal == self.goal):
            self.map_panel.set_plan(result["path"])
        phase = result.get("goal_state")
        if phase and phase != self._last_goal_state:
            self._last_goal_state = phase
            labels = {"navigating": "正在前往目标", "succeeded": "已到达目标", "canceled": "导航已取消",
                      "aborted": "导航失败，车辆已停", "error": "导航异常，车辆已停",
                      "paused": "导航暂停，等待通行"}
            if phase in labels:
                detail = str(result.get("detail") or "").strip()
                text = labels[phase]
                if phase == "paused":
                    # 车端的 detail 已经写清是红灯还是障碍、距离多少。
                    text = detail or text
                elif phase in ("canceled", "aborted", "error") and detail and detail != text:
                    text = "%s：%s" % (text, detail)
                self._notice(text, phase in ("aborted", "error"))
                self._keyframe(phase)

    def _accept_navigation_pose(self, event):
        """Show the car-side map localization even if the UI missed a TF edge."""
        result = event.get("result") or {}
        now = time.monotonic()
        try:
            received_at = float(event.get("received_at", now))
            age = float(result.get("pose_age", 0.))
            valid_age = math.isfinite(age) and math.isfinite(received_at) and 0. <= age <= self.model.POSE_TIMEOUT
            valid_age = valid_age and 0. <= now - received_at + age <= self.model.POSE_TIMEOUT
            confirmed = self.engaged and result.get("localized") is True and valid_age
            accepted = confirmed and self.model.accept_map_pose(result.get("pose"), received_at-age,
                frame_id=result.get("pose_frame", "map"))
        except (TypeError, ValueError, OverflowError):
            accepted = False
        if accepted:
            self.map_panel.set_localization(True)
        else:
            self.model.clear_map_pose()
            detail = "请启动导航定位，并标定实际位置与朝向" if not self.engaged else "等待雷达确认定位；标定点不是实时位置"
            self.map_panel.set_localization(False, detail)

    def on_tick(self, st):
        if self.closed:
            return
        width = max(300, self.parent.winfo_width() - 30)
        self.hint.config(wraplength=width)
        self.status.config(text=self._status_text, fg=theme.ERR if self._status_error else theme.ACCENT,
                           wraplength=width)
        self.map_label.config(text=self._map_label_text)
        self.peer.config(text="当前车：%s" % self.car_config()["host"])
        self.sandbox.on_tick()
        self.btn_import.config(state="disabled" if self._loading or self.engaged or self.motion_active else "normal")
        self.btn_navigate.config(state="normal" if self.goal and self._ready() and not self.motion_active else "disabled")
        self._show_ready_hint()
        self.map_panel.on_tick(st)
        self.cam.on_tick(st)

    def _on_frame(self, timestamp, payload, mode):
        self._last_frame = timestamp, payload, mode

    def _start_record(self):
        self._finish_record()
        self._reported_paths.clear()
        folder = self.ctx.save_dir("沙盘导航/" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        self._record = NavigationRecord(folder, self.task_camera(), self._identity)
        self._keyframe("导航准备")
        self.ctx.log("导航录像和关键帧直接保存在电脑：" + str(self._record.folder))

    def _keyframe(self, label):
        if self._record and self._last_frame:
            try:
                self._record.frame(label, self._last_frame)
            except OSError:
                self.stop_all()

    def _finish_record(self):
        record, self._record = self._record, None
        if record:
            try:
                record.frame("导航结束", self._last_frame)
            except OSError as exc:
                self.ctx.log("导航记录写入失败：" + str(exc))
            finally:
                try:
                    record.finish()
                except OSError as exc:
                    self.ctx.log("导航记录写入失败：" + str(exc))

    def on_close(self):
        self.closed = True
        self.sandbox.close()
        self._load_generation += 1
        self.disconnect()
        self._finish_record()
        self.map_panel.on_close()
        self.cam.on_close()
