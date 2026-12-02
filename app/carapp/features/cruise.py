"""Cruise controls, live camera and PC-only operation evidence."""
import json
import math
import os
import threading
import time
import tkinter as tk
from datetime import datetime
from dataclasses import asdict

from carapp.config import save_preferences
from carapp.core.cruise import CruisePolicy, CruiseRunner, CruiseSettings
from carapp.core.laser_scan import LaserMonitor, SIDE_STOP_DISTANCE
from carapp.core.vehicle_tasks import VehicleTask
from carapp.features.base import Feature
from carapp.ui import theme
from carapp.ui.videoscreen import VehicleVideo
from carapp.ui.speedpicker import SpeedPicker


class CruiseTask(VehicleTask):
    """一台车的巡航任务：独立 runner + 录像状态。"""

    def __init__(self, feature, vehicle_id):
        self.feature = feature
        self.ctx = feature.ctx
        self.vehicle_id = vehicle_id
        self.runner = CruiseRunner(
            self.ctx, feature.monitor,
            lambda text: feature._notify(vehicle_id, text),
            monitor_for=feature.monitor_for)
        # 录像、事件、关键帧按车分开，两台车同时巡航不会互相覆盖。
        self.record = dict(dir=None, camera=None, settings=None, owns=False,
                           events=[], pending=[])
        cfg = self.ctx.cfg.get("cruise", {})
        try:
            self.runner.configure(CruiseSettings(
                detection_distance=float(cfg.get("detection_distance", .60)),
                speed=float(cfg.get("speed", .06)),
                mode=cfg.get("mode", "avoid"),
                scan_angle=float(cfg.get("scan_angle", 90.)),
                lidar_type=cfg.get("lidar_type", "standard")))
        except (ValueError, TypeError, KeyError, AttributeError):
            pass

    def active(self):
        return self.runner.running or bool(
            self.runner.thread and self.runner.thread.is_alive())

    def stop(self):
        self.runner.stop()
        self.feature._finish_record(self.vehicle_id)

class CruiseFeature(Feature):
    key = "cruise"
    title = "自动巡航 + 实时画面"
    stop_on_focus_loss = False
    # 巡航按启动时锁定的 vehicle_id 继续跑，切到别的车不打断。
    keep_task_on_vehicle_change = True
    MODES = {"avoid": "雷达避障", "follow": "雷达跟随", "guard": "雷达警卫"}
    MODE_HELP = {
        "avoid": "雷达避障：正前方只检查 60° 扇形；左右 30–120° 区域小于 0.15 m 时停车；后方忽略。",
        "follow": "雷达跟随：追踪检测距离内的最近目标，会前进、后退和转向；距离控制目标为检测距离的一半。",
        "guard": "雷达警卫：朝向检测距离内的最近目标，只转向，不前进或后退。",
    }

    def __init__(self, ctx):
        super().__init__(ctx)
        self.active = False
        self.monitor = LaserMonitor()          # 界面显示：当前 active 车的雷达
        self._monitors = {}                    # 后台任务：按会话各自的雷达
        # 一个连接一个 CruiseTask（见 CruiseTask）：1 号车在跑时切到 2 号车，
        # 2 号车仍能独立启动/停止，互不覆盖。
        self._cruise = self.tasks("cruise", lambda vid: CruiseTask(self, vid))
        self.record_lock = threading.RLock()

    # ---------- 按车的巡航器与录像状态 ----------
    @property
    def runner(self):
        """当前界面对应车的巡航器（UI 读写都走这里）。"""
        return self.runner_for(self.ctx.active_vehicle_id)

    def runner_for(self, vehicle_id):
        """按车取巡航器；首次使用时由 registry 创建，之后一直复用。"""
        return self._cruise.get(vehicle_id).runner

    def _record_for(self, vehicle_id):
        """按车取录像状态。"""
        return self._cruise.get(vehicle_id).record

    def monitor_for(self, vehicle_id):
        """返回该会话专属的 LaserMonitor；切车后旧任务仍读自己那份。"""
        vid = vehicle_id or self.ctx.active_vehicle_id or ""
        if vid not in self._monitors:
            self._monitors[vid] = LaserMonitor()
        return self._monitors[vid]

    def realtime_ros_handlers_for(self, vehicle_id):
        return {"/scan_raw": self.monitor_for(vehicle_id).update}

    @property
    def motion_vehicle_id(self):
        """兼容单值查询：优先当前车，否则任意一台在跑的。"""
        ids = self.motion_vehicle_ids
        if not ids:
            return None
        active = self.ctx.active_vehicle_id
        return active if active in ids else next(iter(ids))

    @property
    def _busy(self):
        return self.runner.running

    @property
    def _motion_thread(self):
        return self.runner.thread

    def build(self, parent):
        cfg = self.ctx.cfg.get("cruise", {})
        panel = tk.Frame(parent, bg=theme.PANEL, padx=12, pady=6)
        panel.pack(fill="x", padx=6, pady=4)
        modes = tk.Frame(panel, bg=theme.PANEL)
        modes.pack(fill="x", pady=(0, 6))
        self.mode = tk.StringVar(value=cfg.get("mode", "avoid"))
        if self.mode.get() not in self.MODES:
            self.mode.set("avoid")
        for value, title in self.MODES.items():
            tk.Radiobutton(modes, text=title, variable=self.mode, value=value,
                           command=self._mode_changed, bg=theme.PANEL, fg=theme.TEXT,
                           selectcolor=theme.PANEL_2, activebackground=theme.PANEL,
                           activeforeground=theme.ACCENT, font=theme.FONT,
                           anchor="w").pack(side="left", padx=(0, 22))
        row = tk.Frame(panel, bg=theme.PANEL)
        row.pack(fill="x")
        self.detection_distance = tk.StringVar(value=str(cfg.get("detection_distance", .60)))
        tk.Label(row, text="检测距离（米）", bg=theme.PANEL, fg=theme.TEXT,
                 font=theme.FONT).grid(row=0, column=0, sticky="w")
        tk.Spinbox(row, from_=.30, to=1.50, increment=.05,
                   textvariable=self.detection_distance, width=7, format="%.2f",
                   bg=theme.PANEL_2, fg=theme.ACCENT, insertbackground=theme.TEXT,
                   buttonbackground=theme.PANEL_2, font=theme.FONT_MONO,
                   relief="flat").grid(row=0, column=1, padx=(6, 16))
        self.speed_picker = SpeedPicker(row, label="移动速度（米/秒）", low=.02, high=.15,
                                        value=float(cfg.get("speed", .06)),
                                        presets=(.03, .06, .10, .15))
        self.speed_picker.grid(row=0, column=2, sticky="w", padx=(0, 10))
        self.speed = self.speed_picker.var
        actions = tk.Frame(panel, bg=theme.PANEL)
        actions.pack(fill="x", pady=(6, 0))
        for text, command, color in (
            ("应用设置", self.apply_settings, theme.ACCENT),
            ("▶ 启动巡航", self.start, theme.OK),
            ("■ 停止巡航", self.stop_current, theme.ERR),
        ):
            tk.Button(actions, text=text, command=command, bg=theme.PANEL_2, fg=color,
                      font=theme.FONT, relief="flat", padx=12, pady=6,
                      activebackground=theme.BORDER).pack(side="left", padx=(0, 8))
        limits_hint = tk.Label(panel, text="检测距离从雷达中心计量，范围 0.30–1.50 m；移动速度 0.02–0.15 m/s。切换模式后须重新启动。",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                 anchor="w", justify="left", wraplength=1050)
        limits_hint.pack(fill="x", pady=(4, 3))
        sector_hint = tk.Label(panel, text="正前方扇区为 -30°～+30°；左、右安全区为 ±30°～±120°，任一区小于 0.15 m 时停车；后方雷达不参与避障。",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                 anchor="w", justify="left", wraplength=1050)
        sector_hint.pack(fill="x", pady=(0, 3))
        self.mode_help = tk.Label(panel, text=self.MODE_HELP[self.mode.get()], bg=theme.PANEL,
                                  fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                                  anchor="w", justify="left", wraplength=1050)
        self.mode_help.pack(fill="x", pady=(0, 3))
        self.applied = tk.Label(panel, text="", bg=theme.PANEL, fg=theme.ACCENT,
                                font=theme.FONT_SMALL, anchor="w", justify="left", wraplength=1050)
        self.applied.pack(fill="x")
        self.phase = tk.Label(panel, text="待机：等待雷达和画面就绪后启动", bg=theme.PANEL,
                              fg=theme.TEXT, font=theme.FONT_BOLD, anchor="w", justify="left", wraplength=1050)
        self.phase.pack(fill="x", pady=(4, 3))
        self.sensor = tk.Label(panel, text="雷达：等待 /scan_raw", bg=theme.PANEL,
                               fg=theme.TEXT_DIM, font=theme.FONT_SMALL, anchor="w")
        self.sensor.pack(fill="x")
        ranges = tk.Frame(panel, bg=theme.PANEL)
        ranges.pack(fill="x", pady=(2, 0))
        self.front_range = tk.Label(ranges, text="正前方 --", bg=theme.PANEL,
                                    fg=theme.TEXT_DIM, font=theme.FONT_MONO)
        self.front_range.pack(side="left", padx=(0, 22))
        self.left_range = tk.Label(ranges, text="左方 --", bg=theme.PANEL,
                                   fg=theme.TEXT_DIM, font=theme.FONT_MONO)
        self.left_range.pack(side="left", padx=(0, 22))
        self.right_range = tk.Label(ranges, text="右方 --", bg=theme.PANEL,
                                    fg=theme.TEXT_DIM, font=theme.FONT_MONO)
        self.right_range.pack(side="left")
        hint = tk.Label(panel, text="采用原厂雷达避障、跟随和警卫策略，按配置的前方检测角处理雷达数据。"
                            "切页、失焦后继续巡航；雷达超时暂时停车，新数据恢复后自动继续。顶部可停止全部。",
                 bg=theme.PANEL, fg=theme.TEXT_DIM, font=theme.FONT_SMALL,
                 wraplength=1050, justify="left", anchor="w")
        hint.pack(fill="x", pady=(6, 0))
        def wrap(event):
            width = max(200, event.width-24)
            hint.configure(wraplength=width)
            limits_hint.configure(wraplength=width)
            self.applied.configure(wraplength=width)
            self.sensor.configure(wraplength=width)
            self.phase.configure(wraplength=width)
            self.mode_help.configure(wraplength=width)
            sector_hint.configure(wraplength=width)
        panel.bind("<Configure>", wrap)
        self.cam = VehicleVideo(parent, self.ctx)
        self.cam.pack(fill="both", expand=True, pady=(0, 6))
        try:
            self.runner.configure(self.read_settings())
        except ValueError as exc:
            self.ctx.log("巡航设置需修正："+str(exc))
        self._show_applied()

    def read_settings(self):
        try:
            cfg = self.ctx.cfg.get("cruise", {})
            return CruiseSettings(detection_distance=float(self.detection_distance.get()),
                                  speed=float(self.speed.get()), mode=self.mode.get(),
                                  scan_angle=float(cfg.get("scan_angle", 90.)),
                                  lidar_type=cfg.get("lidar_type", "standard"))
        except (ValueError, TypeError, OverflowError) as exc:
            raise ValueError("参数无效："+str(exc)) from exc

    def _show_applied(self):
        cfg = self.runner.settings
        text = "当前已应用：%s，检测距离 %.2f m，移动速度 %.2f m/s" % (
            self.MODES[cfg.mode], cfg.detection_distance, cfg.speed)
        self.applied.config(text=text, fg=theme.ACCENT)

    def _mode_changed(self):
        """A mode selection always ends the previous session; it never starts motors."""
        self.stop_current()
        self.mode_help.config(text=self.MODE_HELP[self.mode.get()])
        if self.apply_settings():
            self.runner.phase = "%s已选择，请点击启动巡航" % self.MODES[self.mode.get()]
            self.ctx.log(self.runner.phase)
        else:
            self.mode.set(self.runner.settings.mode)
            self.mode_help.config(text=self.MODE_HELP[self.mode.get()])

    def apply_settings(self):
        try:
            settings = self.read_settings()
            old = self.ctx.cfg.get("cruise", {})
            updated = dict(old, **settings.__dict__)
            updated.pop("front_back_distance", None)
            updated.pop("side_distance", None)
            self.ctx.cfg["cruise"] = updated
            try:
                save_preferences(self.ctx.cfg, ("cruise",))
            except OSError:
                self.ctx.cfg["cruise"] = old
                raise
            if settings.mode != self.runner.settings.mode:
                self.stop_current()
            self.runner.configure(settings)
            self._show_applied()
            self.ctx.log("巡航参数已应用：%s，检测距离 %.2f m，速度 %.2f m/s" %
                         (self.MODES[settings.mode], settings.detection_distance, settings.speed))
            return True
        except (ValueError, OSError) as exc:
            self.ctx.log("未应用巡航参数："+str(exc))
            return False

    def ros_subscriptions(self):
        return {"/scan_raw": 100}

    def realtime_ros_handlers(self):
        return {"/scan_raw": self.monitor.update}

    def reset_realtime_ros(self):
        self.monitor.reset()

    def on_ros_message(self, topic, msg, received_at):
        if topic == "/scan_raw":
            self.monitor.update(msg, received_at)

    def start(self):
        if not self.active:
            return
        runner = self.runner
        if runner.running:
            self.ctx.log("这台车（%s）已在巡航；要重新启动请先点「停止巡航」"
                         % self.car_config().get("profile_id", ""))
            return
        if self.motion_in_use_here():
            self.ctx.log("请先停止这台车上的其他底盘或夹取动作")
            return
        if not self.apply_settings():
            return
        try:
            scan = self.monitor.snapshot()
            probe = CruisePolicy()
            check = probe.decide(scan, runner.settings, runner.clock())
            if probe.waiting_for_scan:
                raise ValueError("请等待有效的新雷达数据后再启动巡航")
            if check[3]:
                raise ValueError(check[2])
            camera = self.task_camera()
            if not camera or not self.task_state().get("cam_connected"):
                raise ValueError("等待实时画面就绪后才能启动并记录巡航")
            record = self._record_for(self.ctx.active_vehicle_id)
            record["dir"] = self.ctx.save_dir(
                "自动巡航/"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"),
                self.task_vehicle_id)
            record["camera"], record["owns"] = camera, not camera.recording
            record["settings"] = asdict(runner.settings)
            record["events"] = []
            record["pending"] = []
            if record["owns"]:
                camera.start_record(record["dir"])
            runner.start(runner.settings)
        except (ValueError, OSError) as exc:
            self.ctx.log("未启动巡航："+str(exc))
            self._finish_record()

    def _notify(self, vehicle_id, text):
        vid = vehicle_id or self.ctx.active_vehicle_id
        task = self._cruise.peek(vid)
        runner = task.runner if task is not None else None
        prefix = "[%s] " % vid if len(self._cruise.ids()) > 1 else ""
        self.ctx.log("自动巡航：" + prefix + text)
        with self.record_lock:
            task = self._cruise.peek(vid)
            record = task.record if task is not None else None
            if not record or not record["dir"] or runner is None:
                return
            scan = runner.policy.last_scan or self.monitor_for(vid).snapshot()
            state = self.ctx.state_for(vid)
            record["events"].append(dict(time=time.time(), phase=text, raw_scan=scan,
                                         mode=runner.settings.mode,
                                         settings=asdict(runner.settings),
                                         pose=state.get("pose"), base=state.get("base_cmd"),
                                         lateral=state.get("base_vy"),
                                         decision=runner.policy.diagnostics))
            panel = getattr(self.cam, "_panels", {}).get(vid) if hasattr(self, "cam") else None
            frame = getattr(panel, "_last_frame", None)
            if frame is None and hasattr(self, "cam"):
                # 兼容离线测试/旧版单路画面直接挂在 self.cam 上的帧。
                frame = getattr(self.cam, "_last_frame", None)
            if frame:
                # Disk I/O belongs on the UI side, never inside the motor watchdog.
                record["pending"].append((len(record["events"]), frame))

    def _flush_frames(self, vehicle_id=None):
        vid = vehicle_id or self.ctx.active_vehicle_id
        with self.record_lock:
            task = self._cruise.peek(vid)
            record = task.record if task is not None else None
            if not record or not record["dir"]:
                return
            pending, record["pending"] = record["pending"], []
            directory = record["dir"]
        for index, frame in pending:
            ext = "jpg" if frame[2] == "jpeg" else "png"
            try:
                with open(os.path.join(directory, "阶段_%03d.%s" % (index, ext)), "wb") as out:
                    out.write(frame[1])
            except OSError as exc:
                self.ctx.log("巡航关键帧保存失败："+str(exc))

    def _finish_record(self, vehicle_id=None):
        vid = vehicle_id or self.ctx.active_vehicle_id
        with self.record_lock:
            task = self._cruise.peek(vid)
            record = task.record if task is not None else None
            if not record or not record["dir"]:
                return
            self._flush_frames(vid)
            if record["owns"] and record["camera"]:
                record["camera"].stop_record()
            path = record["dir"]
            runner = task.runner if task is not None else None
            settings = record["settings"] or asdict((runner or self.runner).settings)
            report = dict(host=self.ctx.car_config(vid).get("host", ""), settings=settings,
                          algorithm="vendor_lidar_controller", mode=settings["mode"],
                          events=record["events"],
                          result=runner.phase if runner is not None else "已停止",
                          vehicle_files_modified=[])
            try:
                with open(os.path.join(path, "运行记录.json"), "w", encoding="utf-8") as out:
                    json.dump(report, out, ensure_ascii=False, indent=2)
            except OSError as exc:
                self.ctx.log("巡航记录保存失败："+str(exc))
            finally:
                record.update(dir=None, camera=None, settings=None, owns=False)
            self.ctx.log("巡航录像及关键帧已保存到电脑："+path)

    def on_activate(self):
        self.active = True

    def on_deactivate(self):
        self.active = False

    def on_vehicle_change(self):
        # 切车不再停巡航（change_host 会跳过 keep_task 页面）。只清界面显示
        # 用的单例 monitor，逐车数据保留给后台任务继续跑。
        self.monitor.reset()

    def on_background_tick(self, st):
        self.runner          # 确保当前车有任务（切到新车的第一次 tick）
        for vid, task in self._cruise.items():
            running = task.active()
            status = dict(cruise_running=running,
                          cruise_waiting=running and task.runner.policy.waiting_for_scan)
            self.ctx.state_for(vid).update(**status)
            if vid == self.ctx.active_vehicle_id:
                st.update(status)
            record = task.record
            if record and record["dir"]:
                self._flush_frames(vid)
                if not running:
                    self._finish_record(vid)

    def on_tick(self, st):
        scan = self.monitor.snapshot()
        age = time.monotonic()-scan["received_at"]
        fresh = 0 <= age <= LaserMonitor.TIMEOUT and not scan["error"]
        decision = self.runner.policy.diagnostics
        display_scan = self.runner.policy.last_scan
        if self.runner.running and display_scan and decision.get("scan_sequence") == display_scan["sequence"]:
            values = dict(scan, target_distance=decision.get("target_distance"),
                          target_angle=decision.get("target_angle"))
        else:
            values = scan

        def valid_distance(key):
            value = values.get(key)
            return value if isinstance(value, (int, float)) and math.isfinite(value) and value > 0 else None

        def distance(key):
            value = valid_distance(key)
            return "%.2f m" % value if value is not None else "--"

        front = valid_distance("front_distance")
        left = valid_distance("left_side_distance")
        right = valid_distance("right_side_distance")
        self.front_range.config(
            text="正前方 %s" % distance("front_distance"),
            fg=theme.WARN if front is not None and front <= self.runner.settings.detection_distance
            else theme.OK if front is not None else theme.TEXT_DIM)
        self.left_range.config(
            text="左方 %s" % distance("left_side_distance"),
            fg=theme.ERR if left is not None and left < SIDE_STOP_DISTANCE
            else theme.OK if left is not None else theme.TEXT_DIM)
        self.right_range.config(
            text="右方 %s" % distance("right_side_distance"),
            fg=theme.ERR if right is not None and right < SIDE_STOP_DISTANCE
            else theme.OK if right is not None else theme.TEXT_DIM)
        if values.get("target_distance") is not None:
            target_text = "%s（%.1f°）" % (distance("target_distance"), values["target_angle"])
        else:
            nearest = [value for value in (front, left, right) if value is not None]
            target_text = "%.2f m" % min(nearest) if nearest else "未知"
        self.phase.config(text=self.runner.phase, fg=theme.WARN if self.runner.policy.waiting_for_scan
                          and self.runner.running else theme.OK if self.runner.running else theme.TEXT)
        self.sensor.config(text="雷达 %s｜最近目标 %s｜%s" %
                           ("就绪" if fresh else "不可用", target_text,
                            "延迟 %.2f s" % age if scan["received_at"] else "等待数据"),
                           fg=theme.OK if fresh else theme.ERR)
        self.cam.on_tick(st)

    def on_close(self):
        self.stop_all()
        self.cam.on_close()
