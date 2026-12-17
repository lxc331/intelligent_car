"""Controls for colour tracking, per-car pickup calibration and supervised approach."""
import importlib.util
import json
import os
import threading
import time
import tkinter as tk

from carapp.config import save_preferences, validate_servo_targets
from carapp.core.motion_target import capture_target, target_is_current
from carapp.core.color_tracker import COLORS, ColorTracker
from carapp.core.pick_approach import approach_config
# 标定键、准备姿态、可用话题的规则只保留一份实现，导航途中自动夹取用的是
# 同一组函数；这里不再各自维护一套，否则两边迟早分叉。
from carapp.core.pick_reference import (calibration_key,
                                        car_identity as reference_identity,
                                        find_calibration, frame_topic_ok,
                                        preparation_pose)
from carapp.core.visual_pick import (VisualPickRunner, calibration_problem,
                                     validate_calibration, validate_pick_reference)
from carapp.ui import theme


class TrackingPickControls:
    def __init__(self, parent, owner):
        self.owner, self.ctx = owner, owner.ctx
        self.cfg = self.ctx.cfg["tracking_pick"]
        self.runner = None
        # 颜色分析默认关闭。只有勾选本页开关后才订阅 /image_raw 并启动
        # ColorTracker；摄像头连接本身仍由公共 CameraStream 保持。
        self._analysis_enabled = False
        # 每台车一个追踪运行器：1 号车在追踪时切到 2 号车，「一键追踪夹取」
        # 会创建 2 号车自己的 runner，而不是复用/覆盖 1 号车那个。
        self._runners = {}
        self.events = []
        self.prepared_at = 0
        self.available = importlib.util.find_spec("PIL") is not None
        # 每台车一个颜色追踪器：共享一个 tracker 时，2 号车的帧会覆盖 1 号车
        # 的目标，让旧车的 runner 朝新车的目标开车。
        self._trackers = {}
        # 按车帧通道：每台车一条，和画面墙同一机制。公共通道只广播被控车，
        # 追踪任务跨车继续时不能再用它（那会把新车的画面当成旧车的目标）。
        self._frame_listeners = {}
        box = owner._section(parent, "视觉追踪夹取（目标需在视野内，首次先标定）")
        row = tk.Frame(box, bg=theme.PANEL)
        row.pack(fill="x")
        self.color_var = tk.StringVar(value=next((cn for cn,en in COLORS.items() if en==self.cfg["color"]), "红色"))
        menu = tk.OptionMenu(row, self.color_var, *COLORS, command=self.change_color)
        menu.config(bg=theme.PANEL_2, fg=theme.TEXT, highlightthickness=0)
        menu.pack(side="left")
        self.analysis_var = tk.BooleanVar(value=False)
        self.analysis_check = tk.Checkbutton(
            row, text="启用颜色分析", variable=self.analysis_var,
            command=self.toggle_analysis, bg=theme.PANEL, fg=theme.TEXT,
            selectcolor=theme.PANEL_2, activebackground=theme.PANEL,
            activeforeground=theme.ACCENT, highlightthickness=0,
            font=theme.FONT)
        self.analysis_check.pack(side="left", padx=(6, 10))
        owner._btn(row, "① 视觉准备", self.prepare)
        owner._btn(row, "② 两爪间标定", self.calibrate)
        owner._btn(row, "一键追踪夹取", self.start, fg=theme.ACCENT)
        owner._btn(row, "中止追踪", self.cancel, fg=theme.ERR)
        limits = tk.Frame(box, bg=theme.PANEL)
        limits.pack(fill='x')
        tk.Label(limits, text='最大追踪行程（米）', bg=theme.PANEL, fg=theme.TEXT_DIM,
                 font=theme.FONT_SMALL).pack(side='left')
        self.distance_var = tk.StringVar(value=str(self.cfg.get('approach_distance', 1.5)))
        tk.Spinbox(limits, from_=.3, to=3., increment=.1, width=5, textvariable=self.distance_var,
                   bg=theme.PANEL_2, fg=theme.TEXT).pack(side='left', padx=4)
        tk.Label(limits, text='1 米目标建议 1.5 米行程；目标需持续可见', bg=theme.PANEL,
                 fg=theme.TEXT_DIM, font=theme.FONT_SMALL).pack(side='left')
        self.label = tk.Label(box, text="标定：目标要推到两个夹爪的根部（合上夹爪能夹住它），不能只放在爪尖之间或远处；"
                                        "标定后跟车会一直走到这条夹取线才合爪。仅换目标远近时无需重标定。",
                              bg=theme.PANEL, fg=theme.TEXT_DIM, anchor="w", font=theme.FONT_SMALL,
                              wraplength=720, justify="left")
        self.label.pack(fill="x", pady=(3,0))

    def _cfg(self):
        """按后台任务所属车取配置视图；离线替身没有 owner 时回退全局 cfg。"""
        holder = getattr(self, "owner", None)
        getter = getattr(holder, "task_config", None)
        return getter() if callable(getter) else self.ctx.cfg

    def car_identity(self):
        """Who the calibration belongs to: the vehicle, not the address we reach it on."""
        return reference_identity(self._cfg()["car"])

    def key(self):
        return calibration_key(self._cfg()["car"], self.cfg["color"])

    def pose(self):
        """视觉准备姿态：默认俯视+降臂，逐车标定里存过就用那台车的高度。"""
        cfg = self._cfg()
        return preparation_pose(cfg, cfg["car"])

    def calibration(self):
        """本车本颜色的夹取标定；查找顺序与导航途中自动夹取完全一致。"""
        cfg = self._cfg()
        return find_calibration(cfg, cfg["car"], self.cfg["color"])

    def _ensure_frames(self):
        """给每台车订一条按车帧通道；新会话加入后由 tick 补订。"""
        if not getattr(self, "_analysis_enabled", False):
            return
        listeners = getattr(self, "_frame_listeners", None)
        if listeners is None:
            listeners = self._frame_listeners = {}
        app = getattr(self.ctx, "app", None)
        registry = getattr(app, "registry", None)
        adder = getattr(app, "add_session_frame_listener", None)
        if registry is None or not callable(adder):
            return
        for session in registry.all():
            if session.id in listeners:
                continue
            cb = lambda ts, p, m, v=session.id: self.on_frame(v, ts, p, m)
            adder(session.id, cb)
            listeners[session.id] = cb

    def _detach_frames(self):
        app = getattr(self.ctx, "app", None)
        remover = getattr(app, "remove_session_frame_listener", None)
        if callable(remover):
            for vid, cb in list(getattr(self, "_frame_listeners", {}).items()):
                try:
                    remover(vid, cb)
                except Exception:
                    pass
        self._frame_listeners = {}

    def toggle_analysis(self):
        """页面开关：只启停电脑端颜色分析，不连接或关闭摄像头。"""
        return self.set_analysis_enabled(bool(self.analysis_var.get()))

    def set_analysis_enabled(self, enabled):
        enabled = bool(enabled)
        if enabled == bool(getattr(self, "_analysis_enabled", False)):
            if hasattr(self, "analysis_var"):
                self.analysis_var.set(enabled)
            return True
        if enabled:
            if not getattr(self, "available", False):
                if hasattr(self, "analysis_var"):
                    self.analysis_var.set(False)
                self.ctx.log("颜色分析需要 Pillow，请先安装 Pillow 后重启 App")
                return False
            self._analysis_enabled = True
            if hasattr(self, "analysis_var"):
                self.analysis_var.set(True)
            self._ensure_frames()
            self._tracker_for()
            self.status("颜色分析已开启")
            return True

        # 关闭分析等同停止当前视觉夹取，避免追踪任务在没有画面的情况下继续。
        for runner in list(getattr(self, "_runners", {}).values()):
            if runner is not None:
                try:
                    runner.cancel()
                except Exception:
                    pass
        self._analysis_enabled = False
        if hasattr(self, "analysis_var"):
            self.analysis_var.set(False)
        self._detach_frames()
        for tracker in list(getattr(self, "_trackers", {}).values()):
            tracker.stop()
        self._trackers = {}
        state = self._state()
        state.update(tracking_target=None)
        self.status("颜色分析已关闭")
        return True

    def require_analysis(self):
        if not getattr(self, "_analysis_enabled", False):
            raise ValueError("请先勾选“启用颜色分析”，再使用视觉追踪夹取")

    def _camera_for(self, vehicle_id):
        getter = getattr(self.ctx, "camera_for", None)
        if callable(getter):
            return getter(vehicle_id)
        return getattr(getattr(self.ctx, "app", None), "camera", None)

    def on_frame(self, vehicle_id, timestamp, payload, mode):
        """只把该车自己的帧送进它自己的 tracker。"""
        if not self.available or not getattr(self, "_analysis_enabled", False):
            return
        active = getattr(self.ctx, "active_vehicle_id", "") or ""
        runner = getattr(self, "_runners", {}).get(vehicle_id)
        runner_active = bool(runner is not None and not runner.cancelled.is_set())
        if active and vehicle_id != active and not runner_active:
            return
        # 判定规则和导航途中自动夹取共用：非 /image_raw 的帧一律不进识别，
        # 否则压缩/带标注图上的颜色与位置会把伺服带偏。
        if not frame_topic_ok(self._camera_for(vehicle_id)):
            return
        self._tracker_for(vehicle_id).submit(payload)

    def reset(self):
        self.prepared_at = 0
        self.tracker.reset()
        self._state().update(tracking_target=None, tracking_phase="等待标定或启动")

    def _tracker_for(self, vehicle_id=None):
        """按车取颜色追踪器；首次使用时创建并启动。"""
        holder = getattr(self, "owner", None)
        vid = vehicle_id or getattr(holder, "task_vehicle_id", None) or ""
        tracker = self._trackers.get(vid)
        if tracker is None:
            tracker = ColorTracker(self.cfg["color"])
            if self.available and getattr(self, "_analysis_enabled", False):
                tracker.start()
            self._trackers[vid] = tracker
        return tracker

    @property
    def tracker(self):
        """当前界面车的追踪器（旧代码/测试继续可用）。"""
        return self._tracker_for()

    @tracker.setter
    def tracker(self, value):
        trackers = getattr(self, "_trackers", None)
        if trackers is None:
            trackers = self._trackers = {}
        holder = getattr(self, "owner", None)
        vid = getattr(holder, "task_vehicle_id", None) or ""
        trackers[vid] = value

    def _state(self, vehicle_id=None):
        """后台任务自己的 CarState；假 ctx 回退全局。"""
        vid = vehicle_id or getattr(self.owner, "task_vehicle_id", None)
        setter = getattr(self.ctx, "state_for", None)
        return setter(vid) if callable(setter) else self.ctx.state

    def change_color(self, name):
        if self.owner._busy:
            self.color_var.set(next(cn for cn,en in COLORS.items() if en==self.cfg["color"]))
            self.ctx.log("追踪执行中，请先中止再换颜色")
            return
        self.cfg["color"] = COLORS[name]
        self.tracker.reset(self.cfg["color"])
        self.prepared_at = 0
        save_preferences(self.ctx.cfg, ("tracking_pick",))

    def require_camera(self):
        if not self.available:
            raise ValueError("视觉追踪需要 Pillow，请先安装 Pillow 后重启 APP")
        target = getattr(self.owner, "task_vehicle_id", None)
        bridge = (self.ctx.bridge_for(target)
                  if hasattr(self.ctx, "bridge_for") else self.ctx.bridge)
        if not bridge or not getattr(bridge, "connected", False):
            raise ValueError("小车尚未连接")
        camera = (self.ctx.camera_for(target)
                  if hasattr(self.ctx, "camera_for") else getattr(self.ctx.app, "camera", None))
        topic = getattr(camera, "topic", None) or getattr(self.ctx.app, "cam_topic", None)
        if topic and topic != "/image_raw":
            raise ValueError("请先把实时画面切换到 /image_raw 原始图像")

    def prepare(self):
        if self.owner.motion_in_use_here():
            self.ctx.log("其他功能正在占用底盘，请先点击顶部「停止全部」")
            return
        if self.owner._busy:
            self.ctx.log("请先中止当前动作")
            return
        try:
            self.require_camera()
            self.require_analysis()
            self.owner.stop_wheels()
            targets = dict(self.pose(), gripper=self._cfg()["servo"]["actions"]["open"])
            if not self.ctx.publish_servo(targets, 1.0):
                return
            self.prepared_at = time.monotonic()
            self.tracker.reset()
            self.status("视觉准备：把目标推到两个张开夹爪的最里面（贴住夹爪根部，不是只放在爪子前端），等识别框稳定后标定")
        except ValueError as exc:
            self.ctx.log(str(exc))

    def calibrate(self):
        if self.owner._busy:
            self.ctx.log("动作执行中不能重新标定")
            return
        try:
            self.require_camera()
            self.require_analysis()
            obs = self.tracker.snapshot()
            now = time.monotonic()
            targets = self._state().get("servo_targets") or {}
            if not self.prepared_at or now-self.prepared_at < 1.3 or any(targets.get(k)!=v for k,v in self.pose().items()):
                raise ValueError("先点①视觉准备，保持准备姿态，再标定")
            if now-obs["seen_at"] > self.cfg["frame_timeout"] or obs["stable"] < self.cfg["stable_frames"] or not obs["target"]:
                raise ValueError("目标未稳定识别，请检查颜色、光照和目标是否在画面内")
            target = obs["target"]
            validate_pick_reference(target)
            cal = dict((k,target[k]) for k in ("x","y","width"))
            cal.update(host=self.car_identity(), color=self.cfg["color"], pose=self.pose(),
                       created=time.strftime("%Y-%m-%d %H:%M:%S"), version=2, contact_confirmed=True)
            self.cfg["calibrations"][self.key()] = cal
            save_preferences(self.ctx.cfg, ("tracking_pick",))
            path = self.ctx.save_dir("追踪夹取/标定", self.car_identity())
            if self.tracker.last_payload:
                with open(os.path.join(path, "标定_%s.jpg" % time.strftime("%Y%m%d_%H%M%S")), "wb") as f:
                    f.write(self.tracker.last_payload)
            self.status("标定已保存；保持相机姿态，将同一目标放远后点一键追踪夹取")
            self.ctx.log("追踪夹取：夹取线 x=%.3f y=%.3f width=%.3f（合爪位置须与此一致）"
                         % (cal["x"], cal["y"], cal["width"]))
        except ValueError as exc:
            self.ctx.log(str(exc))

    def status(self, text, vehicle_id=None):
        state = self._state(vehicle_id)
        holder = getattr(self, "owner", None)
        vid = vehicle_id or getattr(holder, "task_vehicle_id", None) or ""
        tracker = getattr(self, "_trackers", {}).get(vid)
        state.update(tracking_phase=text)
        self.ctx.log("追踪夹取："+text)
        self.events.append({"time": time.time(), "phase": text,
                            "target": tracker.snapshot().get("target") if tracker else None,
                            "pose": state.get("pose"), "base_command": state.get("base_cmd")})
        path = getattr(self, "record_dir", None)
        if path and tracker is not None and tracker.last_payload:
            with open(os.path.join(path, "阶段_%02d.jpg" % len(self.events)), "wb") as f:
                f.write(tracker.last_payload)

    def start(self):
        self.ctx.log("追踪夹取：收到启动请求")
        try:
            self._start()
        except Exception as exc:
            # 界面回调里抛异常只会进控制台，现场看起来就是“点了没反应”。
            self.ctx.log("追踪夹取启动失败：%s: %s" % (type(exc).__name__, exc))

    def _start(self):
        if self.owner.motion_in_use_here():
            self.ctx.log("其他功能正在占用底盘，请先点击顶部「停止全部」")
            return
        if self.owner._busy:
            self.ctx.log("已有动作执行中")
            return
        try:
            self.require_camera()
            self.require_analysis()
            run_cfg = approach_config(self.cfg, self.distance_var.get())
            cal = validate_calibration(self.calibration(), self.car_identity(), self.cfg["color"], self.pose())
            validate_servo_targets(self._cfg(), dict(self.pose(), gripper=self._cfg()["servo"]["actions"]["open"]))
            self.owner.stop_wheels()
            if self.owner._motion_thread and self.owner._motion_thread.is_alive():
                raise ValueError("请等待手动运动停止")
        except ValueError as exc:
            text = str(exc)
            self.ctx.log(text)
            if "标定" in text:
                self.ctx.log("追踪夹取：这台车还没有可用的夹取标定，车轮不会动。"
                             "顺序：①视觉准备 → 把目标放到张开的两爪之间 → ②两爪间标定 → 一键追踪夹取")
            return
        target = capture_target(self.ctx)
        camera = (self.ctx.camera_for(target) if hasattr(self.ctx, "camera_for")
                  else self.ctx.app.camera)
        if camera is None:
            self.ctx.log("摄像头未启动，不能开始追踪")
            return
        self.ctx.log("追踪夹取：开始追踪，标定线 y=%.3f（目标 y 到线才合爪；最后 %.0f%% 画面高度只直行）"
                     % (cal["y"], run_cfg.get("straight_margin", .12) * 100))
        self.record_dir = self.ctx.save_dir("追踪夹取/"+time.strftime("%Y%m%d_%H%M%S"), target)
        task = (self.owner._task_for(target) if hasattr(self.owner, "_task_for") else None)
        if task is not None:
            task.busy = True
            task.abort = False
        else:
            self.owner._busy = True
            self.owner._abort = False
        self.events, self.trace_entries = [], []
        owned_recording = not camera.recording
        tracker = self._tracker_for(target)
        # 启动时锁定该车的姿态/动作/host：后台线程不能在中途切车后读新车。
        pose = self.pose()
        actions = self._cfg()["servo"]["actions"]
        host = self._cfg().get("car", {}).get("host", "")

        def drive(vx, wz, t=target):
            if not vx and not wz:
                # 零速统一走 stop_base：切车后由旧会话补零速，既不会把
                # 停止指令发给新车，也不会因指令被拒而让旧车停不下来。
                self.ctx.stop_base(t)
                return True
            return self.ctx.publish_twist(vx, wz, quiet=True, vehicle_id=t)

        # 后台任务按目标车读状态/连接，切车后旧车任务继续（无注册表时回退门面）。
        def state_of():
            getter = getattr(self.ctx, "state_for", None)
            return getter(target) if getter else self.ctx.state
        def bridge_of():
            getter = getattr(self.ctx, "bridge_for", None)
            return getter(target) if getter else self.ctx.bridge
        runner = VisualPickRunner(run_cfg, cal, actions,
            tracker.snapshot,
            lambda: {"pose": state_of().get("pose"), "seen_at": state_of().get("pose_seen_at",0)} if state_of().get("pose") else None,
            drive,
            lambda targets, duration: self.ctx.publish_servo(targets, duration, vehicle_id=target),
            lambda text: self.status(text, target),
            lambda: bool(getattr(bridge_of(), "connected", False)) and target_is_current(self.ctx, target),
            self.trace_entries.append)
        self.runner = runner
        self._runners[target] = runner

        def worker():
            try:
                if owned_recording:
                    camera.start_record(self.record_dir)
                self.status("设置视觉准备姿态", target)
                if not runner._servo(dict(pose, gripper=actions["open"]), 1.):
                    return
                tracker.reset()
                runner.run()
            except Exception as exc:
                runner.result = "停止："+str(exc)
                self.status("停止："+str(exc), target)
            finally:
                try:
                    runner.cancel()
                    if owned_recording:
                        camera.stop_record()
                    with open(os.path.join(self.record_dir,"运行记录.json"),"w",encoding="utf-8") as f:
                        json.dump({"host": host,"calibration":cal,
                                   "events":self.events,"trace":self.trace_entries,"result":runner.result,
                                   "approach_limits":{k:run_cfg[k] for k in ('max_distance','max_seconds','max_speed')},
                                   "vehicle_files_modified":[]},f,ensure_ascii=False,indent=2)
                finally:
                    if task is not None:
                        task.busy = False
                    else:
                        self.owner._busy = False
                    self.record_dir = None
        threading.Thread(target=worker,daemon=True,name="visual-pick").start()

    def cancel(self, vehicle_id=None):
        runner = (self._runners.get(vehicle_id) if vehicle_id else self.runner)
        if runner:
            runner.cancel()

    def background_tick(self, state):
        """Refresh shared overlays even while the controls' page is hidden."""
        enabled = bool(getattr(self, "_analysis_enabled", False))
        if enabled:
            self._ensure_frames()
            obs = self.tracker.snapshot()
            target = (obs.get("target")
                      if time.monotonic() - obs["seen_at"] <= self.cfg["frame_timeout"]
                      else None)
        else:
            target = None
        cal = self.calibration()
        state.update(tracking_target=target, tracking_calibration=cal)
        if not enabled:
            state.update(tracking_phase="颜色分析已关闭")
        holder = getattr(self, "owner", None)
        vid = getattr(holder, "task_vehicle_id", None) if holder is not None else None
        setter = getattr(self.ctx, "state_for", None)
        target_state = setter(vid) if callable(setter) else self.ctx.state
        target_state.update(tracking_target=target, tracking_calibration=cal)
        if not enabled:
            target_state.update(tracking_phase="颜色分析已关闭")

    def tick(self, state, *, refresh=True):
        # The standalone entry retains its old state-refresh behavior. Gripper
        # already runs the background hook once per cycle and only draws here.
        if refresh:
            self.background_tick(state)
        target, cal = state.get("tracking_target"), state.get("tracking_calibration")
        suffix = ("目标 x=%.2f y=%.2f" % (target["x"],target["y"])) if target else "未发现稳定目标"
        problem = calibration_problem(cal,self.car_identity(),self.cfg["color"],self.pose())
        if problem:
            calibration_text = "标定不可用（%s）" % problem
        else:
            calibration_text = "已标定，夹取线 y=%.2f" % cal["y"]
        self.label.config(text="%s；%s；%s" % (state.get("tracking_phase") or "等待操作",suffix,calibration_text),
                          fg=theme.ERR if problem else theme.TEXT_DIM)

    def close(self):
        for runner in list(self._runners.values()):
            if runner:
                runner.cancel()
        self._analysis_enabled = False
        if hasattr(self, "analysis_var"):
            self.analysis_var.set(False)
        for tracker in list(self._trackers.values()):
            tracker.stop()
        self._trackers.clear()
        self._runners.clear()
        self._detach_frames()
