# -*- coding: utf-8 -*-
"""功能插件的公共基类与上下文对象。

加新功能的正确姿势（三步）：
    1. 在 carapp/features/ 下新建一个 xxx.py，写一个继承 Feature 的类
    2. 实现 build(parent) 造界面，需要的话实现 on_tick(state) 刷新
    3. 在 carapp/features/__init__.py 的 FEATURES 列表里加上这个类

主程序会自动把它挂成一个新的选项卡，不需要改 main.py。
"""

import os
import math

from carapp.config import APP_DIR, validate_servo_targets
from carapp.core.vehicle_tasks import VehicleTaskRegistry


class AppContext:
    """各功能模块能用到的公共资源。"""

    def __init__(self, app):
        self.app = app

    # ---- 常用对象的快捷访问 ----
    @property
    def cfg(self):
        return self.app.cfg

    @property
    def state(self):
        return self.app.state

    @property
    def bridge(self):
        return self.app.bridge

    @property
    def root(self):
        return self.app.root

    # ---- 服务 ----
    def log(self, msg):
        self.app.log(msg)

    def add_frame_listener(self, cb):
        """注册摄像头帧回调：cb(timestamp, payload_bytes, mode)。"""
        add = getattr(self.app, "add_frame_listener", None)
        if add is not None:
            add(cb)
        else:
            self.app.frame_listeners.append(cb)

    def remove_frame_listener(self, cb):
        remove = getattr(self.app, "remove_frame_listener", None)
        if remove is not None:
            remove(cb)
            return
        try:
            self.app.frame_listeners.remove(cb)
        except (AttributeError, ValueError):
            pass

    def motion_in_use(self, exclude=None, vehicle_id=None):
        """查询底盘占用。

        不传 vehicle_id 时是全局视角（「停止全部」等确实要覆盖所有车的路径）；
        传了 vehicle_id 就只统计「占用这台车」的任务，各车任务才能真正并行。
        ``Feature.motion_vehicle_id`` 为 None 的旧任务按当前选中车归属，不再
        被当成「占用所有车」。
        """
        features = getattr(self.app, "features", ())

        def owners(feature):
            """这个功能当前占用哪些车的底盘。

            ``motion_vehicle_ids`` 让一个页面同时跑多台车的任务（每台车一个
            实例）；没有该属性的旧页面仍按单个 ``motion_vehicle_id`` 处理。
            """
            ids = getattr(feature, "motion_vehicle_ids", None)
            if isinstance(ids, (set, frozenset, list, tuple)):
                return set(ids)
            owner = getattr(feature, "motion_vehicle_id", None)
            return {owner if owner is not None else self.active_vehicle_id}

        def relevant(feature):
            if feature is exclude or not feature.motion_active:
                return False
            if vehicle_id is None:
                return True
            return vehicle_id in owners(feature)

        return any(relevant(feature) for feature in features)

    def motion_interlock(self):
        """Global temporary hold, also consumed by the vehicle-side navigation lease."""
        control = getattr(self.app, "traffic_light", None)
        return control.snapshot() if control else dict(enabled=False, blocked=False, reason="未开启")

    def signal_receiver(self):
        """One UDP receiver shared by the broadcast page and sandbox checkpoints."""
        receiver = getattr(self.app, "_signal_receiver", None)
        if receiver is not None:
            return receiver
        from carapp.core.signal_receiver import DEFAULT_PORT, SignalReceiver
        settings = self.cfg.get("signal") or {}
        try:
            port = int(settings.get("port", DEFAULT_PORT))
            timeout = float(settings.get("timeout", 3.))
        except (TypeError, ValueError, OverflowError):
            port, timeout = DEFAULT_PORT, 3.
        if not 1 <= port <= 65535 or not math.isfinite(timeout) or timeout <= 0.:
            port, timeout = DEFAULT_PORT, 3.
        receiver = SignalReceiver(port, timeout=timeout)
        self.app._signal_receiver = receiver
        return receiver

    def signal_listening_enabled(self):
        """Whether the broadcast page currently enables traffic checkpoints."""
        return bool(getattr(self.app, "_signal_listening_enabled", False))

    def set_signal_listening_enabled(self, enabled):
        self.app._signal_listening_enabled = bool(enabled)
        return self.app._signal_listening_enabled

    # ---- 控制目标：指令必须落到某台车的会话实例上 ----
    @property
    def active_vehicle_id(self):
        """当前界面指向的会话 id（没有会话时为空串）。"""
        registry = getattr(self.app, "registry", None)
        return registry.active_id if registry is not None else ""

    def session(self, vehicle_id=None):
        """按 id 取会话；不传 id 时取当前车。"""
        registry = getattr(self.app, "registry", None)
        if registry is None:
            return None
        return registry.get(vehicle_id) if vehicle_id else registry.active

    # ---- 按会话路由：指令与状态必须落到目标车，而不是「当前选中车」 ----
    def _target_session(self, vehicle_id=None):
        """按 id 取目标会话；空 id 取当前车。没有注册表时返回 None。"""
        registry = getattr(self.app, "registry", None)
        if registry is None:
            return None
        return registry.get(vehicle_id) if vehicle_id else registry.active

    def bridge_for(self, vehicle_id=None):
        """目标车的 RosBridge；无注册表的测试上下文回退到原有动态门面。"""
        session = self._target_session(vehicle_id)
        return session.bridge if session is not None else self.bridge

    def state_for(self, vehicle_id=None):
        """目标车的 CarState；无注册表的测试上下文回退到原有动态门面。"""
        session = self._target_session(vehicle_id)
        return session.state if session is not None else self.state

    def runtime(self, vehicle_id=None):
        """目标车的运行时容器（配置/任务/联锁的归属）；没有会话时返回 None。"""
        session = self._target_session(vehicle_id)
        return getattr(session, "runtime", None) if session is not None else None

    def config_for(self, vehicle_id=None):
        """目标车的配置视图：逐车标定 + 这台车自己的连接信息。

        全局 ``cfg`` 只保留"上次选中的车"与用户基础设置；任何会随车辆变化的
        参数（云台限位、红绿灯视角、host、transport、档案地址）都必须走这里，
        否则切车后旧车后台任务会读到新车的标定。
        """
        session = self._target_session(vehicle_id)
        if session is not None:
            runtime = getattr(session, "runtime", None)
            cfg = getattr(runtime, "config", None) or getattr(session, "config", None)
            if isinstance(cfg, dict):
                return cfg
        return self.cfg

    def car_config(self, vehicle_id=None):
        """目标车的 car 段；页面建 SSH / 校验身份时用它替代 ctx.cfg["car"]。"""
        return self.config_for(vehicle_id).get("car") or {}

    def update_state_for(self, vehicle_id=None, **values):
        """把后台任务状态写回目标车自己的 CarState，而不是 active 门面。"""
        self.state_for(vehicle_id).update(**values)

    def camera_for(self, vehicle_id=None):
        """目标车的 CameraStream；无会话时回退到 active 门面。"""
        session = self._target_session(vehicle_id)
        return session.camera if session is not None else getattr(self.app, "camera", None)

    def _check_target(self, vehicle_id):
        """绑定目标必须仍是已注册的车。

        切车**不再**是终止条件：旧任务继续把指令发回原车，新车由新动作自己
        负责。只有目标车被移除才拒绝，避免指令发给一个不存在的连接。
        """
        if not vehicle_id:
            return True
        registry = getattr(self.app, "registry", None)
        if registry is None:
            return True
        if registry.get(vehicle_id) is None:
            self.log("控制目标 %s 已不在连接列表，本次指令未发送" % vehicle_id)
            return False
        return True

    # ---- 长任务的目标绑定：所有持续下发都必须经过这里 ----
    def motion_target(self):
        """长动作/常驻任务启动时捕获控制目标，之后每次下发显式带上它。

        没有会话时返回空串；``_check_target`` 对空串放行，兼容启动阶段
        与没有注册表的测试上下文。
        """
        return self.active_vehicle_id

    def target_active(self, vehicle_id):
        """目标车是否还能继续跑：会话仍在且 ROS 仍连接。

        切车后旧任务应当继续，而不是退出循环；只有目标车被移除或掉线
        才停止。无注册表的假上下文按原有 active 比较兜底，兼容离线测试。
        """
        if not vehicle_id:
            return True
        registry = getattr(self.app, "registry", None)
        if registry is None:
            return not vehicle_id or vehicle_id == self.active_vehicle_id
        session = registry.get(vehicle_id)
        return session is not None and bool(getattr(session, "connected", True))

    def save_dir(self, sub="", vehicle_id=None):
        """本机保存目录；传 vehicle_id 时按车分开，避免两车同秒互相覆盖。"""
        base = self.cfg["camera"].get("save_dir", "捕获")
        path = base if os.path.isabs(base) else os.path.join(APP_DIR, base)
        if vehicle_id:
            sub = os.path.join(str(vehicle_id), sub) if sub else str(vehicle_id)
        if sub:
            path = os.path.join(path, sub)
        os.makedirs(path, exist_ok=True)
        return path

    # ---- 舵机控制（所有功能共用这一条通路）----
    def publish_servo(self, targets, duration=0.8, *, vehicle_id=None):
        """所有按钮、滑杆、预设和序列都必须经过此处的边界校验。"""
        if not self._check_target(vehicle_id):
            return False
        cfg = self.config_for(vehicle_id)
        try:
            targets = validate_servo_targets(cfg, targets)
            duration = float(duration)
            if not math.isfinite(duration) or not 0.1 <= duration <= 10.0:
                raise ValueError("舵机动作时间需在 0.1–10 秒")
        except (ValueError, TypeError, OverflowError) as exc:
            self.log("拒绝舵机指令：%s" % exc)
            return False
        ids = cfg["servo"]["ids"]
        names = cfg["servo"]["names"]
        state = []
        for key, pos in targets.items():
            if key not in ids:
                continue
            state.append({"id": [ids[key]], "position": [int(pos)], "offset": [0]})
        if not state:
            return False
        bridge = self.bridge_for(vehicle_id)
        target_state = self.state_for(vehicle_id)
        ok = bridge.publish("/ros_robot_controller/pwm_servo/set_state",
                            {"duration": float(duration), "state": state})
        if ok:
            merged = dict(target_state.get("servo_targets") or {})
            merged.update({k: int(v) for k, v in targets.items()})
            target_state.update(servo_targets=merged,
                                gripper_target=merged.get("gripper"),
                                last_action="舵机 %s" % ", ".join(
                                    "%s=%s" % (names.get(k, k), v) for k, v in targets.items()))
            self.log("下发 " + ", ".join("%s=%s" % (names.get(k, k), v) for k, v in targets.items()))
        else:
            self.log("下发失败：ROS 未连接")
        return ok

    # ---- 底盘运动（车轮）----
    def publish_twist(self, vx=0.0, wz=0.0, quiet=False, *, vy=0.0, vehicle_id=None):
        """vx 前进、vy 向左平移（m/s），wz 向左旋转（rad/s）。

        话题默认 /controller/cmd_vel（geometry_msgs/Twist），
        这是车上 controller 节点订阅的那条，和手柄/APP 走同一通路。

        ``vehicle_id`` 是可选的**控制目标路由键**：长动作启动时记下会话 id，
        指令走这台车自己的 bridge/state；切车后旧任务继续发往旧车，
        不会误落到刚选中的车上。只有目标车被移除或掉线才拒绝下发。
        """
        if not self._check_target(vehicle_id):
            return False
        try:
            vx, vy, wz = float(vx), float(vy), float(wz)
            if not all(math.isfinite(v) for v in (vx, vy, wz)):
                raise ValueError("底盘速度必须为有限数值")
        except (ValueError, TypeError, OverflowError) as exc:
            self.log("拒绝底盘指令：%s" % exc)
            return False
        cfg = self.cfg.get("base", {})
        topic = cfg.get("topic", "/controller/cmd_vel")
        bridge = self.bridge_for(vehicle_id)
        target_state = self.state_for(vehicle_id)
        def publish(blocked=False, command=None):
            x, y, z = (0., 0., 0.) if blocked else command if command is not None else (vx, vy, wz)
            ok = bridge.publish(topic, {
                "linear": {"x": x, "y": y, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": z},
            })
            if ok:
                target_state.update(base_cmd=(x, z), base_vy=y)
                if not quiet and (x or y or z):
                    target_state.update(last_action="底盘 vx=%.2f vy=%.2f wz=%.2f" % (x, y, z))
            return ok
        control = getattr(self.app, "traffic_light", None)
        scene_guard = getattr(control, "guard_twist", None)
        if scene_guard:
            try:
                return scene_guard(vx, vy, wz,
                                   lambda x, y, z: publish(command=(x, y, z)),
                                   vehicle_id)
            except TypeError:
                # 旧联锁实现没有 vehicle_id 参数。
                return scene_guard(vx, vy, wz,
                                   lambda x, y, z: publish(command=(x, y, z)))
        # Returning the actual zero-send result keeps a paused task alive;
        # it never reports a failed network send as a successful stop.
        return control.guard_motion(publish) if control else publish()

    def stop_base(self, vehicle_id=None):
        """连续发三次零速；网络断开时无法保证指令送达车辆。

        ``vehicle_id`` 指向已经切走的那台车时，直接走它自己的会话补零速，
        避免停车指令落到刚切过去的新车上。
        """
        if vehicle_id and vehicle_id != self.active_vehicle_id:
            session = self.session(vehicle_id)
            if session is not None:
                session.stop_base()
            return
        for _ in range(3):
            self.publish_twist(0.0, 0.0, quiet=True)
        self.state.update(base_cmd=(0.0, 0.0), base_vy=0.0)

    def stop_all_motion(self):
        """Stop autonomous and manual motion, including hidden pages."""
        self.app.stop_all_motion()


class Feature:
    """所有功能选项卡的基类。"""

    key = "base"
    title = "功能"
    stop_on_focus_loss = True
    # 后台任务按启动时锁定的 vehicle_id 继续跑，切车不打断。声明为 True 的
    # 页面（巡航 / 夹取 / AI 等）由 change_host 跳过 stop_all / on_vehicle_change。
    keep_task_on_vehicle_change = False
    # 持续运动归属哪台车；None 表示尚未按车归属（按全局互斥处理）。
    motion_vehicle_id = None

    def __init__(self, ctx: AppContext):
        self.ctx = ctx
        # key -> VehicleTaskRegistry；页面用 tasks() 声明，一个连接一个任务实例。
        self._task_registries = {}

    def tasks(self, key, factory):
        """声明本页面的任务容器；同一 key 只建一个 registry。

        ``factory(vehicle_id)`` 返回该车的任务实例（``active()`` / ``stop()``）。
        """
        registries = getattr(self, "_task_registries", None)
        if registries is None:
            registries = self._task_registries = {}
        registry = registries.get(key)
        if registry is None:
            registry = VehicleTaskRegistry(factory, key=key)
            registries[key] = registry
        return registry

    @property
    def motion_vehicle_ids(self):
        """所有 registry 里正在占用的车；子类可覆盖。"""
        ids = set()
        for registry in (getattr(self, "_task_registries", None) or {}).values():
            ids |= registry.ids(active_only=True)
        return ids

    @property
    def motion_active(self):
        """持续运动功能覆写此查询；默认看 registry 里有没有 active 的任务。"""
        return bool(self.motion_vehicle_ids)

    def stop_current(self, vehicle_id=None):
        """只停当前被控车（或指定车）的任务。"""
        vid = (vehicle_id if vehicle_id is not None
               else getattr(self.ctx, "active_vehicle_id", None))
        for registry in (getattr(self, "_task_registries", None) or {}).values():
            registry.stop(vid)

    def stop_all(self):
        """停所有车的任务；顶部「停止全部」与关闭程序时使用。"""
        for registry in (getattr(self, "_task_registries", None) or {}).values():
            registry.stop_all()

    @property
    def task_vehicle_id(self):
        """这个页面后台任务归属的车；未声明归属时按当前选中车。"""
        return getattr(self, "motion_vehicle_id", None) or self.ctx.active_vehicle_id

    def task_state(self):
        """后台任务自己的 CarState；切车后不把旧车状态写进新车。"""
        getter = getattr(self.ctx, "state_for", None)
        return getter(self.task_vehicle_id) if callable(getter) else self.ctx.state

    def task_config(self):
        """后台任务自己的配置视图（逐车标定 / 该车连接信息）。

        假 ctx 没有 config_for 时回退全局 cfg，兼容离线测试与单车模式。
        """
        getter = getattr(self.ctx, "config_for", None)
        return getter(self.task_vehicle_id) if callable(getter) else self.ctx.cfg

    def car_config(self):
        """后台任务所属车的 car 段（host / profile_id / transport / 档案地址）。"""
        return self.task_config().get("car") or {}

    def task_camera(self):
        """后台任务所属车的 CameraStream；假 ctx 回退到原有 active 门面。"""
        getter = getattr(self.ctx, "camera_for", None)
        if callable(getter):
            return getter(self.task_vehicle_id)
        return getattr(self.ctx.app, "camera", None)

    def task_bridge(self):
        """后台任务所属车的 RosBridge；假 ctx 回退到原有 active 门面。"""
        getter = getattr(self.ctx, "bridge_for", None)
        if callable(getter):
            return getter(self.task_vehicle_id)
        return self.ctx.bridge

    def motion_in_use_here(self, exclude=None):
        """当前选中车上是否有其它页面占用底盘（按车互斥的统一入口）。

        假 ctx 没有 motion_target 时退回全局查询，兼容离线测试。
        """
        getter = getattr(self.ctx, "motion_target", None)
        target = getter() if callable(getter) else None
        return self.motion_in_use_for(target, exclude=exclude)

    def motion_in_use_for(self, vehicle_id=None, exclude=None):
        """指定车上是否有其它功能占用底盘；``None`` 表示当前车。"""
        query = getattr(self.ctx, "motion_in_use", None)
        if not callable(query):
            return False
        vid = (vehicle_id if vehicle_id is not None
               else getattr(self.ctx, "active_vehicle_id", None))
        try:
            return query(exclude=exclude or self, vehicle_id=vid)
        except TypeError:
            # 旧测试替身的 motion_in_use 只有 (exclude=) 一个参数。
            return query(exclude=exclude or self)

    def build(self, parent):
        """在 parent 里创建控件。子类必须实现。"""
        raise NotImplementedError

    def on_tick(self, st):
        """仅当前页面每 100ms 绘制一次，st 是 CarState.snapshot()。"""

    def on_background_tick(self, st):
        """所有页面每 100ms 维护后台任务；不解码视频或绘制地图。"""

    def realtime_ros_handlers(self):
        """topic -> ROS 线程纯数据回调，禁止访问 Tk 控件。

        注册为实时通路的话题不再调用 on_ros_message；该话题的所有
        消费者均须在此注册，其他话题继续使用原界面队列通路。
        """
        return {}

    def realtime_ros_handlers_for(self, vehicle_id):
        """按会话返回实时回调，供「后台任务按车继续」使用。

        默认空：旧页面保持单例语义。需要逐车数据的页面（巡航等）覆写它，
        返回只更新该会话专属容器的回调。active 会话会同时注册本方法与
        realtime_ros_handlers()，因此界面显示仍用单例、任务用逐车数据。
        """
        return {}

    def reset_realtime_ros_for(self, vehicle_id):
        """按会话的实时数据清空回调；默认无（切车不清掉后台任务的数据）。"""
        return None

    def ros_subscription_types(self):
        """Explicit types for topics whose publishers may be started later."""
        return {}

    def reset_realtime_ros(self):
        """连接会话更换时清空实时数据，由消息路由锁保护。"""

    def on_close(self):
        """关闭程序时的清理。"""

    def on_activate(self):
        """进入本选项卡；不自动恢复动作。"""

    def on_deactivate(self):
        """离开本选项卡。"""
