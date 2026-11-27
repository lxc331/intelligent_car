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

    def motion_in_use(self, exclude=None):
        """查询其他功能是否仍占用底盘，包括停止过程中的运动线程。"""
        return any(feature.motion_active for feature in getattr(self.app, "features", ()) if feature is not exclude)

    def motion_interlock(self):
        """Global temporary hold, also consumed by the vehicle-side navigation lease."""
        control = getattr(self.app, "traffic_light", None)
        return control.snapshot() if control else dict(enabled=False, blocked=False, reason="未开启")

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

    def _check_target(self, vehicle_id):
        """绑定目标已经失效（切车/移除）时拒绝下发，避免开车到别的车上。"""
        if not vehicle_id:
            return True
        current = self.active_vehicle_id
        if vehicle_id != current:
            self.log("控制目标已切换（原 %s，现 %s），本次指令未发送" % (vehicle_id, current or "无"))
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
        """目标是否仍是当前车；切车后旧任务应退出循环而不是刷拒绝日志。"""
        return not vehicle_id or vehicle_id == self.active_vehicle_id

    def save_dir(self, sub=""):
        base = self.cfg["camera"].get("save_dir", "捕获")
        path = base if os.path.isabs(base) else os.path.join(APP_DIR, base)
        if sub:
            path = os.path.join(path, sub)
        os.makedirs(path, exist_ok=True)
        return path

    # ---- 舵机控制（所有功能共用这一条通路）----
    def publish_servo(self, targets, duration=0.8, *, vehicle_id=None):
        """所有按钮、滑杆、预设和序列都必须经过此处的边界校验。"""
        if not self._check_target(vehicle_id):
            return False
        try:
            targets = validate_servo_targets(self.cfg, targets)
            duration = float(duration)
            if not math.isfinite(duration) or not 0.1 <= duration <= 10.0:
                raise ValueError("舵机动作时间需在 0.1–10 秒")
        except (ValueError, TypeError, OverflowError) as exc:
            self.log("拒绝舵机指令：%s" % exc)
            return False
        ids = self.cfg["servo"]["ids"]
        names = self.cfg["servo"]["names"]
        state = []
        for key, pos in targets.items():
            if key not in ids:
                continue
            state.append({"id": [ids[key]], "position": [int(pos)], "offset": [0]})
        if not state:
            return False
        ok = self.bridge.publish("/ros_robot_controller/pwm_servo/set_state",
                                 {"duration": float(duration), "state": state})
        if ok:
            merged = dict(self.state.get("servo_targets") or {})
            merged.update({k: int(v) for k, v in targets.items()})
            self.state.update(servo_targets=merged,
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

        ``vehicle_id`` 是可选的**控制目标绑定**：长动作开始时记下会话 id，
        中途切了车就拒绝下发，而不是把指令发给刚切过去的那台。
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
        def publish(blocked=False, command=None):
            x, y, z = (0., 0., 0.) if blocked else command if command is not None else (vx, vy, wz)
            ok = self.bridge.publish(topic, {
                "linear": {"x": x, "y": y, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": z},
            })
            if ok:
                self.state.update(base_cmd=(x, z), base_vy=y)
                if not quiet and (x or y or z):
                    self.state.update(last_action="底盘 vx=%.2f vy=%.2f wz=%.2f" % (x, y, z))
            return ok
        control = getattr(self.app, "traffic_light", None)
        scene_guard = getattr(control, "guard_twist", None)
        if scene_guard:
            return scene_guard(vx, vy, wz, lambda x, y, z: publish(command=(x, y, z)))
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

    def __init__(self, ctx: AppContext):
        self.ctx = ctx

    @property
    def motion_active(self):
        """持续运动功能覆写此查询；页面之间不读取对方的线程或内部标志。"""
        return False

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
