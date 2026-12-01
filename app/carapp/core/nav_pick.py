"""巡航途中遇到色块时的一次自动夹取：复用「夹取」页的视觉伺服，不依赖 Tk。

和「一键追踪夹取」是同一条控制链路（对准 → 接近 → 合爪 → 抬臂），区别只在
触发方式：那边是用户点按钮，这边是巡航中检测到方块。标定和视觉准备姿态用
同一套键（见 pick_reference），所以一处标定两处都能用。
"""
from carapp.core.motion_target import target_is_current
from carapp.core.pick_approach import approach_config
from carapp.core.pick_reference import car_identity, find_calibration, preparation_pose
from carapp.core.visual_pick import VisualPickRunner, calibration_problem

# 夹取会临时改舵机姿态；结束后恢复成夹取前用户摆好的样子，别把相机留在
# 俯视夹取位，否则后面的巡航看不到前方。
RESTORE_KEYS = ("pitch", "yaw", "arm", "gripper")


def run_pick(ctx, vehicle_id, cfg, car, color, tracker, status=lambda text: None,
             trace=None, distance=None, holder=None, odometry=None):
    """跑一次夹取，返回 (是否到位, 说明)。失败不抛异常，由调用方决定下一步。

    ``holder`` 给调用方留一个 cancel 入口：传进来的 dict 会被塞进 ``runner``，
    巡航被人工停止时可以立刻 cancel 掉正在跑的对准/接近。
    ``odometry`` 让调用方指定位姿来源：导航用 MapModel 的定位（TF/AMCL），
    默认回退到会话状态里的 /odom。
    """
    cfg, color = cfg or {}, (color or "red")
    tracking = cfg.get("tracking_pick") or {}
    # 与「一键追踪夹取」的 require_camera() 对齐：桥断了就别开始，免得跑到
    # 一半才由视觉伺服报「连接断开」。
    bridge = (ctx.bridge_for(vehicle_id) if callable(getattr(ctx, "bridge_for", None))
              else getattr(ctx, "bridge", None))
    if bridge is not None and not getattr(bridge, "connected", False):
        return False, "小车尚未连接"
    calibration = find_calibration(cfg, car, color)
    pose = preparation_pose(cfg, car)
    problem = calibration_problem(calibration, car_identity(car), color, pose)
    if problem:
        return False, problem
    try:
        run_cfg = approach_config(tracking, distance or tracking.get("max_distance") or .8)
    except (TypeError, ValueError) as exc:
        return False, "接近行程参数无效：%s" % exc
    # 导航夹取时车已经停稳（租约暂停，车端不发速度），位姿只用来累计位移。
    # 暂停后定位刷新变慢是常态，0.8 s 的新鲜度门槛会让夹取在起步前就中止；
    # 放宽到本次运行的时限，只保留「完全没有位姿才中止」。
    run_cfg["odom_timeout"] = max(float(run_cfg.get("odom_timeout", .8)),
                                  float(run_cfg.get("max_seconds", 45.)))
    actions = (cfg.get("servo") or {}).get("actions") or {}
    state = ctx.state_for(vehicle_id)
    before = {key: value for key, value in (state.get("servo_targets") or {}).items()
              if key in RESTORE_KEYS}

    def drive(vx, wz):
        if not vx and not wz:
            ctx.stop_base(vehicle_id)
            return True
        return ctx.publish_twist(vx, wz, quiet=True, vehicle_id=vehicle_id)

    def odometry_from_state():
        pose_now = state.get("pose")
        return {"pose": pose_now, "seen_at": state.get("pose_seen_at", 0)} if pose_now else None

    locate = odometry or odometry_from_state

    try:
        if not ctx.publish_servo(dict(pose, gripper=actions["open"]), 1., vehicle_id=vehicle_id):
            return False, "视觉准备姿态下发失败（ROS 未连接？）"
        tracker.reset()
        runner = VisualPickRunner(
            run_cfg, calibration, actions, tracker.snapshot, locate, drive,
            lambda targets, duration: ctx.publish_servo(targets, duration, vehicle_id=vehicle_id),
            status,
            lambda: target_is_current(ctx, vehicle_id),
            trace or (lambda entry: None))
        if holder is not None:
            holder["runner"] = runner
        runner.run()
        result = str(runner.result or "未返回结果")
        return result.startswith("动作完成"), result
    finally:
        if before:
            ctx.publish_servo(before, 1., vehicle_id=vehicle_id)
