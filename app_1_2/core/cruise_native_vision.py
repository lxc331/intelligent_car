# -*- coding: utf-8 -*-
"""发车前关闭小车厂商「原生态识别+跟踪」进程（复用桌面 carapp 脚本，只关不开）。

对应桌面顶栏「小车原生态识别+跟踪功能」按钮背后的 ``carapp.core.vehicle_process``：
厂商进程 ``color_track_pick``（含 ``ros2 run/launch example color_track_pick``）会占用相机图像、
做颜色跟踪并可能直接驱动电机，与 Nav2 循迹抢底盘、抢 Wi-Fi 带宽。
后端同学的标准流程是「小车以及 app 启动后，先关闭小车原生态识别+跟踪功能」。

本模块与桌面 ``ColorTrackProcessService._toggle`` 关闭分支一致：
1. 用轻量 ``STATUS_SCRIPT``（不 source ROS 环境）查容器内真实进程；
2. 已在运行才执行 ``STOP_SCRIPT``（绝不盲目 toggle，避免把原本关闭的进程打开）；
3. 杀进程可能导致 SSH 通道提前断开，捕获该异常后仍以**再次查询到的真实进程状态**为准，
   只有复核确认 ``STOPPED`` 才算关闭成功，否则抛错阻止该车发车。
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

from app_1_2.core.cruise_route import APP_DIR

if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from carapp.core.vehicle_process import (  # noqa: E402
    SSHProcessConnection,
    STATUS_SCRIPT,
    STOP_SCRIPT,
    RemoteProcessError,
    parse_process_status,
)


def ensure_native_vision_stopped(host, *, username="pi", password="", port=22,
                                 known_hosts="", profile_id="", label="", log=None,
                                 connection_factory=None):
    """确保 ``host`` 容器内 ``color_track_pick`` 处于停止状态。

    ``connection_factory`` 可选注入 ``() -> conn``（``conn.run(script, timeout=...)``、
    ``conn.close()``，接收**原始** STATUS_SCRIPT/STOP_SCRIPT，与桌面 ``ColorTrackProcessService``
    一致，``_container_command`` 包装由 ``run`` 内部完成，不可在外层重复包装），供测试替身使用；
    默认使用与桌面相同的 ``SSHProcessConnection``。
    返回 ``{"was_running": bool, "running": False, "pids_before": tuple}``。
    """
    log = log or (lambda text: None)

    def make_conn():
        if connection_factory is not None:
            return connection_factory()
        return SSHProcessConnection(
            host, username, password=password, port=int(port or 22),
            profile_id=profile_id or "", known_hosts=known_hosts)

    def run_once(script, timeout):
        conn = make_conn()
        try:
            return conn.run(script, timeout=timeout)
        finally:
            try:
                conn.close()
            except Exception:
                pass

    prefix = (str(label) + " ") if label else ""

    running, pids = parse_process_status(run_once(STATUS_SCRIPT, 12))
    if not running:
        log("%s原生态识别+跟踪（color_track_pick）原本已关闭（未运行）" % prefix)
        return {"was_running": False, "running": False, "pids_before": ()}

    log("%s检测到原生态识别+跟踪进程运行中（PID: %s），正在关闭…" % (
        prefix, ", ".join(str(pid) for pid in pids)))
    command_error = None
    try:
        run_once(STOP_SCRIPT, 22)
    except Exception as exc:
        # 与桌面 _toggle 一致：kill 进程组可能关闭 SSH channel，最终以真实复查为准。
        command_error = exc
    time.sleep(0.2)
    still_running, after_pids = parse_process_status(run_once(STATUS_SCRIPT, 12))
    if still_running:
        if command_error is not None:
            raise RemoteProcessError("%s原生态识别+跟踪关闭命令异常且进程仍在：%s" % (prefix, command_error))
        raise RemoteProcessError("%s原生态识别+跟踪进程未能关闭，仍存活 PID：%s" % (
            prefix, ", ".join(str(pid) for pid in after_pids)))
    log("%s原生态识别+跟踪进程已关闭并复核确认（STOPPED）" % prefix)
    return {"was_running": True, "running": False, "pids_before": tuple(pids)}
