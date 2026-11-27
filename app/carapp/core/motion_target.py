# -*- coding: utf-8 -*-
"""长任务的控制目标捕获与校验。

持续下发指令的模块（巡航 / 夹取序列 / 追踪 / AI / 红绿灯 / 导航）共用这两个
入口。放在 core 下且零依赖，是为了避免 ``core`` 模块 import
``carapp.features.base`` 时触发 ``features/__init__.py`` 的循环导入。

真实 ``AppContext`` 提供 ``motion_target()`` / ``target_active()``；测试里
没有注册表的假上下文按 ``active_vehicle_id`` 兜底（空串表示未绑定，放行）。
"""


def capture_target(ctx):
    """长任务启动时捕获控制目标（会话 id）；无会话/假上下文返回空串。"""
    getter = getattr(ctx, "motion_target", None)
    if callable(getter):
        return getter() or ""
    return getattr(ctx, "active_vehicle_id", "") or ""


def target_is_current(ctx, target):
    """目标是否仍是当前车；切车后旧任务应据此退出循环。"""
    checker = getattr(ctx, "target_active", None)
    if callable(checker):
        return checker(target)
    return not target or target == (getattr(ctx, "active_vehicle_id", "") or "")
