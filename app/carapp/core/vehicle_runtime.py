# -*- coding: utf-8 -*-
"""一台车的完整运行时容器。

会话层（:class:`VehicleSession`）已经独享连接、状态、相机与帧队列；这里把
「这台车的配置视图、任务容器、联锁」收成同一个归属对象，页面通过
``ctx.runtime(vehicle_id)`` 一次取全，不再从 App 的 active 门面猜自己该操作谁。

本模块不依赖 Tk、不启动线程：它只表达归属关系，方便后续把各页面的
「单例任务」逐个搬进 ``tasks``，最终做到「一个连接 = 一套独享系统」。
"""


class VehicleRuntime:
    """一台车的运行时归属；不持有 Tk 控件。"""

    def __init__(self, session, config=None):
        self.session = session
        self._config = config if isinstance(config, dict) else None
        # 任务容器：后续 gripper/navigation/ai/mapping 的实例按 key 放这里，
        # 例如 tasks["cruise"] / tasks["gripper"]。
        self.tasks = {}
        # 红绿灯联锁（每车一份时挂这里；全局服务阶段先留空）。
        self.interlock = None

    @property
    def id(self):
        return self.session.id

    @property
    def name(self):
        return self.session.name

    @property
    def config(self):
        """该车的配置视图（逐车标定 + 连接信息），不写回全局 cfg。"""
        return self._config

    def refresh_config(self, config):
        """地址/档案变化后重算配置视图，不重建会话。"""
        self._config = config if isinstance(config, dict) else None
        return self._config

    def task(self, key, factory=None):
        """按名字取任务实例；给了 factory 时首次创建，之后复用。"""
        task = self.tasks.get(key)
        if task is None and factory is not None:
            task = factory()
            self.tasks[key] = task
        return task

    def stop_tasks(self):
        """停掉这台车的所有任务；会话移除或程序关闭时调用。"""
        for task in list(self.tasks.values()):
            stopper = getattr(task, "stop", None) or getattr(task, "stop_all", None)
            if callable(stopper):
                try:
                    stopper()
                except Exception:
                    pass
        self.tasks.clear()

    def __repr__(self):
        return "VehicleRuntime(%s)" % self.id
