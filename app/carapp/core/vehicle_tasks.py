# -*- coding: utf-8 -*-
"""按车管理页面任务实例的统一容器。

一个页面一个 :class:`VehicleTaskRegistry`，一个连接一个 :class:`VehicleTask`。
系统里没有「前台车 / 后台车」，只有 ``registry.active`` 这个「当前被控车」；
每台车的连接、状态、相机、帧通道都是持续独立的，页面只负责实现
``active()`` / ``stop()``，停止语义与按车归属由这里统一。
"""


class VehicleTask:
    """一台车上的一个长任务。"""

    vehicle_id = ""

    def active(self):
        """是否正在占用底盘或连接（决定按车互斥、画面租约、切车后是否继续）。"""
        return False

    def stop(self):
        """停止本车任务；必须幂等。"""

    def close(self):
        """释放资源（关闭页面、会话被移除时调用）。"""
        self.stop()


class VehicleTaskRegistry:
    """按 vehicle_id 管理任务实例；一车一个，首次使用时创建。"""

    def __init__(self, factory, key=""):
        self.key = key
        self._factory = factory
        self._tasks = {}

    def get(self, vehicle_id):
        """取/建该车任务；同一 vehicle_id 永远返回同一个实例。"""
        vid = vehicle_id or ""
        task = self._tasks.get(vid)
        if task is None:
            task = self._factory(vid)
            task.vehicle_id = vid
            self._tasks[vid] = task
        return task

    def peek(self, vehicle_id):
        """只读，不创建。"""
        return self._tasks.get(vehicle_id or "")

    def items(self):
        return list(self._tasks.items())

    def ids(self, active_only=False):
        if not active_only:
            return set(self._tasks)
        return {vid for vid, task in self._tasks.items() if task.active()}

    def stop(self, vehicle_id=None):
        """只停指定车；返回是否真的存在这个任务。"""
        task = self._tasks.get(vehicle_id)
        if task is None:
            return False
        task.stop()
        return True

    def stop_all(self):
        for task in list(self._tasks.values()):
            task.stop()

    def close(self):
        for task in list(self._tasks.values()):
            task.close()
        self._tasks.clear()
