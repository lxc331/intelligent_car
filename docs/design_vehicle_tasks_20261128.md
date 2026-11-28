# 设计稿：统一任务容器 VehicleTaskRegistry

> 状态：待评审（未改代码）
> 日期：2026-11-28
> 关联：`docs/refactor_vehicle_runtime_20261128.md` 阶段 2

---

## 0. 一句话

> **前提**：系统里没有「前台车 / 后台车」，只有**当前被控车**（`registry.active`）。
> 每台车的连接、状态、相机、帧通道、画面格都是独立且持续存在的；切换被控车只改变
> UI 的操作目标，不改变任何一台车的运行状态。

把「每个页面各自维护 `_runners` / `_tasks` / `_sessions`」收敛成一套 `VehicleTaskRegistry`：
**一个页面一个 registry，一个连接一个任务实例**，停止语义、按车互斥、画面租约、切车默认行为全部由基类统一，页面只负责实现 `active()` / `stop()`。

---

## 1. 为什么需要

现状（巡航已改，其余各写一套）：

| 页面 | 容器 | 停止入口 | 切换被控车后 |
|---|---|---|---|
| 巡航 | `_runners` / `_records` / `_monitors` | `stop_current` / `stop_all` | 继续 |
| 夹取 | `_tasks`（本次刚加） | `stop_current` / `stop_all` | 继续（一键）；一键追踪夹取会停——帧通道接错，见 §5.1 |
| 导航 | `session`（单） | `stop_all` | **停**（未声明 `keep_task_on_vehicle_change`） |
| AI | `runner`（单） | `stop_all` | 停 |
| 建图 | `session`（单） | `stop_all` | 停（跟随焦点） |
| 终端 | `session`（单） | `disconnect` | 停（跟随焦点） |

后果：

1. 每加一个页面就要重新实现一遍「按车存、停止只停当前、`motion_vehicle_ids`」；
2. 漏声明 `keep_task_on_vehicle_change` 就会在切车时被静默停掉（导航就是这样）；
3. 资源（帧源、UI、SSH）没有统一的归属，只能各页自己找地方挂。

---

## 2. 核心抽象

### 2.1 `VehicleTask`

```python
# carapp/core/vehicle_tasks.py
class VehicleTask:
    """一台车上的一个长任务。

    页面把它需要的一切（runner / thread / session / record）封在实例里；
    基类只要求两个方法，其余由子类按需扩展。
    """
    vehicle_id = ""

    def active(self) -> bool:
        """是否正在占用底盘/连接（决定按车互斥、画面租约、切车后是否继续）。"""
        return False

    def stop(self) -> None:
        """停止本车任务；必须幂等。"""

    def close(self) -> None:
        """释放资源（关闭页面、会话被移除时调用）；默认等价 stop()。"""
        self.stop()
```

可选扩展（不强制）：

```python
    def snapshot(self) -> dict:      # 给 UI 读状态
        return {}
    def on_vehicle_removed(self):    # 会话被移除
        self.close()
```

### 2.2 `VehicleTaskRegistry`

```python
class VehicleTaskRegistry:
    """按 vehicle_id 管理任务实例；一车一个，lazy 创建。"""

    def __init__(self, factory, key=""):
        self.key = key
        self._factory = factory      # factory(vehicle_id) -> VehicleTask
        self._tasks = {}

    def get(self, vehicle_id):
        """取/建该车任务；vehicle_id 为空时用 "" 作为键（启动早期）。"""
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

    def ids(self, active_only=False):
        if not active_only:
            return set(self._tasks)
        return {vid for vid, task in self._tasks.items() if task.active()}

    def stop(self, vehicle_id=None):
        task = self._tasks.get(vehicle_id)
        if task is not None:
            task.stop()
        return task is not None

    def stop_all(self):
        for task in list(self._tasks.values()):
            task.stop()

    def close(self):
        for task in list(self._tasks.values()):
            task.close()
        self._tasks.clear()
```

**不变量**

- `get()` 幂等：同一 `vehicle_id` 永远返回同一个实例；
- `stop(vid)` 只影响那一台，`stop_all()` 影响全部；
- `close()` 之后 registry 可继续用（会重新 lazy 建）。

### 2.3 `Feature` 集成

```python
class Feature:
    _task_registries = None          # key -> VehicleTaskRegistry

    def tasks(self, key, factory):
        """页面声明自己的任务容器；同一 key 只建一个 registry。"""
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
        """所有 registry 里 active 的车；页面可覆盖。"""
        ids = set()
        for registry in (getattr(self, "_task_registries", None) or {}).values():
            ids |= registry.ids(active_only=True)
        return ids

    @property
    def motion_active(self):
        return bool(self.motion_vehicle_ids)

    def stop_current(self, vehicle_id=None):
        vid = (vehicle_id if vehicle_id is not None
               else getattr(self.ctx, "active_vehicle_id", None))
        for registry in (getattr(self, "_task_registries", None) or {}).values():
            registry.stop(vid)

    def stop_all(self):
        for registry in (getattr(self, "_task_registries", None) or {}).values():
            registry.stop_all()
```

页面覆盖 `stop_all` 时负责调 `super().stop_all()`，避免漏停。

---

## 3. 示例：巡航迁移

迁移前（现状）：

```python
class CruiseFeature(Feature):
    def __init__(self, ctx):
        self._runners = {}
        self._records = {}
    def runner(self): return self.runner_for(active)
    def stop_current(self): ...
    def stop_all(self): ...
```

迁移后：

```python
class CruiseTask(VehicleTask):
    def __init__(self, feature, vehicle_id):
        self.feature = feature
        self.ctx = feature.ctx
        self.vehicle_id = vehicle_id
        self.runner = CruiseRunner(
            self.ctx, feature.monitor_for(vehicle_id),
            lambda text: feature._notify(vehicle_id, text),
            monitor_for=feature.monitor_for)
        self.record = CruiseRecord()          # dir / events / pending

    def active(self):
        return self.runner.running or bool(
            self.runner.thread and self.runner.thread.is_alive())

    def stop(self):
        self.runner.stop()
        self.record.finish(self.ctx, self.vehicle_id)

    def snapshot(self):
        return dict(running=self.runner.running,
                    phase=self.runner.phase,
                    waiting=self.runner.policy.waiting_for_scan)


class CruiseFeature(Feature):
    keep_task_on_vehicle_change = True

    def __init__(self, ctx):
        self._cruise = self.tasks("cruise", lambda vid: CruiseTask(self, vid))

    @property
    def runner(self):
        return self._cruise.get(self.ctx.active_vehicle_id).runner

    def start(self):
        task = self._cruise.get(self.ctx.active_vehicle_id)
        if task.active():
            self.ctx.log("这台车已在巡航…")
            return
        task.start(...)
```

**迁移的收益**：`motion_vehicle_ids` / `stop_current` / `stop_all` 全部由基类提供，页面只剩业务。

---

## 4. 逐页接入对照

| 页面 | registry key | Task 类持有 | 切换被控车后 | 备注 |
|---|---|---|---|---|
| 巡航 | `cruise` | runner / record / monitor | 继续 | 样板 |
| 夹取 | `gripper` | 动作线程 / `abort` / `jog_evt` / 追踪 runner / tracker | 继续 | 见 §5.1 |
| 视觉追踪 | 并入 `gripper` | 同上 | 继续 | 不再单独一个 registry |
| 导航 | `navigation` | session / MapModel / goal / record / sandbox | 继续 | 见 §5.2 |
| AI 大模型 | `ai` | `AIActionRunner` / plan | 继续 | 任务很短，收益中等 |
| 终端 | `terminal` | SSH session / 屏幕缓冲 / 目录状态 | 继续 | 一车一条 shell，切回来滚动缓冲还在 |
| 建图 | `mapping` | （未分桶） | 断开 | 见下方说明 |
| 遥控 | `remote` | `TeleopController` | 断开（跟随焦点） | 手动按键必须跟随焦点 |

**建图为什么刻意不分桶**：页面里带一路**手动遥控**（`TeleopPanel`），按键必须只对眼前
这台车生效；而车端 SLAM 与地图本来就在车上，切车重连即可。要把建图也做成并行实例，
得先把遥控按车拆开、再把 `/map` 的解码从界面线程搬到按车队列——收益是「切走还能看回
建图画面」，成本明显高于收益，所以代码里用 `keep_task_on_vehicle_change = False` +
注释明确声明，不留成隐患。

`keep_task_on_vehicle_change` 建议**逐步改为默认 True**（即不跟随焦点），显式写 False 的页面必须能说清「为什么切换被控车必须断开」。

**本机录像/抓帧目录按车分开**：`ctx.save_dir(sub, vehicle_id)` 会在中间插入车号
（`捕获/HW-…/自动巡航/20261128_153000`）。两车同秒开始录像/抓帧不再撞名，事后也看
得出是哪台车的数据。

---

## 5. 两个不能统一的东西

### 5.1 一键追踪夹取：帧通道接错了，不是「没有帧」

**事实**：每台车的帧一直都在。画面墙的 `CameraPanel` 用
`add_session_frame_listener(vehicle_id, cb)`，每格一条独立通道；「全部车」模式下
`_sync_streams` 也给所有会话持有画面租约。切走被控车之后，那台车的画面仍然在推帧、
仍然在显示。

**出问题的只有一处**：`TrackingPickControls` 用的是公共通道
`ctx.add_frame_listener(self.on_frame)`，而公共通道只广播**被控车**的帧。于是切车后：

- 它收到的是新车画面 → tracker 把新车的目标当成旧车的（会朝错误方向开车）；
- 加上我之前的守卫「非被控车不吃帧」→ 变成收不到帧，`frame_timeout` 到点就停。

**修复**：让它和画面墙用同一条按车通道，而不是另造一套「后台帧」：

```python
class TrackingPickControls:
    def _ensure_frames(self):
        app, registry = self.ctx.app, self.ctx.app.registry
        for session in registry.all():
            if session.id in self._frame_targets:
                continue
            app.add_session_frame_listener(
                session.id,
                lambda ts, p, m, v=session.id: self._on_frame_for(v, ts, p, m))
            self._frame_targets.add(session.id)

    def _on_frame_for(self, vehicle_id, timestamp, payload, mode):
        # 只把该车自己的帧送进它自己的 tracker
        if not self.available:
            return
        camera = self.ctx.camera_for(vehicle_id)
        if getattr(camera, "topic", None) != "/image_raw":
            return
        self._tracker_for(vehicle_id).submit(payload)
```

- 每车一个 `ColorTracker`（已经做了），两台车的颜色目标不会互相覆盖；
- `wants_frames()` 只是省 CPU 的优化（只处理「准备中 / 追踪中」的车），不是正确性前提；
- 会话移除时 `remove_session_frame_listener`；
- 公共帧通道保留给没有 `vehicle_id` 的旧面板。

修完之后：切走被控车，追踪任务继续用**自己那台车**的帧跑完，既不会停，也不会走错画面。

### 5.2 导航：两台车各跑一套实例，切车只换界面

没有「旧车/新车」，也没有「后台车」：每台连接各有一套 `NavigationTask`
（`MapModel` / `NavigationSession` / 路网 / `goal` / `record` / `sandbox`），
平行存活。

- 切车：`on_tick` 把 `tasks.get(active)` 的地图、路网、目标、定位状态重新贴到
  面板上（`_bind_task`）；**不 disconnect 另一台**，它的 Nav2 目标照常在车端执行。
- 页面放不下两台车的信息就不显示另一台——不额外加顶栏提示。
- 每台车自己的 `/tf`、`/tf_static`、`/scan_raw` 实时回调 + 功能订阅，后台车的
  定位、雷达与自动重规划才成立（`realtime_ros_handlers_for` /
  `_apply_feature_subscriptions` 逐会话）。
- 导航录像的关键帧也走按车帧通道，不会把当前车的画面写进另一台的记录。
- `stop_current`（页面「停止导航」）只停界面这台，`stop_all`（顶部「停止全部」、
  关闭程序）停全部。

> 已实现（提交 `navigation per-vehicle`）。`_NAV_FIELDS` 代理让页面逻辑保持原样，
> 只在 `_run(task)` 期间把 `self.model/session/goal/...` 解析到被操作那台车。

---

## 6. 迁移路径

1. **地基**（不改行为）：`core/vehicle_tasks.py` + `Feature.tasks()` / 默认 `motion_vehicle_ids` / `stop_current` / `stop_all`；单测覆盖 registry。
2. **巡航**：`_runners` / `_records` 收进 `CruiseTask`，删掉页面里的三个容器和停止方法。
3. **夹取 + 追踪**：动作状态收进 `GripperTask`；实现按车帧订阅（§5.1）；删掉 `on_frame` 的「非被控车不吃帧」守卫。
4. **AI**：`runner` 收进 `AITask`。
5. **导航**：`NavigationTask` + UI 切换（§5.2）。
6. **建图/终端/遥控**：只做结构迁移，保持 `keep_task=False`。

每一步独立提交、全量保绿、可回滚。

---

## 7. 兼容与回滚

- 现有属性可以保留为 registry 的薄封装（如 `CruiseFeature.runner`），外部调用不用改；
- 旧测试里的 `feature._runners` / `_tasks` 在迁移后改为 `feature._cruise.get(vid)`，或保留 `_runners` 为 `{vid: task.runner}` 的只读视图；
- 每步提交前跑全量（当前 1025 项），失败即回滚该步。

---

## 8. 测试计划

- `test_vehicle_tasks.py`：lazy 一车一实例、`ids(active_only)`、`stop(vid)` 不影响其他车、`stop_all` 全停、`close` 可重建；
- 每页迁移后新增「A 车任务运行中，切 B 车启动同类任务」；
- 追踪：切走后 A 车仍收到自己车的帧（用两个 FakeCamera 注入不同 payload 验证不会串）；
- 导航：切车后 A 任务 `active()` 仍为 True、UI 显示 B 的空任务。

---

## 9. 不做的事

- 不引入事件总线 / DI 容器 / 依赖注入框架；
- 不改 `settings.json` 结构；
- 不追求「一个页面同时操作 N 台车」的 UI；
- 建图/终端/遥控不强行改成切车后继续——它们语义上就是跟随焦点。
