# 以「连接」为单位的重构方案

> 状态：设计稿（未改任何代码）
> 日期：2026-11-28
> 范围：`app/carapp` 全项目；行号截至 2026-11-28 13:25
> 依据：三路只读扫描 + 关键点人工复核

---

## 0. 一句话结论

会话层（`VehicleSession`）已经做到「一台车一份运行时」，但**页面层仍是单例**、**App 层还挂着全局服务**、**配置仍是全局写回**。三者叠加的结果是：切车后，一部分功能跟着旧车继续跑（对），另一部分功能却还在操作「当前选中车」（错），还有一部分把旧车的状态写进新车。

继续打补丁会不断出现「这个页面改了、那个页面没改」的遗漏。建议按本文的分层模型做一次收口。

---

## 1. 设计目标

用户原话：

> 我们最初的设计是类似于单例模式，建立连接的时候只会有一个实例，我们的方法只能访问这一个实例，但是我们现在应该以连接为单位，连接上一个车就为这个车创立新的实例，它可以独享这一套系统。

落成三条可检验的规则：

1. **一个连接 = 一个 `VehicleRuntime`**，独享连接、状态、相机、帧队列、配置视图、任务实例、联锁、订阅。
2. **页面是视图，不是所有者**。8 个 tab 只负责「把某个 runtime 的状态画出来 / 把用户操作翻译成对某个 runtime 的调用」。
3. **任何带 `vehicle_id` 的调用都必须落到那台车**，与「当前顶栏选中谁」无关。

---

## 2. 现状：三层里的单例残留

### 2.1 会话层：已基本独享，缺口在「配置快照」

`VehicleSession` 已经各自持有：`bridge`、`camera`、`frames`、`CarState`、`delivery`、`generation`、身份线程、`calibration`、`config`、`_feature_topics`、`_stream_leases`。**这一层方向是对的**。

缺口：

| 问题 | 位置 | 后果 |
|---|---|---|
| `session.config` 是建会话时的一次性深拷贝 | `core/vehicle_factory.py:75-76`、`core/vehicle_session.py:92` | 顶栏改了地址、但 transport 不变时，`change_host` 复用旧会话（`main.py:564-580`），`config_for()` 仍返回**旧 host**；建图/导航/SSH/终端/AI 全连旧地址，界面却显示新地址。**P0** |
| `self.calibration` 存了但无人读取 | `core/vehicle_session.py:89` | 死字段，容易误以为标定已按会话生效 |

### 2.2 App 层：全局服务与 active 门面

| 共享点 | 位置 | 现状 | 影响 |
|---|---|---|---|
| `state` / `bridge` / `camera` / `cam_q` | `main.py:196-214` | 动态 property 指向 `registry.active` | 作为显示门面可保留；控制路径继续用就会串车。`cam_q` 全仓库无读取点，可删 |
| `cam_topic` | `main.py:78,317,469` | 只保存 active 车的话题 | `tracking_pick` 用它判断「是否 `/image_raw`」（`tracking_pick.py:116,139`），后台夹取车≠active 时误判 |
| `frame_listeners` | `main.py:217-226,697` | 只广播 active 车的帧 | `mapping`、`navigation`、`tracking_pick`、`wifi_setup` 都挂这里；后台任务录像/关键帧取自**当前车**画面 |
| `traffic_light` | `features/traffic_light.py:57-71` | App 级单例；detector/look 在 `__init__` 用**全局 cfg** 构建，`reset()` 只重捕 target | 两车 `traffic_light` 标定本就在 `CALIBRATIONS` 里分车存放，一旦数值分化，切车后云台按错车角度动作。**P0（安全）** |
| `guard_twist` | `features/base.py:279-282` | 联锁对所有车的 `publish_twist` 生效 | 后台 A 车巡航时，界面切到 B 车看到红灯会把 A 车一起刹停。**P1** |
| `vision` | `main.py:105,121-135` | App 级单例；`VisionWorker` 从未实例化，`vision_boxes` 无人写入 | 叠框是死路径；一旦接入必然串车 |
| `_wired_key` / `_subscribed_key` / `_active_was_connected` | `main.py:96-98` | 只记录 active 的接线状态 | 会话增删需要额外清键（`change_host` 已手工清） |

### 2.3 页面层：单例视图 + 单例任务

8 个 tab 各只有一个实例。任务对象是否分桶：

| 页面 | 单实例字段 | 分桶？ | 切车后 |
|---|---|---|---|
| 巡航 | `_runners` / `_records`（已改） | ✅ | 各车独立启停 |
| 夹取 | `_motion_thread` `_motion_target` `tracking.runner` | ❌ | A 的追踪任务继续跑，但 `on_frame` 只吃 active 画面 → **A 按 B 的图像走**；`_motion_target` 从不清理（`gripper.py:358/404/486` 只赋值）→ `publish_servo` 把 A 的姿态发给 B。**P0** |
| 沙盘导航 | `session` `sandbox` `_retired_sessions` `_motion_target` | ❌ | 切车 `disconnect` 但 `_motion_target` 不清理（`navigation.py:504` 只赋值）→ `car_config()` 锁在旧车；`_retired_sessions` 里的旧 Nav2 goal 无人取消，`stop_all` 只停当前 session |
| AI 大模型 | `runner` | ❌ | 切车即停，不会串车，但同时只能给一台车下任务 |
| 建图 | `session` `_record` `model` | ❌ | 切车 `disconnect` + 停录像；不能两车并行建图 |
| 集成终端 | `session` | ❌ | 切车强制断开，不会串车；只支持一个 shell |
| 远程遥控 | `controller`（每页一个） | ❌ | 按下锁 target、切车自停，行为正确；但判连接读 active 的 `state` |
| 广播灯态 | 无长任务 | — | — |

### 2.4 配置与持久化

| 问题 | 位置 | 影响 |
|---|---|---|
| 启动时把「上次选中车」的标定写进**全局** `servo/traffic_light/junction` | `config.py:366` `apply_calibration(cfg)` | 未知/手动地址的车会继承上一台车的限位与视角；两车标定一旦分化，可能顶到机械限位。**P0** |
| 12 处全量 `save_config` | cruise / gripper / remote / mapping / navigation / tracking_pick / wifi_setup / main | 任何一次调参都会把上面那份「固化标定」写进 `settings.json`，配置漂移 |
| `apply_connection` 只把 **STA** 地址写回档案 | `core/connection_profiles.py:153-160` | 用有线/热点改地址不落到该车档案，下次点这台车又回旧地址 |
| `cfg["car"]` 同时承担「上次选择」和「当前连接参数」 | `main.py:585-597`、`ui/topbar.py:74-103` | 页面到底该信谁不明确；本次配置事故就出在这里 |

---

## 3. 目标架构

```
App
├── VehicleRegistry                  # id -> runtime，active 只是 UI 指针
│   └── VehicleRuntime               # ★ 新增：一台车一套
│       ├── VehicleSession           # 连接 / CarState / CameraStream / frames / 身份（已有）
│       ├── VehicleConfig            # effective_config 的活视图，可 refresh()
│       ├── VehicleTasks             # 每车任务容器：cruise / gripper / nav / ai / mapping / terminal
│       ├── VehicleInterlock         # 红绿灯联锁（按车参数 + 按车状态）
│       └── VehicleSubscriptions     # 订阅租约（引用计数，按功能活跃释放）
└── Feature × 8                      # 纯视图，只读 runtime，不持有任务
```

### 3.1 访问规则（一条铁律）

> **`ctx.cfg` / `ctx.state` / `ctx.bridge` / `ctx.camera` 只允许「显示」使用。**
> 任何 `publish_twist` / `publish_servo` / `subscribe` / 任务实例 / 标定 / 联锁，必须显式传 `vehicle_id`，由 `ctx.runtime(vehicle_id)` 解析。

建议把旧门面改名或加断言：在 `__debug__` 下，控制类方法读到 `vehicle_id=None` 时打一条警告，逐步清零。

### 3.2 停止语义（三个层级，不要混）

| 入口 | 语义 | 作用范围 |
|---|---|---|
| 页面「停止」按钮 | `stop_current(vehicle_id)` | 只停当前车 |
| 顶部「停止全部」 | `stop_all()` | 所有车的所有任务 + 每车补零速 |
| 切车 | `on_vehicle_change()` / `keep_task_on_vehicle_change` | 只收尾「随焦点」的手动动作，后台任务继续 |

### 3.3 配置模型

- 全局 `cfg`：只保留 **用户偏好**（速度档、建图参数、摄像头话题列表）+ **档案表**（`cars[]`）。
- 逐车参数：一律 `effective_config(cfg, profile_id, profile, transport, host)` 现场计算，**不写回**。
- 持久化：`save_preferences(cfg, sections=(...))` 白名单落盘，不再整份 `json.dump`。

---

## 4. 迁移路径

原则：**每个阶段结束都能独立上线、测试保绿、可回滚**。

### 阶段 0：地基（无行为变化，1 天）

1. 新增 `core/vehicle_runtime.py`：`VehicleRuntime(session)`，先只持有 `session`、`config`、`tasks={}`、`interlock=None`；`VehicleRegistry` 返回 runtime，`App` 仍按 session 工作。
2. `VehicleSession.config` 改为可刷新：`refresh_config(profile)`；`change_host` 复用会话时调用。
3. 新增 `save_preferences(cfg, sections=...)`；先把 12 处调用包一层，行为不变。
4. `self.calibration` 删除或标注「仅供启动自检」。

**验收**：全量 1018 项保绿；新增「改地址后 `config_for()` 返回新 host」用例。

### 阶段 1：配置与状态彻底按车（1–2 天）

1. 删除 `load_config` 的 `apply_calibration`；全局 `servo/traffic_light/junction` 只作基线。
2. 12 处 `save_config` → `save_preferences` 白名单（只写用户真正改的段）。
3. `apply_connection` 补 wired/wifi 的档案写回。
4. `publish_twist` 的联锁按 `vehicle_id` 生效（`guard_twist(vx,vy,wz,vehicle_id,...)`）。
5. 删除 `cam_q`；`cam_topic` 标 deprecated，`tracking_pick` 改读 `camera_for(target).topic`。

**验收**：改地址后建图/导航/SSH/AI 都连新地址；`settings.json` 不再出现被固化的标定。

### 阶段 2：任务分桶（3–5 天，按页面推进）

每个页面照 `CruiseFeature` 的模板改：`_tasks[vid]`、`task_for(vid)`、`motion_vehicle_ids`、`stop_current` / `stop_all`。

| 顺序 | 页面 | 关键点 | 风险 |
|---|---|---|---|
| 2.1 | 夹取 + 视觉追踪 | `_motion_thread` / `tracking.runner` 分桶；帧源、标定基线、`servo_targets` 全部按 `owner.task_vehicle_id`；`_motion_target` 任务结束后清空 | **P0**，A 车夹取时切 B 车会按 B 的画面走 |
| 2.2 | 沙盘导航 | `_sessions[vid]`；`_retired_sessions` 取消 goal；`_motion_target` 生命周期明确；`avoid_settings` 用 `task_config()` | **P0**，旧 Nav2 goal 停不掉 |
| 2.3 | AI 大模型 | `_runners[vid]`；权限判断 `state_for/bridge_for/camera_for(target)` | P2，当前切车即停 |
| 2.4 | 建图 / 终端 | 按「是否需要同时建图/开两个 shell」决定是否分桶 | P2，可分阶段 |

**验收**：每页新增「A 车任务运行中，B 车启动同类任务」用例；真机双车并行。

### 阶段 3：联锁 / 视觉 / UI 收口（2–3 天）

1. `TrafficLightControl` → `interlock_for(vehicle_id)`：detector/look 用 `config_for(vid)` 构建，切车重建而不是复用启动参数；或保留全局服务但参数/状态按车分桶。
2. `VisionDetector`：每车一个 worker，或明确「只服务 active」并在 UI 标注。
3. `CameraPanel`：去掉 active fallback；`MappingCamera` 标题带车名、话题初值读 `session.camera_topic`、抓帧/录像目录按 `vehicle_id` 分。
4. `TopBar`：显示读 `registry.active`，编辑写「目标档案」并支持 wired/wifi。
5. `RosBridge`：`_subs` 加锁；订阅按「功能活跃 × 车辆」引用计数，会话移除时精确退订（普通切车保留 `/scan_raw` 的约束不变）。

**验收**：两车红绿灯视角不同也能正确跟随；切车不重建画面；两车同时抓帧不撞名。

---

## 5. 测试策略

- 每阶段新增「两车同时」用例，命名统一 `test_*_per_vehicle.py`。
- 复用 `app_support.make_app / make_session`；`CONFIG_PATH` 已在测试进程重定向，不会污染现场配置。
- 真机脚本（每阶段跑一次）：
  1. A 车巡航 + 切 B + B 启停；
  2. A 车夹取/追踪 + 切 B + B 导航；
  3. 改地址后各页面连的是新地址；
  4. 顶部「停止全部」真的全停。

---

## 6. 风险与不做的事

**风险**
- 阶段一「切车不退订」是刻意约束（后台巡航依赖旧车 `/scan_raw`），退订策略要按「功能活跃」而不是「是否 active」。
- 联锁改按车后，红绿灯行为变化最大，需要真车回归。
- 测试里大量 `Mock()` feature 没有 `motion_vehicle_ids`，`motion_in_use` / `_stream_targets` 已做类型判断兼容，改造时不要退化成 `hasattr`。

**不做**
- 不重写 Tk UI 框架，不引入事件总线 / DI 容器。
- 不改 `settings.json` 结构，只改写回范围。
- 不追求「一台 PC 同时操作 N 台车」的 UI，仍是「顶栏选一台，后台任务各自继续」。

---

## 附录：P0/P1/P2 清单（可直接当 issue 列表）

| 级别 | 问题 | 位置 |
|---|---|---|
| P0 | `session.config` 建会话时冻结，改地址后不刷新 | `vehicle_factory.py:75`、`vehicle_session.py:92`、`main.py:564` |
| P0 | 启动时把一台车标定写进全局 cfg，并被 12 处 save 落盘 | `config.py:366` |
| P0 | 夹取/追踪：任务跨车继续，但帧源、标定、状态仍读 active | `gripper.py:358/404/486`、`tracking_pick.py:116/137/169/231` |
| P0 | 导航：`_motion_target` 不清理、`_retired_sessions` 的 goal 不取消 | `navigation.py:504/515-521/676-682` |
| P0 | 红绿灯联锁参数按启动车固化，两车分化后按错车视角动作 | `traffic_light.py:57-65`、`main.py:493-507` |
| P1 | `guard_twist` 对所有车生效，B 车红灯会刹停 A 车 | `base.py:279-282` |
| P1 | 公共帧通道只 active，后台任务录像取自当前车 | `main.py:217-226,697` |
| P1 | `cam_topic` 只代表 active | `main.py:78,317,469`、`tracking_pick.py:116,139` |
| P1 | `apply_connection` 只写 STA 地址到档案 | `connection_profiles.py:153-160` |
| P1 | 12 处全量 `save_config` 导致配置漂移 | 见 §2.4 |
| P1 | `RosBridge._subs` 无锁、`_feature_topics` 漏记直连订阅 | `rosbridge.py:97-120`、`vehicle_session.py:462-466`、`mapping.py:458` |
| P2 | `cam_q` 无读取点 | `main.py:211-214` |
| P2 | `VisionWorker` 从未实例化，`vision_boxes` 无人写入 | `main.py:105`、`camerapanel.py:295` |
| P2 | `MappingCamera` 标题硬编码、话题不读会话 | `mapping_camera.py:14-19` |
| P2 | 抓帧/录像目录不含车号，两车同名覆盖 | `camerapanel.py:197,208` |
| P2 | `self.calibration` 死字段 | `vehicle_session.py:89` |
