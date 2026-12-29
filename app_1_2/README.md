# 1、2 号车后端

这是面向 ClawPi 的独立 HTTP 服务。迁入的功能包括逐车 ROS 会话、电量、摄像头、基础遥控、舵机、视觉夹取和 SSH 终端，也包括现有的沙盘地图和路侧灯态接口。车辆服务由此进程创建，网页通过 HTTP 使用这些服务。

## 启动和数据

```powershell
python -m pip install -r app_1_2/requirements.txt
python -m app_1_2.main
```

默认监听 `127.0.0.1:8766`。可以用 `--settings` 和 `--maps` 指定配置文件和地图目录，或用 `--offline` 只验证本机档案和地图。

首次启动会把实验软件的现有车辆设置、地图和 SSH 已知主机数据复制到本地的 `app_1_2/data/`。车辆设置与 SSH 已知主机只在缺失时复制；**地图目录 `app_1_2/data/savedMap` 每次启动都会与仓库里的 `app/savedMap` 按文件内容同步**，所以仓库路网更新后大屏直接显示最新版本，不需要手动拷贝。网页夹取产生的标定和路侧摄像头配置放在这里。用 `--maps` 指定地图目录时不参与同步。车辆通信与算法使用本目录迁入的模块，SSH 终端沿用项目根目录已有的本机凭据文件。

`GET /api/health` 返回服务状态，`GET /api/fleet` 报告已配置车辆及其身份、车号和连接情况。静态大屏由浏览器直接调用后端接口。默认允许 `http://127.0.0.1:8765` 和 `http://localhost:8765`，可用 `--web-origin` 追加一个或多个来源。AI 服务将按演示流程接入。

## 四车巡航（1、2 号车执行，3、4 号车转发）

`POST /api/fleet/cruise/start` 让四车按闭合打点存档无限循环巡航（请求体 `{"request_id": "...", "speed": 0.25}`，`speed` 可选，0.02–0.35 m/s），`POST /api/fleet/cruise/stop` 停车，`GET /api/fleet/cruise/state` 上报逐车状态与当前速度；接口字段与按钮、速度挡位、确认弹窗的联动见 [大屏交互接口](../docs/大屏交互接口.md)「四车联合启动与停止」。

- 路线默认取 `app/捕获/导航路线/小车路线_4版.json`（同学 11:30 保存，节点坐标与 11:29 更新后的路网一致），按存档 `map` 找到 `app/savedMap/` 下的沙盘工程，按存档标号在当前路网中取边与走向，位置锚点对齐当前路网节点坐标（不沿用存档旧的打点坐标），还原成圆角平滑闭环（338 点，约 12.393 m）；路线构建在 `core/cruise_route.py`，复用桌面端 `carapp.core` 的路网平滑、转向标注与循环校验。可用 `fleet_cruise.route` 切换到该目录下其他闭合打点存档（支持 `"小车路线_4版"`、`"小车路线_4版.json"` 或相对仓库路径）。
- 1、2 号车每台一个后台线程（`core/fleet_cruise.py`），通过 `carapp.core.navigation_remote` 的 SSH 适配器连接车端（账号取 `terminal.username` / `terminal.port`，密码读 `小车账号密码信息.txt`，已知主机用 `data/ssh_known_hosts`），按桌面同学操作顺序执行：只读预检 → **关闭小车原生态识别+跟踪进程**（`core/cruise_native_vision.py` 复用 `carapp` 的 `STATUS_SCRIPT`/`STOP_SCRIPT` 关闭并复查 `color_track_pick`，只关不开，关不掉阻止该车发车；开关 `fleet_cruise.disable_native_vision` 默认 `true`）→ 检查 `ws_connected` 后上传最新沙盘工程/路网与定位图启动车端 Nav2（失败按桌面 4 次 / 5 s 退避重试）→ **只标定一次** AMCL 初始位姿（`queued` 交给车端自动补发，PC 不重设种子）→ 等实时位姿连续稳定收敛（默认 3 s 最短等待 + 2 s 内位移 ≤1 cm / 航向 ≤3° 且位姿新鲜）→ 按桌面 `_launch_points` 用实时 `pose` 生成接入段、`loop_options` + 含接入段 `check_centerline`，打印发车诊断日志后以本次 `speed` 和 `laps=0` 提交 `follow_path`（`verify_path=False`），提交成功立即 `begin_cruise()` 进入监控（`follow_path` 回执在 `_monitor` 异步处理，与桌面一致）；巡航中持续监视，异常或停止时撤销运动许可并结束车端导航。
- **运行日志与命令行窗口**：后端日志统一走 `core/run_log.py`（`RunLog`）——既带时间戳实时打印到后端 stdout/stderr，又保存在 5000 条环形缓冲并通过 `GET /api/logs?since=<seq>&limit=<n>` 提供增量读取。双击仓库根目录 `启动大屏.bat`（标题 `ClawPi Dashboard`）时：若本窗口直接托管后端则日志原生实时显示；若复用已在运行的后端，启动器会自动开启日志转发线程，把后端运行日志、报错提示、各车状态提示实时拉到该 cmd 窗口，并在开窗时打印最近 30 条日志与当前四车状态快照；`8767` 违章服务已运行时自动复用，不再报 `WinError 10048`。
- 3、4 号车由旧车后端（`app_3_4`）负责：在 `data/settings.json` 增加 `"fleet_cruise": {"legacy_origin": "http://127.0.0.1:8768"}` 后，启动、停止和状态请求由 `core/cruise_peer.py` 转发给旧车后端并合并逐车结果；未配置或地址无效时 3、4 号车回报「旧车巡航后端待接入」，不影响 1、2 号车。旧车后端需要实现的接口见 [app_3_4/README.md](../app_3_4/README.md)。
- 起步点默认 1、2 号车都严格在存档路线起点（当前小车路线_4版 均为 `#51`，坐标 `(0.0011, -2.7788)`）；可在 `data/settings.json` 的 `fleet_cruise` 里用 `starts` 覆盖（如 `{"route": "小车路线_4版", "starts": {"1": 51, "2": 51}, "legacy_origin": "http://127.0.0.1:8768"}`）。
- **租约、心跳与带宽同源**：`NavigationRemote`/`NavigationSession` 直接使用 `carapp.core` 原版，车端运行时脚本也由桌面 `app/carapp/core` 原样上传；0.3 s 授权心跳 / 1 s 空闲 / 0.1 s 补租、轻量 `HEARTBEAT_SCRIPT`、每次心跳重估时钟偏差、2 s 租约、epoch 防旧授权、SSH keepalive 15 s 与弱网 3 次容错全部继承；`RosBridge` 自带 4 s ping / 12 s 失活重连，雷达订阅 `/scan_raw` throttle=100 ms 与桌面一致且不与主会话重复订阅，相机拉流为桌面同款 `width=480, quality=75` JPEG。
- **完整迁移桌面巡航链路（`core/cruise_interlock.py`，无 Tk）**：
  - 联合避障默认开启（`fleet_cruise.joint_avoid_enabled` 默认跟随 `navigation.joint_avoid.enabled`）：相机帧取自大屏 `CameraHub` 逐车独立订阅队列，YOLO 用 `navigation.joint_avoid.model` 配置的 OpenVINO 红锥桶模型；雷达 `/scan_raw` 在巡航启动定位后即开始监听（供就绪检查与避障共用），`VisualRadarGate` 门控参数 `joint_cone` 与接近减速经 `NavigationRemote` 租约下发车端执行左绕避障。
  - 路线红绿灯检查点用 `fleet_cruise.traffic_enabled` 控制（对应桌面广播监听开关，**默认 `true`**）：复用 `SandboxService` 的 `SignalReceiver`（`receiver.running/start()` 与桌面一致），`loop_signals` 按旋转后的 `route_labels`/`drawn_line` 计算站点里程，跨圈 `sync_distance` 推进 `#300/#276/#249` 三个检查点，支持运行中随开关动态启停；位姿过期判定计入 `status` 接收后的经过时间（≤2 s）。
  - 车载视觉红绿灯与云台抬头联锁**已按用户要求移除**（对应桌面顶栏「红绿灯功能」按钮）：不接入车载相机视觉看灯、低头确认斑马线/抬头读灯及 pitch 舵机控制，不加载 `best_traffic_26` 模型；`motion_interlock` 只合成上述路侧广播检查点与联合避障限速/门控，不合成视觉看灯 `base` 项。原 `core/cruise_traffic_light.py` 与 `fleet_cruise.visual_traffic_light` 开关已删除。
  - 参数对齐桌面：`navigation` 参数（含联合避障 `joint_avoid`、红绿灯检查点 `traffic_checkpoint`、圆角等）深合并桌面 `app/config/settings.json` 当前值（不再沿用 `app_1_2` 旧快照中的 `joint_avoid` 速度 `0.1/0.55`，而是桌面的 `0.12/0.65`），可另用 `fleet_cruise.navigation_overrides` 覆盖；`NavigationRemote` 同时挂接 `motion_interlock` 与 `motion_hold`（`gate_hold`）。
  - **状态机与桌面逐分支一致**：发车前执行 `_loop_options`（`preview_closure`、`loop_signals`、0.15 m 限制）、`check_centerline`（含接入段的底图占据检查）和 `ready_blockers` 复核；巡航中 `session.drain()` 的每条 `status` 逐条交给 `on_status`（完整含 `_goal_seen`、`joint_avoid_started`、`checkpoint.blocked` 保护、`cruise.blocked` 保护、`AvoidancePolicy` 更新与 `reroute/stop` 分支）；桌面同款 `_notice` 通知（避障开始/失败/完成接回、检查点提示、`phase` labels 文案）同步到日志与逐车 `reason`；`status` 轮询前 2 次抖动只提示不取消；`_cancel_if_not_ready` 区分可恢复阻塞（定位未就绪/雷达未就绪，继续等待不取消）与硬阻塞（SSH/ROS 断线、导航服务未启动、其他功能占用底盘，主动取消）；`CruiseStateMachine` 按 `begin_cruise`/`_supervise_cruise`/`end_cruise` 推进。
- 巡航依赖仓库内的 `app/carapp/core`（不依赖 Tk）；离线模式（`--offline`）不创建巡航服务，启动接口仍返回四车阻塞报告。

## 违章抓拍接收

启动时会同时拉起一个独立的抓拍接收服务，默认监听 `0.0.0.0:8767`（`--violation-port` 改端口，`--no-violation` 关闭），让另一台沙盘控制主机上传违章抓拍图片，供大屏总览左下方显示。该服务只提供 `GET /api/violations`、`GET /api/violations/{id}/image`、`GET /api/health` 和 `POST /api/violations`，不暴露车辆控制接口；图片与索引保存在 `app_1_2/data/violations/`。上传格式见 [大屏交互接口](../docs/大屏交互接口.md)。
