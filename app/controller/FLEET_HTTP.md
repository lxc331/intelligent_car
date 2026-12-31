# 1、2 号车大屏只读服务

在仓库根目录启动独立服务，默认监听 `0.0.0.0:8766`。需要桌面 App 已运行，才能从其 `8768` 接口持续取得已确认的定位。视频和车辆状态不依赖桌面页面显示。

```powershell
python -m app.controller.fleet_http
```

进入 `app/` 后也可执行 `python -m controller.fleet_http`。只使用 Python 标准库，复用 `carapp.core.camera.CameraStream`，不会启动旧 `app_1_2` 后端、导航或 Tk 界面。默认读取现有 `app/config/settings.json`，优先使用各车 `sta_host`，不写配置或车辆文件。

## 接口

| 请求 | 成功 | 失败与边界 |
|---|---|---|
| `GET /api/fleet` | `200`，`vehicles` 只包含 1、2 号车，稳定 ID 为 `HW-10CCA58E`、`HW-A0857935`，`number` 为数字 | 相机状态以最近 1.5 秒内的有效 JPEG 为准，ROS 状态为后台 TCP `9090` 可达性检查。`online` 表示任一服务可达。未确认状态用 `false`，无阻塞现场探测 |
| `GET /api/fleet/poses` | `200`，`project_id`、`frame_id: map`、`vehicles`，可选 `vehicle_id` 过滤 | 无有效数据返回 `vehicles: []`、`source_status: waiting` 和 `reason`。源断开、工程不一致、坐标无效或单调时钟年龄达到 2000 ms 时清除。未知车辆 `404` JSON |
| `GET /api/camera/stream?vehicle_id=<id>` | `200`，`multipart/x-mixed-replace; boundary=frame`，JPEG 分帧带 `Content-Length` | 缺少或重复参数 `400`，未知 ID `404`。1 秒内无新鲜 JPEG 返回 `503` JSON。流建立后断源则终止响应，由前端重连 |
| `GET /api/health` | `200`，`ok: true`、`service: fleet-dashboard-readonly` | 表示 HTTP 服务正在运行，不表示定位已就绪 |

所有上述 GET 的成功与失败响应均对请求中的 `http://127.0.0.1:8765` 或 `http://localhost:8765` 返回匹配的 `Access-Control-Allow-Origin`，并带 `Vary: Origin`。OPTIONS 返回 `204`，允许 `GET, OPTIONS` 和 `Content-Type`。不匹配的来源没有允许跨域头，非法预检返回 `403`。POST、PUT、PATCH、DELETE 返回 `405` JSON。仅部署在可信局域网，不提供鉴权或公网访问。

每辆车保留一条共享的上游 JPEG 视频连接，用于状态判断和所有客户端。浏览器各自约 20 fps，只取最新帧，源帧率不足时重复仍有效的最新 JPEG，不增加源相机采样率。超过 1.5 秒未更新的画面不再发送。慢客户端不会积压画面或阻塞 JSON 接口，写入超时为 3 秒。客户端退出后释放计数和请求线程，上游连接随整个服务退出关闭，不因浏览器数量增加订阅。此共享范围是本进程，桌面 App 原有的视频连接保持独立。

定位由单个后台线程每 250 ms 读取本机 `8768`，HTTP 请求仅复制内存快照。年龄包含源 `age_ms`、本机拉取耗时及缓存等待时间。默认工程 ID 为本次约定的 `28c3627578fc`，换沙盘工程时须以 `app_sandbox GET /api/sandbox/map` 为准，使用 `--project-id` 设置并重启。本服务不生成定位、不把 `odom` 伪装成 `map`，也不自动启动或确认桌面导航。

## 运行参数

```powershell
python -m app.controller.fleet_http --host 0.0.0.0 --port 8766 --project-id 28c3627578fc --pose-source http://127.0.0.1:8768/api/fleet/poses
```

`--settings` 可指定另一个本机配置文件。IP 变化应更新该配置的 `sta_host` 后重启，不修改车辆稳定 ID。

Windows 管理员 PowerShell 放行端口入站 TCP，规则仅限本地子网。

```powershell
New-NetFirewallRule -DisplayName "IntelligentCar Fleet HTTP 8766" -Direction Inbound -Action Allow -Protocol TCP -LocalPort 8766 -RemoteAddress LocalSubnet -Profile Any
```

## 离线验证

```powershell
cd app
python -B -m unittest tests.test_dashboard_http tests.test_fleet_poses tests.test_pose_api
```

仅新增接口测试 `tests.test_dashboard_http` 可独立验证本服务，不需要车端、Tk 或桌面定位服务运行。
