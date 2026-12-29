# 3、4 号车后端

本目录用于旧车型适配。实现后，在 `app_web/web/backend-config.js` 的 `legacyBaseUrl` 填入后端的 HTTP 来源，并在后端允许大屏来源跨域访问接口。

车辆发现接口沿用 `GET /api/fleet`。返回对象的 `vehicles` 列表仅包含已经配置的车辆。每条记录应提供跨后端唯一的 `id`、固定的 `number`（3 或 4）、`name`、连接状态和可展示的地址。车载视频使用 `GET /api/camera/stream?vehicle_id=<id>`。控制请求使用相同的车辆身份，由本后端解释底盘能力和限制。

当前已在大屏验证 3、4 号车的接口分流及待接入位置。旧车的通信、循迹或定位、红灯停车与会车逻辑等待车辆接口适配。

## 四车巡航预留接口（大屏「一键启动巡航 / 停止所有巡航」）

大屏只调用 `app_1_2` 的 `POST /api/fleet/cruise/start`、`POST /api/fleet/cruise/stop`、`GET /api/fleet/cruise/state` 三个入口。旧车后端的巡航接入方式是：在 `app_1_2/data/settings.json` 配置 `"fleet_cruise": {"legacy_origin": "http://<旧车后端>:<端口>"}` 后，`app_1_2` 会把同一请求由服务端转发过来并合并 3、4 号车的结果。**巡航不需要在 `legacyBaseUrl` 之外另配地址，也不需要为巡航开放跨域**（请求由 `app_1_2` 服务端发出；`legacyBaseUrl` 仍用于图传、遥控、终端等浏览器直连接口）。

旧车后端只需处理 3、4 号车，实现与 `app_1_2` 同名同字段的三个接口即可：

- `GET /api/fleet/cruise/state`：返回 `200`，`{"ok": true, "state": "idle|starting|cruising|stopping", "speed": 0.25, "vehicles": [...]}`。每车字段：`number`（3 或 4）、`vehicle_id`、`name`、`state`（`idle/connecting/starting/localizing/launching/cruising/stopping/stopped/failed`）、`state_label`、`ready`、`started`（`state == "cruising"`）、`reason`、`gate`（计圈节点，可空）、`loop`（`laps/completed/current/progress/distance/length`，可空）。
- `POST /api/fleet/cruise/start`：请求 `{"request_id": "一次启动请求的标识", "speed": 0.25}`（`speed` 单位 m/s，1–7 挡为 0.06–0.35）。受理返回 `202`、`{"ok": true, "state": "accepted", "request_id", "speed", "reason", "vehicles": [...]}`；阻塞返回 `409`、`{"ok": false, "state": "blocked", "reason", "vehicles": [...]}`。逐车带 `accepted`（本次是否受理）、`ready`、`started`、`state`、`reason`。启动是异步的：受理后由状态接口上报进度；同一 `request_id` 重复提交应返回第一次结果；车辆已在运行时返回阻塞并在 `reason` 说明「巡航任务已在运行」。
- `POST /api/fleet/cruise/stop`：请求体 `{}`，立即返回 `200`、`{"ok": true, "state": "stopping|idle", "reason", "vehicles": [...]}`，逐车 `state` 为 `stopping` 表示正在停车；没有运行任务时 `state: "idle"`、`reason: "当前没有正在运行的巡航任务"`。旧车应在 2 秒内停车并结束巡航。

约定与容错：

- 旧车后端未配置（或 `legacy_origin` 非法）时，3、4 号车显示「旧车巡航后端待接入」。
- 旧车后端不可达或超时（状态查询 1.2 秒、启停 4.5 秒）时显示「旧车巡航后端未连接：…」；接口返回 `404` 时显示「旧车巡航后端未提供巡航接口」；均不阻塞 1、2 号车启动。
- 旧车后端可对速度做自身限制（例如拒绝过高的挡位），在逐车 `reason` 中说明；`state`、`reason` 等字段文本会直接显示在大屏提示里。
