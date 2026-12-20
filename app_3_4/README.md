# 3、4 号车后端

本目录用于旧车型适配。实现后，在 `app_web/web/backend-config.js` 的 `legacyBaseUrl` 填入后端的 HTTP 来源，并在后端允许大屏来源跨域访问接口。

车辆发现接口沿用 `GET /api/fleet`。返回对象的 `vehicles` 列表仅包含已经配置的车辆。每条记录应提供跨后端唯一的 `id`、固定的 `number`（3 或 4）、`name`、连接状态和可展示的地址。车载视频使用 `GET /api/camera/stream?vehicle_id=<id>`。控制请求使用相同的车辆身份，由本后端解释底盘能力和限制。

当前已在大屏验证 3、4 号车的接口分流及待接入位置。旧车的通信、循迹或定位、红灯停车与会车逻辑等待车辆接口适配。
