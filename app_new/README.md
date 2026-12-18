# app_new 数据大屏原型

这是一个与 `app/carapp` 隔离的新版控制台。它读取本机车辆配置、地图目录和车辆端口状态，不接管原控制台界面。总览页只读；基础功能页在用户主动操作时可以发送底盘、舵机和视觉夹取指令。

## 启动

在仓库根目录运行：

```powershell
python -m app_new.main --open
```

也可以双击 `app_new/run.bat`。默认地址为 `http://127.0.0.1:8765`。

## 当前基础功能

- 汇总原控制台的 8 个功能页：夹取、遥控、AI 助手、巡航、建图、导航、终端、红绿灯。
- 中间功能矩阵提供 5 个主页面入口：基础功能、沙盘生态、AI助手、实景导航、集成终端。
- 显示本机车辆档案、接入方式、ROS/图传端口状态。
- 车辆档案下方列出已配置车辆，可在 1 号车与 2 号车档案之间切换。
- 车辆档案使用原 app 的电池电压显示与阈值：`>=7.00V` 正常、`>=6.60V` 预警、更低为低电量。
- 控制台功能矩阵内置双车实时画面，分别显示 1 号车和 2 号车。
- 读取 `app/savedMap` 的地图集数量。
- 点击功能柱或右侧索引查看子功能说明和原控制台入口。
- 图传复用原 `app` 的 `CameraStream`：每台车各一条 MJPEG 连续流，前端通过本地代理显示。
- 支持车辆切换、全部车辆概览、刷新、全屏与 16:9 指挥中心布局。

## 页面路由接口

除 `#/basic-control` 已接入基础控制外，其余主页面暂时使用统一占位页，但路由和挂载接口已经固定：

- `#/basic-control`
- `#/sandbox`
- `#/ai-assistant`
- `#/real-navigation`
- `#/integrated-terminal`

页面元数据位于 `app_new/features/pages.py`。真实页面完成后，可在
`app_new/web/app.js` 加载之后调用：

```javascript
window.AppNewPages.register("basic_control", {
    mount(host, page, dashboard) {
        // Render or attach the real page inside host.
    },
    mountSide(host, page, dashboard) {
        // Optional: replace the default right-side capability panel.
    },
    unmount(host) {
        // Optional cleanup.
    },
    unmountSide(host) {
        // Optional side-panel cleanup.
    }
});
```

也可以注册单个挂载函数。未注册实现的路由会继续显示占位页，不影响大屏
总览和其他页面。

## 基础功能

`#/basic-control` 已接入原 app 的底盘控制方式：

- 前进、后退、左转、右转、平行左移、平行右移。
- 线速度范围 `0.02-0.15 m/s`，支持滑杆、预设值和自定义输入。
- 按住方向按钮持续发送，松开立即停止。
- 键盘支持 `W/S` 前进后退、`A/D` 左右转、`Q/E` 平行左右移，并支持组合按键。
- `Space` / `Esc` 立即停车；输入速度或选择车辆时不会触发键盘遥控。
- 键盘与按钮每次请求都携带递增序号，较晚到达的旧请求不会覆盖新的停车指令。
- 前端每 260ms 发送一次控制心跳；超过 1.2 秒无心跳，服务端自动停车。
- 控制目标可切换 1 号车或 2 号车，指令只发送到所选车辆的 `VehicleSession`。
- 电量通过 `/ros_robot_controller/battery` 读取，不使用估算值。
- 基础功能页右侧已由通用预留能力替换为当前目标车辆的实时画面。
- 车辆选择、ROS 连接状态和剩余电量统一位于右侧画面区域。
- 切换 1 号车或 2 号车时，会关闭旧画面并连接所选车辆的 CameraStream。
- 夹取模块提供张开、闭合、半开夹爪，升降臂抬起/降下，以及云台俯视/前视七个动作。
- 提供颜色分析开关和红、绿、蓝、黄四种目标颜色。
- 页面仅保留“一键夹取”和“中止夹取”；视觉准备与两爪间标定由一键流程自动串联。
- 最大追踪行程可配置为 `0.3-3.0m`。
- 一键夹取复用原 app 的 `ColorTracker`、`VisualPickRunner` 和已有逐车逐色标定。
- 新标定保存在 `app_new/data/visual_pick_calibrations.json`，不会改写原 app 配置。
- `app_new/data/` 属于本机运行数据，已从 Git 忽略。
- 主操作区使用“运动控制 / 夹取功能”两个页签；方向和速度控制合并到“运动控制”模块内。
- 夹取动作使用原 app 的 `/ros_robot_controller/pwm_servo/set_state` 话题和舵机配置值。

## 集成终端

`#/integrated-terminal` 已接入原 app 的 SSH 核心：

- 每辆车独立维护 SSH PTY 会话和回滚缓冲，切换车辆只切换显示。
- 服务启动时从仓库根目录密码文件读取本机密码，自动连接所有配置车辆的 SSH；断线后自动重试。
- 支持 SSH 用户、密码、端口、连接、断开和连接状态；密码不会回传或写入日志。
- 浏览器密码框只显示“已读取本机密码（留空复用）”，实际密码只保存在服务进程内存中。
- 使用本地化的 xterm.js 显示终端，输出通过 SSE 推送，输入和终端尺寸通过本地接口发送。
- 支持 `Ctrl+C`、清屏、复制、粘贴和“进入 ClawPi”容器。
- 右侧提供宿主机 / ClawPi 容器只读文件浏览、用户目录和 ROS 源码快捷入口。
- 普通文件最多只读预览前 256KB；二进制文件只显示大小，不提供编辑、上传或删除。
- 原依赖 `paramiko`；xterm.js `5.5.0` 与 addon-fit `0.10.0` 已放在 `app_new/web/vendor/xterm/`。

## 沙盘生态

- 服务启动后自动监听 `signal.port`（默认 UDP `8765`）的红绿灯 JSON 广播。
- 页面显示横向/纵向红黄绿灯、倒计时、阶段、发送端、序号、掩码和收包统计。
- 接收逻辑复用原 app 的 `SignalReceiver` 和灯态校正规则，超时后保留最后灯态并标记。
- 右侧预留两路路侧摄像头，支持浏览器可直接显示的 HTTP/HTTPS 图片或 MJPEG 地址。
- 摄像头地址填写在 `app_new/data/sandbox_cameras.json` 的 `cameras[].url`；没有配置或地址格式不支持时显示等待槽位。

## 边界

- 新代码全部位于 `app_new`，不修改原 `app`。
- 默认绑定 `127.0.0.1`，不向局域网暴露服务。
- 打开页面不会启动车辆运动；只有用户在基础功能页主动操作时才发送控制指令。
- 底盘控制使用前端心跳和超时停车；松开按键、切换目标或超过心跳时间都会发送停车指令。
