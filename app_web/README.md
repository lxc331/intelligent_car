# 沙盘大屏

`web/` 是静态站点，可交给任意静态文件服务器。它保留沙盘地图、有向路网、车辆档案和纵向视频栏，也保留原有的页面地址。

## 本机运行

双击仓库根目录的 `启动大屏.bat` 可一键启动静态站点和沙盘后端 `app_sandbox`（端口 8767），并打开浏览器。`app_web/run.bat` 单独启动静态站点。

也可在仓库根目录分别启动：

```powershell
python -m app_sandbox.main
python -m http.server 8765 --bind 127.0.0.1 --directory app_web/web
```

大屏地址为 `http://127.0.0.1:8765/`。`启动大屏.bat` 的 `--offline` 传给沙盘后端时表示不启动 UDP 灯态接收。

## 后端地址与直连架构

大屏前端 `app_web` 直接连接三个对等后端，配置在 `web/backend-config.js`：

| 配置项 | 默认地址 | 负责方 | 接口 |
|---|---|---|---|
| `clawpiBaseUrl` | `http://127.0.0.1:8766` | 1、2 号车后端（`app/`） | `GET /api/fleet`、`GET /api/fleet/poses`、`GET /api/camera/stream`、`/api/fleet/cruise/*` 等车辆接口 |
| `legacyBaseUrl` | `http://192.168.167.236:8780` | 3、4 号车后端（`wheeltec/`） | 与 1、2 号车后端相同的车辆接口 |
| `sandboxBaseUrl` | `http://127.0.0.1:8767` | 沙盘后端（`app_sandbox/`） | `GET /api/sandbox/map`、`GET /api/sandbox/state`、`/api/violations*` |
| `clawpiPoseBaseUrl` | `http://192.168.167.158:8768` | 可选：1、2 号车独立只读位姿来源 | 仅 `GET /api/fleet/poses`；留空时回退 `clawpiBaseUrl` 的 `/api/fleet/poses` |

- 兼容旧配置：`sandboxBaseUrl` 留空时，沙盘接口与违章面板回退使用旧的 `violationBaseUrl`（默认同为 `http://127.0.0.1:8767`）。

- 1、2 号车与 3、4 号车后端按相同契约对称直连：各自返回所属车辆的 `/api/fleet`，各自提供本组的 `/api/fleet/poses`、图传流与四车巡航三接口。地址留空时该组显示未配置/待接入。
- 浏览器按 `vehicle_id` 归属把车辆请求发给对应后端；车辆标识须跨后端唯一。任一组离线不影响另一组与沙盘数据展示。
- 两个车辆后端与沙盘后端都需要允许大屏的 HTTP 来源跨域访问（默认 `http://127.0.0.1:8765`、`http://localhost:8765`）。

## 页头巡航控制

总览页头从左到右为「巡航速度」滑块（1–7 挡，0.06–0.35 m/s）、「一键启动巡航」「停止所有巡航」。两个按钮都先弹确认框，默认焦点在「取消」；确认后由前端**并行直连两组车辆后端**下发：1、2 号车发往 `clawpiBaseUrl`（`app/` 后端），3、4 号车发往 `legacyBaseUrl`（`wheeltec/` 后端），不经任何转发服务。

状态轮询同样并行请求两组 `/api/fleet/cruise/state` 并按车号归属合并：只采信 `clawpiBaseUrl` 返回中的 1、2 号车、`legacyBaseUrl` 返回中的 3、4 号车，多余占位会被过滤。两组使用同一个 `request_id` 启动以保证各自幂等；任一组离线、超时（状态查询单组 1.2 秒超时）或被拒绝时，只影响该组车辆并在提示中列出原因，**不阻塞另一组启动或停止**。挡位保存在浏览器本地存储，运行中锁定并显示实际速度。接口协议见 [大屏交互接口](../docs/大屏交互接口.md)「四车联合启动与停止」。

前端直连自动化测试（Node 22，模拟本地 HTTP 后端，不连真车）：

```bash
node --test app_web/tests/cruise-direct.test.js app_web/tests/pose-source.test.js
```

## 违章抓拍与沙盘数据

违章抓拍、沙盘地图和灯态由 `app_sandbox` 提供，单服务监听 `0.0.0.0:8767`（沙盘控制主机通过局域网向该端口上传抓拍）。大屏通过 `backend-config.js` 的 `sandboxBaseUrl`（默认 `http://127.0.0.1:8767`）读取违章列表与图片、沙盘地图和沙盘状态。上传字段与响应见 [大屏交互接口](../docs/大屏交互接口.md) 的「违章抓拍上传与显示」。

## 页面地址

- `#/basic-control` 提供底盘、舵机与视觉夹取
- `#/sandbox` 提供灯态与路侧摄像头（来自 `app_sandbox`）
- `#/integrated-terminal` 提供逐车 SSH 会话及只读文件浏览
- `#/ai-assistant` 和 `#/real-navigation` 保留挂载位置

## 左上角车模

页头品牌区的两辆车模是纯显示元素，不请求任何接口，离线静态页也能渲染。

- `web/rover-brand-models.js`：两辆车的程序化几何与材质（1、2 号车 HIWONDER ClawPi，3、4 号车 WHEELTEC），尺寸取自 `web/image/` 下的外形参数图与实拍照片，导出 `window.AppRoverModels`。
- `web/rover-brand.js`：渲染器。优先 WebGL2（深度缓冲、GGX 高光、三盏方向光、环境反射与地面阴影）；浏览器不支持 WebGL2 时退回 Canvas 2D 软件光栅化，帧率降到约 9 fps。页面不可见、用户开启“减少动态效果”或画布尺寸变化时会自动停绘或重绘。
- `web/rover-brand.css`：品牌区两个画布槽位的尺寸与底座光圈。

调整车型外观只改 `rover-brand-models.js`，改完用无头浏览器固定角度截图核对；`window.AppRoverBrand.renderAt(弧度)` 可暂停自转并按指定角度重绘。

## 沙盘地图背景图

总览页「沙盘地图」默认使用高清沙盘正俯视图横置 90°（顺时针）后的横版 `web/image/sandbox_overview_bg.png`（1751×1041）作为底图，前端不展示路网线条、路网箭头、节点圆点与节点编号，仅叠加 4 辆小车的实时定位图标：由左上角 3D 车模正交正俯视渲染生成的车模贴图（1、2 号车用 `web/image/car_top_clawpi.png`，3、4 号车用 `web/image/car_top_legacy.png`），按地图真实物理比例绘制、随车辆 `yaw` 旋转（车头朝行驶方向），并带车底同色柔光、车头小导向三角与右上角车号徽章（1 青、2 橙、3 绿、4 紫），贴图未加载完成时临时回退原三角箭头。沙盘后端 `GET /api/sandbox/map` 仍用于获取 `project_id`、`frame_id` 与投影基准。`web/overview-map.js` 顶部的 `MAP_BACKGROUND` 常量保存了该图与原雷达栅格坐标系的配准变换（旋转 + 等比缩放 + 平移，由路网折线与原图车道箭头最小二乘拟合，内点中位误差约 0.32 栅格像素 ≈ 1.6 cm），以及对应的横版地图 `origin/resolution`，使车辆实时位姿（含车头朝向）精准落在该图车道上。

若自定义背景图加载失败会自动回退显示后端原始栅格底图。如需恢复默认雷达栅格图，将 `overview-map.js` 中 `MAP_BACKGROUND` 的 `url` 置空或移除覆盖逻辑即可；若更换视角或尺寸不同的新图，需重新配准 `toImage` 矩阵与 `origin/resolution`，否则车辆位置会与车道错位。
