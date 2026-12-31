# 沙盘后端 app_sandbox

大屏的沙盘侧独立后端，只负责**沙盘 / 路侧生态数据**，不连接车辆、不提供车队发现、图传、巡航、遥控、夹取或终端接口：

- **违章抓拍接收与展示**：`POST /api/violations` 接收另一台沙盘控制主机上传的抓拍图片与字段，`GET /api/violations`、`GET /api/violations/{id}/image` 供大屏显示；图片与索引保存在 `app_sandbox/data/violations/`。
- **沙盘地图**：`GET /api/sandbox/map`，读取与 `app/savedMap` 保持同步的沙盘工程。
- **路侧红绿灯状态**：进程内启动 UDP 广播接收器（配置取自 `app/config/settings.json` 的 `signal` 段），`GET /api/sandbox/state` 返回灯态与路侧摄像头配置；后续沙盘主动推送的红绿灯信息也在此扩展。
- **健康检查**：`GET /api/health`（`service: "app_sandbox"`）。

车辆相关接口（`/api/fleet`、`/api/fleet/poses`、`/api/camera/stream`、`/api/fleet/cruise/*` 等）由 1、2 号车后端（`app/`）和 3、4 号车后端（`wheeltec/`）各自提供，大屏 `app_web` 直接连接，不再经由本服务转发。

## 启动

```powershell
python -m pip install -r app_sandbox/requirements.txt
python -m app_sandbox.main
```

默认监听 `0.0.0.0:8767`（沙盘控制主机需要通过局域网向本机上传违章抓拍）。可用参数：

- `--port` / `--host`：监听地址（默认 `0.0.0.0:8767`）。
- `--maps`：指定 `savedMap` 目录，指定后不与 `app/savedMap` 同步。
- `--store-dir`：违章抓拍保存目录。
- `--settings`：提供 `signal` 段配置的 JSON 文件（默认读取 `app/config/settings.json`）。
- `--offline`：不启动 UDP 灯态接收，仅提供地图与违章接口。
- `--web-origin`：追加允许访问的大屏来源（默认允许 `http://127.0.0.1:8765` 和 `http://localhost:8765`）。

`启动大屏.bat` 会自动启动本服务与大屏静态站点。大屏 `app_web/web/backend-config.js` 中的 `sandboxBaseUrl` 默认指向 `http://127.0.0.1:8767`。

## 数据与测试

- 首次启动会把 `app/savedMap` 镜像到 `app_sandbox/data/savedMap`；之后每次启动只同步有变化的文件，仓库路网更新后重启本服务即可生效。
- 路侧摄像头配置写在 `app_sandbox/data/sandbox_cameras.json`（可选）。
- 离线测试：

```powershell
python -m unittest discover -s app_sandbox/tests -t . -p "test_*.py"
```

上传字段与响应格式见 [大屏交互接口](../docs/大屏交互接口.md)。
