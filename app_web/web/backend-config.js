// Each value is an HTTP(S) origin, including its port when applicable.
window.AppWebConfig = Object.freeze({
    // 1、2 号车后端（app/ 目录，在同学电脑运行）：/api/fleet、/api/camera/stream、/api/fleet/cruise/* 等；
    // 地址待后端同学1给出对外地址后填入（确认前保持原本机地址）。
    clawpiBaseUrl: "http://127.0.0.1:8766",
    // 1、2 号车地图实时位姿可选独立只读来源（仅 GET /api/fleet/poses）；
    // 留空时回退使用 clawpiBaseUrl 的 /api/fleet/poses，不影响车队列表、图传与巡航所用地址。
    clawpiPoseBaseUrl: "http://192.168.167.158:8768",
    // 3、4 号车后端（wheeltec/ 目录，在同学电脑运行；当前对外服务 192.168.167.236:8780）。
    legacyBaseUrl: "http://192.168.167.236:8780",
    // 沙盘后端（app_sandbox/ 目录）：沙盘地图、灯态与违章抓拍。
    sandboxBaseUrl: "http://127.0.0.1:8767",
    // 兼容旧配置：违章抓拍地址（sandboxBaseUrl 留空时使用）。
    violationBaseUrl: "http://127.0.0.1:8767"
});
