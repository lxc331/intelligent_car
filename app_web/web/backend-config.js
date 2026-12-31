// Each value is an HTTP(S) origin, including its port when applicable.
window.AppWebConfig = Object.freeze({
    // 1、2 号车后端（app/ 目录，在后端同学电脑运行，对外 192.168.167.158:8766）：
    // /api/fleet、/api/fleet/poses、/api/camera/stream（只读服务，图传/定位见 docs/大屏交互接口.md）。
    clawpiBaseUrl: "http://192.168.167.158:8766",
    // 1、2 号车实时位姿可选的独立只读来源；现 1、2 号车后端在同一地址已提供 /api/fleet/poses，
    // 留空自动回退 clawpiBaseUrl；如位姿单独拆了端口，在此填写该只读地址。
    clawpiPoseBaseUrl: "",
    // 3、4 号车后端（wheeltec/ 目录，在同学电脑运行；当前对外服务 192.168.167.236:8780）。
    legacyBaseUrl: "http://192.168.167.236:8780",
    // 沙盘后端（app_sandbox/ 目录）：沙盘地图、灯态与违章抓拍。
    sandboxBaseUrl: "http://127.0.0.1:8767",
    // 兼容旧配置：违章抓拍地址（sandboxBaseUrl 留空时使用）。
    violationBaseUrl: "http://127.0.0.1:8767"
});
