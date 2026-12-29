// Each value is an HTTP(S) origin, including its port when applicable.
window.AppWebConfig = Object.freeze({
    clawpiBaseUrl: "http://127.0.0.1:8766",
    legacyBaseUrl: "http://192.168.167.236:8782",
    // 违章抓拍接收服务：大屏在这台主机上读取沙盘控制主机上传的抓拍
    violationBaseUrl: "http://127.0.0.1:8767"
});
