(function () {
    "use strict";

    let cleanupPage = null;
    let cameraController = null;
    let signalController = null;

    const LAMPS = [
        { key: "red", label: "红灯" },
        { key: "yellow", label: "黄灯" },
        { key: "green", label: "绿灯" }
    ];

    function lampAxisMarkup(key, title) {
        return `
            <section class="sandbox-signal-axis" data-axis="${key}">
                <strong class="sandbox-axis-title">${title}</strong>
                <div class="sandbox-lamps">
                    ${LAMPS.map((lamp) => `
                        <div class="sandbox-lamp ${lamp.key}" data-lamp="${lamp.key}">
                            <i></i><span>${lamp.label}</span>
                        </div>
                    `).join("")}
                </div>
                <strong class="sandbox-axis-state" data-axis-state>未知</strong>
                <span class="sandbox-axis-countdown" data-axis-countdown></span>
            </section>
        `;
    }

    function cameraMarkup() {
        return `
            <aside class="sandbox-cameras main-cameras">
                <div class="sandbox-cameras-heading">
                    <h3>路侧摄像头</h3>
                    <span>两路实时视频</span>
                </div>
                <div class="sandbox-camera-list">
                    ${[1, 2].map((number) => `
                        <article class="sandbox-camera-card" data-roadside-camera="${number}">
                            <header>
                                <strong>路侧摄像头 ${number}</strong>
                                <span data-camera-status>等待配置</span>
                            </header>
                            <div class="sandbox-camera-stage">
                                <div class="sandbox-camera-placeholder">
                                    <strong>等待路侧视频源</strong>
                                    <span>在 sandbox_cameras.json 中配置 HTTP 视频地址</span>
                                </div>
                                <img alt="路侧摄像头 ${number}" hidden>
                            </div>
                        </article>
                    `).join("")}
                </div>
            </aside>
        `;
    }

    function mount(host, page, dashboard) {
        host.innerHTML = cameraMarkup();
        const activeUrls = new Map();
        let disposed = false;
        let polling = null;

        cameraController = {
            renderCameras(cameras) {
                [1, 2].forEach((number, index) => {
                    const card = host.querySelector(`[data-roadside-camera="${number}"]`);
                    const image = card.querySelector("img");
                    const placeholder = card.querySelector(".sandbox-camera-placeholder");
                    const status = card.querySelector("[data-camera-status]");
                    const item = cameras[index] || {};
                    if (item.name) card.querySelector("header strong").textContent = item.name;
                    status.textContent = item.status === "configured"
                        ? "视频源已配置"
                        : item.status === "unsupported"
                            ? "地址格式不支持"
                            : "等待配置";
                    if (!item.url) {
                        if (activeUrls.get(number)) {
                            image.removeAttribute("src");
                            image.hidden = true;
                            placeholder.hidden = false;
                            activeUrls.delete(number);
                        }
                        return;
                    }
                    if (activeUrls.get(number) === item.url) return;
                    activeUrls.set(number, item.url);
                    image.hidden = false;
                    placeholder.hidden = true;
                    image.onload = () => { status.textContent = "在线"; };
                    image.onerror = () => {
                        image.hidden = true;
                        placeholder.hidden = false;
                        status.textContent = "连接失败";
                    };
                    image.src = item.url;
                });
            }
        };

        async function poll() {
            if (disposed) return;
            try {
                const response = await fetch("/api/sandbox/state", { cache: "no-store" });
                if (!response.ok) throw new Error(`HTTP ${response.status}`);
                const data = await response.json();
                cameraController?.renderCameras(data.cameras || []);
                signalController?.renderSignal(data.signal || {});
            } catch {
                signalController?.showError("沙盘状态读取失败");
            }
        }

        poll();
        polling = window.setInterval(poll, 500);
        cleanupPage = () => {
            disposed = true;
            window.clearInterval(polling);
            cameraController = null;
            cleanupPage = null;
        };
    }

    function unmount() {
        if (cleanupPage) cleanupPage();
    }

    function mountSide(host, page, dashboard) {
        host.innerHTML = `
            <aside class="sandbox-signal-side">
                <div class="sandbox-signal-head">
                    <strong>路侧红绿灯</strong>
                    <span class="sandbox-signal-status" data-signal-status><i></i><span>正在监听 UDP…</span></span>
                </div>
                <div class="sandbox-signal-grid">
                    ${lampAxisMarkup("h", "横向道路")}
                    ${lampAxisMarkup("v", "纵向道路")}
                </div>
            </aside>
        `;

        const status = host.querySelector("[data-signal-status]");

        function lampName(value) {
            const key = String(value || "").toLowerCase();
            return { red: "红灯", yellow: "黄灯", green: "绿灯" }[key] || "未知";
        }

        function countdownText(signal, axis) {
            const value = Number(signal.countdown);
            if (!Number.isFinite(value) || value < 0) return "";
            const other = axis === "h" ? signal.v : signal.h;
            const offset = String(signal[axis]).toLowerCase() === "red"
                && String(other).toLowerCase() === "green" ? 3 : 0;
            return `${Math.ceil(value) + offset} 秒${signal.stale ? "（已超时）" : ""}`;
        }

        signalController = {
            showError(message) {
                status.classList.remove("online");
                status.querySelector("span").textContent = message;
            },
            renderSignal(signal) {
                const online = Boolean(signal.running && !signal.error);
                status.classList.toggle("online", online && !signal.stale);
                status.querySelector("span").textContent = signal.error
                    ? `监听失败：${signal.error}`
                    : signal.running
                        ? `UDP ${signal.port} · ${signal.stale ? "广播超时" : "实时接收"}`
                        : `UDP ${signal.port} 未监听`;
                ["h", "v"].forEach((axis) => {
                    const panel = host.querySelector(`[data-axis="${axis}"]`);
                    const state = String(signal[axis] || "").toLowerCase();
                    panel.querySelector("[data-axis-state]").textContent =
                        lampName(state) + (state && signal.stale ? "（超时）" : "");
                    panel.querySelector("[data-axis-countdown]").textContent =
                        countdownText(signal, axis);
                    panel.querySelectorAll("[data-lamp]").forEach((lamp) => {
                        lamp.classList.toggle("active", lamp.dataset.lamp === state);
                    });
                });
            }
        };
    }

    function unmountSide(host) {
        signalController = null;
        host.replaceChildren();
    }

    const api = window.AppNewPages;
    if (api) {
        api.register("sandbox", { mount, unmount, mountSide, unmountSide });
    }
})();
