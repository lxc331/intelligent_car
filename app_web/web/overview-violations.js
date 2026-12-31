(function () {
    "use strict";

    const POLL_INTERVAL = 2000;
    const LIST_LIMIT = 12;

    const elements = {
        meta: document.getElementById("violationMeta"),
        stage: document.getElementById("violationStage"),
        image: document.getElementById("violationImage"),
        empty: document.getElementById("violationEmpty"),
        emptyTitle: document.getElementById("violationEmptyTitle"),
        emptyDetail: document.getElementById("violationEmptyDetail"),
        tag: document.getElementById("violationTag"),
        caption: document.getElementById("violationCaption"),
        title: document.getElementById("violationTitle"),
        detail: document.getElementById("violationDetail"),
        time: document.getElementById("violationTime"),
        thumbs: document.getElementById("violationThumbs"),
        overview: document.getElementById("overview")
    };

    const state = {
        baseUrl: "",
        items: [],
        selectedId: null,
        lastNewestId: null,
        initialized: false,
        loading: false,
        thumbsSignature: "",
        loadToken: 0,
        flashTimer: null
    };

    function configuredBaseUrl() {
        const raw = window.AppWebConfig?.sandboxBaseUrl || window.AppWebConfig?.violationBaseUrl;
        if (typeof raw !== "string" || !raw.trim()) return "";
        try {
            const url = new URL(raw.trim());
            if (!["http:", "https:"].includes(url.protocol)) return "";
            return url.origin;
        } catch {
            return "";
        }
    }

    function setMeta(text) {
        if (elements.meta && elements.meta.textContent !== text) {
            elements.meta.textContent = text;
        }
    }

    function imageUrl(record) {
        return `${state.baseUrl}/api/violations/${encodeURIComponent(record.id)}/image`;
    }

    function parseMoment(record) {
        const captured = Date.parse(record.captured_at || "");
        if (Number.isFinite(captured)) return new Date(captured);
        const received = Number(record.received_at);
        if (Number.isFinite(received) && received > 0) return new Date(received);
        return null;
    }

    function pad(value) {
        return String(value).padStart(2, "0");
    }

    function formatMoment(record, withDate = true) {
        const moment = parseMoment(record);
        if (!moment) return "--:--:--";
        const clock = `${pad(moment.getHours())}:${pad(moment.getMinutes())}:${pad(moment.getSeconds())}`;
        if (!withDate) return clock;
        return `${pad(moment.getMonth() + 1)}-${pad(moment.getDate())} ${clock}`;
    }

    function detailText(record) {
        // 说明文字只保留前两段（地点 + 备注首段），避免过长被截断。
        const parts = [record.location, record.note]
            .flatMap((part) => (typeof part === "string" ? part.split(/[·•]/) : []))
            .map((part) => part.trim())
            .filter(Boolean);
        return parts.slice(0, 2).join(" · ") || "未提供地点与备注";
    }

    function showEmpty(title, detail) {
        elements.image.hidden = true;
        elements.tag.hidden = true;
        elements.empty.hidden = false;
        elements.emptyTitle.textContent = title;
        elements.emptyDetail.textContent = detail;
    }

    function flashStage() {
        if (!elements.stage) return;
        elements.stage.classList.remove("is-fresh");
        // Restart the highlight animation for consecutive captures.
        void elements.stage.offsetWidth;
        elements.stage.classList.add("is-fresh");
        window.clearTimeout(state.flashTimer);
        state.flashTimer = window.setTimeout(() => {
            elements.stage.classList.remove("is-fresh");
        }, 1800);
    }

    function selectRecord(record, { animate = false } = {}) {
        if (!record) return;
        state.selectedId = record.id;
        elements.title.textContent = record.violation_type || "违章抓拍";
        elements.detail.textContent = detailText(record);
        elements.time.textContent = formatMoment(record);
        elements.time.setAttribute("datetime", record.captured_at || "");
        const isNewest = state.items.length > 0 && state.items[0].id === record.id;
        elements.tag.hidden = !isNewest;
        if (elements.caption) elements.caption.hidden = false;
        syncThumbActive();
        if (animate) flashStage();

        if (elements.image.dataset.recordId === record.id && !elements.image.hidden) {
            return;
        }
        const token = ++state.loadToken;
        elements.image.hidden = true;
        elements.empty.hidden = false;
        elements.emptyTitle.textContent = "正在加载抓拍…";
        elements.emptyDetail.textContent = "";
        const onLoad = () => {
            if (token !== state.loadToken) return;
            elements.image.hidden = false;
            elements.empty.hidden = true;
        };
        const onError = () => {
            if (token !== state.loadToken) return;
            elements.image.dataset.recordId = "";
            showEmpty("抓拍图片加载失败", "请检查抓拍接收服务是否正常");
        };
        elements.image.onload = onLoad;
        elements.image.onerror = onError;
        elements.image.dataset.recordId = record.id;
        elements.image.src = imageUrl(record);
    }

    function syncThumbActive() {
        elements.thumbs.querySelectorAll(".violation-thumb").forEach((button) => {
            const active = button.dataset.id === state.selectedId;
            button.classList.toggle("active", active);
            button.setAttribute("aria-pressed", String(active));
        });
    }

    function renderThumbs() {
        const signature = state.items.map((item) => item.id).join(",");
        if (signature === state.thumbsSignature) {
            syncThumbActive();
            return;
        }
        state.thumbsSignature = signature;
        elements.thumbs.replaceChildren();
        state.items.forEach((record) => {
            const button = document.createElement("button");
            button.type = "button";
            button.className = "violation-thumb";
            button.dataset.id = record.id;
            button.title = `${record.violation_type || "违章抓拍"} ${formatMoment(record)}`;
            const image = document.createElement("img");
            image.src = imageUrl(record);
            image.alt = `${record.violation_type || "违章抓拍"} ${formatMoment(record, false)}`;
            image.loading = "lazy";
            const stamp = document.createElement("span");
            stamp.textContent = formatMoment(record, false);
            button.append(image, stamp);
            elements.thumbs.append(button);
        });
        syncThumbActive();
    }

    function clearAll() {
        state.items = [];
        state.selectedId = null;
        state.lastNewestId = null;
        state.thumbsSignature = "";
        elements.thumbs.replaceChildren();
        elements.image.dataset.recordId = "";
        elements.image.removeAttribute("src");
        elements.title.textContent = "暂无抓拍";
        elements.detail.textContent = "--";
        elements.time.textContent = "--:--:--";
        elements.time.removeAttribute("datetime");
        if (elements.caption) elements.caption.hidden = true;
        showEmpty("等待违章抓拍", "沙盘控制主机上传后自动显示");
    }

    function applySnapshot(items) {
        const valid = items.filter((record) => record && typeof record.id === "string"
            && /^[a-z0-9-]{6,40}$/.test(record.id));
        const idsChanged = valid.map((item) => item.id).join(",")
            !== state.items.map((item) => item.id).join(",");
        const hadItems = state.items.length > 0;
        const previousNewestId = state.lastNewestId;
        state.items = valid;
        if (!valid.length) {
            clearAll();
            setMeta("等待上传");
            return;
        }
        const newestId = valid[0].id;
        const newestChanged = previousNewestId !== null && previousNewestId !== newestId;
        const firstLoad = !state.initialized;
        state.initialized = true;
        state.lastNewestId = newestId;
        if (firstLoad || newestChanged || !valid.some((item) => item.id === state.selectedId)) {
            state.selectedId = newestId;
        }
        renderThumbs();
        const selected = valid.find((item) => item.id === state.selectedId) || valid[0];
        const animate = !firstLoad && (newestChanged || !hadItems);
        if (idsChanged || firstLoad || newestChanged) {
            selectRecord(selected, { animate });
        }
        setMeta(`已接收 ${valid.length} 条`);
    }

    async function refresh() {
        if (!state.baseUrl || state.loading) return;
        if (document.visibilityState !== "visible") return;
        if (state.overview && state.overview.hidden) return;
        state.loading = true;
        try {
            const response = await fetch(`${state.baseUrl}/api/violations?limit=${LIST_LIMIT}`, {
                cache: "no-store",
                headers: { Accept: "application/json" },
                signal: AbortSignal.timeout(2500)
            });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const payload = await response.json();
            if (!payload || !Array.isArray(payload.items)) throw new Error("响应格式无效");
            applySnapshot(payload.items);
        } catch {
            if (state.items.length) {
                setMeta("连接中断 · 显示最近抓拍");
            } else {
                setMeta("抓拍服务未连接");
                showEmpty("抓拍服务未连接", "请确认沙盘后端已启动（app_sandbox，端口 8767）");
            }
        } finally {
            state.loading = false;
        }
    }

    function bind() {
        elements.thumbs?.addEventListener("click", (event) => {
            const button = event.target.closest(".violation-thumb");
            if (!button) return;
            const record = state.items.find((item) => item.id === button.dataset.id);
            if (record) selectRecord(record);
        });
        document.addEventListener("visibilitychange", () => {
            if (document.visibilityState === "visible") refresh();
        });
        window.addEventListener("hashchange", () => {
            if (!state.overview?.hidden) {
                state.initialized = false;
                refresh();
            }
        });
    }

    function init() {
        if (!elements.stage || !elements.image || !elements.thumbs) return;
        state.baseUrl = configuredBaseUrl();
        if (!state.baseUrl) {
            setMeta("未配置接收地址");
            showEmpty("未配置抓拍接收服务", "请在 backend-config.js 设置 sandboxBaseUrl");
            return;
        }
        bind();
        refresh();
        window.setInterval(refresh, POLL_INTERVAL);
    }

    init();
})();
