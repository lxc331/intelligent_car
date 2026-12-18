(function () {
    "use strict";

    const ICONS = {
        "activity": '<path d="M22 12h-4l-3 9L9 3l-3 9H2"/>',
        "bot": '<rect width="18" height="10" x="3" y="11" rx="2"/><circle cx="12" cy="5" r="2"/><path d="M12 7v4M8 16h0M16 16h0"/>',
        "camera": '<path d="M14.5 4h-5L7 7H4a2 2 0 0 0-2 2v9a2 2 0 0 0 2 2h16a2 2 0 0 0 2-2V9a2 2 0 0 0-2-2h-3l-2.5-3z"/><circle cx="12" cy="13" r="3"/>',
        "car": '<path d="M19 17h2l.64-2.54a2 2 0 0 0-.07-1.2L19.5 9H4.5L2.43 13.26a2 2 0 0 0-.07 1.2L3 17h2"/><path d="M5 17h14"/><circle cx="7" cy="17" r="2"/><circle cx="17" cy="17" r="2"/><path d="M6 9l2-4h8l2 4"/>',
        "car-front": '<path d="M10 2h4l2 7H8l2-7z"/><path d="M6.2 9h11.6A2.2 2.2 0 0 1 20 11.2V18H4v-6.8A2.2 2.2 0 0 1 6.2 9z"/><circle cx="7" cy="15" r="1"/><circle cx="17" cy="15" r="1"/>',
        "chevron-left": '<path d="m15 18-6-6 6-6"/>',
        "chevron-down": '<path d="m6 9 6 6 6-6"/>',
        "gamepad": '<path d="M6 12h4M8 10v4M15 13h.01M18 11h.01"/><path d="M17.32 5H6.68a4 4 0 0 0-3.84 2.87l-1.36 4.52A2 2 0 0 0 3.42 15L6 18h12l2.58-3a2 2 0 0 0 1.94-2.61l-1.36-4.52A4 4 0 0 0 17.32 5z"/>',
        "gauge": '<path d="m12 14 4-4"/><path d="M3.34 19a10 10 0 1 1 17.32 0"/>',
        "grip": '<path d="M8 11V5a2 2 0 1 1 4 0v6M12 11V4a2 2 0 1 1 4 0v7M16 11V6a2 2 0 1 1 4 0v8a7 7 0 0 1-7 7h-1a6 6 0 0 1-5.2-3L4 13a2 2 0 0 1 3.2-2.4L9 13"/>',
        "layers": '<path d="m12 2 9 5-9 5-9-5 9-5z"/><path d="m3 12 9 5 9-5M3 17l9 5 9-5"/>',
        "lock": '<rect width="18" height="11" x="3" y="11" rx="2"/><path d="M7 11V7a5 5 0 0 1 10 0v4"/>',
        "maximize": '<path d="M8 3H5a2 2 0 0 0-2 2v3M21 8V5a2 2 0 0 0-2-2h-3M3 16v3a2 2 0 0 0 2 2h3M16 21h3a2 2 0 0 0 2-2v-3"/>',
        "navigation": '<path d="m3 11 19-9-9 19-2-8-8-2z"/>',
        "network": '<rect x="16" y="16" width="6" height="6" rx="1"/><rect x="2" y="16" width="6" height="6" rx="1"/><rect x="9" y="2" width="6" height="6" rx="1"/><path d="M5 16v-3h14v3M12 8v5"/>',
        "refresh": '<path d="M20 11a8.1 8.1 0 0 0-15.5-2M4 4v5h5M4 13a8.1 8.1 0 0 0 15.5 2M20 20v-5h-5"/>',
        "route": '<circle cx="6" cy="19" r="3"/><path d="M9 19h8.5a3.5 3.5 0 0 0 0-7h-11a3.5 3.5 0 0 1 0-7H15"/><circle cx="18" cy="5" r="3"/>',
        "shield": '<path d="M20 13c0 5-3.5 7.5-8 9-4.5-1.5-8-4-8-9V5l8-3 8 3v8z"/><path d="m9 12 2 2 4-4"/>',
        "terminal": '<path d="m4 17 6-6-6-6M12 19h8"/>',
        "traffic": '<path d="M9 3h6l2 4H7l2-4z"/><path d="M6 7h12l1 14H5L6 7z"/><path d="M9 11h6M9 15h6M9 19h6"/>',
        "wifi": '<path d="M12 20h.01M5 12.55a11 11 0 0 1 14.08 0M8.5 16.03a6 6 0 0 1 7 0M2 8.82a15 15 0 0 1 20 0"/>',
        "x": '<path d="M18 6 6 18M6 6l12 12"/>'
    };

    const state = {
        dashboard: null,
        vehicleId: null,
        requestId: 0,
        toastTimer: null,
        activePageId: null,
        pageImplementation: null,
        cameraSignature: "",
        shellDefaults: null
    };

    const elements = {};
    const pageMounts = new Map();

    function cacheElements() {
        [
            "refreshButton", "fullscreenButton",
            "currentTime", "currentDate", "profileMeta", "profileName", "profileId",
            "profileBadge", "profileTransport", "profileBattery", "profileFeatures",
            "profileEndpoint", "profileRos", "profileCamera", "runVehicleStatus",
            "runVehicleCode", "runSafetyStatus", "trackCaption", "profileFleet",
            "featurePanelMeta", "pageTotal", "routeCards", "cameraPair", "networkRing",
            "onlineRate", "onlineCount", "offlineCount", "networkFoot", "footerState",
            "footerSummary", "footerUpdated", "toast", "overview", "routePage", "routeBackButton",
            "routeBreadcrumb", "routePageIcon", "routePageEnglish", "routePageTitle",
            "routePageDescription", "routePageStatus", "routePlaceholderIcon",
            "routeHash", "routePageHost", "routePlaceholder", "routeCapabilities",
            "routeLegacyEntries", "routeDefaultSidePanel", "routeSideHost"
        ].forEach((id) => {
            elements[id] = document.getElementById(id);
        });
        elements.brandLink = document.querySelector(".brand-block");
        elements.brandMark = document.querySelector(".brand-mark");
        elements.brandTitle = document.querySelector(".brand-copy strong");
        elements.brandSubtitle = document.querySelector(".brand-copy small");
        elements.shellKicker = document.querySelector(".title-kicker");
        elements.shellTitle = document.querySelector(".title-block h1");
        elements.shellSubtitle = document.querySelector(".title-block p");
        state.shellDefaults = {
            mark: elements.brandMark?.textContent || "CP",
            brandTitle: elements.brandTitle?.textContent || "CLAWPI",
            brandSubtitle: elements.brandSubtitle?.textContent || "MOBILE ROBOT COMMAND",
            kicker: elements.shellKicker?.textContent || "",
            title: elements.shellTitle?.textContent || "",
            subtitle: elements.shellSubtitle?.textContent || ""
        };
    }

    function applyRouteShell(page) {
        document.body.classList.add("route-mode");
        elements.brandLink?.setAttribute("aria-label", "返回首页");
        if (elements.brandMark) elements.brandMark.textContent = "⌂";
        if (elements.brandTitle) elements.brandTitle.textContent = "首页";
        if (elements.brandSubtitle) elements.brandSubtitle.textContent = "HOME";
        if (elements.shellKicker) elements.shellKicker.textContent = page.english || "PAGE";
        if (elements.shellTitle) elements.shellTitle.textContent = page.title;
        if (elements.shellSubtitle) elements.shellSubtitle.textContent = page.description || "";
    }

    function restoreOverviewShell() {
        document.body.classList.remove("route-mode");
        const defaults = state.shellDefaults;
        elements.brandLink?.setAttribute("aria-label", "回到运行总览");
        if (defaults) {
            if (elements.brandMark) elements.brandMark.textContent = defaults.mark;
            if (elements.brandTitle) elements.brandTitle.textContent = defaults.brandTitle;
            if (elements.brandSubtitle) elements.brandSubtitle.textContent = defaults.brandSubtitle;
            if (elements.shellKicker) elements.shellKicker.textContent = defaults.kicker;
            if (elements.shellTitle) elements.shellTitle.textContent = defaults.title;
            if (elements.shellSubtitle) elements.shellSubtitle.textContent = defaults.subtitle;
        }
    }

    function iconMarkup(name, className = "") {
        const paths = ICONS[name] || ICONS.activity;
        return `<span class="icon ${className}" aria-hidden="true"><svg viewBox="0 0 24 24" fill="none" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round">${paths}</svg></span>`;
    }

    function hydrateIcons(root = document) {
        root.querySelectorAll("[data-icon]").forEach((node) => {
            const name = node.dataset.icon;
            const paths = ICONS[name] || ICONS.activity;
            node.innerHTML = `<svg viewBox="0 0 24 24" fill="none" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round">${paths}</svg>`;
            node.removeAttribute("data-icon");
        });
    }

    function escapeHtml(value) {
        return String(value ?? "")
            .replaceAll("&", "&amp;")
            .replaceAll("<", "&lt;")
            .replaceAll(">", "&gt;")
            .replaceAll('"', "&quot;")
            .replaceAll("'", "&#039;");
    }

    function updateClock() {
        const now = new Date();
        const days = ["星期日", "星期一", "星期二", "星期三", "星期四", "星期五", "星期六"];
        elements.currentTime.textContent = now.toLocaleTimeString("zh-CN", {
            hour12: false,
            hour: "2-digit",
            minute: "2-digit",
            second: "2-digit"
        });
        elements.currentDate.textContent = [
            now.getFullYear(),
            String(now.getMonth() + 1).padStart(2, "0"),
            String(now.getDate()).padStart(2, "0")
        ].join(".") + " " + days[now.getDay()];
    }

    async function loadDashboard(vehicleId = state.vehicleId) {
        const requestId = ++state.requestId;
        elements.refreshButton.disabled = true;
        try {
            const query = vehicleId ? `?vehicle_id=${encodeURIComponent(vehicleId)}` : "";
            const response = await fetch(`/api/dashboard${query}`, { cache: "no-store" });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const data = await response.json();
            if (requestId !== state.requestId) {
                return { ok: false, stale: true };
            }
            state.dashboard = data;
            state.vehicleId = data.selected_vehicle_id;
            renderDashboard(data);
            return { ok: true, stale: false };
        } catch (error) {
            if (requestId !== state.requestId) {
                return { ok: false, stale: true };
            }
            elements.footerState.textContent = "本机数据读取失败";
            elements.networkFoot.textContent = `刷新失败：${error.message}`;
            showToast("数据刷新失败，请确认 app_new 服务仍在运行。");
            return { ok: false, stale: false };
        } finally {
            if (requestId === state.requestId) {
                elements.refreshButton.disabled = false;
            }
        }
    }

    function renderDashboard(data) {
        const vehicle = data.vehicle;
        const system = data.system;
        const isAll = vehicle.id === "all";
        elements.profileMeta.textContent = isAll ? "多车聚合视图" : vehicle.id || "LOCAL PROFILE";
        elements.profileName.textContent = vehicle.name || "未配置车辆";
        elements.profileId.textContent = isAll ? "FLEET OVERVIEW" : vehicle.id || "LOCAL PROFILE";
        elements.profileBadge.textContent = vehicle.online ? "链路可达" : "待连接";
        elements.profileBadge.classList.toggle("online", Boolean(vehicle.online));
        elements.profileTransport.textContent = vehicle.transport_label || "—";
        const battery = batteryDisplay(vehicle);
        elements.profileBattery.textContent = battery.label;
        elements.profileBattery.style.color = battery.color;
        elements.profileFeatures.textContent = `${system.feature_count} 个`;
        elements.profileEndpoint.textContent = vehicle.endpoint || "等待配置";
        elements.profileRos.textContent = vehicle.ros_label || "检测中";
        elements.profileCamera.textContent = vehicle.camera_label || "检测中";
        elements.runVehicleStatus.textContent = vehicle.online ? "车辆端口可达" : "等待车辆连接";
        elements.runVehicleCode.textContent = vehicle.online ? "LINKED" : "IDLE";
        elements.runSafetyStatus.textContent = "本页不控制实车";
        elements.trackCaption.textContent = isAll ? "多车聚合视图" : "等待定位话题接入";

        elements.featurePanelMeta.textContent = `${system.page_count} 个主页面 · ${system.capability_count} 项子功能`;
        elements.pageTotal.textContent = String(system.page_count);

        renderProfileFleet(data);
        renderRouteCards(data.page_routes);
        renderNetwork(data);
        renderFooter(data);
        renderCameraState(data);
    }

    function batteryDisplay(vehicle) {
        const rawVoltage = vehicle?.battery_voltage;
        let voltage = rawVoltage === null || rawVoltage === undefined || rawVoltage === ""
            ? null
            : Number(rawVoltage);
        if (!Number.isFinite(voltage)) {
            const rawMillivolts = vehicle?.battery_mv;
            const millivolts = rawMillivolts === null || rawMillivolts === undefined || rawMillivolts === ""
                ? null
                : Number(rawMillivolts);
            voltage = Number.isFinite(millivolts)
                ? (millivolts > 100 ? millivolts / 1000 : millivolts)
                : null;
        }
        if (voltage === null || !Number.isFinite(voltage)) {
            return { label: "--", color: "var(--muted-dim)", voltage: null };
        }
        const color = voltage >= 7.0
            ? "var(--green)"
            : voltage >= 6.6
                ? "var(--gold)"
                : "var(--red)";
        return {
            label: `${voltage.toFixed(2)} V`,
            color,
            voltage
        };
    }

    function renderProfileFleet(data) {
        elements.profileFleet.replaceChildren();
        data.vehicles.forEach((vehicle) => {
            const button = document.createElement("button");
            button.type = "button";
            button.className = "profile-vehicle-row";
            button.dataset.profileVehicleId = vehicle.id;
            button.setAttribute(
                "aria-current",
                String(vehicle.id === data.selected_vehicle_id)
            );
            button.innerHTML = `
                ${iconMarkup("car-front")}
                <span>
                    <strong>${escapeHtml(vehicle.name)}</strong>
                    <small>${escapeHtml(vehicle.endpoint || "等待配置")} · ${escapeHtml(batteryDisplay(vehicle).label)}</small>
                </span>
                <span class="profile-vehicle-link${vehicle.online ? " online" : ""}">
                    <i></i>${vehicle.online ? "链路可达" : "待连接"}
                </span>
            `;
            elements.profileFleet.append(button);
        });
    }

    function renderRouteCards(pages) {
        elements.routeCards.replaceChildren();
        pages.forEach((page, index) => {
            const button = document.createElement("button");
            button.type = "button";
            button.className = "route-card";
            button.dataset.pageId = page.id;
            button.dataset.accent = page.accent;
            button.setAttribute("aria-current", String(page.id === state.activePageId));
            button.innerHTML = `
                <span class="route-number">${String(index + 1).padStart(2, "0")}</span>
                <span class="route-icon">${iconMarkup(page.icon)}</span>
                <h3>${escapeHtml(page.title)}</h3>
                <span class="route-english">${escapeHtml(page.english)}</span>
                <p>${escapeHtml(page.description)}</p>
                <span class="route-card-footer">
                    <span>${escapeHtml(page.status_label)}</span>
                    <strong>进入页面 →</strong>
                </span>
            `;
            elements.routeCards.append(button);
        });
    }

    function renderNetwork(data) {
        const system = data.system;
        const rate = Number(system.online_rate || 0);
        const degrees = rate * 3.6;
        elements.networkRing.style.background = `conic-gradient(var(--green) 0deg ${degrees}deg, rgba(54, 99, 129, 0.2) ${degrees}deg 360deg)`;
        elements.onlineRate.textContent = `${rate}%`;
        elements.onlineCount.textContent = String(system.online_count);
        elements.offlineCount.textContent = String(system.vehicle_count - system.online_count);
        elements.networkFoot.textContent = data.vehicle.checked_at
            ? `最近探测 ${formatTime(data.vehicle.checked_at)} · 仅检查 TCP 端口`
            : "正在执行首次端口探测";
    }

    function renderFooter(data) {
        if (state.activePageId) {
            const page = pageById(state.activePageId);
            const implemented = Boolean(page && pageMounts.has(page.id));
            elements.footerState.textContent = `${page?.title || "页面"} · ${implemented ? "已接入" : "接口已保留"}`;
            elements.footerSummary.textContent = `路由 ${page?.hash || "—"} · ${implemented ? "功能页面" : "占位页面"}`;
            elements.footerUpdated.textContent = `运行总览更新于 ${data.generated_at_label}`;
            return;
        }
        elements.footerState.textContent = data.system.config_ok
            ? "本机配置已同步 · 只读模式"
            : "本机配置读取异常";
        elements.footerSummary.textContent = `主页面 ${data.system.page_count} · 车辆 ${data.system.vehicle_count} · 地图 ${data.system.map_count}`;
        elements.footerUpdated.textContent = `更新于 ${data.generated_at_label}`;
    }

    function renderCameraState(data) {
        const signature = JSON.stringify(
            data.vehicles.map((vehicle) => [
                vehicle.id,
                vehicle.endpoint,
                vehicle.camera_reachable
            ])
        );
        if (signature === state.cameraSignature) return;
        state.cameraSignature = signature;
        elements.cameraPair.replaceChildren();

        data.vehicles.forEach((vehicle) => {
            const cameraReady = vehicle.camera_reachable === true;
            const badgeLabel = cameraReady
                ? "READY"
                : vehicle.camera_reachable === false
                    ? "OFFLINE"
                    : "CHECK";
            const card = document.createElement("article");
            card.className = "matrix-camera-card";
            card.dataset.cameraVehicleId = vehicle.id;
            card.innerHTML = `
                <header>
                    <div>
                        <strong>${escapeHtml(vehicle.name)}</strong>
                        <small>${escapeHtml(vehicle.endpoint || "等待配置")}</small>
                    </div>
                    <span class="camera-live-badge${cameraReady ? " online" : ""}" data-camera-badge>
                        ${badgeLabel}
                    </span>
                </header>
                <div class="matrix-camera-frame">
                    <div class="camera-grid" aria-hidden="true"></div>
                    <div class="camera-placeholder" data-camera-placeholder>
                        <span class="camera-icon">${iconMarkup("camera")}</span>
                        <strong>${cameraReady ? "正在连接视频流" : "等待车辆图传"}</strong>
                        <span data-camera-description>${cameraReady ? "按原 app 方式接入连续画面" : "车辆链路就绪后可接入连续画面"}</span>
                        <button type="button" data-camera-refresh>${cameraReady ? "重新连接" : "尝试连接"}</button>
                    </div>
                    <img alt="${escapeHtml(vehicle.name)}实时画面" data-camera-image hidden>
                    <div class="camera-corners" aria-hidden="true"></div>
                </div>
                <footer class="matrix-camera-footer">
                    <span>${escapeHtml(vehicle.name)} · CAMERA CHANNEL</span>
                    <span>APP MJPEG STREAM</span>
                </footer>
            `;
            elements.cameraPair.append(card);
            if (cameraReady) {
                window.setTimeout(() => startCameraStream(vehicle.id, true), 60);
            }
        });
    }

    function formatTime(value) {
        if (!value) return "—";
        const date = new Date(value);
        if (Number.isNaN(date.getTime())) return String(value).slice(11, 19) || "—";
        return date.toLocaleTimeString("zh-CN", { hour12: false });
    }

    async function selectVehicle(vehicleId) {
        const previousVehicleId = state.vehicleId;
        state.vehicleId = vehicleId;
        const result = await loadDashboard(vehicleId);
        if (result.stale) return;
        if (!result.ok) {
            state.vehicleId = previousVehicleId;
            return;
        }
        showToast(vehicleId === "all" ? "已切换到全部车辆概览。" : "已切换车辆视图。");
    }

    function pageById(pageId) {
        return state.dashboard?.page_routes.find((page) => page.id === pageId);
    }

    function pageFromHash() {
        const routes = state.dashboard?.page_routes || [];
        return routes.find((page) => page.hash === window.location.hash) || null;
    }

    function updateRouteCardState() {
        elements.routeCards.querySelectorAll("[data-page-id]").forEach((card) => {
            card.setAttribute(
                "aria-current",
                String(card.dataset.pageId === state.activePageId)
            );
        });
    }

    function clearPageMount() {
        const implementation = state.pageImplementation;
        if (typeof implementation?.unmount === "function") {
            try {
                implementation.unmount(elements.routePageHost);
            } catch (error) {
                console.error("AppNewPages unmount failed:", error);
            }
        }
        if (typeof implementation?.unmountSide === "function") {
            try {
                implementation.unmountSide(elements.routeSideHost);
            } catch (error) {
                console.error("AppNewPages side unmount failed:", error);
            }
        }
        state.pageImplementation = null;
        elements.routePageHost.replaceChildren();
        elements.routeSideHost.replaceChildren();
        elements.routeSideHost.hidden = true;
        elements.routeDefaultSidePanel.hidden = false;
    }

    function renderRoutePage(page) {
        clearPageMount();
        applyRouteShell(page);
        elements.routeBreadcrumb.textContent = `运行总览 / ${page.title}`;
        elements.routePageEnglish.textContent = page.english;
        elements.routePageTitle.textContent = page.title;
        elements.routePageDescription.textContent = page.description;
        elements.routePageStatus.textContent = pageMounts.has(page.id)
            ? "已接入"
            : page.status_label;
        elements.routePageIcon.innerHTML = iconMarkup(page.icon);
        elements.routePlaceholderIcon.innerHTML = iconMarkup(page.icon);
        elements.routeHash.textContent = page.hash;

        elements.routeCapabilities.replaceChildren();
        page.capabilities.forEach((capability, index) => {
            const row = document.createElement("div");
            row.className = "route-capability-item";
            row.innerHTML = `
                ${iconMarkup("activity")}
                <span>${escapeHtml(capability)}</span>
                <em>${String(index + 1).padStart(2, "0")}</em>
            `;
            elements.routeCapabilities.append(row);
        });

        elements.routeLegacyEntries.replaceChildren();
        page.legacy_entries.forEach((entry) => {
            const chip = document.createElement("span");
            chip.textContent = entry;
            elements.routeLegacyEntries.append(chip);
        });

        const implementation = pageMounts.get(page.id);
        const mount = typeof implementation === "function"
            ? implementation
            : implementation?.mount;
        if (typeof mount === "function") {
            elements.routePlaceholder.hidden = true;
            elements.routePageHost.hidden = false;
            state.pageImplementation = implementation;
            try {
                mount(elements.routePageHost, page, state.dashboard);
                const mountSide = typeof implementation === "function"
                    ? null
                    : implementation?.mountSide;
                if (typeof mountSide === "function") {
                    elements.routeDefaultSidePanel.hidden = true;
                    elements.routeSideHost.hidden = false;
                    mountSide(elements.routeSideHost, page, state.dashboard);
                }
            } catch (error) {
                console.error("AppNewPages mount failed:", error);
                clearPageMount();
                elements.routePageHost.hidden = true;
                elements.routePlaceholder.hidden = false;
                showToast(`${page.title}页面挂载失败，已回退到占位页。`);
            }
        } else {
            elements.routePageHost.hidden = true;
            elements.routePlaceholder.hidden = false;
        }
        renderFooter(state.dashboard);
    }

    function showOverviewRoute() {
        state.activePageId = null;
        clearPageMount();
        restoreOverviewShell();
        elements.overview.hidden = false;
        elements.routePage.hidden = true;
        updateRouteCardState();
        if (state.dashboard) renderFooter(state.dashboard);
    }

    function handleRoute() {
        if (!state.dashboard) return;
        const page = pageFromHash();
        if (!page) {
            showOverviewRoute();
            return;
        }
        state.activePageId = page.id;
        elements.overview.hidden = true;
        elements.routePage.hidden = false;
        updateRouteCardState();
        renderRoutePage(page);
    }

    function navigateToPage(pageId) {
        const page = pageById(pageId);
        if (!page) {
            showToast("页面路由尚未注册。");
            return;
        }
        if (window.location.hash === page.hash) {
            handleRoute();
        } else {
            window.location.hash = page.hash;
        }
    }

    function openOverview() {
        if (window.location.hash) {
            window.location.hash = "";
        } else {
            showOverviewRoute();
        }
    }

    function registerPage(routeId, implementation) {
        if (state.dashboard && !pageById(routeId)) {
            throw new Error(`Unknown dashboard route: ${routeId}`);
        }
        if (
            typeof implementation !== "function"
            && typeof implementation?.mount !== "function"
        ) {
            throw new TypeError("Page implementation must be a function or have mount().");
        }
        pageMounts.set(routeId, implementation);
        if (state.dashboard && state.activePageId === routeId) {
            renderRoutePage(pageById(routeId));
        }
        return implementation;
    }

    function unregisterPage(routeId) {
        const removed = pageMounts.delete(routeId);
        if (state.activePageId === routeId) {
            renderRoutePage(pageById(routeId));
        }
        return removed;
    }

    function startCameraStream(vehicleId, automatic = false) {
        const card = elements.cameraPair.querySelector(
            `[data-camera-vehicle-id="${CSS.escape(vehicleId)}"]`
        );
        if (!card) return;
        const button = card.querySelector("[data-camera-refresh]");
        const image = card.querySelector("[data-camera-image]");
        const placeholder = card.querySelector("[data-camera-placeholder]");
        const description = card.querySelector("[data-camera-description]");
        const badge = card.querySelector("[data-camera-badge]");
        const showFailure = (message) => {
            placeholder.hidden = false;
            image.hidden = true;
            badge.textContent = "OFFLINE";
            badge.classList.remove("online");
            description.textContent = message;
            button.disabled = false;
            button.textContent = "重新连接";
            if (!automatic) {
                showToast(`${vehicleId} 视频流连接失败，请确认图传服务正在运行。`);
            }
        };

        button.disabled = true;
        button.textContent = "连接中";
        description.textContent = "正在建立原 app 同款连续视频流";
        badge.textContent = "CONNECTING";
        badge.classList.remove("online");
        placeholder.hidden = false;
        image.hidden = true;

        image.onload = () => {
            image.hidden = false;
            placeholder.hidden = true;
            badge.textContent = "LIVE";
            badge.classList.add("online");
            button.disabled = false;
            button.textContent = "重连";
        };
        image.onerror = () => showFailure("连续画面连接失败，可手动重试");
        image.src = `/api/camera/stream?vehicle_id=${encodeURIComponent(vehicleId)}&t=${Date.now()}`;
    }

    function showToast(message) {
        elements.toast.textContent = message;
        elements.toast.classList.add("visible");
        window.clearTimeout(state.toastTimer);
        state.toastTimer = window.setTimeout(() => {
            elements.toast.classList.remove("visible");
        }, 2600);
    }

    function syncFullscreenMode() {
        const active = Boolean(document.fullscreenElement);
        document.body.classList.toggle("fullscreen-mode", active);
        window.requestAnimationFrame(() => window.dispatchEvent(new Event("resize")));
    }

    function bindEvents() {
        elements.brandLink?.addEventListener("click", (event) => {
            event.preventDefault();
            openOverview();
        });
        elements.profileFleet.addEventListener("click", (event) => {
            const target = event.target.closest("[data-profile-vehicle-id]");
            if (target) selectVehicle(target.dataset.profileVehicleId);
        });
        elements.refreshButton.addEventListener("click", () => loadDashboard());
        elements.fullscreenButton.addEventListener("click", async () => {
            try {
                if (!document.fullscreenElement) {
                    await document.documentElement.requestFullscreen();
                } else {
                    await document.exitFullscreen();
                }
            } catch {
                showToast("当前浏览器不允许全屏切换。");
            }
        });
        document.addEventListener("fullscreenchange", syncFullscreenMode);
        elements.cameraPair.addEventListener("click", (event) => {
            const button = event.target.closest("[data-camera-refresh]");
            const card = button?.closest("[data-camera-vehicle-id]");
            if (card) startCameraStream(card.dataset.cameraVehicleId, false);
        });
        elements.routeCards.addEventListener("click", (event) => {
            const target = event.target.closest("[data-page-id]");
            if (target) navigateToPage(target.dataset.pageId);
        });
        elements.routeBackButton.addEventListener("click", openOverview);
        document.addEventListener("keydown", (event) => {
            if (event.key === "Escape") {
                if (state.activePageId) openOverview();
            }
        });
        window.addEventListener("hashchange", handleRoute);
    }

    window.AppNewPages = Object.freeze({
        register: registerPage,
        unregister: unregisterPage,
        navigate: navigateToPage,
        overview: openOverview,
        getRoutes: () => (state.dashboard?.page_routes || []).map((page) => ({ ...page }))
    });

    async function init() {
        cacheElements();
        hydrateIcons();
        bindEvents();
        syncFullscreenMode();
        updateClock();
        window.setInterval(updateClock, 1000);
        await loadDashboard();
        handleRoute();
        window.setInterval(() => {
            if (document.visibilityState === "visible") loadDashboard();
        }, 30000);
    }

    init();
})();
