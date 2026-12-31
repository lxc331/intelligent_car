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
        "power": '<path d="M12 2v10"/><path d="M18.36 6.64a9 9 0 1 1-12.73 0"/>',
        "refresh": '<path d="M20 11a8.1 8.1 0 0 0-15.5-2M4 4v5h5M4 13a8.1 8.1 0 0 0 15.5 2M20 20v-5h-5"/>',
        "route": '<circle cx="6" cy="19" r="3"/><path d="M9 19h8.5a3.5 3.5 0 0 0 0-7h-11a3.5 3.5 0 0 1 0-7H15"/><circle cx="18" cy="5" r="3"/>',
        "shield": '<path d="M20 13c0 5-3.5 7.5-8 9-4.5-1.5-8-4-8-9V5l8-3 8 3v8z"/><path d="m9 12 2 2 4-4"/>',
        "stop": '<rect x="6" y="6" width="12" height="12" rx="2"/>',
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
        cameraSignature: null,
        shellDefaults: null,
        powerTarget: null,
        powerBusy: false,
        cruise: null,
        cruiseBusy: null,
        cruiseGear: null,
        cruiseSpeed: null,
        cruiseDialog: null,
        cruiseDialogBusy: false,
        cruiseDialogTrigger: null
    };

    const elements = {};
    const pageMounts = new Map();

    function cacheElements() {
        [
            "refreshButton", "fullscreenButton", "fleetCruiseButton", "fleetCruiseLabel",
            "fleetCruiseStopButton", "fleetCruiseStopLabel",
            "cruiseSpeedControl", "cruiseSpeedRange", "cruiseSpeedGear", "cruiseSpeedValue",
            "cruiseSpeedTicks", "cruiseModal", "cruiseDialog", "cruiseDialogTitleText",
            "cruiseDialogIcon", "cruiseDialogFacts", "cruiseDialogText",
            "cruiseCancelButton", "cruiseConfirmButton",
            "currentTime", "currentDate", "profileMeta", "profileName", "profileId",
            "profileBadge", "profileTransport", "profileBattery", "profileFeatures",
            "profileEndpoint", "profileRos", "profileCamera", "profileFleet",
            "overviewCameras", "footerState",
            "footerSummary", "footerUpdated", "toast", "overview", "routePage", "routeBackButton",
            "routeBreadcrumb", "routePageIcon", "routePageEnglish", "routePageTitle",
            "routePageDescription", "routePageStatus", "routePlaceholderIcon",
            "routeHash", "routePageHost", "routePlaceholder", "routeCapabilities",
            "routeLegacyEntries", "routeDefaultSidePanel", "routeSideHost",
            "powerModal", "powerVehicleName", "powerVehicleEndpoint",
            "powerCancelButton", "powerConfirmButton"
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
            const data = await window.AppWebDashboard.load(vehicleId);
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
            if (!state.dashboard) {
                elements.overviewCameras.textContent = "车辆图传配置读取失败";
            }
            showToast("数据刷新失败，请确认车辆后端仍在运行。");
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

        renderProfileFleet(data);
        renderFooter(data);
        if (!pageFromHash()) renderCameraState(data);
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

    function overviewSlots(data) {
        const vehicles = new Map(data.vehicles.map((vehicle) => [vehicle.id, vehicle]));
        // Older dashboard services expose configured vehicles without the slot list.
        const configured = data.vehicles.filter((vehicle) => vehicle.endpoint);
        const slots = data.fleet_slots ?? Array.from({ length: 4 }, (_, index) => ({
            number: index + 1,
            name: `${index + 1} 号车`,
            vehicle_id: configured[index]?.id
        }));
        return slots.map((slot) => ({ ...slot, vehicle: vehicles.get(slot.vehicle_id) }));
    }

    function renderProfileFleet(data) {
        elements.profileFleet.replaceChildren();
        overviewSlots(data).forEach(({ name, vehicle }) => {
            const row = document.createElement(vehicle ? "button" : "div");
            row.className = "profile-vehicle-row";
            if (vehicle) {
                row.type = "button";
                row.dataset.profileVehicleId = vehicle.id;
                row.setAttribute("aria-current", String(vehicle.id === data.selected_vehicle_id));
            }
            const details = vehicle
                ? `${vehicle.endpoint} · ${batteryDisplay(vehicle).label}`
                : "未配置地址";
            const status = vehicle ? (vehicle.online ? "链路可达" : "待连接") : "待接入";
            row.innerHTML = `
                ${iconMarkup("car-front")}
                <span>
                    <strong>${escapeHtml(vehicle?.name || name)}</strong>
                    <small>${escapeHtml(details)}</small>
                </span>
                <span class="profile-vehicle-link${vehicle?.online ? " online" : ""}">
                    <i></i>${status}
                </span>
            `;
            elements.profileFleet.append(row);
        });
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
        const offlineLabels = [];
        if (data.backends?.app === "unreachable") offlineLabels.push("1、2 号车");
        if (data.backends?.wheeltec === "unreachable") offlineLabels.push("3、4 号车");
        if (offlineLabels.length) {
            elements.footerState.textContent = `${offlineLabels.join("、")}后端未连接`;
        } else {
            elements.footerState.textContent = data.system.config_ok
                ? "本机配置已同步 · 只读模式"
                : "本机配置读取异常";
        }
        elements.footerSummary.textContent = `已配置车辆 ${data.system.vehicle_count} · 地图 ${data.system.map_count}`;
        elements.footerUpdated.textContent = `更新于 ${data.generated_at_label}`;
    }

    function renderCameraState(data) {
        const slots = overviewSlots(data);
        const signature = JSON.stringify(
            slots.map(({ number, name, vehicle }) => [
                number, vehicle?.name || name, vehicle?.id, vehicle?.endpoint, vehicle?.camera_reachable
            ])
        );
        if (signature === state.cameraSignature) return;
        state.cameraSignature = signature;
        elements.overviewCameras.replaceChildren();

        slots.forEach(({ number, name, vehicle }) => {
            const card = document.createElement("article");
            card.className = "overview-camera-card";
            const vehicleName = escapeHtml(vehicle?.name || name);
            const cameraReady = vehicle?.camera_reachable === true;
            const badgeLabel = vehicle
                ? (cameraReady ? "READY" : vehicle.camera_reachable === false ? "OFFLINE" : "CHECK")
                : "待接入";
            const streamControls = vehicle ? `
                <span data-camera-description></span>
                <button type="button" data-camera-refresh>${cameraReady ? "重新连接" : "尝试连接"}</button>
            ` : "";
            // 1、2 号车后端提供关机能力；3、4 号车先放入图标但不接入后端。
            const powerEnabled = Boolean(vehicle && [1, 2].includes(vehicle.number));
            const powerButton = powerEnabled ? `
                <button type="button" class="camera-power-button"
                    data-power-vehicle-id="${escapeHtml(vehicle.id)}"
                    data-power-vehicle-name="${vehicleName}"
                    data-power-endpoint="${escapeHtml(vehicle.endpoint || "")}"
                    title="关闭${vehicleName}" aria-label="关闭${vehicleName}"
                    aria-haspopup="dialog">
                    ${iconMarkup("power")}
                </button>
            ` : `
                <button type="button" class="camera-power-button is-pending"
                    data-power-pending="${number}"
                    title="${number} 号车关机待接入" aria-label="${number} 号车关机待接入"
                    aria-disabled="true">
                    ${iconMarkup("power")}
                </button>
            `;
            card.innerHTML = `
                <header>
                    <div>
                        <strong>${vehicleName}</strong>
                        <small>${escapeHtml(vehicle?.endpoint || "未配置地址")}</small>
                    </div>
                    <div class="camera-card-actions">
                        ${powerButton}
                        <span class="camera-live-badge${cameraReady ? " online" : ""}" data-camera-badge>
                            ${badgeLabel}
                        </span>
                    </div>
                </header>
                <div class="overview-camera-frame">
                    <div class="camera-grid" aria-hidden="true"></div>
                    <div class="camera-placeholder" data-camera-placeholder>
                        <span class="camera-icon">${iconMarkup("camera")}</span>
                        <strong>${vehicle ? (cameraReady ? "正在连接视频流" : "等待车辆图传") : "图传待接入"}</strong>
                        ${streamControls}
                    </div>
                    ${vehicle ? `<img alt="${vehicleName}实时画面" data-camera-image hidden>` : ""}
                    <div class="camera-corners" aria-hidden="true"></div>
                </div>
            `;
            if (vehicle) card.dataset.cameraVehicleId = vehicle.id;
            elements.overviewCameras.append(card);
            if (cameraReady) {
                startCameraStream(vehicle.id, true);
            }
        });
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
        if (state.dashboard) {
            renderFooter(state.dashboard);
            renderCameraState(state.dashboard);
        }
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
        elements.overviewCameras.replaceChildren();
        state.cameraSignature = null;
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
        const card = elements.overviewCameras.querySelector(
            `[data-camera-vehicle-id="${CSS.escape(vehicleId)}"]`
        );
        if (!card) return;
        const button = card.querySelector("[data-camera-refresh]");
        const image = card.querySelector("[data-camera-image]");
        const placeholder = card.querySelector("[data-camera-placeholder]");
        const status = placeholder.querySelector("strong");
        const description = card.querySelector("[data-camera-description]");
        const badge = card.querySelector("[data-camera-badge]");
        const showFailure = (message) => {
            placeholder.hidden = false;
            image.hidden = true;
            badge.textContent = "OFFLINE";
            badge.classList.remove("online");
            status.textContent = "视频未连接";
            description.textContent = message;
            button.disabled = false;
            button.textContent = "重新连接";
            if (!automatic) {
                showToast(`${vehicleId} 视频流连接失败，请确认图传服务正在运行。`);
            }
        };

        button.disabled = true;
        button.textContent = "连接中";
        status.textContent = "正在连接视频流";
        description.textContent = "";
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
        try {
            image.crossOrigin = "anonymous";
            image.src = window.AppWebApi.vehicleUrl("/api/camera/stream", vehicleId, { t: Date.now() });
        } catch (error) {
            showFailure(error.message);
        }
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

    // 四车巡航：启动/停止接口只负责受理，逐车进度由状态接口轮询更新按钮与提示。
    const CRUISE_POLL_MS = 1500;
    const CRUISE_GEARS = [0.06, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35];
    const CRUISE_GEAR_KEY = "app.cruise.gear";
    const DEFAULT_CRUISE_GEAR = 4;

    function cruiseGearIndex() {
        const index = Number.isInteger(state.cruiseGear) ? state.cruiseGear : DEFAULT_CRUISE_GEAR;
        return Math.min(CRUISE_GEARS.length - 1, Math.max(0, index));
    }

    function gearForSpeed(speed) {
        let best = DEFAULT_CRUISE_GEAR;
        let gap = Infinity;
        CRUISE_GEARS.forEach((value, index) => {
            const distance = Math.abs(value - speed);
            if (distance < gap - 1e-9) {
                gap = distance;
                best = index;
            }
        });
        return best;
    }

    function loadCruiseGear() {
        try {
            const raw = window.localStorage.getItem(CRUISE_GEAR_KEY);
            if (raw === null) return;
            const index = Number.parseInt(raw, 10);
            if (Number.isInteger(index) && index >= 0 && index < CRUISE_GEARS.length) {
                state.cruiseGear = index;
            }
        } catch {
            // 无痕模式等场景读不到本地存储时使用默认挡位。
        }
    }

    function saveCruiseGear(index) {
        try {
            window.localStorage.setItem(CRUISE_GEAR_KEY, String(index));
        } catch {
            // 忽略存储失败，挡位仍在本次会话内生效。
        }
    }

    function renderCruiseSpeed() {
        const control = elements.cruiseSpeedControl;
        if (!control) return;
        const cruise = state.cruise;
        const supported = Boolean(cruise?.supported);
        const overall = cruise?.overall || "idle";
        const busy = state.cruiseBusy;
        const locked = !supported || Boolean(busy) || overall !== "idle" || state.cruiseDialogBusy;
        const index = cruiseGearIndex();
        const speed = Number.isFinite(state.cruiseSpeed) ? state.cruiseSpeed : CRUISE_GEARS[index];
        const range = elements.cruiseSpeedRange;
        if (range) {
            range.value = String(index);
            range.disabled = locked;
            range.setAttribute("aria-valuetext", `${index + 1} 挡，${speed.toFixed(2)} 米每秒`);
            const ratio = index / (CRUISE_GEARS.length - 1);
            range.style.setProperty("--fill", `calc(6px + (100% - 12px) * ${ratio.toFixed(4)})`);
        }
        if (elements.cruiseSpeedGear) elements.cruiseSpeedGear.textContent = `${index + 1} 挡`;
        if (elements.cruiseSpeedValue) elements.cruiseSpeedValue.textContent = `${speed.toFixed(2)} m/s`;
        const ticks = elements.cruiseSpeedTicks?.children || [];
        for (let i = 0; i < ticks.length; i += 1) {
            ticks[i].classList.toggle("is-on", i <= index);
        }
        control.classList.toggle("is-locked", locked);
        control.title = locked
            ? "巡航启动或运行期间锁定速度挡位"
            : "拖动选择 1–4 号车巡航速度挡位（0.06–0.35 m/s）";
    }

    function initCruiseSpeed() {
        loadCruiseGear();
        const ticks = elements.cruiseSpeedTicks;
        if (ticks && !ticks.childElementCount) {
            CRUISE_GEARS.forEach(() => ticks.appendChild(document.createElement("i")));
        }
        elements.cruiseSpeedRange?.addEventListener("input", () => {
            const index = Number.parseInt(elements.cruiseSpeedRange.value, 10);
            if (!Number.isInteger(index) || index < 0 || index >= CRUISE_GEARS.length) return;
            state.cruiseGear = index;
            saveCruiseGear(index);
            renderCruiseSpeed();
        });
        renderCruiseSpeed();
    }

    function renderCruiseControls() {
        const startButton = elements.fleetCruiseButton;
        const stopButton = elements.fleetCruiseStopButton;
        if (!startButton || !stopButton) return;
        const cruise = state.cruise;
        const supported = Boolean(cruise?.supported);
        const overall = cruise?.overall || "idle";
        const busy = state.cruiseBusy;
        if (elements.fleetCruiseLabel) {
            elements.fleetCruiseLabel.textContent = busy === "start" ? "正在请求…"
                : overall === "starting" ? "正在启动巡航…"
                : overall === "cruising" ? "巡航进行中"
                : "一键启动巡航";
        }
        startButton.disabled = !supported || Boolean(busy) || overall !== "idle";
        startButton.setAttribute("aria-busy", String(busy === "start"));
        if (elements.fleetCruiseStopLabel) {
            elements.fleetCruiseStopLabel.textContent = overall === "stopping" ? "正在停止巡航…" : "停止所有巡航";
        }
        stopButton.disabled = !supported || Boolean(busy) || overall === "idle" || overall === "stopping";
        stopButton.setAttribute("aria-busy", String(busy === "stop" || overall === "stopping"));
        renderCruiseSpeed();
    }

    function announceCruiseChange(previous, current) {
        const before = new Map((previous.vehicles || []).map((vehicle) => [vehicle.number, vehicle.state]));
        const failed = (current.vehicles || []).filter((vehicle) =>
            vehicle.state === "failed" && before.get(vehicle.number) !== "failed");
        if (failed.length) {
            showToast(failed.map((vehicle) => `${vehicle.number} 号车${vehicle.reason || "巡航启动失败"}`).join("；"));
            return;
        }
        if (previous.overall !== "cruising" && current.overall === "cruising") {
            const numbers = (current.vehicles || [])
                .filter((vehicle) => vehicle.state === "cruising")
                .map((vehicle) => vehicle.number);
            showToast(`${numbers.join("、")} 号车已开始无限循环巡航。`);
            return;
        }
        if (previous.overall === "stopping" && current.overall === "idle") {
            showToast("已停止全部巡航。");
        }
    }

    async function refreshCruiseState({ announce = true } = {}) {
        let response;
        try {
            response = await window.AppWebApi.getFleetCruiseState();
        } catch {
            return null;
        }
        if (response.status === 404 || response.status === 503) {
            state.cruise = { supported: false, overall: "idle", vehicles: [] };
            state.cruiseSpeed = null;
            renderCruiseControls();
            return state.cruise;
        }
        if (!response.ok) return null;
        let payload;
        try {
            payload = await response.json();
        } catch {
            return null;
        }
        if (!payload || !Array.isArray(payload.vehicles)) return null;
        const previous = state.cruise;
        const overall = payload.state || "idle";
        const reportedSpeed = Number(payload.speed);
        if (Number.isFinite(reportedSpeed) && reportedSpeed > 0) {
            if (state.cruiseGear === null) state.cruiseGear = gearForSpeed(reportedSpeed);
            if (overall !== "idle") {
                // 运行中滑块锁定并显示车端实际巡航速度；停止后保留最后一次挡位。
                state.cruiseGear = gearForSpeed(reportedSpeed);
                state.cruiseSpeed = reportedSpeed;
            } else {
                state.cruiseSpeed = null;
            }
        } else if (overall === "idle") {
            state.cruiseSpeed = null;
        }
        state.cruise = {
            supported: true,
            overall,
            route: payload.route || null,
            speed: Number.isFinite(reportedSpeed) ? reportedSpeed : null,
            vehicles: payload.vehicles
        };
        renderCruiseControls();
        if (announce && previous?.supported) announceCruiseChange(previous, state.cruise);
        return state.cruise;
    }

    async function startFleetCruise() {
        const button = elements.fleetCruiseButton;
        if (!button || state.cruiseBusy) return;
        state.cruiseBusy = "start";
        renderCruiseControls();
        try {
            const requestId = Array.from(crypto.getRandomValues(new Uint32Array(4)),
                (part) => part.toString(16).padStart(8, "0")).join("");
            const speed = CRUISE_GEARS[cruiseGearIndex()];
            const response = await window.AppWebApi.startFleetCruise(requestId, speed);
            if (response.status === 404) {
                showToast("车辆后端未提供四车巡航接口，请确认已启动新版后端。");
                return;
            }
            const result = await response.json();
            if (response.ok && result.ok) {
                showToast(result.reason || "四车巡航启动请求已受理。");
                await refreshCruiseState();
                return;
            }
            const reasons = new Map();
            for (const { number, reason } of result.vehicles || []) {
                if (!reason) continue;
                if (!reasons.has(reason)) reasons.set(reason, []);
                reasons.get(reason).push(number);
            }
            const details = Array.from(reasons, ([reason, numbers]) => `${numbers.join("、")} 号车${reason}`);
            showToast([result.reason || "四车巡航请求被拒绝", ...details].join("。"));
        } catch {
            showToast("四车巡航结果未确认，请检查车辆后端。");
        } finally {
            state.cruiseBusy = null;
            renderCruiseControls();
        }
    }

    async function stopFleetCruise() {
        const button = elements.fleetCruiseStopButton;
        if (!button || state.cruiseBusy) return;
        state.cruiseBusy = "stop";
        renderCruiseControls();
        try {
            const response = await window.AppWebApi.stopFleetCruise();
            if (response.status === 404 || response.status === 503) {
                showToast("车辆后端未提供巡航停止接口，请确认已启动新版后端。");
                return;
            }
            const result = await response.json();
            if (response.ok && result.ok) {
                showToast(result.reason || "已下发停止指令。");
                await refreshCruiseState();
                return;
            }
            showToast(result.reason || "停止巡航请求被拒绝。");
        } catch {
            showToast("停止巡航结果未确认，请检查车辆后端。");
        } finally {
            state.cruiseBusy = null;
            renderCruiseControls();
        }
    }

    // 启停确认弹窗：默认聚焦「取消」，防止误触直接发车或停车。
    function setCruiseDialogIcon(name) {
        const node = elements.cruiseDialogIcon;
        if (!node) return;
        const paths = ICONS[name] || ICONS.route;
        node.innerHTML = `<svg viewBox="0 0 24 24" fill="none" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round">${paths}</svg>`;
    }

    function addCruiseFact(container, label, value) {
        const row = document.createElement("p");
        const name = document.createElement("span");
        name.textContent = label;
        const text = document.createElement("strong");
        text.textContent = value;
        row.append(name, text);
        container.appendChild(row);
    }

    function describeVehicles(vehicles) {
        const groups = new Map();
        for (const vehicle of vehicles) {
            const reason = vehicle.reason || "暂不可用";
            if (!groups.has(reason)) groups.set(reason, []);
            groups.get(reason).push(vehicle.number);
        }
        return Array.from(groups, ([reason, numbers]) => `${numbers.join("、")} 号车${reason}`).join("，");
    }

    function cruiseDialogFacts(kind) {
        const cruise = state.cruise;
        const vehicles = cruise?.vehicles || [];
        const route = cruise?.route;
        const index = cruiseGearIndex();
        const speed = Number.isFinite(state.cruiseSpeed) ? state.cruiseSpeed : CRUISE_GEARS[index];
        const facts = [];
        if (route) {
            facts.push(["巡航路线", `${route.name} · ${Number(route.length).toFixed(2)} m · 无限循环`]);
        }
        facts.push(["巡航速度", `${index + 1} 挡 · ${speed.toFixed(2)} m/s`]);
        if (kind === "start") {
            const ready = vehicles.filter((vehicle) => vehicle.ready);
            const waiting = vehicles.filter((vehicle) => !vehicle.ready);
            const parts = [];
            if (ready.length) parts.push(`${ready.map((vehicle) => vehicle.number).join("、")} 号车启动巡航`);
            if (waiting.length) parts.push(describeVehicles(waiting));
            facts.push(["执行车辆", parts.join("；") || "四车巡航"]);
        } else {
            const activeStates = ["connecting", "starting", "localizing", "launching", "cruising", "stopping"];
            const active = vehicles.filter((vehicle) => activeStates.includes(vehicle.state));
            const idle = vehicles.filter((vehicle) => !activeStates.includes(vehicle.state));
            const parts = [];
            if (active.length) parts.push(`${active.map((vehicle) => vehicle.number).join("、")} 号车立即停车`);
            if (idle.length) parts.push(describeVehicles(idle));
            facts.push(["执行车辆", parts.join("；") || "四车巡航"]);
        }
        return facts;
    }

    function openCruiseDialog(kind) {
        const modal = elements.cruiseModal;
        const cruise = state.cruise;
        if (!modal || state.cruiseBusy || state.cruiseDialogBusy || !cruise?.supported) return;
        const overall = cruise.overall || "idle";
        if (kind === "start" && overall !== "idle") return;
        if (kind === "stop" && (overall === "idle" || overall === "stopping")) return;
        const start = kind === "start";
        state.cruiseDialog = kind;
        state.cruiseDialogTrigger = start ? elements.fleetCruiseButton : elements.fleetCruiseStopButton;
        elements.cruiseDialog?.classList.toggle("is-start", start);
        if (elements.cruiseDialogTitleText) {
            elements.cruiseDialogTitleText.textContent = start ? "是否确认启动巡航？" : "是否确认停止巡航？";
        }
        setCruiseDialogIcon(start ? "route" : "stop");
        const facts = elements.cruiseDialogFacts;
        if (facts) {
            facts.replaceChildren();
            for (const [label, value] of cruiseDialogFacts(kind)) addCruiseFact(facts, label, value);
        }
        if (elements.cruiseDialogText) {
            elements.cruiseDialogText.textContent = start
                ? "确认后将分别向 1、2 号车后端与 3、4 号车后端直连下发启动指令，车辆会按路线自动循环行驶；请确认车辆周围无人、无障碍，且车头朝向路线方向。"
                : "确认后将分别向 1、2 号车后端与 3、4 号车后端直连下发停止指令，车辆在 2 秒运动租约内停车并结束车端导航。";
        }
        if (elements.cruiseConfirmButton) {
            elements.cruiseConfirmButton.disabled = false;
            elements.cruiseConfirmButton.textContent = start ? "确认启动" : "确认停止";
        }
        if (elements.cruiseCancelButton) elements.cruiseCancelButton.disabled = false;
        modal.hidden = false;
        // 默认聚焦「取消」，避免直接回车误启动或误停止。
        elements.cruiseCancelButton?.focus();
    }

    function closeCruiseDialog(force = false) {
        const modal = elements.cruiseModal;
        if (!modal || modal.hidden) return;
        if (state.cruiseDialogBusy && !force) return;
        const trigger = state.cruiseDialogTrigger;
        modal.hidden = true;
        state.cruiseDialog = null;
        state.cruiseDialogTrigger = null;
        if (trigger?.isConnected) trigger.focus();
    }

    async function confirmCruiseDialog() {
        const kind = state.cruiseDialog;
        if (!kind || state.cruiseDialogBusy) return;
        state.cruiseDialogBusy = true;
        const confirmButton = elements.cruiseConfirmButton;
        const cancelButton = elements.cruiseCancelButton;
        if (confirmButton) {
            confirmButton.disabled = true;
            confirmButton.textContent = kind === "start" ? "正在启动…" : "正在停止…";
        }
        if (cancelButton) cancelButton.disabled = true;
        renderCruiseSpeed();
        try {
            if (kind === "start") await startFleetCruise();
            else await stopFleetCruise();
        } finally {
            state.cruiseDialogBusy = false;
            closeCruiseDialog(true);
            renderCruiseControls();
        }
    }

    function openPowerDialog(button) {
        const { powerModal, powerVehicleName, powerVehicleEndpoint } = elements;
        if (!powerModal) return;
        state.powerTarget = {
            id: button.dataset.powerVehicleId,
            name: button.dataset.powerVehicleName || "车辆",
            endpoint: button.dataset.powerEndpoint || "未知地址",
            trigger: button
        };
        state.powerBusy = false;
        powerVehicleName.textContent = state.powerTarget.name;
        powerVehicleEndpoint.textContent = state.powerTarget.endpoint;
        if (elements.powerConfirmButton) {
            elements.powerConfirmButton.disabled = false;
            elements.powerConfirmButton.textContent = "确认关机";
        }
        if (elements.powerCancelButton) elements.powerCancelButton.disabled = false;
        powerModal.hidden = false;
        // 默认聚焦「取消」，避免直接回车误关机。
        window.requestAnimationFrame(() => elements.powerCancelButton?.focus());
    }

    function closePowerDialog(force = false) {
        if (!elements.powerModal || elements.powerModal.hidden) return;
        if (state.powerBusy && !force) return;
        const trigger = state.powerTarget?.trigger;
        elements.powerModal.hidden = true;
        state.powerTarget = null;
        if (trigger?.isConnected) trigger.focus();
    }

    async function confirmPowerOff() {
        const target = state.powerTarget;
        if (!target || state.powerBusy) return;
        state.powerBusy = true;
        const confirmButton = elements.powerConfirmButton;
        const cancelButton = elements.powerCancelButton;
        if (confirmButton) {
            confirmButton.disabled = true;
            confirmButton.textContent = "正在关机…";
        }
        if (cancelButton) cancelButton.disabled = true;
        try {
            const response = await window.AppWebApi.shutdownVehicle(target.id);
            if (response.status === 404) {
                showToast("车辆后端未提供关机接口，请确认已启动新版后端。");
                return;
            }
            const result = await response.json().catch(() => ({}));
            if (response.ok && result.ok) {
                closePowerDialog(true);
                showToast(`${target.name}：${result.detail || "已下发关机指令"}。请等待指示灯熄灭后再断开电源。`);
                return;
            }
            showToast(`${target.name} 关机失败：${result.reason || "车辆后端未返回原因"}`);
        } catch {
            showToast(`${target.name} 关机结果未确认，请检查车辆后端是否在线。`);
        } finally {
            state.powerBusy = false;
            if (elements.powerModal && !elements.powerModal.hidden) {
                if (confirmButton) {
                    confirmButton.disabled = false;
                    confirmButton.textContent = "确认关机";
                }
                if (cancelButton) cancelButton.disabled = false;
            }
        }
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
        elements.fleetCruiseButton.addEventListener("click", () => openCruiseDialog("start"));
        elements.fleetCruiseStopButton?.addEventListener("click", () => openCruiseDialog("stop"));
        elements.cruiseCancelButton?.addEventListener("click", () => closeCruiseDialog());
        elements.cruiseConfirmButton?.addEventListener("click", confirmCruiseDialog);
        elements.cruiseModal?.addEventListener("click", (event) => {
            if (event.target === elements.cruiseModal) closeCruiseDialog();
        });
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
        elements.overviewCameras.addEventListener("click", (event) => {
            const powerButton = event.target.closest(".camera-power-button");
            if (powerButton) {
                if (powerButton.dataset.powerPending) {
                    showToast(`${powerButton.dataset.powerPending} 号车尚未接入，关机功能待后续接入。`);
                    return;
                }
                openPowerDialog(powerButton);
                return;
            }
            const button = event.target.closest("[data-camera-refresh]");
            const card = button?.closest("[data-camera-vehicle-id]");
            if (card) startCameraStream(card.dataset.cameraVehicleId, false);
        });
        elements.powerCancelButton?.addEventListener("click", () => closePowerDialog());
        elements.powerConfirmButton?.addEventListener("click", confirmPowerOff);
        elements.powerModal?.addEventListener("click", (event) => {
            if (event.target === elements.powerModal) closePowerDialog();
        });
        elements.routeBackButton.addEventListener("click", openOverview);
        document.addEventListener("keydown", (event) => {
            const powerOpen = Boolean(elements.powerModal && !elements.powerModal.hidden);
            const cruiseOpen = Boolean(elements.cruiseModal && !elements.cruiseModal.hidden);
            if (event.key === "Escape") {
                if (powerOpen) {
                    event.preventDefault();
                    closePowerDialog();
                    return;
                }
                if (cruiseOpen) {
                    event.preventDefault();
                    closeCruiseDialog();
                    return;
                }
                if (state.activePageId) openOverview();
            } else if (event.key === "Tab" && (powerOpen || cruiseOpen)) {
                // 焦点限制在弹窗的两个按钮内。
                const focusable = (powerOpen
                    ? [elements.powerCancelButton, elements.powerConfirmButton]
                    : [elements.cruiseCancelButton, elements.cruiseConfirmButton])
                    .filter((node) => node && !node.disabled);
                if (!focusable.length) return;
                const first = focusable[0];
                const last = focusable[focusable.length - 1];
                if (event.shiftKey && document.activeElement === first) {
                    event.preventDefault();
                    last.focus();
                } else if (!event.shiftKey && document.activeElement === last) {
                    event.preventDefault();
                    first.focus();
                }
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
        initCruiseSpeed();
        bindEvents();
        syncFullscreenMode();
        updateClock();
        window.setInterval(updateClock, 1000);
        await loadDashboard();
        handleRoute();
        await refreshCruiseState({ announce: false });
        window.setInterval(() => {
            if (document.visibilityState === "visible") refreshCruiseState();
        }, CRUISE_POLL_MS);
        window.setInterval(() => {
            if (document.visibilityState === "visible") loadDashboard();
        }, 30000);
    }

    init();
})();
