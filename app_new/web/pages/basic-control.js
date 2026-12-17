(function () {
    "use strict";

    const DIRECTIONS = [
        { action: "strafe_left", label: "平行左移", arrow: "⇤", key: "Q" },
        { action: "forward", label: "前进", arrow: "↑", key: "W" },
        { action: "strafe_right", label: "平行右移", arrow: "⇥", key: "E" },
        { action: "turn_left", label: "左转", arrow: "↶", key: "A" },
        { action: "backward", label: "后退", arrow: "↓", key: "S" },
        { action: "turn_right", label: "右转", arrow: "↷", key: "D" },
    ];

    const KEY_ACTIONS = {
        w: "forward",
        s: "backward",
        a: "turn_left",
        d: "turn_right",
        q: "strafe_left",
        e: "strafe_right"
    };

    const KEY_LABELS = {
        w: "前进",
        s: "后退",
        a: "左转",
        d: "右转",
        q: "平行左移",
        e: "平行右移"
    };

    const SPEED_KEY = "clawpi.basicControl.speed";
    let cleanupCurrentPage = null;
    let sideController = null;
    let sideVehicleChangeHandler = null;
    let controlSequence = 0;

    function nextControlSequence() {
        controlSequence = Math.max(controlSequence + 1, Date.now() * 1000);
        return controlSequence;
    }

    function clampSpeed(value) {
        const number = Number(value);
        if (!Number.isFinite(number)) return 0.06;
        return Math.min(0.15, Math.max(0.02, Number(number.toFixed(2))));
    }

    function savedSpeed() {
        try {
            return clampSpeed(localStorage.getItem(SPEED_KEY) || 0.06);
        } catch {
            return 0.06;
        }
    }

    function persistSpeed(value) {
        try {
            localStorage.setItem(SPEED_KEY, String(value));
        } catch {
            // Driving remains available when storage is disabled.
        }
    }

    function batteryView(state) {
        const rawVoltage = state?.battery_voltage;
        let voltage = rawVoltage === null || rawVoltage === undefined || rawVoltage === ""
            ? null
            : Number(rawVoltage);
        if (!Number.isFinite(voltage)) {
            const rawValue = state?.battery_mv;
            const raw = rawValue === null || rawValue === undefined || rawValue === ""
                ? null
                : Number(rawValue);
            voltage = Number.isFinite(raw) ? (raw > 100 ? raw / 1000 : raw) : null;
        }
        if (voltage === null || !Number.isFinite(voltage)) {
            return { text: "--", color: "var(--muted-dim)" };
        }
        return {
            text: `${voltage.toFixed(2)} V`,
            color: voltage >= 7.0
                ? "var(--green)"
                : voltage >= 6.6
                    ? "var(--gold)"
                    : "var(--red)"
        };
    }

    function directionMarkup(direction) {
        return `
            <button class="basic-drive-button" type="button" data-control-action="${direction.action}">
                <span class="arrow" aria-hidden="true">${direction.arrow}</span>
                <strong>${direction.label}</strong>
                <small>${direction.key}</small>
            </button>
        `;
    }

    function mountSide(host, page, dashboard) {
        const vehicles = dashboard?.vehicles || [];
        const initialVehicleId = dashboard?.selected_vehicle_id
            || vehicles[0]?.id
            || "";
        let vehicleId = initialVehicleId;
        let cameraRetryTimer = null;
        let destroyed = false;

        host.innerHTML = `
            <aside class="basic-side-camera">
                <div class="basic-side-camera-heading">
                    <div>
                        <span class="section-kicker">VEHICLE CAMERA</span>
                        <h3>车辆实时画面</h3>
                    </div>
                    <span class="basic-side-camera-badge" data-side-camera-badge>CONNECTING</span>
                </div>
                <div class="basic-side-switcher">
                    <label for="basicSideVehicle">切换车辆</label>
                    <select id="basicSideVehicle" class="basic-target-select" data-control-vehicle aria-label="控制车辆">
                        ${vehicles.map((vehicle) => `
                            <option value="${vehicle.id}"${vehicle.id === vehicleId ? " selected" : ""}>${vehicle.name} · ${vehicle.id}</option>
                        `).join("")}
                    </select>
                </div>
                <div class="basic-side-status-row">
                    <span class="basic-status-chip" data-control-link><i></i><span>等待链路</span></span>
                    <span class="basic-status-chip" data-control-battery><i></i><span>-- V</span></span>
                </div>
                <div class="basic-side-camera-target">
                    <strong data-side-camera-name>等待车辆</strong>
                    <span data-side-camera-endpoint>--</span>
                </div>
                <div class="basic-side-camera-frame">
                    <div class="camera-grid" aria-hidden="true"></div>
                    <div class="camera-placeholder" data-side-camera-placeholder>
                        <span class="camera-icon"><span aria-hidden="true">◉</span></span>
                        <strong data-side-camera-message>正在连接视频流</strong>
                        <span>复用原 app CameraStream</span>
                    </div>
                    <img data-side-camera-image alt="车辆实时画面" hidden>
                    <div class="camera-corners" aria-hidden="true"></div>
                </div>
                <div class="basic-side-camera-footer">
                    <span data-side-camera-state>等待画面</span>
                    <button type="button" data-side-camera-retry>重新连接</button>
                </div>
                <div class="basic-side-telemetry">
                    <div><span>ROS 链路</span><strong data-side-ros>等待链路</strong></div>
                    <div><span>剩余电量</span><strong data-side-battery>-- V</strong></div>
                </div>
            </aside>
        `;

        const badge = host.querySelector("[data-side-camera-badge]");
        const name = host.querySelector("[data-side-camera-name]");
        const endpoint = host.querySelector("[data-side-camera-endpoint]");
        const placeholder = host.querySelector("[data-side-camera-placeholder]");
        const message = host.querySelector("[data-side-camera-message]");
        const image = host.querySelector("[data-side-camera-image]");
        const stateText = host.querySelector("[data-side-camera-state]");
        const retry = host.querySelector("[data-side-camera-retry]");
        const rosText = host.querySelector("[data-side-ros]");
        const batteryText = host.querySelector("[data-side-battery]");
        const vehicleSelect = host.querySelector("[data-control-vehicle]");
        const linkChip = host.querySelector("[data-control-link]");
        const batteryChip = host.querySelector("[data-control-battery]");

        function showOffline(text) {
            badge.textContent = "OFFLINE";
            badge.classList.remove("online");
            placeholder.hidden = false;
            image.hidden = true;
            message.textContent = text;
            stateText.textContent = "画面未连接";
        }

        function startStream() {
            const vehicle = vehicles.find((item) => item.id === vehicleId);
            window.clearTimeout(cameraRetryTimer);
            cameraRetryTimer = null;
            image.onload = null;
            image.onerror = null;
            image.hidden = true;
            image.removeAttribute("src");
            placeholder.hidden = false;
            badge.textContent = "CONNECTING";
            badge.classList.remove("online");
            message.textContent = "正在连接视频流";
            stateText.textContent = "等待首帧";
            name.textContent = vehicle?.name || "等待车辆";
            endpoint.textContent = vehicle?.endpoint || "--";
            if (!vehicle) {
                showOffline("未找到车辆图传配置");
                return;
            }
            image.onload = () => {
                window.clearTimeout(cameraRetryTimer);
                cameraRetryTimer = null;
                image.hidden = false;
                placeholder.hidden = true;
                badge.textContent = "LIVE";
                badge.classList.add("online");
                stateText.textContent = "连续视频流";
            };
            image.onerror = () => {
                showOffline("连续画面连接失败，稍后自动重试");
                if (!destroyed) {
                    cameraRetryTimer = window.setTimeout(() => {
                        if (!destroyed) startStream();
                    }, 5000);
                }
            };
            image.src = `/api/camera/stream?vehicle_id=${encodeURIComponent(vehicleId)}&t=${Date.now()}`;
        }

        function setVehicle(nextVehicleId, force = false) {
            if (!nextVehicleId || (nextVehicleId === vehicleId && !force && image.getAttribute("src"))) {
                return;
            }
            vehicleId = nextVehicleId;
            vehicleSelect.value = vehicleId;
            startStream();
        }

        function setTelemetry(state) {
            const connected = Boolean(state?.connected);
            const battery = batteryView(state);
            linkChip.classList.toggle("online", connected);
            linkChip.querySelector("span").textContent = connected ? "ROS 已连接" : "ROS 未连接";
            batteryChip.querySelector("span").textContent = battery.text;
            batteryChip.style.color = battery.color;
            rosText.textContent = connected ? "ROS 已连接" : "ROS 未连接";
            rosText.style.color = connected ? "var(--green)" : "var(--muted)";
            batteryText.textContent = battery.text;
            batteryText.style.color = battery.color;
        }

        retry.addEventListener("click", () => setVehicle(vehicleId, true));
        vehicleSelect.addEventListener("change", () => {
            const nextVehicleId = vehicleSelect.value;
            setVehicle(nextVehicleId, true);
            const vehicle = vehicles.find((item) => item.id === nextVehicleId);
            setTelemetry({
                ...vehicle,
                connected: Boolean(vehicle?.control_connected ?? vehicle?.online)
            });
            sideVehicleChangeHandler?.(nextVehicleId);
        });
        sideController = {
            setVehicle,
            setTelemetry,
            destroy() {
                destroyed = true;
                window.clearTimeout(cameraRetryTimer);
                cameraRetryTimer = null;
                image.onload = null;
                image.onerror = null;
                image.removeAttribute("src");
            }
        };
        setVehicle(vehicleId, true);
        const initialVehicle = vehicles.find((item) => item.id === vehicleId) || {};
        setTelemetry({
            ...initialVehicle,
            connected: Boolean(initialVehicle.control_connected ?? initialVehicle.online)
        });
    }

    function unmountSide(host) {
        if (sideController?.destroy) sideController.destroy();
        sideController = null;
        host.replaceChildren();
    }

    function mount(host, page, dashboard) {
        const vehicles = dashboard?.vehicles || [];
        let vehicleId = dashboard?.selected_vehicle_id;
        if (vehicleId === "all" || !vehicles.some((vehicle) => vehicle.id === vehicleId)) {
            vehicleId = vehicles[0]?.id || "";
        }
        let speed = savedSpeed();
        let activeAction = null;
        let heartbeat = null;
        const keyboardKeys = new Set();
        let keyboardHeartbeat = null;
        let polling = null;
        let visualPolling = null;
        let visualBusy = false;
        let lastVisualState = null;
        let unmounted = false;
        let activeTab = "motion";

        host.innerHTML = `
            <div class="basic-control-page">
                <div class="basic-control-layout">
                    <section class="basic-operation-module">
                        <div class="basic-operation-tabs" role="tablist" aria-label="基础功能切换">
                            <button type="button" role="tab" data-basic-tab="motion" aria-selected="true">运动控制</button>
                            <button type="button" role="tab" data-basic-tab="gripper" aria-selected="false">夹取功能</button>
                        </div>
                        <div class="basic-tab-panel" data-basic-panel="motion">
                            <div class="basic-motion-layout">
                                <section class="basic-control-surface">
                                    <div class="basic-module-heading">
                                        <h4>方向控制</h4>
                                        <span data-keyboard-mode>键盘就绪 · W A S D · Q E · SPACE 停止</span>
                                    </div>
                                    <div class="basic-drive-grid">
                                        ${DIRECTIONS.map(directionMarkup).join("")}
                                    </div>
                                    <div class="basic-control-footer">
                                        <span class="basic-control-message" data-control-message>按住方向键移动，松开立即停止</span>
                                        <button class="basic-stop-button" type="button" data-control-stop>停止 / 退出</button>
                                    </div>
                                </section>
                                <aside class="basic-speed-surface">
                                    <div class="basic-module-heading">
                                        <h4>速度控制</h4>
                                        <output class="basic-speed-value" data-speed-output>${speed.toFixed(2)}</output>
                                    </div>
                                    <div class="basic-speed-control">
                                        <label for="basicSpeedRange">
                                            <span>线速度</span>
                                            <span>m/s</span>
                                        </label>
                                        <input id="basicSpeedRange" data-speed-range type="range" min="0.02" max="0.15" step="0.01" value="${speed}">
                                        <div class="basic-speed-scale"><span>0.02</span><span>0.15</span></div>
                                        <div class="basic-speed-presets">
                                            ${[0.06, 0.10, 0.15].map((value) => `
                                                <button type="button" data-speed-preset="${value}" aria-pressed="${Math.abs(value - speed) < 0.001}">${value.toFixed(2)}</button>
                                            `).join("")}
                                        </div>
                                        <div class="basic-speed-number">
                                            <input data-speed-number type="number" min="0.02" max="0.15" step="0.01" value="${speed.toFixed(2)}" aria-label="自定义线速度">
                                            <span>m/s</span>
                                        </div>
                                    </div>
                                    <div class="basic-control-facts">
                                        <div><span>转向速度</span><strong>0.40 rad/s</strong></div>
                                        <div><span>控制模式</span><strong>按住运行</strong></div>
                                        <div><span>键盘控制</span><strong>W A S D · Q E</strong></div>
                                        <div><span>停车保护</span><strong>1.2 秒失联停车</strong></div>
                                    </div>
                                </aside>
                            </div>
                        </div>
                        <div class="basic-tab-panel" data-basic-panel="gripper" hidden>
                            <section class="basic-gripper-surface">
                                <div class="basic-module-heading">
                                    <h4>夹取功能</h4>
                                    <span data-gripper-status>READY</span>
                                </div>
                                <div class="basic-gripper-actions">
                                    <button type="button" data-gripper-action="open"><strong>张开夹爪</strong><small>2000 · OPEN</small></button>
                                    <button type="button" data-gripper-action="close"><strong>闭合夹爪</strong><small>1500 · CLOSE</small></button>
                                    <button type="button" data-gripper-action="half_open"><strong>半开夹爪</strong><small>1750 · HALF</small></button>
                                    <button type="button" data-gripper-action="arm_up"><strong>升降臂抬起</strong><small>1200 · ARM UP</small></button>
                                    <button type="button" data-gripper-action="arm_down"><strong>升降臂降下</strong><small>1700 · ARM DOWN</small></button>
                                    <button type="button" data-gripper-action="look_down"><strong>云台俯视</strong><small>1300 · LOOK DOWN</small></button>
                                    <button type="button" data-gripper-action="look_forward"><strong>云台前视</strong><small>1500 · LOOK FORWARD</small></button>
                                </div>
                                <div class="basic-visual-pick">
                                    <div class="basic-visual-toolbar">
                                        <select data-visual-color aria-label="目标颜色">
                                            <option value="red">红色</option>
                                            <option value="green">绿色</option>
                                            <option value="blue">蓝色</option>
                                            <option value="yellow">黄色</option>
                                        </select>
                                        <label class="basic-analysis-toggle">
                                            <input type="checkbox" data-visual-enabled>
                                            <span>启用颜色分析</span>
                                        </label>
                                        <button type="button" class="primary" data-visual-action="start">一键夹取</button>
                                        <button type="button" class="danger" data-visual-action="cancel">中止夹取</button>
                                    </div>
                                    <div class="basic-visual-distance">
                                        <label>最大追踪行程（米） <input data-visual-distance type="number" min="0.3" max="3" step="0.1" value="1.5"></label>
                                        <span>目标需持续可见，首次使用先完成两爪间标定</span>
                                    </div>
                                    <div class="basic-visual-status" data-visual-status>颜色分析已关闭；尚未发现稳定目标</div>
                                </div>
                            </section>
                        </div>
                    </section>
                </div>
            </div>
        `;

        const message = host.querySelector("[data-control-message]");
        const speedRange = host.querySelector("[data-speed-range]");
        const speedNumber = host.querySelector("[data-speed-number]");
        const speedOutput = host.querySelector("[data-speed-output]");
        const presetButtons = [...host.querySelectorAll("[data-speed-preset]")];
        const driveButtons = [...host.querySelectorAll("[data-control-action]")];
        const keyboardIndicator = host.querySelector("[data-keyboard-mode]");
        const gripperButtons = [...host.querySelectorAll("[data-gripper-action]")];
        const gripperStatus = host.querySelector("[data-gripper-status]");
        const visualColor = host.querySelector("[data-visual-color]");
        const visualEnabled = host.querySelector("[data-visual-enabled]");
        const visualActions = [...host.querySelectorAll("[data-visual-action]")];
        const visualDistance = host.querySelector("[data-visual-distance]");
        const visualStatus = host.querySelector("[data-visual-status]");
        const tabButtons = [...host.querySelectorAll("[data-basic-tab]")];
        const tabPanels = [...host.querySelectorAll("[data-basic-panel]")];

        function currentVehicle() {
            return vehicles.find((vehicle) => vehicle.id === vehicleId) || null;
        }

        function switchTab(tab) {
            if (tab !== "motion" && tab !== "gripper") return;
            if (tab === activeTab) return;
            stopLocal(true);
            stopKeyboard(true);
            activeTab = tab;
            tabButtons.forEach((button) => {
                button.setAttribute(
                    "aria-selected",
                    String(button.dataset.basicTab === tab)
                );
            });
            tabPanels.forEach((panel) => {
                panel.hidden = panel.dataset.basicPanel !== tab;
            });
            if (tab === "motion") {
                setMessage("运动控制已就绪", "var(--muted)");
            }
        }

        function setSpeed(value) {
            speed = clampSpeed(value);
            persistSpeed(speed);
            speedRange.value = String(speed);
            speedNumber.value = speed.toFixed(2);
            speedOutput.textContent = speed.toFixed(2);
            presetButtons.forEach((button) => {
                button.setAttribute(
                    "aria-pressed",
                    String(Math.abs(Number(button.dataset.speedPreset) - speed) < 0.001)
                );
            });
        }

        function setMessage(text, color = "var(--muted)") {
            message.textContent = text;
            message.style.color = color;
        }

        function keyboardKeysAreCurrent(keys) {
            if (keyboardKeys.size !== keys.length) return false;
            return keys.every((key) => keyboardKeys.has(key));
        }

        function applyTelemetry(state) {
            sideController?.setTelemetry(state);
        }

        async function pollState() {
            if (!vehicleId || unmounted) return;
            try {
                const response = await fetch(
                    `/api/control/state?vehicle_id=${encodeURIComponent(vehicleId)}`,
                    { cache: "no-store" }
                );
                if (!response.ok) throw new Error(`HTTP ${response.status}`);
                applyTelemetry(await response.json());
            } catch {
                applyTelemetry({ connected: false });
            }
        }

        function updateVisualControls() {
            const state = lastVisualState || { enabled: false, running: false };
            visualEnabled.checked = Boolean(state.enabled);
            visualColor.disabled = Boolean(state.running);
            visualEnabled.disabled = Boolean(state.running);
            visualActions.forEach((button) => {
                const action = button.dataset.visualAction;
                if (action === "cancel") {
                    button.disabled = !state.running;
                } else if (action === "start") {
                    button.disabled = visualBusy || !state.enabled || state.running;
                } else {
                    button.disabled = visualBusy || !state.enabled || state.running;
                }
            });
        }

        function applyVisualState(state) {
            if (!state || state.error) return;
            lastVisualState = state;
            if (state.color) visualColor.value = state.color;
            const target = state.target
                ? `目标 x=${state.target.x.toFixed(2)} y=${state.target.y.toFixed(2)}`
                : "未发现稳定目标";
            const calibration = state.calibration_ready
                ? `已标定 y=${state.calibration.y.toFixed(2)}`
                : "未标定或标定不可用";
            visualStatus.textContent = `${state.phase || "等待操作"}；${target}；${calibration}`;
            visualStatus.style.color = state.running
                ? "var(--gold)"
                : state.calibration_ready
                    ? "var(--muted)"
                    : "var(--muted-dim)";
            updateVisualControls();
        }

        async function pollVisualPick() {
            if (!vehicleId || unmounted) return;
            try {
                const response = await fetch(
                    `/api/visual-pick/state?vehicle_id=${encodeURIComponent(vehicleId)}`,
                    { cache: "no-store" }
                );
                if (!response.ok) throw new Error(`HTTP ${response.status}`);
                applyVisualState(await response.json());
            } catch (error) {
                visualStatus.textContent = `视觉夹取状态读取失败：${error.message}`;
            }
        }

        async function postVisual(action, extra = {}) {
            if (!vehicleId || visualBusy) return false;
            visualBusy = true;
            updateVisualControls();
            try {
                const response = await fetch(`/api/visual-pick/${action}`, {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({ vehicle_id: vehicleId, ...extra })
                });
                const result = await response.json().catch(() => ({}));
                if (result.state) applyVisualState(result.state);
                if (!response.ok || !result.ok) {
                    throw new Error(result.reason || `HTTP ${response.status}`);
                }
                return true;
            } catch (error) {
                visualStatus.textContent = error.message || "视觉夹取请求失败";
                visualStatus.style.color = "var(--red)";
                return false;
            } finally {
                visualBusy = false;
                updateVisualControls();
                pollVisualPick();
            }
        }

        function stopLocal(sendRelease = true) {
            window.clearInterval(heartbeat);
            heartbeat = null;
            driveButtons.forEach((button) => button.classList.remove("is-held"));
            const previousAction = activeAction;
            activeAction = null;
            if (sendRelease && vehicleId && previousAction) {
                fetch("/api/control/release", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        vehicle_id: vehicleId,
                        sequence: nextControlSequence()
                    }),
                    keepalive: true
                }).catch(() => {});
                setMessage("已停止", "var(--gold)");
            }
        }

        function stopKeyboard(sendRelease = true, forceRelease = false) {
            window.clearInterval(keyboardHeartbeat);
            keyboardHeartbeat = null;
            const hadKeys = keyboardKeys.size > 0 || forceRelease;
            keyboardKeys.clear();
            driveButtons.forEach((button) => button.classList.remove("is-held"));
            keyboardIndicator.textContent = "键盘就绪 · W A S D · Q E · SPACE 停止";
            keyboardIndicator.style.color = "";
            if (sendRelease && hadKeys && vehicleId) {
                fetch("/api/control/release", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        vehicle_id: vehicleId,
                        sequence: nextControlSequence()
                    }),
                    keepalive: true
                }).catch(() => {});
                setMessage("已停止", "var(--gold)");
            }
        }

        async function sendKeyboardPress() {
            if (!keyboardKeys.size || !vehicleId) return;
            const keys = [...keyboardKeys];
            try {
                const response = await fetch("/api/control/press", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        vehicle_id: vehicleId,
                        keys,
                        speed,
                        sequence: nextControlSequence()
                    })
                });
                const result = await response.json().catch(() => ({}));
                if (!response.ok || !result.ok) {
                    throw new Error(result.reason || `HTTP ${response.status}`);
                }
                if (!keyboardKeysAreCurrent(keys)) {
                    return;
                }
                const labels = keys.map((key) => KEY_LABELS[key]).join(" + ");
                setMessage(`${labels} · ${speed.toFixed(2)} m/s`, "var(--cyan-soft)");
                keyboardIndicator.textContent = `键盘操控：${keys.map((key) => key.toUpperCase()).join(" + ")}`;
                keyboardIndicator.style.color = "var(--cyan-soft)";
            } catch (error) {
                if (!keyboardKeysAreCurrent(keys)) return;
                stopKeyboard(true, true);
                setMessage(error.message || "键盘控制指令发送失败", "var(--red)");
            }
        }

        function beginKeyboardHold(key) {
            if (!vehicleId || !KEY_ACTIONS[key]) return;
            if (activeAction) stopLocal(true);
            keyboardKeys.add(key);
            const action = KEY_ACTIONS[key];
            driveButtons.find((button) => button.dataset.controlAction === action)
                ?.classList.add("is-held");
            sendKeyboardPress();
            if (!keyboardHeartbeat) {
                keyboardHeartbeat = window.setInterval(sendKeyboardPress, 260);
            }
        }

        async function sendPress() {
            if (!activeAction || !vehicleId) return;
            const action = activeAction;
            try {
                const response = await fetch("/api/control/press", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        vehicle_id: vehicleId,
                        action,
                        speed,
                        sequence: nextControlSequence()
                    })
                });
                const result = await response.json().catch(() => ({}));
                if (!response.ok || !result.ok) {
                    throw new Error(result.reason || `HTTP ${response.status}`);
                }
                if (activeAction !== action) return;
                const direction = DIRECTIONS.find((item) => item.action === action);
                setMessage(`${direction?.label || "移动"}中 · ${speed.toFixed(2)} m/s`, "var(--cyan-soft)");
            } catch (error) {
                stopLocal(false);
                setMessage(error.message || "控制指令发送失败", "var(--red)");
            }
        }

        function beginHold(button) {
            if (!vehicleId) return;
            stopKeyboard(true);
            stopLocal(true);
            activeAction = button.dataset.controlAction;
            button.classList.add("is-held");
            sendPress();
            heartbeat = window.setInterval(sendPress, 260);
        }

        function isEditableTarget(target) {
            return Boolean(target?.closest?.(
                "input, textarea, select, [contenteditable='true']"
            ));
        }

        function handleKeyDown(event) {
            if (unmounted) return;
            if (event.ctrlKey || event.altKey || event.metaKey) {
                if (keyboardKeys.size) stopKeyboard(true);
                return;
            }
            if (event.key === " " || event.key === "Escape") {
                if (isEditableTarget(event.target)) {
                    if (event.key === "Escape") {
                        stopLocal(true);
                        stopKeyboard(true);
                    }
                    return;
                }
                event.preventDefault();
                if (!event.repeat) {
                    stopLocal(true);
                    stopKeyboard(true);
                    setMessage("键盘控制已停止", "var(--gold)");
                }
                return;
            }
            if (isEditableTarget(event.target)) return;
            if (activeTab !== "motion") return;
            const key = event.key.toLowerCase();
            if (!KEY_ACTIONS[key]) return;
            event.preventDefault();
            if (event.repeat || keyboardKeys.has(key)) return;
            beginKeyboardHold(key);
        }

        function handleKeyUp(event) {
            const key = event.key.toLowerCase();
            if (!KEY_ACTIONS[key] || !keyboardKeys.has(key)) return;
            event.preventDefault();
            keyboardKeys.delete(key);
            const action = KEY_ACTIONS[key];
            driveButtons.find((button) => button.dataset.controlAction === action)
                ?.classList.remove("is-held");
            if (keyboardKeys.size) {
                sendKeyboardPress();
            } else {
                stopKeyboard(true, true);
            }
        }

        driveButtons.forEach((button) => {
            button.addEventListener("pointerdown", (event) => {
                event.preventDefault();
                button.setPointerCapture?.(event.pointerId);
                beginHold(button);
            });
            button.addEventListener("pointerup", () => stopLocal(true));
            button.addEventListener("pointercancel", () => stopLocal(true));
            button.addEventListener("lostpointercapture", () => stopLocal(true));
        });

        host.querySelector("[data-control-stop]").addEventListener("click", () => {
            stopKeyboard(true);
            stopLocal(true);
            setMessage("已发送停止指令", "var(--gold)");
        });
        speedRange.addEventListener("input", () => setSpeed(speedRange.value));
        speedRange.addEventListener("change", () => setSpeed(speedRange.value));
        speedNumber.addEventListener("change", () => setSpeed(speedNumber.value));
        presetButtons.forEach((button) => {
            button.addEventListener("click", () => setSpeed(button.dataset.speedPreset));
        });
        sideVehicleChangeHandler = (nextVehicleId) => {
            stopLocal(true);
            stopKeyboard(true);
            vehicleId = nextVehicleId;
            setMessage("控制目标已切换；请重新按住方向键");
            gripperStatus.textContent = "READY";
            gripperStatus.style.color = "";
            lastVisualState = null;
            pollState();
            pollVisualPick();
        };

        const gripperLabels = {
            open: "夹爪已张开",
            close: "夹爪已闭合",
            arm_up: "升降臂已抬起",
            arm_down: "升降臂已降下"
        };

        async function sendGripperAction(action, button) {
            if (!vehicleId) return;
            stopLocal(true);
            stopKeyboard(true);
            const targetVehicle = vehicleId;
            gripperButtons.forEach((item) => { item.disabled = true; });
            gripperStatus.textContent = "执行中";
            gripperStatus.style.color = "var(--gold)";
            try {
                const response = await fetch("/api/control/servo", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        vehicle_id: targetVehicle,
                        action
                    })
                });
                const result = await response.json().catch(() => ({}));
                if (!response.ok || !result.ok) {
                    throw new Error(result.reason || `HTTP ${response.status}`);
                }
                gripperStatus.textContent = gripperLabels[action] || "已完成";
                gripperStatus.style.color = "var(--green)";
                setMessage(gripperLabels[action] || "夹取动作已完成", "var(--cyan-soft)");
            } catch (error) {
                gripperStatus.textContent = "执行失败";
                gripperStatus.style.color = "var(--red)";
                setMessage(error.message || "夹取指令发送失败", "var(--red)");
            } finally {
                gripperButtons.forEach((item) => { item.disabled = false; });
            }
        }

        gripperButtons.forEach((button) => {
            button.addEventListener("click", () => {
                sendGripperAction(button.dataset.gripperAction, button);
            });
        });
        visualColor.addEventListener("change", () => {
            postVisual("color", { color: visualColor.value });
        });
        visualEnabled.addEventListener("change", () => {
            lastVisualState = {
                ...(lastVisualState || {}),
                enabled: visualEnabled.checked
            };
            if (visualEnabled.checked) {
                stopLocal(true);
                stopKeyboard(true);
            }
            postVisual("analysis", { enabled: visualEnabled.checked });
        });
        visualActions.forEach((button) => {
            button.addEventListener("click", () => {
                const action = button.dataset.visualAction;
                if (action === "cancel") {
                    postVisual("cancel");
                    return;
                }
                stopLocal(true);
                stopKeyboard(true);
                if (action === "start") {
                    const distance = Math.min(
                        3,
                        Math.max(0.3, Number(visualDistance.value) || 1.5)
                    );
                    visualDistance.value = distance.toFixed(1);
                    postVisual("start", { distance });
                } else {
                    postVisual(action);
                }
            });
        });
        tabButtons.forEach((button) => {
            button.addEventListener("click", () => {
                switchTab(button.dataset.basicTab);
            });
        });

        const globalRelease = () => {
            stopLocal(true);
            stopKeyboard(true);
        };
        const visibilityRelease = () => {
            if (document.visibilityState !== "visible") {
                stopLocal(true);
                stopKeyboard(true);
            }
        };
        window.addEventListener("pointerup", globalRelease);
        window.addEventListener("blur", globalRelease);
        window.addEventListener("keydown", handleKeyDown);
        window.addEventListener("keyup", handleKeyUp);
        document.addEventListener("visibilitychange", visibilityRelease);

        const initialVehicle = currentVehicle() || {};
        applyTelemetry({
            ...initialVehicle,
            connected: Boolean(
                initialVehicle.control_connected ?? initialVehicle.online
            )
        });
        pollState();
        polling = window.setInterval(pollState, 1000);
        pollVisualPick();
        visualPolling = window.setInterval(pollVisualPick, 1000);
        updateVisualControls();
        cleanupCurrentPage = () => {
            unmounted = true;
            stopLocal(true);
            stopKeyboard(true);
            window.clearInterval(polling);
            window.clearInterval(visualPolling);
            window.removeEventListener("pointerup", globalRelease);
            window.removeEventListener("blur", globalRelease);
            window.removeEventListener("keydown", handleKeyDown);
            window.removeEventListener("keyup", handleKeyUp);
            document.removeEventListener("visibilitychange", visibilityRelease);
            sideVehicleChangeHandler = null;
            cleanupCurrentPage = null;
        };
    }

    function unmount() {
        if (cleanupCurrentPage) cleanupCurrentPage();
    }

    const api = window.AppNewPages;
    if (api) {
        api.register("basic_control", { mount, unmount, mountSide, unmountSide });
    }
})();
