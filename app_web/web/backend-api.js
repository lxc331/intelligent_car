(function () {
    "use strict";

    function backendOrigin(value) {
        if (!value) return null;
        try {
            const url = new URL(value);
            if (["http:", "https:"].includes(url.protocol) && !url.username && !url.password
                && url.pathname === "/" && !url.search && !url.hash) {
                return url.origin;
            }
        } catch {
            // A bad address in one group must not prevent loading the other.
        }
        console.warn("车辆后端地址需要为 HTTP 或 HTTPS 来源");
        return null;
    }

    const config = window.AppWebConfig;
    // 1、2 号车后端（app/）与 3、4 号车后端（wheeltec/）对等直连：
    // 两组都只需提供 /api/fleet、/api/fleet/poses、/api/fleet/cruise/*、/api/camera/stream 等车辆接口。
    const backends = [
        { name: "app", origin: backendOrigin(config.clawpiBaseUrl), numbers: [1, 2] },
        { name: "wheeltec", origin: backendOrigin(config.legacyBaseUrl), numbers: [3, 4] }
    ];
    // 沙盘后端（app_sandbox/）：沙盘地图、灯态与违章抓拍，独立于车辆后端。
    // sandboxBaseUrl 未配置时兼容旧的 violationBaseUrl。
    const sandboxOrigin = backendOrigin(config.sandboxBaseUrl)
        || backendOrigin(config.violationBaseUrl);
    let vehicleOrigins = new Map();
    let fleetRequest = 0;

    function endpoint(origin, path, query = {}) {
        if (!origin) throw new Error("车辆后端未配置");
        const url = new URL(path, origin);
        for (const [name, value] of Object.entries(query)) {
            url.searchParams.set(name, value);
        }
        return url.href;
    }

    function read(url, timeout = 5000) {
        return fetch(url, { cache: "no-store", signal: AbortSignal.timeout(timeout) });
    }

    async function readFleet(backend) {
        if (!backend.origin) return null;
        try {
            const response = await read(endpoint(backend.origin, "/api/fleet"), 2500);
            if (!response.ok) return null;
            const fleet = await response.json();
            if (!Array.isArray(fleet?.vehicles)) return null;
            const numbers = new Set();
            for (const vehicle of fleet.vehicles) {
                if (!vehicle || !backend.numbers.includes(vehicle.number) || numbers.has(vehicle.number)
                    || typeof vehicle.id !== "string" || !/^[A-Za-z0-9_.:-]+$/.test(vehicle.id)
                    || vehicle.id === "all") {
                    return null;
                }
                numbers.add(vehicle.number);
            }
            return fleet;
        } catch {
            return null;
        }
    }

    async function loadFleets() {
        const request = ++fleetRequest;
        const fleets = await Promise.all(backends.map(async (backend) => ({
            ...backend,
            snapshot: await readFleet(backend)
        })));
        const counts = new Map();
        for (const { snapshot } of fleets) {
            for (const { id } of snapshot?.vehicles || []) {
                counts.set(id, (counts.get(id) || 0) + 1);
            }
        }
        const owners = new Map();
        for (const { origin, snapshot } of fleets) {
            if (!snapshot) continue;
            snapshot.vehicles = snapshot.vehicles.filter(({ id }) => counts.get(id) === 1);
            for (const { id, number } of snapshot.vehicles) owners.set(id, { origin, number });
        }
        if (request === fleetRequest) vehicleOrigins = owners;
        return fleets;
    }

    function vehicleOrigin(vehicleId) {
        const origin = vehicleOrigins.get(vehicleId)?.origin;
        if (!origin) throw new Error("车辆尚未接入，或所属后端未连接");
        return origin;
    }

    function vehicleUrl(path, vehicleId, query = {}) {
        return endpoint(vehicleOrigin(vehicleId), path, { ...query, vehicle_id: vehicleId });
    }

    async function getVehicle(path, vehicleId, query) {
        return read(vehicleUrl(path, vehicleId, query));
    }

    async function postVehicle(path, vehicleId, fields = {}, { keepalive = false } = {}) {
        return fetch(endpoint(vehicleOrigin(vehicleId), path), {
            method: "POST",
            // Stop requests can be sent during page exit without waiting for a preflight.
            headers: { "Content-Type": keepalive ? "text/plain;charset=UTF-8" : "application/json" },
            body: JSON.stringify({ ...fields, vehicle_id: vehicleId }),
            keepalive
        });
    }

    async function getSandbox(path) {
        if (!sandboxOrigin) throw new Error("沙盘后端未配置");
        return read(endpoint(sandboxOrigin, path));
    }

    // 1、2 号车位姿可选独立只读来源：clawpiPoseBaseUrl 只提供位姿相关接口；
    // 留空时由 clawpiBaseUrl（1、2 号车后端）提供。车辆归属仍来自各自后端的 /api/fleet。
    const poseSources = [
        {
            name: "app",
            origin: backendOrigin(config.clawpiPoseBaseUrl) || backends[0].origin,
            ownerOrigin: backends[0].origin,
            numbers: [1, 2]
        },
        {
            name: "wheeltec",
            origin: backends[1].origin,
            ownerOrigin: backends[1].origin,
            numbers: [3, 4]
        }
    ];

    function sourceMeta(source) {
        return {
            ownerOrigin: source.ownerOrigin,
            numbers: source.numbers,
            dedicatedPoseSource: source.origin !== source.ownerOrigin
        };
    }

    // 轮询与 SSE 共用同一位姿快照过滤：按 /api/fleet 的车号归属补全 number，
    // 严格只采信本组车号、丢弃重复 vehicle_id 与不规范条目，避免串组或重复定位。
    function sanitizePoseSnapshot(data, meta) {
        if (!data || !Array.isArray(data.vehicles)) return null;
        const { ownerOrigin, numbers, dedicatedPoseSource } = meta;
        const counts = new Map();
        for (const pose of data.vehicles) {
            if (pose) counts.set(pose.vehicle_id, (counts.get(pose.vehicle_id) || 0) + 1);
        }
        const vehicles = data.vehicles.flatMap((pose) => {
            if (!pose || typeof pose.vehicle_id !== "string") return [];
            if (counts.get(pose.vehicle_id) !== 1) return [];
            const owner = vehicleOrigins.get(pose.vehicle_id);
            if (owner) {
                const belongs = numbers.includes(owner.number)
                    && (dedicatedPoseSource || owner.origin === ownerOrigin);
                return belongs ? [{ ...pose, number: owner.number }] : [];
            }
            // 专用只读位姿源在车辆档案尚未加载完成时的兜底：仅接受条目自带的本组车号
            if (dedicatedPoseSource && numbers.includes(pose.number)) {
                return [{ ...pose, number: pose.number }];
            }
            return [];
        });
        return { ...data, vehicles };
    }

    // 两组车辆后端各自提供（或经专用只读来源提供）本组车辆的实时位姿（GET /api/fleet/poses），
    // 先由 /api/fleet 确认车辆归属，再严格按车号过滤。onlyGroups 可限定只轮询仍在走轮询的组。
    async function loadFleetPoses(onUpdate, onlyGroups = null) {
        const groups = onlyGroups
            ? poseSources.filter((source) => onlyGroups.includes(source.name))
            : poseSources;
        await Promise.all(groups.map(async (source) => {
            const { name, origin, ownerOrigin, numbers } = source;
            const start = performance.now();
            let snapshot = null;
            const meta = sourceMeta(source);
            const groupDiscovered = Array.from(vehicleOrigins.values()).some((owner) =>
                owner.origin === ownerOrigin && numbers.includes(owner.number));
            if (origin && (meta.dedicatedPoseSource || groupDiscovered)) {
                try {
                    const response = await read(endpoint(origin, "/api/fleet/poses"), 1000);
                    if (response.ok) {
                        const data = await response.json();
                        const sanitized = sanitizePoseSnapshot(data, meta);
                        if (sanitized) snapshot = sanitized;
                    }
                } catch {
                    // Each backend loses only its own markers.
                }
            }
            onUpdate(name, snapshot, performance.now() - start);
        }));
    }

    // 实时位姿 SSE（GET /api/fleet/poses/stream，与轮询载荷完全一致）：每组后端各自提供。
    // 页面按组优先连接 SSE，upstream 未实现/连接失败/流中断时自动回退到自适应轮询。
    function getPoseStreams() {
        return poseSources.map((source) => ({
            name: source.name,
            origin: source.origin,
            ownerOrigin: source.ownerOrigin,
            numbers: source.numbers.slice(),
            dedicatedPoseSource: source.origin !== source.ownerOrigin,
            url: source.origin ? endpoint(source.origin, "/api/fleet/poses/stream") : null
        }));
    }

    function openPoseStream(name, handlers = {}) {
        const source = poseSources.find((item) => item.name === name);
        const EventSourceCtor = typeof EventSource === "function" ? EventSource : null;
        if (!source?.origin || !EventSourceCtor) return null;
        const meta = sourceMeta(source);
        const stream = new EventSourceCtor(endpoint(source.origin, "/api/fleet/poses/stream"));
        let closed = false;
        stream.onopen = () => {
            if (!closed) handlers.onOpen?.();
        };
        stream.onerror = () => {
            if (!closed) handlers.onError?.();
        };
        stream.onmessage = (event) => {
            if (closed) return;
            let data;
            try {
                data = JSON.parse(event.data);
            } catch {
                return;
            }
            const snapshot = sanitizePoseSnapshot(data, meta);
            if (snapshot) handlers.onMessage?.(name, snapshot);
        };
        return {
            url: stream.url,
            close() {
                if (closed) return;
                closed = true;
                stream.onopen = null;
                stream.onmessage = null;
                stream.onerror = null;
                stream.close();
            }
        };
    }

    // 巡航直连接口：1、2 号车走 backends[0]（clawpiBaseUrl，app/ 后端），3、4 号车走 backends[1]
    // （legacyBaseUrl，wheeltec/ 后端），前端并行直连、合并结果。两组启动共用同一个 request_id
    // 保证各自幂等。
    const CRUISE_STATE_TIMEOUT_MS = 1200; // 小于 app.js 的 1500ms 轮询周期，避免慢后端堆积请求
    const CRUISE_ACTION_TIMEOUT_MS = 6000;
    const STARTING_STATES = ["connecting", "starting", "localizing", "launching"];
    const STATE_LABELS = {
        idle: "待机", connecting: "连接车端", starting: "启动导航", localizing: "定位标定",
        launching: "下发路线", cruising: "巡航中", stopping: "正在停止", stopped: "已停止", failed: "启动失败"
    };
    const BACKEND_SHORT_LABELS = { app: "1、2 号车", wheeltec: "3、4 号车" };

    function jsonResponse(payload, status) {
        return new Response(JSON.stringify(payload), {
            status,
            headers: { "Content-Type": "application/json" }
        });
    }

    function cleanReason(value, fallback = "") {
        return String(value || fallback || "").trim().replace(/[。；\s]+$/u, "");
    }

    function placeholderVehicle(number, reason) {
        return {
            number,
            vehicle_id: null,
            name: `${number} 号车`,
            state: "idle",
            state_label: STATE_LABELS.idle,
            ready: false,
            started: false,
            accepted: false,
            reason,
            gate: null,
            loop: null
        };
    }

    // 只提取属于该后端负责车号（[1,2] 或 [3,4]）的车辆条目：
    // 两个后端各自只应返回本组车辆，这里仍按车号过滤，保证车辆状态与指令不串组。
    function groupVehiclesByNumber(payload, group) {
        const map = new Map();
        const list = payload && Array.isArray(payload.vehicles) ? payload.vehicles : [];
        for (const item of list) {
            if (!item || typeof item !== "object") continue;
            const number = Number(item.number);
            if (!group.numbers.includes(number) || map.has(number)) continue;
            map.set(number, { ...item, number });
        }
        return map;
    }

    function fillGroupVehicles(group, byNumber, fallbackReason) {
        return group.numbers.map((number) => {
            const found = byNumber.get(number);
            if (!found) return placeholderVehicle(number, cleanReason(fallbackReason, "未返回车辆状态"));
            if (typeof found.state !== "string" || !found.state) found.state = "idle";
            if (!found.state_label) found.state_label = STATE_LABELS[found.state] || found.state;
            return found;
        });
    }

    function overallFromVehicles(entries) {
        const states = entries.map((item) => item.state);
        if (states.includes("stopping")) return "stopping";
        if (states.some((state) => STARTING_STATES.includes(state))) return "starting";
        if (states.includes("cruising")) return "cruising";
        return "idle";
    }

    function httpFailureReason(group, status, timedOut) {
        const label = BACKEND_SHORT_LABELS[group.name] || group.name;
        if (timedOut) return `${label}后端连接超时`;
        if (status === 404) return `${label}后端未提供巡航接口`;
        if (status) return `${label}后端返回异常（HTTP ${status}）`;
        return `${label}后端未连接`;
    }

    async function postCruiseJson(group, path, body, timeoutMs) {
        let response;
        try {
            response = await fetch(endpoint(group.origin, path), {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify(body),
                signal: AbortSignal.timeout(timeoutMs)
            });
        } catch (error) {
            const timedOut = error && (error.name === "TimeoutError" || error.name === "AbortError");
            return { ok: false, status: 0, payload: null, timedOut: Boolean(timedOut) };
        }
        let payload = null;
        try {
            payload = await response.json();
        } catch {
            payload = null;
        }
        return { ok: response.ok, status: response.status, payload, timedOut: false };
    }

    async function getFleetCruiseState() {
        const results = await Promise.all(backends.map(async (group) => {
            const label = BACKEND_SHORT_LABELS[group.name] || group.name;
            if (!group.origin) {
                const reason = group.name === "wheeltec" ? "旧车巡航后端待接入" : `${label}后端未配置`;
                return { group, ok: false, configured: false, status: 0,
                    entries: group.numbers.map((number) => placeholderVehicle(number, reason)),
                    payload: null, errorReason: reason };
            }
            let response;
            try {
                response = await read(endpoint(group.origin, "/api/fleet/cruise/state"),
                    CRUISE_STATE_TIMEOUT_MS);
            } catch (error) {
                const timedOut = error && (error.name === "TimeoutError" || error.name === "AbortError");
                const reason = httpFailureReason(group, 0, timedOut);
                return { group, ok: false, configured: true, status: 0,
                    entries: group.numbers.map((number) => placeholderVehicle(number, reason)),
                    payload: null, errorReason: reason };
            }
            let payload = null;
            try {
                payload = await response.json();
            } catch {
                payload = null;
            }
            if (response.ok && payload && Array.isArray(payload.vehicles)) {
                return { group, ok: true, configured: true, status: response.status,
                    entries: fillGroupVehicles(group, groupVehiclesByNumber(payload, group), `${label}未返回状态`),
                    payload, errorReason: "" };
            }
            const reason = httpFailureReason(group, response.status, false);
            return { group, ok: false, configured: true, status: response.status,
                entries: group.numbers.map((number) => placeholderVehicle(number, reason)),
                payload, errorReason: reason };
        }));

        const vehicles = results.flatMap((item) => item.entries)
            .sort((a, b) => a.number - b.number);
        const anyOk = results.some((item) => item.ok);
        if (!anyOk) {
            const all404 = results.every((item) => item.configured && item.status === 404);
            return jsonResponse({ ok: false, state: "idle", vehicles }, all404 ? 404 : 503);
        }

        const overall = overallFromVehicles(vehicles);
        const activeResults = results.filter((item) => item.ok);
        const positiveSpeed = (item) => {
            const value = item.payload && item.payload.speed;
            return typeof value === "number" && Number.isFinite(value) && value > 0 ? value : null;
        };
        const busyGroup = activeResults.find((item) =>
            overall !== "idle" && overallFromVehicles(item.entries) !== "idle" && positiveSpeed(item) !== null);
        const speedItem = busyGroup || activeResults.find((item) => positiveSpeed(item) !== null);
        const speed = speedItem ? positiveSpeed(speedItem) : null;
        const route = (results.find((item) => item.group.name === "app" && item.ok
            && item.payload && item.payload.route)?.payload.route)
            || (activeResults.find((item) => item.payload && item.payload.route)?.payload.route)
            || null;

        return jsonResponse({
            ok: true,
            state: overall,
            speed,
            route,
            vehicles
        }, 200);
    }

    function summarizeVehiclesReason(entries, fallback) {
        const reasons = new Map();
        for (const item of entries) {
            const reason = cleanReason(item.reason, fallback || "未受理");
            if (!reasons.has(reason)) reasons.set(reason, []);
            reasons.get(reason).push(item.number);
        }
        const details = Array.from(reasons, ([reason, numbers]) => `${numbers.join("、")} 号车${reason}`);
        return details.join("，") || fallback || "未受理";
    }

    async function startFleetCruise(requestId, speed) {
        const results = await Promise.all(backends.map(async (group) => {
            const label = BACKEND_SHORT_LABELS[group.name] || group.name;
            if (!group.origin) {
                const reason = group.name === "wheeltec" ? "旧车巡航后端待接入" : `${label}后端未配置`;
                return { group, accepted: false, status: 0, payload: null,
                    entries: group.numbers.map((number) => ({
                        ...placeholderVehicle(number, reason), accepted: false
                    })) };
            }
            const outcome = await postCruiseJson(group, "/api/fleet/cruise/start",
                { request_id: requestId, speed }, CRUISE_ACTION_TIMEOUT_MS);
            const { payload } = outcome;
            const accepted = outcome.ok && Boolean(payload && payload.ok);
            let entries;
            if (payload && Array.isArray(payload.vehicles)) {
                const byNumber = groupVehiclesByNumber(payload, group);
                entries = fillGroupVehicles(group, byNumber,
                    cleanReason(payload.reason, accepted ? "启动请求已受理" : "未受理"));
            } else {
                const reason = outcome.timedOut || !outcome.status
                    ? "启动请求未确认（后端超时或连接失败）"
                    : httpFailureReason(group, outcome.status, false);
                entries = group.numbers.map((number) => ({
                    ...placeholderVehicle(number, reason), accepted: false
                }));
            }
            return { group, accepted, status: outcome.status, payload, entries };
        }));

        const vehicles = results.flatMap((item) => item.entries)
            .sort((a, b) => a.number - b.number);
        const acceptedResults = results.filter((item) => item.accepted);
        const rejectedResults = results.filter((item) => !item.accepted);

        if (acceptedResults.length === 0) {
            const all404 = results.every((item) => item.status === 404);
            return jsonResponse({
                ok: false,
                state: "blocked",
                reason: "四车巡航未启动",
                vehicles
            }, all404 ? 404 : 409);
        }

        const groupReason = (item) => cleanReason(item.payload && item.payload.reason,
            `${BACKEND_SHORT_LABELS[item.group.name]}启动请求已受理`);
        let reason;
        if (rejectedResults.length === 0) {
            reason = acceptedResults.map(groupReason).join("；");
        } else {
            const okText = acceptedResults
                .map((item) => BACKEND_SHORT_LABELS[item.group.name]).join("、");
            const failText = rejectedResults.map((item) => {
                const fallback = item.payload ? cleanReason(item.payload.reason) : "";
                return summarizeVehiclesReason(item.entries, fallback);
            }).join("；");
            reason = `${okText}启动请求已受理；未受理：${failText}`;
        }

        return jsonResponse({
            ok: true,
            state: "accepted",
            request_id: requestId,
            speed,
            reason,
            route: (acceptedResults[0].payload && acceptedResults[0].payload.route) || null,
            vehicles
        }, 202);
    }

    async function stopFleetCruise() {
        const results = await Promise.all(backends.map(async (group) => {
            if (!group.origin) {
                return { group, ok: false, skipped: true, payload: null, entries: [] };
            }
            const outcome = await postCruiseJson(group, "/api/fleet/cruise/stop", {},
                CRUISE_ACTION_TIMEOUT_MS);
            const { payload } = outcome;
            const ok = outcome.ok && Boolean(payload) && payload.ok !== false;
            const entries = fillGroupVehicles(group, groupVehiclesByNumber(payload, group),
                ok ? "已下发停止指令" : cleanReason(payload && payload.reason, "停止请求未确认"));
            return { group, ok, skipped: false, status: outcome.status, payload, entries };
        }));

        const activeResults = results.filter((item) => !item.skipped);
        const okResults = activeResults.filter((item) => item.ok);
        const failResults = activeResults.filter((item) => !item.ok);
        const allEntries = results.flatMap((item) => item.entries)
            .sort((a, b) => a.number - b.number);

        if (okResults.length === 0) {
            const all404 = activeResults.length > 0 && activeResults.every((item) => item.status === 404);
            return jsonResponse({
                ok: false,
                state: "idle",
                reason: "停止巡航请求未确认：" + activeResults.map((item) => {
                    const label = BACKEND_SHORT_LABELS[item.group.name] || item.group.name;
                    return `${label}（${summarizeVehiclesReason(item.entries, "后端未连接")}）`;
                }).join("；"),
                vehicles: allEntries
            }, all404 ? 404 : 503);
        }

        let reason;
        if (failResults.length === 0) {
            const reasons = Array.from(new Set(okResults
                .map((item) => cleanReason(item.payload && item.payload.reason, "已下发停止指令"))));
            reason = reasons.join("；") || "已下发停止指令";
        } else {
            const failText = failResults.map((item) => {
                const label = BACKEND_SHORT_LABELS[item.group.name] || item.group.name;
                return `${label}（${summarizeVehiclesReason(item.entries, "停止未确认，请检查车辆")}）`;
            }).join("；");
            reason = `${okResults.map((item) => BACKEND_SHORT_LABELS[item.group.name]).join("、")}已下发停止指令；`
                + `停止未确认：${failText}`;
        }

        return jsonResponse({
            ok: true,
            state: overallFromVehicles(allEntries),
            reason,
            vehicles: allEntries
        }, 200);
    }

    async function shutdownVehicle(vehicleId) {
        return fetch(endpoint(vehicleOrigin(vehicleId), "/api/vehicle/shutdown"), {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ vehicle_id: vehicleId }),
            signal: AbortSignal.timeout(25000)
        });
    }

    window.AppWebApi = Object.freeze({
        loadFleets, loadFleetPoses, getPoseStreams, openPoseStream, vehicleUrl, getVehicle, postVehicle, getSandbox,
        startFleetCruise, stopFleetCruise, getFleetCruiseState, shutdownVehicle
    });
})();
