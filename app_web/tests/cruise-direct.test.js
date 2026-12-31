"use strict";

// 前端四车巡航直连测试：用本地随机端口 HTTP 服务模拟 1、2 号与 3、4 号后端，
// 不连接任何真实车辆，也不向真实 3、4 号车后端发送启动/停止请求。
const test = require("node:test");
const assert = require("node:assert/strict");
const http = require("node:http");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const ROOT = path.resolve(__dirname, "..", "..");
const WEB_DIR = path.join(ROOT, "app_web", "web");

function startMockServer(handler) {
    const state = { requests: [], server: null, origin: "" };
    const server = http.createServer((req, res) => {
        let body = "";
        req.on("data", (chunk) => { body += chunk; });
        req.on("end", () => {
            const record = { method: req.method, url: req.url, body, headers: req.headers };
            state.requests.push(record);
            Promise.resolve(handler(record)).then((result) => {
                const status = result?.status || 200;
                const payload = result && Object.prototype.hasOwnProperty.call(result, "json")
                    ? result.json : { ok: true };
                const delay = result?.delayMs || 0;
                setTimeout(() => {
                    if (res.writableEnded || res.destroyed) return;
                    res.writeHead(status, { "Content-Type": "application/json" });
                    res.end(payload === null ? "" : JSON.stringify(payload));
                }, delay);
            });
        });
    });
    return new Promise((resolve) => {
        server.listen(0, "127.0.0.1", () => {
            state.server = server;
            state.origin = `http://127.0.0.1:${server.address().port}`;
            resolve(state);
        });
    });
}

function vehicle(number, state = "idle", reason = "", extra = {}) {
    return {
        number,
        vehicle_id: number <= 2 ? `HW-${number}` : `wheeltec-0${number - 2}`,
        name: `${number} 号车`,
        state,
        state_label: state,
        ready: state === "idle" && reason !== "车端未连接",
        started: state === "cruising",
        reason,
        gate: null,
        loop: null,
        ...extra
    };
}

function loadApi(config) {
    const context = vm.createContext({
        window: { AppWebConfig: config },
        console,
        fetch,
        Response,
        URL,
        AbortSignal,
        performance
    });
    const code = fs.readFileSync(path.join(WEB_DIR, "backend-api.js"), "utf8");
    vm.runInContext(code, context, { filename: "backend-api.js" });
    return context.window.AppWebApi;
}

test("backend-config.js 保留原配置并新增独立沙盘后端地址", () => {
    const sandbox = vm.createContext({ window: {} });
    vm.runInContext(fs.readFileSync(path.join(WEB_DIR, "backend-config.js"), "utf8"), sandbox);
    const config = sandbox.window.AppWebConfig;
    assert.equal(config.clawpiBaseUrl, "http://127.0.0.1:8766");
    assert.equal(config.clawpiPoseBaseUrl, "http://192.168.167.158:8768");
    assert.equal(config.legacyBaseUrl, "http://192.168.167.236:8780");
    assert.equal(config.sandboxBaseUrl, "http://127.0.0.1:8767");
    assert.equal(config.violationBaseUrl, "http://127.0.0.1:8767");
});

test("状态查询：并行直连两组并按车号过滤多余占位", async (t) => {
    const m12 = await startMockServer(() => ({
        json: {
            ok: true, state: "idle", speed: 0.25,
            route: { name: "小车路线_4版", length: 12.393, laps: 0 },
            vehicles: [
                vehicle(1, "idle", "待机就绪"),
                vehicle(2, "idle", "距 #51 0.27 m"),
                // 若 1、2 号车后端返回了 3、4 号车占位，也必须被忽略：
                vehicle(3, "idle", "旧车巡航后端待接入"),
                vehicle(4, "idle", "旧车巡航后端待接入")
            ]
        }
    }));
    const m34 = await startMockServer(() => ({
        json: {
            ok: true, state: "idle", speed: null,
            vehicles: [
                vehicle(3, "idle", "待机就绪"),
                vehicle(4, "idle", "车端未连接")
            ]
        }
    }));
    t.after(() => { m12.server.close(); m34.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    const res = await api.getFleetCruiseState();
    assert.equal(res.status, 200);
    assert.equal(res.ok, true);
    const data = await res.json();
    assert.equal(data.state, "idle");
    assert.equal(data.speed, 0.25);
    assert.deepEqual(Array.from(data.vehicles.map((v) => v.number)), [1, 2, 3, 4]);
    assert.equal(data.vehicles[1].reason, "距 #51 0.27 m");
    assert.equal(data.vehicles[2].reason, "待机就绪");
    assert.equal(data.vehicles[3].reason, "车端未连接");
    assert.equal(data.route.name, "小车路线_4版");
    assert.equal(m12.requests.length, 1);
    assert.equal(m34.requests.length, 1);
});

test("状态查询：overall 只按合并后四车真实状态推导，不受组 top-level state 干扰", async (t) => {
    let state34 = "cruising";
    const m12 = await startMockServer(() => ({
        json: {
            ok: true, state: "idle", speed: 0.2,
            vehicles: [vehicle(1, "cruising", "巡航中"), vehicle(2, "cruising", "巡航中")]
        }
    }));
    const m34 = await startMockServer(() => ({
        json: {
            ok: true, state: "idle", speed: null,
            vehicles: state34 === "cruising"
                ? [vehicle(3, "cruising", "巡航中"), vehicle(4, "idle", "待机")]
                : [vehicle(3, "stopping", "正在停止"), vehicle(4, "stopping", "正在停止")]
        }
    }));
    t.after(() => { m12.server.close(); m34.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    let data = await (await api.getFleetCruiseState()).json();
    assert.equal(data.state, "cruising");
    assert.equal(data.speed, 0.2);

    state34 = "stopping";
    data = await (await api.getFleetCruiseState()).json();
    assert.equal(data.state, "stopping");
});

test("启动：前端直发两组，共用同一 request_id 保证幂等，合并受理提示", async (t) => {
    const m12 = await startMockServer((req) => {
        const body = JSON.parse(req.body || "{}");
        return {
            status: 202,
            json: {
                ok: true, state: "accepted", request_id: body.request_id, speed: body.speed,
                reason: "1、2 号车巡航启动请求已受理（0.20 m/s）",
                vehicles: [vehicle(1, "connecting"), vehicle(2, "connecting")]
            }
        };
    });
    const m34 = await startMockServer((req) => {
        const body = JSON.parse(req.body || "{}");
        return {
            status: 202,
            json: {
                ok: true, state: "accepted", request_id: body.request_id, speed: body.speed,
                reason: "3、4 号车巡航启动请求已受理",
                vehicles: [vehicle(3, "connecting"), vehicle(4, "connecting")]
            }
        };
    });
    t.after(() => { m12.server.close(); m34.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    const res = await api.startFleetCruise("req-123", 0.2);
    assert.equal(res.status, 202);
    assert.equal(res.ok, true);
    const data = await res.json();
    assert.equal(data.ok, true);
    assert.match(data.reason, /1、2 号车/);
    assert.match(data.reason, /3、4 号车/);
    assert.equal(data.vehicles.length, 4);

    const startReq12 = m12.requests.filter((r) => r.url === "/api/fleet/cruise/start");
    const startReq34 = m34.requests.filter((r) => r.url === "/api/fleet/cruise/start");
    assert.equal(startReq12.length, 1);
    assert.equal(startReq34.length, 1);
    assert.equal(startReq12[0].headers["content-type"], "application/json");
    assert.deepEqual(JSON.parse(startReq12[0].body), { request_id: "req-123", speed: 0.2 });
    assert.deepEqual(JSON.parse(startReq34[0].body), { request_id: "req-123", speed: 0.2 });
});

test("启动：部分组受理部分组 409 拒绝时，提示中写明未受理车号与原因", async (t) => {
    const m12 = await startMockServer(() => ({
        status: 202,
        json: {
            ok: true, state: "accepted", reason: "1、2 号车启动请求已受理",
            vehicles: [vehicle(1, "connecting"), vehicle(2, "connecting")]
        }
    }));
    const m34 = await startMockServer(() => ({
        status: 409,
        json: {
            ok: false, state: "blocked", reason: "四车巡航未启动",
            vehicles: [
                { ...vehicle(3, "idle", "巡航任务已在运行"), accepted: false },
                { ...vehicle(4, "idle", "车端未连接"), accepted: false }
            ]
        }
    }));
    t.after(() => { m12.server.close(); m34.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    const res = await api.startFleetCruise("req-partial", 0.15);
    assert.equal(res.status, 202);
    const data = await res.json();
    assert.equal(data.ok, true);
    assert.match(data.reason, /1、2 号车启动请求已受理/);
    assert.match(data.reason, /3 号车巡航任务已在运行/);
    assert.match(data.reason, /4 号车车端未连接/);
    assert.equal(data.vehicles.length, 4);
});

test("启动：两组全部拒绝时返回 409 并保留逐车原因供弹窗 toast 拼接", async (t) => {
    const m12 = await startMockServer(() => ({
        status: 409,
        json: { ok: false, state: "blocked", reason: "四车巡航未启动", vehicles: [vehicle(1, "idle", "起点偏差过大"), vehicle(2, "idle", "起点偏差过大")] }
    }));
    const m34 = await startMockServer(() => ({
        status: 409,
        json: { ok: false, state: "blocked", reason: "四车巡航未启动", vehicles: [vehicle(3, "idle", "车端未连接"), vehicle(4, "idle", "车端未连接")] }
    }));
    t.after(() => { m12.server.close(); m34.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    const res = await api.startFleetCruise("req-fail", 0.25);
    assert.equal(res.status, 409);
    assert.equal(res.ok, false);
    const data = await res.json();
    assert.equal(data.ok, false);
    assert.equal(data.vehicles[0].reason, "起点偏差过大");
    assert.equal(data.vehicles[2].reason, "车端未连接");
});

test("容错：3、4 号后端不可达时，不拖死 1、2 号车的状态/启动/停止，并提示未连接", async (t) => {
    // 先取一个空闲端口再关掉，确保连接立即被拒（ECONNREFUSED）。
    const closed = await startMockServer(() => ({}));
    const deadOrigin = closed.origin;
    closed.server.close();
    await new Promise((resolve) => closed.server.once("close", resolve));

    const m12 = await startMockServer((req) => {
        if (req.url === "/api/fleet/cruise/stop") {
            return { json: { ok: true, state: "stopping", reason: "已下发停止指令", vehicles: [vehicle(1, "stopping"), vehicle(2, "stopping")] } };
        }
        if (req.url === "/api/fleet/cruise/start") {
            return { status: 202, json: { ok: true, state: "accepted", reason: "1、2 号车启动已受理", vehicles: [vehicle(1, "connecting"), vehicle(2, "connecting")] } };
        }
        return { json: { ok: true, state: "idle", speed: 0.25, vehicles: [vehicle(1), vehicle(2)] } };
    });
    t.after(() => { m12.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: deadOrigin });

    const stateRes = await api.getFleetCruiseState();
    assert.equal(stateRes.status, 200);
    const stateData = await stateRes.json();
    assert.equal(stateData.vehicles.length, 4);
    assert.equal(stateData.vehicles[0].ready, true);
    assert.match(stateData.vehicles[2].reason, /3、4 号车后端未连接/);
    assert.equal(stateData.state, "idle");

    const startData = await (await api.startFleetCruise("req-dead34", 0.25)).json();
    assert.equal(startData.ok, true);
    assert.match(startData.reason, /1、2 号车启动请求已受理/);
    assert.match(startData.reason, /未受理/);
    assert.equal(m12.requests.filter((r) => r.url.endsWith("/start")).length, 1);

    const stopRes = await api.stopFleetCruise();
    assert.equal(stopRes.status, 200);
    const stopData = await stopRes.json();
    assert.equal(stopData.ok, true);
    assert.match(stopData.reason, /已下发停止指令/);
    assert.match(stopData.reason, /停止未确认/);
    assert.equal(m12.requests.filter((r) => r.url.endsWith("/stop")).length, 1);
});

test("容错：两组状态接口都不可用时返回 503（两组都 404 时返回 404）", async (t) => {
    const m12 = await startMockServer(() => ({ status: 404, json: { error: "not found" } }));
    const m34 = await startMockServer(() => ({ status: 404, json: { error: "not found" } }));
    t.after(() => { m12.server.close(); m34.server.close(); });

    const api404 = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    assert.equal((await api404.getFleetCruiseState()).status, 404);

    m34.server.close();
    await new Promise((resolve) => m34.server.once("close", resolve));
    assert.equal((await api404.getFleetCruiseState()).status, 503);
});

test("兼容：legacyBaseUrl 为空时仅请求 1、2 号后端，3、4 号显示待接入占位", async (t) => {
    const m12 = await startMockServer((req) => ({
        status: req.url.endsWith("/start") ? 202 : 200,
        json: {
            ok: true, state: "idle", speed: 0.25,
            vehicles: [vehicle(1), vehicle(2), vehicle(3, "idle", "旧车巡航后端待接入")]
        }
    }));
    t.after(() => { m12.server.close(); });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: "" });
    const res = await api.getFleetCruiseState();
    assert.equal(res.status, 200);
    const data = await res.json();
    assert.deepEqual(Array.from(data.vehicles.map((v) => v.number)), [1, 2, 3, 4]);
    assert.equal(data.vehicles[2].reason, "旧车巡航后端待接入");
    assert.equal(data.vehicles[3].reason, "旧车巡航后端待接入");

    const startRes = await api.startFleetCruise("req-no-legacy", 0.2);
    assert.equal(startRes.status, 202);
    assert.equal((await startRes.json()).ok, true);
});

test("性能与隔离：3、4 号状态接口响应慢（超时 1200ms）不会拖慢或污染 1、2 号状态", async (t) => {
    const m12 = await startMockServer(() => ({
        json: { ok: true, state: "idle", speed: 0.25, vehicles: [vehicle(1), vehicle(2)] }
    }));
    const m34 = await startMockServer(() => ({
        delayMs: 2500,
        json: { ok: true, state: "cruising", vehicles: [vehicle(3, "cruising"), vehicle(4, "cruising")] }
    }));
    t.after(() => {
        m12.server.closeAllConnections?.();
        m34.server.closeAllConnections?.();
        m12.server.close();
        m34.server.close();
    });

    const api = loadApi({ clawpiBaseUrl: m12.origin, legacyBaseUrl: m34.origin });
    const startedAt = performance.now();
    const data = await (await api.getFleetCruiseState()).json();
    const elapsed = performance.now() - startedAt;
    assert.ok(elapsed < 1900, `expected timeout isolation under 1900ms, got ${elapsed}ms`);
    assert.equal(data.state, "idle");
    assert.equal(data.vehicles[0].state, "idle");
    assert.match(data.vehicles[2].reason, /3、4 号车后端连接超时/);
});
