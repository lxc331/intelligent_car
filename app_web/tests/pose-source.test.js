"use strict";

// 直连架构测试：1、2 号车后端（app/）与 3、4 号车后端（wheeltec/）对等直连拉取车队与位姿，
// 沙盘接口（地图/状态）单独走 sandboxBaseUrl（app_sandbox/）。
// 仅使用本地 127.0.0.1 随机端口模拟服务，不访问真实车辆与现场后端。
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
        const record = { method: req.method, url: req.url, headers: req.headers };
        state.requests.push(record);
        Promise.resolve(handler(record)).then((result) => {
            const status = result?.status || 200;
            const payload = result && Object.prototype.hasOwnProperty.call(result, "json")
                ? result.json : { ok: true };
            if (res.writableEnded || res.destroyed) return;
            res.writeHead(status, { "Content-Type": "application/json" });
            res.end(payload === null ? "" : JSON.stringify(payload));
        }).catch((err) => {
            if (!res.writableEnded && !res.destroyed) {
                res.writeHead(500, { "Content-Type": "application/json" });
                res.end(JSON.stringify({ error: String(err) }));
            }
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

function closeServer(state) {
    return new Promise((resolve) => state.server.close(() => resolve()));
}

function fleetVehicle(id, number, online = true) {
    return { id, number, name: `${number} 号车`, online };
}

function loadApi(config, extras = {}) {
    const context = vm.createContext({
        window: { AppWebConfig: config },
        console,
        fetch,
        Response,
        URL,
        AbortSignal,
        performance,
        ...extras
    });
    const code = fs.readFileSync(path.join(WEB_DIR, "backend-api.js"), "utf8");
    vm.runInContext(code, context, { filename: "backend-api.js" });
    return context.window.AppWebApi;
}

function projectConfig(overrides = {}) {
    return {
        clawpiBaseUrl: "http://127.0.0.1:1",
        clawpiPoseBaseUrl: "",
        legacyBaseUrl: "http://127.0.0.1:2",
        sandboxBaseUrl: "http://127.0.0.1:3",
        violationBaseUrl: "",
        ...overrides
    };
}

test("backend-config.js 保留原配置项（含 1、2 号车位姿来源与违章地址）", () => {
    const sandbox = vm.createContext({ window: {} });
    vm.runInContext(fs.readFileSync(path.join(WEB_DIR, "backend-config.js"), "utf8"), sandbox);
    const cfg = sandbox.window.AppWebConfig;
    assert.equal(cfg.clawpiBaseUrl, "http://192.168.167.158:8766");
    assert.equal(cfg.clawpiPoseBaseUrl, "");
    assert.equal(cfg.legacyBaseUrl, "http://192.168.167.236:8780");
    assert.equal(cfg.sandboxBaseUrl, "http://127.0.0.1:8767");
    assert.equal(cfg.violationBaseUrl, "http://127.0.0.1:8767");
});

test("配置了 clawpiPoseBaseUrl 时 1、2 号车位姿走该专用只读来源，其余接口仍走各自后端", async (t) => {
    const app12 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") {
            return { json: { vehicles: [fleetVehicle("HW-1", 1), fleetVehicle("HW-2", 2)] } };
        }
        return { status: 404, json: { error: "not found" } };
    });
    const pose12 = await startMockServer(({ url }) => {
        if (url === "/api/fleet/poses") {
            return {
                json: {
                    project_id: "p-test", frame_id: "map",
                    vehicles: [{ vehicle_id: "HW-1", x: 1.5, y: -0.2, yaw: 0.8, age_ms: 50 }]
                }
            };
        }
        return { status: 404, json: { error: "仅提供只读位姿" } };
    });
    const wheeltec34 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") {
            return { json: { vehicles: [fleetVehicle("wheeltec-01", 3)] } };
        }
        if (url === "/api/fleet/poses") {
            return { json: { project_id: "p-test", frame_id: "map", vehicles: [] } };
        }
        return { status: 404, json: {} };
    });
    const sandbox = await startMockServer(({ url }) => {
        if (url === "/api/sandbox/map") return { json: { project_id: "p-test", nodes: [], edges: [] } };
        return { status: 404, json: {} };
    });
    t.after(async () => {
        await Promise.all([closeServer(app12), closeServer(pose12), closeServer(wheeltec34), closeServer(sandbox)]);
    });

    const api = loadApi(projectConfig({
        clawpiBaseUrl: app12.origin,
        clawpiPoseBaseUrl: pose12.origin,
        legacyBaseUrl: wheeltec34.origin,
        sandboxBaseUrl: sandbox.origin
    }));
    await api.loadFleets();
    const updates = new Map();
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot));

    assert.equal(app12.requests.some((r) => r.url === "/api/fleet/poses"), false);
    assert.ok(pose12.requests.some((r) => r.url === "/api/fleet/poses"));
    assert.equal(pose12.requests.every((r) => r.url === "/api/fleet/poses"), true);
    assert.equal(updates.get("app").vehicles[0].vehicle_id, "HW-1");
    assert.equal(updates.get("app").vehicles[0].number, 1);

    // 图传/控制等仍按车辆归属走 1、2 号车业务后端
    assert.ok(api.vehicleUrl("/api/camera/stream", "HW-1").startsWith(app12.origin + "/"));
    await api.getSandbox("/api/sandbox/map");
    assert.equal(pose12.requests.some((r) => r.url.startsWith("/api/sandbox")), false);
});

test("1、2 号与 3、4 号车后端各自直连提供位姿，按车号归属过滤并剔除重复项", async (t) => {
    let duplicateMode = false;
    const app12 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") {
            return { json: { vehicles: [fleetVehicle("HW-10CCA58E", 1, false), fleetVehicle("HW-A0857935", 2, true)] } };
        }
        if (url === "/api/fleet/poses") {
            const list = [
                { vehicle_id: "HW-A0857935", x: -0.18, y: -2.64, yaw: -0.8, age_ms: 120 },
                { vehicle_id: "HW-10CCA58E", x: 1.2, y: -0.5, yaw: 1.1, age_ms: 80 },
                // 混入 3 号车 ID：1、2 号车后端不得采信
                { vehicle_id: "wheeltec-01", x: 9, y: 9, yaw: 0, age_ms: 50 },
                // 缺少 vehicle_id 的脏数据
                { x: 0, y: 0, yaw: 0, age_ms: 10 }
            ];
            if (duplicateMode) {
                list.push({ vehicle_id: "HW-A0857935", x: 0, y: 0, yaw: 0, age_ms: 10 });
            }
            return { json: { project_id: "p-test", frame_id: "map", source_status: "ready", vehicles: list } };
        }
        return { status: 404, json: { error: "not found" } };
    });
    const wheeltec34 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") {
            return { json: { vehicles: [fleetVehicle("wheeltec-01", 3, true), fleetVehicle("wheeltec-02", 4, true)] } };
        }
        if (url === "/api/fleet/poses") {
            return {
                json: {
                    project_id: "p-test", frame_id: "map",
                    vehicles: [
                        { vehicle_id: "wheeltec-01", x: 2.2, y: 0.3, yaw: 0.4, age_ms: 60 },
                        { vehicle_id: "HW-A0857935", x: 5, y: 5, yaw: 0, age_ms: 20 }
                    ]
                }
            };
        }
        return { status: 404, json: { error: "not found" } };
    });
    const sandbox = await startMockServer(({ url }) => {
        if (url === "/api/sandbox/map") return { json: { project_id: "p-test", nodes: [], edges: [] } };
        if (url === "/api/sandbox/state") return { json: { signal: { running: true }, cameras: [] } };
        if (url === "/api/violations") return { json: { ok: true, items: [] } };
        return { status: 404, json: { error: "not found" } };
    });
    t.after(async () => {
        await Promise.all([closeServer(app12), closeServer(wheeltec34), closeServer(sandbox)]);
    });

    const api = loadApi(projectConfig({
        clawpiBaseUrl: app12.origin,
        legacyBaseUrl: wheeltec34.origin,
        sandboxBaseUrl: sandbox.origin
    }));
    await api.loadFleets();

    const updates = new Map();
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot));

    // 1、2 号车从 app 后端自己的 /api/fleet/poses 取位姿
    assert.ok(app12.requests.some((r) => r.url === "/api/fleet/poses"));
    const snap12 = updates.get("app");
    assert.equal(snap12.project_id, "p-test");
    assert.equal(snap12.frame_id, "map");
    assert.deepEqual(snap12.vehicles.map((p) => [p.vehicle_id, p.number]).sort(), [
        ["HW-10CCA58E", 1],
        ["HW-A0857935", 2]
    ].sort());
    assert.equal(snap12.vehicles.find((p) => p.vehicle_id === "HW-A0857935").x, -0.18);

    // 重复 vehicle_id 按契约剔除（不误伤另一辆正常车）
    duplicateMode = true;
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot));
    assert.deepEqual(updates.get("app").vehicles.map((p) => p.vehicle_id), ["HW-10CCA58E"]);
    duplicateMode = false;

    // 3、4 号车后端同样直连提供位姿，并过滤掉别组车辆 ID
    const snap34 = updates.get("wheeltec");
    assert.deepEqual(snap34.vehicles.map((p) => [p.vehicle_id, p.number]), [["wheeltec-01", 3]]);

    // 车辆控制/图传/巡航按车辆归属打到对应后端
    assert.ok(api.vehicleUrl("/api/camera/stream", "HW-A0857935").startsWith(app12.origin + "/"));
    assert.ok(api.vehicleUrl("/api/control/state", "HW-A0857935").startsWith(app12.origin + "/"));
    assert.ok(api.vehicleUrl("/api/camera/stream", "wheeltec-01").startsWith(wheeltec34.origin + "/"));
    assert.equal(app12.requests.some((r) => r.url.includes("wheeltec-01")), false);
    assert.equal(wheeltec34.requests.some((r) => r.url.includes("HW-A0857935")), false);

    // 沙盘地图/灯态/违章统一走独立沙盘后端，不再打到 1、2 号车后端
    await api.getSandbox("/api/sandbox/map");
    await api.getSandbox("/api/sandbox/state");
    assert.ok(sandbox.requests.some((r) => r.url === "/api/sandbox/map"));
    assert.ok(sandbox.requests.some((r) => r.url === "/api/sandbox/state"));
    assert.equal(app12.requests.some((r) => r.url.startsWith("/api/sandbox/")), false);
    assert.equal(wheeltec34.requests.some((r) => r.url.startsWith("/api/sandbox/")), false);

    // 巡航状态仍并行请求两个车辆后端，不请求沙盘后端
    await api.getFleetCruiseState();
    assert.ok(app12.requests.some((r) => r.url === "/api/fleet/cruise/state"));
    assert.ok(wheeltec34.requests.some((r) => r.url === "/api/fleet/cruise/state"));
    assert.equal(sandbox.requests.some((r) => r.url.startsWith("/api/fleet")), false);
});

test("一组位姿等待定位或离线时不影响另一组与沙盘接口", async (t) => {
    let appWaiting = true;
    const app12 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") return { json: { vehicles: [fleetVehicle("HW-1", 1), fleetVehicle("HW-2", 2)] } };
        if (url === "/api/fleet/poses") {
            if (appWaiting) {
                return {
                    json: {
                        project_id: "", frame_id: "map", vehicles: [],
                        source_status: "waiting",
                        reason: "等待当前沙盘工程中已确认的雷达定位"
                    }
                };
            }
            return { status: 503, json: { error: "暂不可用" } };
        }
        return { status: 404, json: {} };
    });
    const wheeltec34 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") {
            return { json: { vehicles: [fleetVehicle("wheeltec-01", 3), fleetVehicle("wheeltec-02", 4)] } };
        }
        if (url === "/api/fleet/poses") {
            return {
                json: {
                    project_id: "p-test", frame_id: "map",
                    vehicles: [{ vehicle_id: "wheeltec-01", x: 2.2, y: 0.3, yaw: 0.4, age_ms: 40 }]
                }
            };
        }
        return { status: 404, json: {} };
    });
    const sandbox = await startMockServer(({ url }) => {
        if (url === "/api/sandbox/map") return { json: { project_id: "p-test", nodes: [], edges: [] } };
        return { status: 404, json: {} };
    });
    t.after(async () => {
        await Promise.all([closeServer(app12), closeServer(wheeltec34), closeServer(sandbox)]);
    });

    const api = loadApi(projectConfig({
        clawpiBaseUrl: app12.origin,
        legacyBaseUrl: wheeltec34.origin,
        sandboxBaseUrl: sandbox.origin
    }));
    await api.loadFleets();
    let updates = new Map();
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot));
    assert.equal(updates.get("app").project_id, "");
    assert.equal(updates.get("app").source_status, "waiting");
    assert.deepEqual(updates.get("app").vehicles, []);
    assert.equal(updates.get("wheeltec").vehicles.length, 1);

    // 模拟 1、2 号车后端离线：本组 snapshot 为 null，另一组与沙盘不受影响
    await closeServer(app12);
    updates = new Map();
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot));
    assert.equal(updates.get("app"), null);
    assert.equal(updates.get("wheeltec").vehicles[0].number, 3);
    const mapResponse = await api.getSandbox("/api/sandbox/map");
    assert.equal(mapResponse.status, 200);

    const fleets = await api.loadFleets();
    assert.equal(fleets[0].snapshot, null);
    assert.equal(fleets[1].snapshot.vehicles.length, 2);
});

test("未配置沙盘地址时 getSandbox 给出明确错误，未发现车辆的后端不请求位姿", async (t) => {
    const app12 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") return { json: { vehicles: [] } };
        return { status: 404, json: {} };
    });
    const wheeltec34 = await startMockServer(({ url }) => {
        if (url === "/api/fleet") return { json: { vehicles: [fleetVehicle("wheeltec-01", 3)] } };
        if (url === "/api/fleet/poses") {
            return { json: { project_id: "p", frame_id: "map", vehicles: [{ vehicle_id: "wheeltec-01", x: 1, y: 2, yaw: 0, age_ms: 10 }] } };
        }
        return { status: 404, json: {} };
    });
    t.after(async () => Promise.all([closeServer(app12), closeServer(wheeltec34)]));

    const api = loadApi(projectConfig({
        clawpiBaseUrl: app12.origin,
        legacyBaseUrl: wheeltec34.origin,
        sandboxBaseUrl: ""
    }));
    await api.loadFleets();
    const updates = new Map();
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot));
    assert.equal(updates.get("wheeltec").vehicles[0].number, 3);
    // 1、2 号车后端未上报车辆，前端不向其发 /api/fleet/poses 请求
    assert.equal(app12.requests.some((r) => r.url === "/api/fleet/poses"), false);
    assert.equal(updates.get("app"), null);

    await assert.rejects(() => api.getSandbox("/api/sandbox/map"), /沙盘后端未配置/);
});

test("dashboard-data：任一组车辆后端离线时仍用另一组快照展示总览", async () => {
    const context = vm.createContext({
        window: {
            AppWebConfig: {},
            AppWebCatalog: { features: [], pageRoutes: [] },
            AppWebApi: {
                loadFleets: async () => [
                    { name: "app", origin: "http://127.0.0.1:8766", snapshot: null },
                    {
                        name: "wheeltec", origin: "http://127.0.0.1:8782",
                        snapshot: {
                            selected_vehicle_id: "wheeltec-01",
                            vehicles: [{
                                id: "wheeltec-01", number: 3, name: "3 号车", online: true,
                                endpoint: "127.0.0.1", ros_reachable: true, camera_reachable: true
                            }],
                            system: { map_count: 2, config_ok: true },
                            control: {},
                            events: []
                        }
                    }
                ]
            }
        },
        console
    });
    vm.runInContext(fs.readFileSync(path.join(WEB_DIR, "dashboard-data.js"), "utf8"), context);
    const data = await context.window.AppWebDashboard.load("");
    assert.equal(data.vehicles.length, 1);
    assert.equal(data.selected_vehicle_id, "wheeltec-01");
    assert.equal(data.vehicle.id, "wheeltec-01");
    assert.equal(data.system.map_count, 2);
    assert.equal(data.system.config_ok, true);
    assert.equal(data.backends.app, "unreachable");
    assert.equal(data.backends.wheeltec, "ready");
    assert.deepEqual(Array.from(data.fleet_slots, (slot) => slot.vehicle_id), [null, null, "wheeltec-01", null]);
    // 后端源本身也是回环地址时不做替换，保留原始值
    assert.equal(data.vehicle.endpoint, "127.0.0.1");
});

test("dashboard-data：3、4 号车回环 endpoint 显示为所属后端网关地址，1、2 号车保持车端地址", async () => {
    const context = vm.createContext({
        window: {
            AppWebConfig: {},
            AppWebCatalog: { features: [], pageRoutes: [] },
            AppWebApi: {
                loadFleets: async () => [
                    {
                        name: "app", origin: "http://192.168.167.158:8766",
                        snapshot: {
                            selected_vehicle_id: "HW-10CCA58E",
                            vehicles: [{
                                id: "HW-10CCA58E", number: 1, name: "1 号车", online: true,
                                endpoint: "192.168.167.118", ros_reachable: true, camera_reachable: true
                            }],
                            system: { map_count: 1, config_ok: true }, control: {}, events: []
                        }
                    },
                    {
                        name: "wheeltec", origin: "http://192.168.167.236:8780",
                        snapshot: {
                            selected_vehicle_id: "wheeltec-01",
                            vehicles: [
                                {
                                    id: "wheeltec-01", number: 3, name: "3号车（车贴1号）", online: true,
                                    endpoint: "127.0.0.1:18792", ros_reachable: true, camera_reachable: true
                                },
                                {
                                    id: "wheeltec-02", number: 4, name: "4号车（车贴2号）", online: true,
                                    endpoint: "localhost:18791", ros_reachable: true, camera_reachable: true
                                }
                            ],
                            system: { map_count: 1, config_ok: true }, control: {}, events: []
                        }
                    }
                ]
            }
        },
        console
    });
    vm.runInContext(fs.readFileSync(path.join(WEB_DIR, "dashboard-data.js"), "utf8"), context);
    const data = await context.window.AppWebDashboard.load("");
    const byNumber = new Map(data.vehicles.map((vehicle) => [vehicle.number, vehicle]));
    assert.equal(byNumber.get(1).endpoint, "192.168.167.118");
    assert.equal(byNumber.get(3).endpoint, "192.168.167.236:8780");
    assert.equal(byNumber.get(4).endpoint, "192.168.167.236:8780");
    assert.equal(byNumber.get(3).name, "3号车");
    assert.equal(byNumber.get(4).name, "4号车");
});

class FakeEventSource {
    constructor(url) {
        this.url = url;
        this.onopen = null;
        this.onmessage = null;
        this.onerror = null;
        this.closed = false;
        FakeEventSource.instances.push(this);
    }
    close() { this.closed = true; }
    emitOpen() { this.onopen?.({}); }
    emitMessage(data) { this.onmessage?.({ data: typeof data === "string" ? data : JSON.stringify(data) }); }
    emitError() { this.onerror?.({}); }
}
FakeEventSource.instances = [];

test("getPoseStreams：按最新配置返回各组 SSE 地址，clawpiPoseBaseUrl 留空回退 clawpiBaseUrl", () => {
    const empty = loadApi(projectConfig({
        clawpiBaseUrl: "http://192.168.167.158:8766",
        legacyBaseUrl: "http://192.168.167.236:8780"
    }));
    const streams = empty.getPoseStreams();
    const byName = new Map(streams.map((item) => [item.name, item]));
    assert.equal(byName.get("app").url, "http://192.168.167.158:8766/api/fleet/poses/stream");
    assert.equal(byName.get("app").dedicatedPoseSource, false);
    assert.equal(byName.get("wheeltec").url, "http://192.168.167.236:8780/api/fleet/poses/stream");

    const dedicated = loadApi(projectConfig({
        clawpiBaseUrl: "http://192.168.167.158:8766",
        clawpiPoseBaseUrl: "http://127.0.0.1:9999",
        legacyBaseUrl: "http://192.168.167.236:8780"
    }));
    const appStream = dedicated.getPoseStreams().find((item) => item.name === "app");
    assert.equal(appStream.url, "http://127.0.0.1:9999/api/fleet/poses/stream");
    assert.equal(appStream.dedicatedPoseSource, true);
});

test("openPoseStream：SSE 消息复用位姿过滤与车号映射，非法/重复/别组条目被丢弃，close 彻底解绑", async (t) => {
    FakeEventSource.instances = [];
    const legacy = await startMockServer(({ url }) => {
        if (url === "/api/fleet") {
            return { json: { vehicles: [fleetVehicle("wheeltec-01", 3), fleetVehicle("wheeltec-02", 4)] } };
        }
        return { status: 404, json: {} };
    });
    t.after(() => closeServer(legacy));

    const api = loadApi(projectConfig({ legacyBaseUrl: legacy.origin }), { EventSource: FakeEventSource });
    await api.loadFleets();

    const messages = [];
    let errors = 0;
    let opens = 0;
    const stream = api.openPoseStream("wheeltec", {
        onOpen: () => { opens += 1; },
        onError: () => { errors += 1; },
        onMessage: (name, snapshot) => messages.push({ name, snapshot })
    });
    assert.ok(stream);
    assert.equal(FakeEventSource.instances.length, 1);
    const es = FakeEventSource.instances[0];
    assert.equal(es.url, `${legacy.origin}/api/fleet/poses/stream`);

    es.emitOpen();
    es.emitMessage({
        project_id: "p", frame_id: "map",
        vehicles: [
            { vehicle_id: "wheeltec-01", x: 1, y: 2, yaw: 0.1, age_ms: 50 },
            { vehicle_id: "wheeltec-02", x: 3, y: 4, yaw: 0.2, age_ms: 60 },
            { vehicle_id: "HW-1", x: 9, y: 9, yaw: 0, age_ms: 10 } // 别组车辆不得混入
        ]
    });
    es.emitMessage("not-json");
    es.emitMessage({
        project_id: "p", frame_id: "map",
        vehicles: [
            { vehicle_id: "wheeltec-01", x: 1, y: 2, yaw: 0.1, age_ms: 50 },
            { vehicle_id: "wheeltec-01", x: 2, y: 2, yaw: 0.1, age_ms: 50 } // 重复 ID 整组剔
        ]
    });
    es.emitError();

    assert.equal(opens, 1);
    assert.equal(errors, 1);
    assert.equal(messages.length, 2);
    assert.equal(messages[0].name, "wheeltec");
    assert.deepEqual(Array.from(messages[0].snapshot.vehicles, (v) => [v.vehicle_id, v.number]), [["wheeltec-01", 3], ["wheeltec-02", 4]]);
    assert.equal(messages[1].snapshot.vehicles.length, 0);

    stream.close();
    assert.equal(es.closed, true);
    assert.equal(es.onmessage, null);
    assert.equal(es.onerror, null);
    assert.equal(api.openPoseStream("unknown-group", {}), null);
});

test("loadFleetPoses 支持 onlyGroups：SSE 生效的组不再被轮询", async (t) => {
    const app = await startMockServer(({ url }) => {
        if (url === "/api/fleet") return { json: { vehicles: [fleetVehicle("HW-1", 1), fleetVehicle("HW-2", 2)] } };
        if (url === "/api/fleet/poses") {
            return { json: { project_id: "p", frame_id: "map", vehicles: [{ vehicle_id: "HW-1", x: 1, y: 1, yaw: 0, age_ms: 10 }] } };
        }
        return { status: 404, json: {} };
    });
    const legacy = await startMockServer(({ url }) => {
        if (url === "/api/fleet") return { json: { vehicles: [fleetVehicle("wheeltec-01", 3), fleetVehicle("wheeltec-02", 4)] } };
        if (url === "/api/fleet/poses") {
            return { json: { project_id: "p", frame_id: "map", vehicles: [{ vehicle_id: "wheeltec-01", x: 2, y: 2, yaw: 0, age_ms: 10 }] } };
        }
        return { status: 404, json: {} };
    });
    t.after(async () => { await Promise.all([closeServer(app), closeServer(legacy)]); });

    const api = loadApi(projectConfig({ clawpiBaseUrl: app.origin, legacyBaseUrl: legacy.origin }));
    await api.loadFleets();
    const updates = new Map();
    await api.loadFleetPoses((group, snapshot) => updates.set(group, snapshot), ["app"]);
    assert.equal(app.requests.filter((r) => r.url === "/api/fleet/poses").length, 1);
    assert.equal(legacy.requests.filter((r) => r.url === "/api/fleet/poses").length, 0);
    assert.deepEqual(Array.from(updates.keys()), ["app"]);
});
