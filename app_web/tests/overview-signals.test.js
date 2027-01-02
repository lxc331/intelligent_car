"use strict";

// 总览沙盘红绿灯小标志测试：加载 overview-signals.js 到最小 DOM/Canvas 替身中，
// 校验灯位配置与轴向、圈出 4 个横置/其余 4 个竖排的灯箱朝向与灯序、横向/纵向灯态映射、
// 广播超时/后端失败熄灭，以及隐藏页面时不轮询。
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const WEB_DIR = path.join(__dirname, "..", "web");
const SOURCE = fs.readFileSync(path.join(WEB_DIR, "overview-signals.js"), "utf8");

const BRIGHT = { red: "#ff5a5f", yellow: "#ffc648", green: "#3ee08b" };
const DIM = { red: "#4a262c", yellow: "#4a3d22", green: "#204232" };
const LAMP_STYLES = new Map([
    ...Object.entries(BRIGHT).map(([lamp, color]) => [color, { lamp, lit: true }]),
    ...Object.entries(DIM).map(([lamp, color]) => [color, { lamp, lit: false }])
]);

function fakeContext(colors, arcs) {
    let fillStyle = "";
    let pending = [];
    const gradient = { addColorStop() {} };
    return {
        save() {}, restore() {}, moveTo() {}, lineTo() {},
        quadraticCurveTo() {}, closePath() {}, stroke() {},
        beginPath() { pending = []; },
        arc(x, y, radius) { pending.push({ x, y, radius }); },
        fill() {
            // 灯色在 arc() 之后才赋给 fillStyle，这里按实际填充时的样式记录。
            for (const item of pending) arcs.push({ style: fillStyle, ...item });
            pending = [];
        },
        createLinearGradient() { return gradient; },
        createRadialGradient() { return gradient; },
        set fillStyle(value) {
            fillStyle = value;
            if (typeof value === "string") colors.push(value);
        },
        get fillStyle() { return fillStyle; },
        strokeStyle: "", lineWidth: 1, shadowColor: "", shadowBlur: 0, shadowOffsetY: 0
    };
}

function fakeView() {
    return {
        data: {
            origin: [0.5337157970090346, -3.6814004625301258, 0.782577414198788],
            resolution: 0.00321008259880511,
            height: 1041
        },
        bounds: [0, 0, 1751, 1041],
        width: 1751,
        height: 1041,
        scale: 0.6,
        project: ([column, row]) => [column, row]
    };
}

function countColor(colors, color) {
    return colors.filter((value) => value === color).length;
}

function drawOnce(layers) {
    const colors = [];
    const arcs = [];
    const context = fakeContext(colors, arcs);
    const view = fakeView();
    for (const layer of layers) layer(context, view);
    return { colors, arcs };
}

function tick() {
    return new Promise((resolve) => setImmediate(resolve));
}

function loadSignals() {
    const state = {
        calls: [],
        redraws: 0,
        intervals: [],
        response: { ok: true, json: async () => ({ signal: null }) }
    };
    const listeners = {};
    const overview = { hidden: false };
    const layers = [];
    const windowObj = {
        AppWebOverviewMap: {
            addLayer(layer) { layers.push(layer); },
            redraw() { state.redraws += 1; }
        },
        AppWebApi: {
            async getSandbox(url) {
                state.calls.push(url);
                if (state.response instanceof Error) throw state.response;
                return state.response;
            }
        },
        setInterval(handler, ms) { state.intervals.push(ms); return 1; },
        setTimeout(handler, ms) { return 1; },
        addEventListener(type, handler) { listeners[type] = handler; }
    };
    const documentObj = {
        visibilityState: "visible",
        getElementById(id) { return id === "overview" ? overview : null; },
        addEventListener() {}
    };
    const sandbox = {
        window: windowObj,
        document: documentObj,
        console,
        setInterval: windowObj.setInterval,
        fetch: () => { throw new Error("unexpected fetch"); }
    };
    vm.createContext(sandbox);
    vm.runInContext(SOURCE, sandbox, { filename: "overview-signals.js" });
    return { state, overview, documentObj, layers, api: windowObj.AppWebOverviewSignals };
}

test("配置 8 处灯位：横置 4 处统一取 h，竖排 4 处统一取 v", () => {
    const { api } = loadSignals();
    const lights = api.lights;
    assert.equal(lights.length, 8);
    assert.equal(new Set(lights.map((light) => light.id)).size, 8);
    for (const light of lights) {
        assert.ok(["h", "v"].includes(light.axis), light.id);
        assert.ok(Number.isFinite(light.x) && Number.isFinite(light.y), light.id);
    }
    assert.deepEqual(Array.from(lights.filter((light) => light.axis === "h"), (light) => light.id).sort(),
        ["center-north", "center-south", "left-south", "right-north"]);
    assert.deepEqual(Array.from(lights.filter((light) => light.axis === "v"), (light) => light.id).sort(),
        ["center-east", "center-west", "left-north", "right-south"]);
    // 只把圈出的 4 个设为横置，其余保持竖排；横置与 h、竖排与 v 一一对应（同类朝向灯态一致）。
    assert.deepEqual(Array.from(lights.filter((light) => light.horizontal === true), (light) => light.id).sort(),
        ["center-north", "center-south", "left-south", "right-north"]);
    assert.ok(lights.every((light) => Boolean(light.horizontal) === (light.axis === "h")), "朝向与轴向应一致");
});

function lightPixel(light) {
    const origin = [0.5337157970090346, -3.6814004625301258, 0.782577414198788];
    const resolution = 0.00321008259880511;
    const height = 1041;
    const dx = light.x - origin[0];
    const dy = light.y - origin[1];
    const cos = Math.cos(origin[2]);
    const sin = Math.sin(origin[2]);
    return [(cos * dx + sin * dy) / resolution, height - (-sin * dx + cos * dy) / resolution];
}

test("灯色按轴向取 h/v，超时、无数据与异常状态返回无灯", () => {
    const { api } = loadSignals();
    const live = { h: "red", v: "green", stale: false, running: true, error: null };
    assert.equal(api.lampFor(live, "h"), "red");
    assert.equal(api.lampFor(live, "v"), "green");
    assert.equal(api.lampFor({ ...live, h: "yellow" }, "h"), "yellow");
    assert.equal(api.lampFor({ ...live, stale: true }, "h"), null);
    assert.equal(api.lampFor({ ...live, running: false }, "v"), null);
    assert.equal(api.lampFor({ ...live, error: "绑定端口失败" }, "v"), null);
    assert.equal(api.lampFor({ ...live, h: "blue" }, "h"), null);
    assert.equal(api.lampFor(null, "h"), null);
});

test("圈出的 4 个灯箱横置（逆时针旋转 90°，左红中黄右绿），其余 4 个保持竖排（上红中黄下绿）", async () => {
    const { state, layers, api } = loadSignals();
    await tick();
    state.response = {
        ok: true,
        json: async () => ({ signal: { h: "red", v: "green", stale: false, running: true, error: null } })
    };
    await api.poll();
    const { arcs } = drawOnce(layers);
    const lamps = arcs.filter((arc) => LAMP_STYLES.has(arc.style));
    assert.equal(lamps.length, 24); // 8 个灯箱 × 3 盏灯
    const horizontal = new Set(["left-south", "center-north", "center-south", "right-north"]);
    for (const light of api.lights) {
        const [cx, cy] = lightPixel(light);
        const own = lamps.filter((arc) => Math.hypot(arc.x - cx, arc.y - cy) < 30);
        assert.equal(own.length, 3, light.id);
        if (horizontal.has(light.id)) {
            // 横置：三灯同一水平线，自左向右红、黄、绿。
            const row = [...own].sort((a, b) => a.x - b.x);
            assert.deepEqual(row.map((arc) => LAMP_STYLES.get(arc.style).lamp), ["red", "yellow", "green"], light.id);
            assert.ok(row.every((arc) => Math.abs(arc.y - row[0].y) < 0.01), light.id);
            assert.ok(row[0].x < row[1].x && row[1].x < row[2].x, light.id);
            assert.equal(light.horizontal, true, light.id);
        } else {
            // 竖排：三灯同一竖线，自上而下红、黄、绿。
            const column = [...own].sort((a, b) => a.y - b.y);
            assert.deepEqual(column.map((arc) => LAMP_STYLES.get(arc.style).lamp), ["red", "yellow", "green"], light.id);
            assert.ok(column.every((arc) => Math.abs(arc.x - column[0].x) < 0.01), light.id);
            assert.ok(column[0].y < column[1].y && column[1].y < column[2].y, light.id);
            assert.notEqual(light.horizontal, true, light.id);
        }
    }
});

test("按灯态绘制 8 个三灯标志，灯态变化才重绘，离线/超时全部熄灭", async () => {
    const { state, layers, api } = loadSignals();
    await tick();
    assert.equal(layers.length, 1);
    assert.ok(state.intervals.includes(500));
    assert.ok(state.calls.every((url) => url === "/api/sandbox/state"));

    // 初始尚无灯态：8 处 × 3 灯全部为暗色，未亮任何灯。
    let { colors } = drawOnce(layers);
    for (const lamp of ["red", "yellow", "green"]) {
        assert.equal(countColor(colors, BRIGHT[lamp]), 0, lamp);
        assert.equal(countColor(colors, DIM[lamp]), 8, lamp);
    }

    // 纵向通行：h 红（4 处横置灯箱），v 绿（4 处竖排灯箱），同类朝向完全一致。
    state.response = {
        ok: true,
        json: async () => ({ signal: { h: "red", v: "green", stale: false, running: true, error: null } })
    };
    const beforeRedraws = state.redraws;
    await api.poll();
    assert.equal(state.redraws, beforeRedraws + 1);
    ({ colors } = drawOnce(layers));
    assert.equal(countColor(colors, BRIGHT.red), 4);
    assert.equal(countColor(colors, BRIGHT.green), 4);
    assert.equal(countColor(colors, BRIGHT.yellow), 0);

    // 相同灯态重复轮询不触发重绘。
    await api.poll();
    assert.equal(state.redraws, beforeRedraws + 1);

    // 纵向末段：h 红（横置 4 处），v 黄（竖排 4 处）。
    state.response = {
        ok: true,
        json: async () => ({ signal: { h: "red", v: "yellow", stale: false, running: true, error: null } })
    };
    await api.poll();
    ({ colors } = drawOnce(layers));
    assert.equal(countColor(colors, BRIGHT.red), 4);
    assert.equal(countColor(colors, BRIGHT.yellow), 4);
    assert.equal(countColor(colors, BRIGHT.green), 0);

    // 横向通行：h 绿（横置 4 处），v 红（竖排 4 处）。
    state.response = {
        ok: true,
        json: async () => ({ signal: { h: "green", v: "red", stale: false, running: true, error: null } })
    };
    await api.poll();
    ({ colors } = drawOnce(layers));
    assert.equal(countColor(colors, BRIGHT.green), 4);
    assert.equal(countColor(colors, BRIGHT.red), 4);
    assert.equal(countColor(colors, BRIGHT.yellow), 0);

    // 广播超时：三灯全部熄灭。
    state.response = {
        ok: true,
        json: async () => ({ signal: { h: "green", v: "red", stale: true, running: true, error: null } })
    };
    await api.poll();
    ({ colors } = drawOnce(layers));
    for (const lamp of ["red", "yellow", "green"]) {
        assert.equal(countColor(colors, BRIGHT[lamp]), 0, lamp);
        assert.equal(countColor(colors, DIM[lamp]), 8, lamp);
    }

    // 后端不可达/返回非 200：恢复为全部熄灭。
    state.response = {
        ok: true,
        json: async () => ({ signal: { h: "red", v: "green", stale: false, running: true, error: null } })
    };
    await api.poll();
    state.response = { ok: false, status: 503, json: async () => ({ error: "unavailable" }) };
    await api.poll();
    ({ colors } = drawOnce(layers));
    assert.equal(countColor(colors, BRIGHT.green), 0);
    state.response = new Error("network down");
    await api.poll();
    ({ colors } = drawOnce(layers));
    assert.equal(countColor(colors, BRIGHT.red) + countColor(colors, BRIGHT.green), 0);
});

test("总览页隐藏或浏览器后台时不请求沙盘状态", async () => {
    const { state, overview, documentObj, api } = loadSignals();
    await tick();
    const initialCalls = state.calls.length;

    overview.hidden = true;
    await api.poll();
    assert.equal(state.calls.length, initialCalls);

    overview.hidden = false;
    documentObj.visibilityState = "hidden";
    await api.poll();
    assert.equal(state.calls.length, initialCalls);

    documentObj.visibilityState = "visible";
    await api.poll();
    assert.equal(state.calls.length, initialCalls + 1);
});
