(function () {
    "use strict";

    // 总览页沙盘地图上的路侧红绿灯小标志。位置取自底图 sandbox_overview_bg.png 上的
    // 8 处路口，用与小车位姿相同的世界坐标（米）换算到底图像素后再投影到地图画布，
    // 底图回退为接口原栅格图时同样有效。
    // 灯箱朝向：现场圈出的 4 处（左侧道路南口、中部路口北口/南口、右侧道路北口）横置，
    // 即原竖排三灯原地逆时针旋转 90°（自左向右红、黄、绿）；其余 4 处（左侧道路北口、
    // 中部路口西口/东口、右侧道路南口）保持竖排（自上而下红、黄、绿）。
    // 灯态来自沙盘后端 app_sandbox 的 GET /api/sandbox/state（后端统一接收 UDP 8765
    // 红绿灯广播）。灯态按灯箱朝向分组保持一致：横置的 4 处统一取 h，竖排的 4 处统一取 v
    // （中间十字路口两个竖排灯取 v 为基准，边缘两个竖排灯对齐）；广播超时、无数据或
    // 后端不可达时三灯全部熄灭。
    const SIGNAL_LIGHTS = Object.freeze([
        { id: "left-north", label: "左侧道路北口", x: -0.6446, y: -2.1595, axis: "v" },
        { id: "left-south", label: "左侧道路南口", x: -0.2483, y: -2.4852, axis: "h", horizontal: true },
        { id: "center-west", label: "中部路口西口", x: 0.5412, y: -1.0302, axis: "v" },
        { id: "center-south", label: "中部路口南口", x: 1.0969, y: -1.1657, axis: "h", horizontal: true },
        { id: "center-north", label: "中部路口北口", x: 0.7926, y: -0.4090, axis: "h", horizontal: true },
        { id: "center-east", label: "中部路口东口", x: 1.3529, y: -0.5535, axis: "v" },
        { id: "right-north", label: "右侧道路北口", x: 2.7641, y: 1.6420, axis: "h", horizontal: true },
        { id: "right-south", label: "右侧道路南口", x: 3.2171, y: 1.2775, axis: "v" }
    ]);
    const POLL_INTERVAL_MS = 500;
    const LAMPS = ["red", "yellow", "green"];
    const LAMP_COLORS = { red: "#ff5a5f", yellow: "#ffc648", green: "#3ee08b" };
    const LAMP_DIM = { red: "#4a262c", yellow: "#4a3d22", green: "#204232" };
    const HOUSING_TOP = "#18263a";
    const HOUSING_BOTTOM = "#080f1a";
    const HOUSING_STROKE = "rgba(154, 183, 214, 0.58)";
    const HOUSING_STROKE_IDLE = "rgba(120, 140, 165, 0.36)";

    let signal = null;          // 最近一次 /api/sandbox/state 返回的 signal 字段
    let lastSignature = null;   // 灯态签名，只有变化时才请求重绘
    let loading = false;

    function activeLamp(value) {
        const color = String(value || "").trim().toLowerCase();
        return LAMPS.includes(color) ? color : null;
    }

    function usableSignal(value) {
        if (!value || typeof value !== "object") return null;
        if (value.stale || value.error || value.running === false) return null;
        return value;
    }

    function lampFor(signalValue, axis) {
        const usable = usableSignal(signalValue);
        return usable ? activeLamp(usable[axis]) : null;
    }

    // 圆角矩形路径（不依赖 ctx.roundRect，兼容旧浏览器）。
    function roundRectPath(context, x, y, width, height, radius) {
        const r = Math.max(0, Math.min(radius, width / 2, height / 2));
        context.beginPath();
        context.moveTo(x + r, y);
        context.lineTo(x + width - r, y);
        context.quadraticCurveTo(x + width, y, x + width, y + r);
        context.lineTo(x + width, y + height - r);
        context.quadraticCurveTo(x + width, y + height, x + width - r, y + height);
        context.lineTo(x + r, y + height);
        context.quadraticCurveTo(x, y + height, x, y + height - r);
        context.lineTo(x, y + r);
        context.quadraticCurveTo(x, y, x + r, y);
        context.closePath();
    }

    // 与 overview-poses.js 相同的世界坐标 -> 底图像素换算（列/行），再交给地图投影。
    function worldToMap(view, x, y) {
        const [ox, oy, angle] = view.data.origin;
        const dx = x - ox;
        const dy = y - oy;
        const cos = Math.cos(angle);
        const sin = Math.sin(angle);
        const column = (cos * dx + sin * dy) / view.data.resolution;
        const row = view.data.height - (-sin * dx + cos * dy) / view.data.resolution;
        const [screenX, screenY] = view.project([column, row]);
        return { column, row, screenX, screenY };
    }

    function drawLight(context, view, light, signalValue) {
        const position = worldToMap(view, light.x, light.y);
        const [left, top, right, bottom] = view.bounds;
        const margin = 60;
        if (position.column < left - margin || position.column > right + margin
            || position.row < top - margin || position.row > bottom + margin) {
            return;
        }
        const ppm = view.scale / view.data.resolution;
        // 竖排（默认）或横置（horizontal=true，相当于原竖排原地逆时针旋转 90°）。
        // length 为三灯排列方向长度，thickness 为灯箱厚度；两种朝向灯序都是红、黄、绿。
        const length = Math.max(24, Math.min(58, 0.21 * ppm));
        const thickness = Math.max(11, Math.round(length * 0.46));
        const horizontal = Boolean(light.horizontal);
        const boxWidth = horizontal ? length : thickness;
        const boxHeight = horizontal ? thickness : length;
        const x = Math.round(position.screenX - boxWidth / 2);
        const y = Math.round(position.screenY - boxHeight / 2);
        const active = lampFor(signalValue, light.axis);
        const radius = thickness * 0.42;

        // 外壳：深色渐变 + 柔阴影。
        context.save();
        context.shadowColor = "rgba(0, 0, 0, 0.55)";
        context.shadowBlur = Math.max(4, thickness * 0.35);
        context.shadowOffsetY = Math.max(1, thickness * 0.16);
        const housing = context.createLinearGradient(0, y, 0, y + boxHeight);
        housing.addColorStop(0, HOUSING_TOP);
        housing.addColorStop(1, HOUSING_BOTTOM);
        roundRectPath(context, x, y, boxWidth, boxHeight, radius);
        context.fillStyle = housing;
        context.fill();
        context.restore();

        // 外壳描边：有有效灯态时亮一些，离线/超时更暗。
        roundRectPath(context, x + 0.5, y + 0.5, boxWidth - 1, boxHeight - 1, radius);
        context.lineWidth = 1;
        context.strokeStyle = active ? HOUSING_STROKE : HOUSING_STROKE_IDLE;
        context.stroke();

        // 三盏灯：当前灯色带柔光高亮，其余（或离线时全部）为暗色。
        const inset = Math.max(2, thickness * 0.16);
        const lampRadius = Math.max(2.2, Math.min(thickness * 0.36, length * 0.125));
        const step = Math.max(lampRadius * 2 + 1, (length - inset * 2 - lampRadius * 2) / 2);
        LAMPS.forEach((lamp, index) => {
            const offset = inset + lampRadius + step * index;
            const centerX = horizontal ? x + offset : x + thickness / 2;
            const centerY = horizontal ? y + thickness / 2 : y + offset;
            const lit = active === lamp;
            if (lit) {
                const glowRadius = lampRadius * 2.4;
                const glow = context.createRadialGradient(centerX, centerY, lampRadius * 0.2,
                    centerX, centerY, glowRadius);
                glow.addColorStop(0, `${LAMP_COLORS[lamp]}99`);
                glow.addColorStop(1, `${LAMP_COLORS[lamp]}00`);
                context.fillStyle = glow;
                context.beginPath();
                context.arc(centerX, centerY, glowRadius, 0, Math.PI * 2);
                context.fill();
            }
            context.beginPath();
            context.arc(centerX, centerY, lampRadius, 0, Math.PI * 2);
            context.fillStyle = lit ? LAMP_COLORS[lamp] : LAMP_DIM[lamp];
            context.fill();
            if (lit) {
                context.beginPath();
                context.arc(centerX - lampRadius * 0.3, centerY - lampRadius * 0.3,
                    lampRadius * 0.34, 0, Math.PI * 2);
                context.fillStyle = "rgba(255, 255, 255, 0.55)";
                context.fill();
            }
        });
    }

    function drawLayer(context, view) {
        for (const light of SIGNAL_LIGHTS) {
            drawLight(context, view, light, signal);
        }
    }

    function overviewVisible() {
        const overview = document.getElementById("overview");
        return document.visibilityState === "visible" && (!overview || !overview.hidden);
    }

    function signalSignature(value) {
        const usable = usableSignal(value);
        if (!usable) return "unavailable";
        return `${activeLamp(usable.h) || "-"}|${activeLamp(usable.v) || "-"}`;
    }

    function applySignal(value) {
        const signature = signalSignature(value);
        if (signature === lastSignature) return;
        lastSignature = signature;
        signal = value;
        window.AppWebOverviewMap?.redraw();
    }

    async function poll() {
        if (loading || !overviewVisible()) return;
        loading = true;
        try {
            const response = await window.AppWebApi.getSandbox("/api/sandbox/state");
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const payload = await response.json();
            applySignal(payload && payload.signal ? payload.signal : null);
        } catch {
            applySignal(null);
        } finally {
            loading = false;
        }
    }

    if (window.AppWebOverviewMap) {
        window.AppWebOverviewMap.addLayer(drawLayer);
    }
    window.AppWebOverviewSignals = Object.freeze({ lights: SIGNAL_LIGHTS, lampFor, poll });
    window.setInterval(poll, POLL_INTERVAL_MS);
    document.addEventListener("visibilitychange", poll);
    // 路由切换由 app.js 的 hashchange 完成显隐，稍后再轮询可确保总览已显示。
    window.addEventListener("hashchange", () => window.setTimeout(poll, 80));
    poll();
})();
