(function () {
    "use strict";

    // 自定义沙盘高清正俯视背景图（与 /api/sandbox/map 的世界坐标系配准，横置 90° 顺时针展示）。
    // 底图文件本身已顺时针旋转 90°（1751×1041 横版：车位 1/2 在右上、操场在左侧）。
    // 前端画布只绘制沙盘底图与小车位置箭头（overview-poses.js），不叠加路网线条/箭头/节点/编号；
    // 仍从 /api/sandbox/map 读取 project_id/origin/resolution 等，使车辆世界坐标与航向精准落在底图车道上。
    const MAP_BACKGROUND = {
        url: "./image/sandbox_overview_bg.png?v=landscape-20261229",
        origin: [0.5337157970090346, -3.6814004625301258, 0.782577414198788],
        resolution: 0.00321008259880511,
        width: 1751,
        height: 1041,
        // (ux, uy) = (m00*gx + m01*gy + ox, m10*gx + m11*gy + oy)，gx/gy 为接口原底图像素
        toImage: {
            m00: 11.0448643377843, m01: -10.9827298543248,
            m10: 10.9827298543248, m11: 11.0448643377843,
            ox: 888.755783210871, oy: -2315.26047323213
        }
    };

    const canvas = document.getElementById("overviewMap");
    const context = canvas.getContext("2d");
    const meta = document.getElementById("overviewMapMeta");
    const message = document.getElementById("overviewMapMessage");
    const extent = document.getElementById("overviewMapExtent");
    const poses = window.AppWebOverviewPoses;
    // 叠加图层：在底图绘制完成后以同一投影绘制（例如总览红绿灯小标志）。
    // 每个图层签名为 fn(context, view)，view 含 data/project/bounds/width/height/scale。
    const layers = [];
    let map = null;
    let requestId = 0;
    let showFullMap = false;
    extent.disabled = true;

    function networkBounds(data) {
        const points = data.nodes.map((node) => node.point);
        for (const edge of data.edges) {
            if (edge.control) points.push(edge.control);
        }
        const x = points.map((point) => point[0]);
        const y = points.map((point) => point[1]);
        // 视野外留白按物理 0.9 m 换算为当前底图像素（兼容 0.05m/px 栅格图与高清沙盘图）。
        const margin = 0.9 / (data.resolution || 0.05);
        return [
            Math.max(0, Math.min(...x) - margin),
            Math.max(0, Math.min(...y) - margin),
            Math.min(data.width, Math.max(...x) + margin),
            Math.min(data.height, Math.max(...y) + margin)
        ];
    }

    function draw() {
        const { width, height } = canvas.getBoundingClientRect();
        if (!map || !width || !height) return;
        const outputScale = window.devicePixelRatio || 1;
        canvas.width = Math.round(width * outputScale);
        canvas.height = Math.round(height * outputScale);
        context.setTransform(outputScale, 0, 0, outputScale, 0, 0);

        const [left, top, right, bottom] = showFullMap
            ? [0, 0, map.data.width, map.data.height]
            : map.bounds;
        const viewWidth = right - left;
        const viewHeight = bottom - top;
        const scale = Math.min(width / viewWidth, height / viewHeight);
        const xOffset = (width - viewWidth * scale) / 2;
        const yOffset = (height - viewHeight * scale) / 2;
        const project = ([x, y]) => [xOffset + (x - left) * scale, yOffset + (y - top) * scale];
        context.imageSmoothingEnabled = true;
        context.imageSmoothingQuality = "high";
        // 只绘制沙盘底图；路网线条、路网箭头、节点圆点与编号均不绘制，车辆箭头由位姿图层绘制。
        context.drawImage(map.image, left, top, viewWidth, viewHeight,
            xOffset, yOffset, viewWidth * scale, viewHeight * scale);

        const view = { data: map.data, project, bounds: [left, top, right, bottom], width, height, scale };
        for (const layer of layers) {
            context.save();
            try {
                layer(context, view);
            } catch (error) {
                console.error("Could not draw overview map layer", error);
            }
            context.restore();
        }
        poses.setViewport(map.data, project, [left, top, right, bottom], width, height, outputScale);
    }

    function adaptMapToBackground(data, image) {
        const t = MAP_BACKGROUND.toImage;
        const mapPoint = (point) => [
            Math.round((t.m00 * point[0] + t.m01 * point[1] + t.ox) * 1000) / 1000,
            Math.round((t.m10 * point[0] + t.m11 * point[1] + t.oy) * 1000) / 1000
        ];
        const width = image.naturalWidth || MAP_BACKGROUND.width;
        const height = image.naturalHeight || MAP_BACKGROUND.height;
        return {
            ...data,
            origin: MAP_BACKGROUND.origin.slice(),
            resolution: MAP_BACKGROUND.resolution,
            width,
            height,
            nodes: data.nodes.map((node) => ({ ...node, point: mapPoint(node.point) })),
            edges: data.edges.map((edge) => ({
                ...edge,
                control: edge.control ? mapPoint(edge.control) : edge.control
            }))
        };
    }

    async function loadBackgroundOrOriginal(data) {
        try {
            const image = new Image();
            image.src = MAP_BACKGROUND.url;
            await image.decode();
            return { image, data: adaptMapToBackground(data, image) };
        } catch {
            // 自定义背景图缺失时回退后端原始栅格底图，保证地图仍可用。
            const image = new Image();
            image.src = data.image;
            await image.decode();
            return { image, data };
        }
    }

    async function refresh() {
        const current = ++requestId;
        try {
            const response = await window.AppWebApi.getSandbox("/api/sandbox/map");
            if (response.status === 404) {
                if (current !== requestId) return;
                meta.textContent = "地图接口不可用";
                message.hidden = Boolean(map);
                message.textContent = "1、2 号车后端未提供地图接口。";
                return;
            }
            if (!response.ok) {
                let detail = `HTTP ${response.status}`;
                try {
                    const body = await response.json();
                    if (body && body.error) detail = String(body.error);
                } catch {
                    // Keep the HTTP status when the response has no JSON body.
                }
                throw new Error(detail);
            }
            const rawData = await response.json();
            const { image, data } = await loadBackgroundOrOriginal(rawData);
            if (current !== requestId) return;
            map = {
                image,
                data,
                bounds: networkBounds(data)
            };
            extent.disabled = false;
            meta.textContent = "高清沙盘 · 车辆实时位置";
            message.hidden = true;
            draw();
        } catch (error) {
            if (current !== requestId) return;
            meta.textContent = "地图读取失败";
            message.hidden = Boolean(map);
            message.textContent = `无法加载沙盘地图：${error?.message || "请尝试刷新"}`;
            console.error("Could not load overview map", error);
        }
    }

    extent.addEventListener("click", () => {
        showFullMap = !showFullMap;
        extent.setAttribute("aria-pressed", String(showFullMap));
        extent.textContent = showFullMap ? "聚焦路网" : "显示全图";
        draw();
    });
    function addLayer(layer) {
        if (typeof layer === "function") layers.push(layer);
    }

    // 供叠加图层（如红绿灯状态）在数据变化时请求重绘底图与全部图层。
    function redraw() {
        draw();
    }

    window.AppWebOverviewMap = Object.freeze({ addLayer, redraw });

    new ResizeObserver(draw).observe(canvas);
    document.getElementById("refreshButton").addEventListener("click", refresh);
    refresh();
})();
