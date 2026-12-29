(function () {
    "use strict";

    const canvas = document.getElementById("overviewMap");
    const context = canvas.getContext("2d");
    const meta = document.getElementById("overviewMapMeta");
    const message = document.getElementById("overviewMapMessage");
    const labels = document.getElementById("overviewMapLabels");
    const extent = document.getElementById("overviewMapExtent");
    const poses = window.AppWebOverviewPoses;
    let map = null;
    let requestId = 0;
    let showFullMap = false;
    labels.disabled = extent.disabled = true;

    function networkBounds(data) {
        const points = data.nodes.map((node) => node.point);
        for (const edge of data.edges) {
            if (edge.control) points.push(edge.control);
        }
        const x = points.map((point) => point[0]);
        const y = points.map((point) => point[1]);
        const margin = 18;
        return [
            Math.max(0, Math.min(...x) - margin),
            Math.max(0, Math.min(...y) - margin),
            Math.min(data.width, Math.max(...x) + margin),
            Math.min(data.height, Math.max(...y) + margin)
        ];
    }

    function drawEdge(edge) {
        context.beginPath();
        context.moveTo(...edge.start);
        if (edge.control) {
            context.quadraticCurveTo(...edge.control, ...edge.end);
        } else {
            context.lineTo(...edge.end);
        }
        context.stroke();
    }

    function drawArrow({ start, end, control }) {
        // Evaluate the path and its tangent at the same point so curved
        // segments carry an arrow in their actual direction of travel.
        const t = 0.67;
        const position = start.map((value, axis) => control
            ? (1 - t) ** 2 * value + 2 * (1 - t) * t * control[axis] + t ** 2 * end[axis]
            : value + t * (end[axis] - value));
        const tangent = start.map((value, axis) => control
            ? (1 - t) * (control[axis] - value) + t * (end[axis] - control[axis])
            : end[axis] - value);
        const length = Math.hypot(...tangent);
        if (!length || Math.hypot(end[0] - start[0], end[1] - start[1]) < 9) return;
        const [dx, dy] = tangent.map((value) => value / length);
        const [x, y] = position;
        context.beginPath();
        context.moveTo(x + 4 * dx, y + 4 * dy);
        context.lineTo(x - 3 * dx + 3 * dy, y - 3 * dy - 3 * dx);
        context.lineTo(x - 3 * dx - 3 * dy, y - 3 * dy + 3 * dx);
        context.closePath();
        context.fill();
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
        context.imageSmoothingEnabled = false;
        context.drawImage(map.image, left, top, viewWidth, viewHeight,
            xOffset, yOffset, viewWidth * scale, viewHeight * scale);

        const edges = map.data.edges.map((edge) => ({
            start: project(map.points.get(edge.source)),
            end: project(map.points.get(edge.target)),
            control: edge.control ? project(edge.control) : null
        }));
        context.lineWidth = 3.4;
        context.strokeStyle = "#102938";
        edges.forEach(drawEdge);
        context.lineWidth = 1.65;
        context.strokeStyle = "#58c8e7";
        edges.forEach(drawEdge);
        context.fillStyle = "#adf0ff";
        edges.forEach(drawArrow);

        context.font = "11px Consolas, monospace";
        for (const node of map.data.nodes) {
            const [x, y] = project(node.point);
            context.beginPath();
            context.arc(x, y, node.signal ? 4.7 : 2.2, 0, 2 * Math.PI);
            context.fillStyle = node.signal ? "#282632" : "#b9e3ed";
            context.fill();
            if (node.signal) {
                context.strokeStyle = "#ffd34d";
                context.lineWidth = 1.65;
                context.stroke();
            }
            if (labels.checked) {
                context.lineWidth = 3;
                context.strokeStyle = "#122435";
                context.fillStyle = node.signal ? "#ffe294" : "#edf9ff";
                context.strokeText(String(node.id), x + 6, y - 5);
                context.fillText(String(node.id), x + 6, y - 5);
            }
        }
        poses.setViewport(map.data, project, [left, top, right, bottom], width, height, outputScale);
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
            const data = await response.json();
            const image = new Image();
            image.src = data.image;
            await image.decode();
            if (current !== requestId) return;
            map = {
                image,
                data,
                bounds: networkBounds(data),
                points: new Map(data.nodes.map((node) => [node.id, node.point]))
            };
            labels.disabled = extent.disabled = false;
            meta.textContent = `${data.nodes.length} 个节点 · ${data.edges.length} 条有向边`;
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

    labels.addEventListener("change", draw);
    extent.addEventListener("click", () => {
        showFullMap = !showFullMap;
        extent.setAttribute("aria-pressed", String(showFullMap));
        extent.textContent = showFullMap ? "聚焦路网" : "显示全图";
        draw();
    });
    new ResizeObserver(draw).observe(canvas);
    document.getElementById("refreshButton").addEventListener("click", refresh);
    refresh();
})();
