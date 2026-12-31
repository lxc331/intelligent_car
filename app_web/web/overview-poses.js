(function () {
    "use strict";

    const canvas = document.getElementById("overviewVehicleLayer");
    const context = canvas.getContext("2d");
    const count = document.getElementById("overviewPoseCount");
    const maximumAge = 2000;
    const colors = ["#58e5ff", "#ff9b5e", "#83efa4", "#d6a8ff"];
    // 左上角两款 3D 车模的正交正俯视渲染图（同源模型数据 rover-brand-models.js 与 PBR 着色）：
    // 1、2 号车为 ClawPi（前置夹爪），3、4 号车为 WHEELTEC（白壳旧车）。
    // 贴图为正方形：车头朝图像 +X（右）、车宽沿图像 +Y（下），旋转原点对应模型 (baseXMeters, *, 0)。
    const clawpiSprite = createSprite("./image/car_top_clawpi.png", {
        sizeMeters: 0.36359279811382295,
        halfSpanMeters: 0.18179639905691147,
        centerXMeters: 0.04539000242948532,
        centerZMeters: -0.0014735013246536255,
        baseXMeters: -0.001,
        noseXMeters: 0.192
    });
    const legacySprite = createSprite("./image/car_top_legacy.png", {
        sizeMeters: 0.3692720055580139,
        halfSpanMeters: 0.18463600277900696,
        centerXMeters: -0.0073000043630599976,
        centerZMeters: 0,
        baseXMeters: -0.0035,
        noseXMeters: 0.1416
    });
    const carSprites = { 1: clawpiSprite, 2: clawpiSprite, 3: legacySprite, 4: legacySprite };

    const groups = new Map();
    let viewport = null;
    let polling = false;

    function createSprite(url, meta) {
        const sprite = { ...meta, url, image: new Image(), ready: false };
        sprite.image.addEventListener("load", () => {
            sprite.ready = true;
            draw();
        });
        sprite.image.src = url;
        return sprite;
    }

    function isVisible() {
        return viewport && document.visibilityState === "visible" && canvas.getClientRects().length > 0;
    }

    function drawFallbackArrow(color) {
        context.beginPath();
        context.moveTo(14, 0);
        context.lineTo(-7, 8);
        context.lineTo(-4, 0);
        context.lineTo(-7, -8);
        context.closePath();
        context.strokeStyle = "#081521";
        context.lineWidth = 3;
        context.stroke();
        context.fillStyle = color;
        context.fill();
    }

    function drawMarker(pose, view) {
        const [ox, oy, angle] = view.data.origin;
        const dx = pose.x - ox;
        const dy = pose.y - oy;
        const cos = Math.cos(angle);
        const sin = Math.sin(angle);
        const column = (cos * dx + sin * dy) / view.data.resolution;
        const row = view.data.height - (-sin * dx + cos * dy) / view.data.resolution;
        const [left, top, right, bottom] = view.bounds;
        if (column < left || column >= right || row < top || row >= bottom) return;
        const [x, y] = view.project([column, row]);
        const color = colors[pose.number - 1] || colors[0];
        const sprite = carSprites[pose.number];
        const ppm = view.pixelsPerMeter || (187);

        context.save();
        context.translate(x, y);

        // 车底柔和同色光晕：让深色底盘在沥青路面上更醒目，并保留四车四种颜色区分。
        const glowRadius = Math.max(22, 0.20 * ppm);
        const glow = context.createRadialGradient(0, 0, glowRadius * 0.2, 0, 0, glowRadius);
        glow.addColorStop(0, `${color}40`);
        glow.addColorStop(0.65, `${color}1c`);
        glow.addColorStop(1, `${color}00`);
        context.fillStyle = glow;
        context.beginPath();
        context.arc(0, 0, glowRadius, 0, Math.PI * 2);
        context.fill();

        context.save();
        context.rotate(angle - pose.yaw);
        if (sprite?.ready) {
            // 按真实物理尺寸绘制：模型 baseXMeters 点精确落在定位点 (0,0)，车头 +X 与局部 +x 对齐。
            const drawSize = sprite.sizeMeters * ppm;
            const drawX = (sprite.centerXMeters - sprite.halfSpanMeters - sprite.baseXMeters) * ppm;
            const drawY = (sprite.centerZMeters - sprite.halfSpanMeters) * ppm;
            context.imageSmoothingEnabled = true;
            context.imageSmoothingQuality = "high";
            context.drawImage(sprite.image, drawX, drawY, drawSize, drawSize);

            // 车头前方小型同色导向三角，保证缩放或车模细节较小时航向依然一眼可读。
            const noseX = (sprite.noseXMeters - sprite.baseXMeters) * ppm + 9;
            const chevron = (tipX, tailX, halfW, fill) => {
                context.beginPath();
                context.moveTo(tipX, 0);
                context.lineTo(tailX, halfW);
                context.lineTo(tailX + 2, 0);
                context.lineTo(tailX, -halfW);
                context.closePath();
                context.fillStyle = fill;
                context.fill();
            };
            chevron(noseX + 6.2, noseX - 4.4, 5.2, "#081521");
            chevron(noseX + 5.2, noseX - 3.0, 3.8, color);
        } else {
            drawFallbackArrow(color);
        }
        context.restore();

        // 车号徽章：固定在定位点右上方屏幕位置，不随车身旋转，便于辨认 1/2/3/4 号车。
        const badgeOffset = Math.max(24, 0.165 * ppm);
        const bx = badgeOffset * 0.8;
        const by = -badgeOffset * 0.8;
        context.beginPath();
        context.arc(bx, by, 8.5, 0, Math.PI * 2);
        context.fillStyle = color;
        context.fill();
        context.lineWidth = 1.6;
        context.strokeStyle = "#081521";
        context.stroke();
        context.fillStyle = "#081521";
        context.font = "bold 11px sans-serif";
        context.textAlign = "center";
        context.textBaseline = "middle";
        context.fillText(String(pose.number), bx, by + 0.5);
        context.textAlign = "start";
        context.textBaseline = "alphabetic";

        context.restore();
    }

    function draw() {
        if (!isVisible()) return;
        context.clearRect(0, 0, viewport.width, viewport.height);
        const now = performance.now();
        const poses = Array.from(groups.values()).flat().filter((pose) => pose.expiresAt > now);
        for (const pose of poses) drawMarker(pose, viewport);
        const label = `定位 ${poses.length}/4`;
        if (count.textContent !== label) count.textContent = label;
    }

    function setViewport(data, project, bounds, width, height, ratio) {
        if (viewport?.data.project_id !== data.project_id) groups.clear();
        if (!data.project_id || data.frame_id !== "map" || !Array.isArray(data.origin)
            || data.origin.length !== 3 || !data.origin.every(Number.isFinite)
            || !Number.isFinite(data.resolution) || data.resolution <= 0) {
            viewport = null;
            canvas.width = 0;
            count.textContent = "定位 0/4";
            return;
        }
        const [px0, py0] = project([0, 0]);
        const [px1, py1] = project([1, 0]);
        const pixelsPerMeter = Math.hypot(px1 - px0, py1 - py0) / data.resolution;
        viewport = { data, project, bounds, width, height, pixelsPerMeter };
        canvas.width = Math.round(width * ratio);
        canvas.height = Math.round(height * ratio);
        context.setTransform(ratio, 0, 0, ratio, 0, 0);
        draw();
    }

    async function poll() {
        if (!isVisible()) return;
        draw();
        if (polling) return;
        polling = true;
        const projectId = viewport.data.project_id;
        try {
            await window.AppWebApi.loadFleetPoses((group, snapshot, elapsed) => {
                if (!isVisible() || viewport.data.project_id !== projectId) return;
                const now = performance.now();
                const matching = snapshot?.project_id === projectId && snapshot.frame_id === "map";
                const poses = matching ? snapshot.vehicles.filter((pose) =>
                    [pose.x, pose.y, pose.yaw, pose.age_ms].every(Number.isFinite)
                    && pose.age_ms >= 0 && pose.age_ms + elapsed < maximumAge
                ).map((pose) => ({ ...pose, expiresAt: now + maximumAge - pose.age_ms - elapsed })) : [];
                groups.set(group, poses);
                draw();
            });
        } finally {
            polling = false;
        }
    }

    window.AppWebOverviewPoses = Object.freeze({ setViewport });
    window.setInterval(poll, 500);
})();
