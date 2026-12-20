(function () {
    "use strict";

    const canvas = document.getElementById("overviewVehicleLayer");
    const context = canvas.getContext("2d");
    const count = document.getElementById("overviewPoseCount");
    const maximumAge = 2000;
    const colors = ["#58e5ff", "#ff9b5e", "#83efa4", "#d6a8ff"];
    const groups = new Map();
    let viewport = null;
    let polling = false;

    function isVisible() {
        return viewport && document.visibilityState === "visible" && canvas.getClientRects().length > 0;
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
        const color = colors[pose.number - 1];

        context.save();
        context.translate(x, y);
        context.rotate(angle - pose.yaw);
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
        context.restore();

        context.font = "bold 13px sans-serif";
        context.strokeStyle = "#081521";
        context.lineWidth = 4;
        context.fillStyle = color;
        context.strokeText(String(pose.number), x + 10, y - 10);
        context.fillText(String(pose.number), x + 10, y - 10);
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
        viewport = { data, project, bounds, width, height };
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
