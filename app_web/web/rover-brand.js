(function () {
    "use strict";

    const brand = document.querySelector(".rover-brand");
    if (!brand) return;

    const metal = [168, 186, 196];
    const darkMetal = [67, 88, 103];
    const graphite = [38, 52, 64];
    const rubber = [74, 85, 91];
    const lens = [32, 105, 137];
    const green = [53, 177, 98];
    const subtract = (a, b) => a.map((n, i) => n - b[i]);
    const cross = (a, b) => [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    ];
    const unit = (a) => {
        const length = Math.hypot(...a);
        return a.map((value) => value / length);
    };

    function mesh(build) {
        const faces = [];

        function face(points, material) {
            faces.push({ points, material, normal: unit(cross(subtract(points[1], points[0]), subtract(points[2], points[0]))) });
        }

        function box(x, y, z, width, height, length, material) {
            const a = width / 2, b = height / 2, c = length / 2;
            const corners = [
                [-a, -b, -c], [a, -b, -c], [a, b, -c], [-a, b, -c],
                [-a, -b, c], [a, -b, c], [a, b, c], [-a, b, c]
            ].map(([dx, dy, dz]) => [x + dx, y + dy, z + dz]);
            for (const side of [[3, 2, 1, 0], [4, 5, 6, 7], [0, 1, 5, 4], [7, 6, 2, 3], [1, 2, 6, 5], [4, 7, 3, 0]]) {
                face(side.map((index) => corners[index]), material);
            }
        }

        function cylinder(start, end, radius, material, segments = 12) {
            const axis = unit(subtract(end, start));
            const u = unit(cross(axis, Math.abs(axis[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0]));
            const v = cross(axis, u);
            const rings = [start, end].map((center) => Array.from({ length: segments }, (_, index) => {
                const angle = index * 2 * Math.PI / segments;
                return center.map((value, i) => value + radius * (u[i] * Math.cos(angle) + v[i] * Math.sin(angle)));
            }));
            const [first, second] = rings;
            face(first.slice().reverse(), material);
            face(second, material);
            for (let i = 0; i < segments; i++) {
                const next = (i + 1) % segments;
                face([first[i], first[next], second[next], second[i]], material);
            }
        }

        build(box, cylinder);
        return faces;
    }

    function buildClawpi(box, cylinder) {
        // Two aluminum decks, four mecanum wheels, a raised lidar, camera and front gripper.
        box(0, 0.34, 0, 2.04, 0.35, 1.10, metal);
        box(0, 0.63, 0, 1.96, 0.08, 1.13, metal);
        box(0.18, 0.56, 0, 0.80, 0.12, 0.86, graphite);
        for (const x of [-0.78, 0.76]) {
            for (const side of [-1, 1]) {
                const z = side * 0.69;
                cylinder([x, 0.30, z - 0.13], [x, 0.30, z + 0.13], 0.29, graphite);
                cylinder([x, 0.30, z], [x, 0.30, z + side * 0.19], 0.20, metal);
                cylinder([x, 0.30, z + side * 0.19], [x, 0.30, z + side * 0.205], 0.10, darkMetal);
                for (let roller = 0; roller < 7; roller++) {
                    const a = 2 * Math.PI * roller / 7;
                    cylinder(
                        [x + 0.26 * Math.cos(a - 0.30), 0.30 + 0.26 * Math.sin(a - 0.30), z - 0.15],
                        [x + 0.26 * Math.cos(a + 0.30), 0.30 + 0.26 * Math.sin(a + 0.30), z + 0.15],
                        0.065, rubber, 6
                    );
                }
            }
        }
        box(-0.64, 0.82, 0, 0.63, 0.33, 0.69, graphite);
        for (const x of [-0.95, -0.33]) {
            for (const z of [-0.34, 0.34]) box(x, 0.82, z, 0.055, 0.34, 0.055, metal);
        }
        box(-0.64, 1.02, 0, 0.72, 0.07, 0.74, metal);
        box(-0.64, 1.17, 0, 0.45, 0.24, 0.45, graphite);
        cylinder([-0.64, 1.28, 0], [-0.64, 1.50, 0], 0.22, darkMetal, 18);
        box(-0.875, 1.17, 0, 0.02, 0.11, 0.25, green);
        box(0.48, 0.82, 0, 0.27, 0.30, 0.44, metal);
        box(0.64, 0.83, 0, 0.10, 0.22, 0.31, graphite);
        cylinder([0.68, 0.85, 0], [0.75, 0.85, 0], 0.082, lens);
        box(1.02, 0.43, 0, 0.49, 0.15, 0.37, darkMetal);
        box(1.26, 0.43, 0, 0.24, 0.22, 0.33, graphite);
        for (const side of [-1, 1]) {
            box(1.52, 0.40, side * 0.16, 0.36, 0.08, 0.12, metal);
            box(1.69, 0.38, side * 0.12, 0.17, 0.08, 0.11, darkMetal);
        }
    }

    function buildLegacy(box, cylinder) {
        const body = [210, 212, 199];
        const roof = [229, 226, 211];
        const glass = [39, 56, 65];
        const tire = [33, 36, 38];
        const rim = [60, 66, 69];
        const hardware = [147, 128, 84];

        // The white shell clears the front and rear wheels and steps down at the hood.
        box(0, 0.66, 0, 2.12, 0.55, 0.91, graphite);
        box(-0.20, 1.03, 0, 1.81, 0.50, 1.14, body);
        box(-0.20, 1.30, 0, 1.81, 0.05, 1.15, roof);
        box(0.91, 0.60, 0, 0.47, 0.59, 1.13, body);
        box(0.91, 0.91, 0, 0.47, 0.05, 1.14, roof);
        box(-1.07, 0.60, 0, 0.08, 0.62, 1.13, body);
        box(-0.08, 0.58, 0, 0.64, 0.51, 1.13, body);
        for (const side of [-1, 1]) {
            for (const x of [-0.78, -0.25, 0.30]) {
                box(x, 1.08, side * 0.574, 0.39, 0.21, 0.017, glass);
            }
            for (const x of [-0.73, 0.60]) {
                const inner = side * 0.46;
                const outer = side * 0.68;
                cylinder([x, 0.34, inner], [x, 0.34, outer], 0.33, tire, 20);
                cylinder([x, 0.34, outer], [x, 0.34, outer + side * 0.013], 0.238, rim, 16);
                cylinder([x, 0.34, outer], [x, 0.34, outer + side * 0.022], 0.193, tire, 16);
                for (let spoke = 0; spoke < 8; spoke++) {
                    const angle = Math.PI * spoke / 4;
                    const start = [x + 0.039 * Math.cos(angle), 0.34 + 0.039 * Math.sin(angle), outer + side * 0.023];
                    const end = [x + 0.20 * Math.cos(angle), 0.34 + 0.20 * Math.sin(angle), outer + side * 0.023];
                    cylinder(start, end, 0.018, rim, 5);
                }
                cylinder([x, 0.34, outer], [x, 0.34, outer + side * 0.035], 0.05, hardware);
            }
            cylinder([1.143, 0.73, side * 0.40], [1.158, 0.73, side * 0.40], 0.098, glass);
            cylinder([-0.98, 1.32, side * 0.26], [-0.99, 2.12, side * 0.29], 0.040, tire);
        }
        for (const y of [0.46, 0.54, 0.64, 0.73, 0.82]) {
            box(1.15, y, 0, 0.018, 0.032, 0.53, graphite);
        }
        box(0.713, 1.15, 0, 0.016, 0.18, 0.56, [42, 104, 170]);
        box(-1.111, 1.07, 0, 0.019, 0.26, 0.89, glass);
        box(-1.119, 0.66, 0, 0.015, 0.24, 0.49, roof);

        for (const x of [-0.93, -0.03]) {
            for (const z of [-0.46, 0.46]) box(x, 1.40, z, 0.035, 0.16, 0.035, hardware);
        }
        box(-0.49, 1.49, 0, 1.02, 0.052, 1.02, glass);
        cylinder([0.38, 1.32, 0], [0.38, 1.52, 0], 0.189, graphite, 18);
        cylinder([0.38, 1.52, 0], [0.38, 1.64, 0], 0.148, tire, 18);
        box(0.96, 0.99, 0, 0.23, 0.11, 0.31, graphite);
        box(0.99, 1.17, 0, 0.23, 0.28, 0.39, graphite);
        cylinder([1.106, 1.19, 0], [1.135, 1.19, 0], 0.102, tire, 16);
        cylinder([1.135, 1.19, 0], [1.148, 1.19, 0], 0.063, lens, 16);
    }

    const models = {
        clawpi: { build: buildClawpi, offsetX: 0.14, centerY: 0.70, span: 3.8, heightSpan: 2.55, phase: -0.75 },
        legacy: { build: buildLegacy, offsetX: 0, centerY: 0.98, span: 3.18, heightSpan: 2.92, phase: -1.00 }
    };
    const rovers = [];
    for (const canvas of brand.querySelectorAll(".rover-brand-model")) {
        const context = canvas.getContext("2d");
        const model = models[canvas.dataset.rover];
        if (!context || !model) return;
        rovers.push({ canvas, context, model, faces: mesh(model.build) });
    }
    if (!rovers.length) return;

    const reducedMotion = matchMedia("(prefers-reduced-motion: reduce)");
    const tilt = 0.44;
    const tiltCos = Math.cos(tilt);
    const tiltSin = Math.sin(tilt);
    let rotation = 0;
    let last = null;
    let animationFrame = null;

    function draw({ canvas, context, model, faces }) {
        const { clientWidth: width, clientHeight: height } = canvas;
        if (!width || !height) return;
        const ratio = Math.min(devicePixelRatio || 1, 2);
        const pixelWidth = Math.round(width * ratio);
        const pixelHeight = Math.round(height * ratio);
        if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
            canvas.width = pixelWidth;
            canvas.height = pixelHeight;
        }
        context.setTransform(ratio, 0, 0, ratio, 0, 0);
        context.clearRect(0, 0, width, height);

        const angle = rotation + model.phase;
        const cos = Math.cos(angle);
        const sin = Math.sin(angle);
        const scale = Math.min(width / model.span, height / model.heightSpan);
        const surfaces = faces.flatMap(({ points, material, normal }) => {
            const nx = cos * normal[0] + sin * normal[2];
            const nz = -sin * normal[0] + cos * normal[2];
            const normalY = tiltCos * normal[1] - tiltSin * nz;
            const normalZ = tiltSin * normal[1] + tiltCos * nz;
            if (normalZ <= 0) return [];
            const light = 0.55 + 0.52 * Math.max(0, -0.33 * nx + 0.77 * normalY + 0.54 * normalZ);
            const projected = points.map(([x, y, z]) => {
                x -= model.offsetX;
                y -= model.centerY;
                const ax = cos * x + sin * z;
                const az = -sin * x + cos * z;
                const depth = tiltSin * y + tiltCos * az;
                const zoom = scale * 6 / (6 - depth);
                return [width / 2 + ax * zoom, height * 0.49 - (tiltCos * y - tiltSin * az) * zoom, depth];
            });
            const depth = projected.reduce((sum, point) => sum + point[2], 0) / projected.length;
            return [{ projected, depth, color: `rgb(${material.map((part) => Math.min(255, Math.round(part * light))).join(" ")})` }];
        });
        surfaces.sort((a, b) => a.depth - b.depth);
        for (const { projected, color } of surfaces) {
            context.beginPath();
            projected.forEach(([x, y], index) => index ? context.lineTo(x, y) : context.moveTo(x, y));
            context.closePath();
            context.fillStyle = color;
            context.fill();
        }
    }

    function visible() {
        return !document.hidden && brand.getClientRects().length > 0;
    }

    function animate(time) {
        animationFrame = null;
        if (!visible() || reducedMotion.matches) {
            last = null;
            return;
        }
        if (last === null || time - last >= 30) {
            if (last !== null) rotation += Math.min(time - last, 50) * 0.00064;
            last = time;
            rovers.forEach(draw);
        }
        animationFrame = requestAnimationFrame(animate);
    }

    function update() {
        if (animationFrame !== null) cancelAnimationFrame(animationFrame);
        animationFrame = null;
        last = null;
        if (!visible()) return;
        rovers.forEach(draw);
        if (!reducedMotion.matches) animationFrame = requestAnimationFrame(animate);
    }

    brand.closest(".brand-block").classList.add("has-rover");
    new ResizeObserver(update).observe(brand);
    reducedMotion.addEventListener("change", update);
    document.addEventListener("visibilitychange", update);
    update();
})();
