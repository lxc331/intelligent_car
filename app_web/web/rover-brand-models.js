// 大屏左上角两辆车的精细化模型（单位：米，+X 朝前，+Y 朝上，+Z 朝右）。
// 尺寸依据 app_web/web/image 下的外形参数信息与实拍照片：
// - 新车（1、2 号车，HIWONDER ClawPi）：四轮麦克纳姆轮，轴距 134.97 mm、轮距 139.54 mm、
//   轮径 59 mm、胎宽 30 mm，后置激光雷达塔、前置夹爪，深色阳极氧化侧板 + 银色铝顶板/保险杠。
// - 旧车（3、4 号车，WHEELTEC）：阿克曼前转向后驱，轴距 143.25 mm、前/后轮距 164.25/159.53 mm、
//   轮径约 66.36 mm、胎宽 26 mm，车长 320 mm、车宽 170 mm，白色车壳 + 车顶电路板平台与激光雷达。
//
// 每个顶点 12 个浮点：位置 3、法线 3、颜色 3（sRGB 0-255）、材质 3（金属度、粗糙度、自发光）。
(function () {
    "use strict";

    const TAU = Math.PI * 2;
    const STRIDE = 12;

    const material = (rgb, metal, rough, emissive) => ({
        c: rgb, m: metal, r: rough, e: emissive || 0
    });

    const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    const cross = (a, b) => [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    ];
    const unit = (a) => {
        const length = Math.hypot(a[0], a[1], a[2]) || 1;
        return [a[0] / length, a[1] / length, a[2] / length];
    };

    function signedArea(points) {
        let sum = 0;
        for (let i = 0; i < points.length; i += 1) {
            const p = points[i];
            const q = points[(i + 1) % points.length];
            sum += p[0] * q[1] - q[0] * p[1];
        }
        return sum / 2;
    }

    // 耳切法三角化（支持凹多边形），返回顶点下标三元组。
    function triangulate(points) {
        const order = points.map((_, index) => index);
        if (signedArea(points) < 0) order.reverse();
        const triangles = [];
        const inside = (p, a, b, c) => {
            const d1 = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
            const d2 = (c[0] - b[0]) * (p[1] - b[1]) - (c[1] - b[1]) * (p[0] - b[0]);
            const d3 = (a[0] - c[0]) * (p[1] - c[1]) - (a[1] - c[1]) * (p[0] - c[0]);
            return d1 >= -1e-12 && d2 >= -1e-12 && d3 >= -1e-12;
        };
        let guard = 0;
        while (order.length > 3 && guard < 4000) {
            guard += 1;
            let clipped = false;
            for (let i = 0; i < order.length; i += 1) {
                const i0 = order[(i + order.length - 1) % order.length];
                const i1 = order[i];
                const i2 = order[(i + 1) % order.length];
                const a = points[i0];
                const b = points[i1];
                const c = points[i2];
                const turn = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                if (turn <= 1e-12) continue;
                let blocked = false;
                for (const k of order) {
                    if (k === i0 || k === i1 || k === i2) continue;
                    if (inside(points[k], a, b, c)) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;
                triangles.push([i0, i1, i2]);
                order.splice(i, 1);
                clipped = true;
                break;
            }
            if (!clipped) break;
        }
        if (order.length === 3) triangles.push([order[0], order[1], order[2]]);
        return triangles;
    }

    function roundRect(cx, cy, width, height, radius, segments = 4) {
        const points = [];
        const corners = [
            [cx + width / 2 - radius, cy - height / 2 + radius, -Math.PI / 2],
            [cx + width / 2 - radius, cy + height / 2 - radius, 0],
            [cx - width / 2 + radius, cy + height / 2 - radius, Math.PI / 2],
            [cx - width / 2 + radius, cy - height / 2 + radius, Math.PI]
        ];
        for (const [x, y, start] of corners) {
            for (let i = 0; i <= segments; i += 1) {
                const angle = start + (Math.PI / 2) * i / segments;
                points.push([x + radius * Math.cos(angle), y + radius * Math.sin(angle)]);
            }
        }
        return points;
    }

    // 把凸多边形的每个尖角用二次贝塞尔近似成圆角。
    function roundPolygon(points, radius, segments = 3) {
        const out = [];
        const count = points.length;
        for (let i = 0; i < count; i += 1) {
            const previous = points[(i + count - 1) % count];
            const corner = points[i];
            const next = points[(i + 1) % count];
            const toPrevious = unit([previous[0] - corner[0], previous[1] - corner[1], 0]);
            const toNext = unit([next[0] - corner[0], next[1] - corner[1], 0]);
            const start = [corner[0] + toPrevious[0] * radius, corner[1] + toPrevious[1] * radius];
            const end = [corner[0] + toNext[0] * radius, corner[1] + toNext[1] * radius];
            for (let s = 0; s <= segments; s += 1) {
                const t = s / segments;
                const u = 1 - t;
                out.push([
                    u * u * start[0] + 2 * u * t * corner[0] + t * t * end[0],
                    u * u * start[1] + 2 * u * t * corner[1] + t * t * end[1]
                ]);
            }
        }
        return out;
    }

    // 轮毂齿形轮廓：半径按余弦在 base ± amp 之间起伏。
    function gearProfile(cx, cy, teeth, base, amplitude, phase = 0) {
        const steps = teeth * 6;
        const points = [];
        for (let i = 0; i < steps; i += 1) {
            const angle = i * TAU / steps;
            const radius = base + amplitude * Math.cos(teeth * (angle - phase));
            points.push([cx + radius * Math.cos(angle), cy + radius * Math.sin(angle)]);
        }
        return points;
    }

    // 轮拱轮廓：从 (x0, yBottom) 向上、越过拱顶、再回到 (x1, yBottom)。
    function archOutline(x0, x1, yBottom, yTop, radius, segments = 4) {
        const points = [[x0, yBottom]];
        for (let i = 0; i <= segments; i += 1) {
            const angle = Math.PI - (Math.PI / 2) * i / segments;
            points.push([x0 + radius + radius * Math.cos(angle), yTop - radius + radius * Math.sin(angle)]);
        }
        for (let i = 0; i <= segments; i += 1) {
            const angle = Math.PI / 2 - (Math.PI / 2) * i / segments;
            points.push([x1 - radius + radius * Math.cos(angle), yTop - radius + radius * Math.sin(angle)]);
        }
        points.push([x1, yBottom]);
        return points;
    }

    function catmullRom(points, steps) {
        const out = [];
        const at = (index) => points[Math.max(0, Math.min(points.length - 1, index))];
        for (let i = 0; i < points.length - 1; i += 1) {
            const p0 = at(i - 1);
            const p1 = at(i);
            const p2 = at(i + 1);
            const p3 = at(i + 2);
            for (let s = 0; s < steps; s += 1) {
                const t = s / steps;
                const t2 = t * t;
                const t3 = t2 * t;
                out.push([0, 1, 2].map((k) => 0.5 * (
                    2 * p1[k]
                    + (-p0[k] + p2[k]) * t
                    + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2
                    + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3
                )));
            }
        }
        out.push(points[points.length - 1].slice());
        return out;
    }

    function createBuilder() {
        const out = [];

        const push = (p, n, m) => {
            out.push(p[0], p[1], p[2], n[0], n[1], n[2], m.c[0], m.c[1], m.c[2], m.m, m.r, m.e);
        };

        // 输出凸多边形（扇形三角化）。绕序按“几何法线与顶点法线同向”自动修正。
        function poly(points, normals, m) {
            const count = points.length;
            if (count < 3) return;
            const single = typeof normals[0] === "number";
            const normalAt = (index) => (single ? normals : normals[index]);
            let gx = 0;
            let gy = 0;
            let gz = 0;
            let rx = 0;
            let ry = 0;
            let rz = 0;
            for (let i = 0; i < count; i += 1) {
                const p = points[i];
                const q = points[(i + 1) % count];
                const n = normalAt(i);
                gx += (p[1] - q[1]) * (p[2] + q[2]);
                gy += (p[2] - q[2]) * (p[0] + q[0]);
                gz += (p[0] - q[0]) * (p[1] + q[1]);
                rx += n[0];
                ry += n[1];
                rz += n[2];
            }
            if (gx * rx + gy * ry + gz * rz === 0 && gx * gx + gy * gy + gz * gz === 0) return;
            const flip = gx * rx + gy * ry + gz * rz < 0;
            for (let i = 1; i < count - 1; i += 1) {
                const order = flip ? [0, i + 1, i] : [0, i, i + 1];
                const a = points[order[0]];
                const b = points[order[1]];
                const c = points[order[2]];
                const area = cross(sub(b, a), sub(c, a));
                if (area[0] * area[0] + area[1] * area[1] + area[2] * area[2] < 1e-24) continue;
                for (const k of order) push(points[k], normalAt(k), m);
            }
        }

        const rotate = (v, rot) => {
            let [x, y, z] = v;
            const [rx, ry, rz] = rot;
            if (rx) {
                const c = Math.cos(rx);
                const s = Math.sin(rx);
                [y, z] = [c * y - s * z, s * y + c * z];
            }
            if (ry) {
                const c = Math.cos(ry);
                const s = Math.sin(ry);
                [x, z] = [c * x + s * z, -s * x + c * z];
            }
            if (rz) {
                const c = Math.cos(rz);
                const s = Math.sin(rz);
                [x, y] = [c * x - s * y, s * x + c * y];
            }
            return [x, y, z];
        };

        // 轴对齐盒体（w 沿 X、h 沿 Y、l 沿 Z），带倒角以产生边缘高光；rot 为绕盒心的欧拉角。
        function box(cx, cy, cz, w, h, l, m, opts = {}) {
            const hw = w / 2;
            const hh = h / 2;
            const hl = l / 2;
            const rot = opts.rot;
            const bevel = Math.max(0, Math.min(opts.bevel ?? 0.0008, hw * 0.8, hh * 0.8, hl * 0.8));
            const point = (x, y, z) => {
                const q = rot ? rotate([x, y, z], rot) : [x, y, z];
                return [q[0] + cx, q[1] + cy, q[2] + cz];
            };
            const normal = (n) => (rot ? rotate(n, rot) : n);
            if (bevel < 1e-6) {
                const corners = [
                    [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                    [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]
                ].map(([sx, sy, sz]) => point(sx * hw, sy * hh, sz * hl));
                poly([corners[3], corners[2], corners[1], corners[0]], normal([0, 0, -1]), m);
                poly([corners[4], corners[5], corners[6], corners[7]], normal([0, 0, 1]), m);
                poly([corners[0], corners[1], corners[5], corners[4]], normal([0, -1, 0]), m);
                poly([corners[7], corners[6], corners[2], corners[3]], normal([0, 1, 0]), m);
                poly([corners[1], corners[2], corners[6], corners[5]], normal([1, 0, 0]), m);
                poly([corners[4], corners[7], corners[3], corners[0]], normal([-1, 0, 0]), m);
                return;
            }
            const corners = {};
            for (const sx of [-1, 1]) {
                for (const sy of [-1, 1]) {
                    for (const sz of [-1, 1]) {
                        corners[`${sx},${sy},${sz}`] = {
                            x: point(sx * hw, sy * (hh - bevel), sz * (hl - bevel)),
                            y: point(sx * (hw - bevel), sy * hh, sz * (hl - bevel)),
                            z: point(sx * (hw - bevel), sy * (hh - bevel), sz * hl),
                            nx: normal([sx, 0, 0]),
                            ny: normal([0, sy, 0]),
                            nz: normal([0, 0, sz])
                        };
                    }
                }
            }
            const at = (sx, sy, sz) => corners[`${sx},${sy},${sz}`];
            for (const s of [-1, 1]) {
                const a = at(s, -1, -1);
                const b = at(s, 1, -1);
                const c = at(s, 1, 1);
                const d = at(s, -1, 1);
                poly([a.x, b.x, c.x, d.x], [a.nx, b.nx, c.nx, d.nx], m);
                const e = at(-1, s, -1);
                const f = at(1, s, -1);
                const g = at(1, s, 1);
                const h = at(-1, s, 1);
                poly([e.y, f.y, g.y, h.y], [e.ny, f.ny, g.ny, h.ny], m);
                const i = at(-1, -1, s);
                const j = at(1, -1, s);
                const k = at(1, 1, s);
                const l = at(-1, 1, s);
                poly([i.z, j.z, k.z, l.z], [i.nz, j.nz, k.nz, l.nz], m);
            }
            for (const s of [-1, 1]) {
                for (const t of [-1, 1]) {
                    const a = at(s, t, -1);
                    const b = at(s, t, 1);
                    poly([a.x, b.x, b.y, a.y], [a.nx, b.nx, b.ny, a.ny], m);
                    const c = at(s, -1, t);
                    const d = at(s, 1, t);
                    poly([c.x, d.x, d.z, c.z], [c.nx, d.nx, d.nz, c.nz], m);
                    const e = at(-1, s, t);
                    const f = at(1, s, t);
                    poly([e.y, f.y, f.z, e.z], [e.ny, f.ny, f.nz, e.nz], m);
                }
            }
            for (const sx of [-1, 1]) {
                for (const sy of [-1, 1]) {
                    for (const sz of [-1, 1]) {
                        const k = at(sx, sy, sz);
                        poly([k.x, k.y, k.z], [k.nx, k.ny, k.nz], m);
                    }
                }
            }
        }

        // 任意方向的圆柱/圆台，侧面法线平滑，可选端部倒角。
        function cyl(a, b, radius, m, opts = {}) {
            const r0 = radius;
            const r1 = opts.r1 ?? radius;
            const segments = opts.segments || 12;
            const axis = sub(b, a);
            const length = Math.hypot(axis[0], axis[1], axis[2]);
            if (length < 1e-9) return;
            const d = axis.map((value) => value / length);
            const reference = Math.abs(d[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
            const u = unit(cross(d, reference));
            const v = cross(d, u);
            const bevel = Math.max(0, Math.min(opts.bevel ?? 0, length * 0.3, r0 * 0.6, r1 * 0.6));
            const slope = (r0 - r1) / length;
            const radial = (i) => {
                const angle = i * TAU / segments;
                return [0, 1, 2].map((k) => u[k] * Math.cos(angle) + v[k] * Math.sin(angle));
            };
            const ring = (center, r) => Array.from({ length: segments }, (_, i) => {
                const n = radial(i);
                return [0, 1, 2].map((k) => center[k] + r * n[k]);
            });
            const sideNormal = (i) => unit(radial(i).map((value, k) => value + d[k] * slope));
            const negative = d.map((value) => -value);
            const along = (origin, distance) => origin.map((value, k) => value + d[k] * distance);
            const spec = [];
            if (bevel > 1e-6) {
                spec.push([a, r0 - bevel, () => negative]);
                spec.push([along(a, bevel), r0, sideNormal]);
                spec.push([along(b, -bevel), r1, sideNormal]);
                spec.push([b, r1 - bevel, () => d]);
            } else {
                spec.push([a, r0, sideNormal]);
                spec.push([b, r1, sideNormal]);
            }
            const rings = spec.map(([center, r]) => ring(center, r));
            for (let s = 0; s < rings.length - 1; s += 1) {
                const normalA = spec[s][2];
                const normalB = spec[s + 1][2];
                for (let i = 0; i < segments; i += 1) {
                    const j = (i + 1) % segments;
                    poly(
                        [rings[s][i], rings[s][j], rings[s + 1][j], rings[s + 1][i]],
                        [normalA(i), normalA(j), normalB(j), normalB(i)],
                        m
                    );
                }
            }
            if (opts.caps !== false) {
                poly(rings[0], negative, m);
                poly(rings[rings.length - 1], d, m);
            }
        }

        function sphere(center, radius, m, opts = {}) {
            const segments = opts.segments || 14;
            const rings = opts.rings || 8;
            const scale = opts.scale || [1, 1, 1];
            const vertex = (i, j) => {
                const phi = Math.PI * j / rings;
                const theta = TAU * i / segments;
                const n = [
                    Math.sin(phi) * Math.cos(theta),
                    Math.cos(phi),
                    Math.sin(phi) * Math.sin(theta)
                ];
                return {
                    p: [0, 1, 2].map((k) => center[k] + radius * scale[k] * n[k]),
                    n: unit([n[0] / scale[0], n[1] / scale[1], n[2] / scale[2]])
                };
            };
            for (let j = 0; j < rings; j += 1) {
                for (let i = 0; i < segments; i += 1) {
                    const a = vertex(i, j);
                    const b = vertex(i + 1, j);
                    const c = vertex(i + 1, j + 1);
                    const d = vertex(i, j + 1);
                    if (j > 0) poly([a.p, b.p, c.p], [a.n, b.n, c.n], m);
                    if (j < rings - 1) poly([a.p, c.p, d.p], [a.n, c.n, d.n], m);
                }
            }
        }

        // 旋转体：profile 为 (半径, 轴向高度) 折线，在 (r, h) 平面内按逆时针给出；
        // smooth[i] 为 true 的折点会与相邻线段平均法线，得到圆滑过渡。
        function lathe(center, axis, profile, m, opts = {}) {
            const segments = opts.segments || 16;
            const smooth = opts.smooth || [];
            const d = unit(axis);
            const reference = Math.abs(d[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
            const u = unit(cross(d, reference));
            const v = cross(d, u);
            const segmentNormals = [];
            for (let i = 0; i < profile.length - 1; i += 1) {
                const dr = profile[i + 1][0] - profile[i][0];
                const dh = profile[i + 1][1] - profile[i][1];
                const length = Math.hypot(dr, dh) || 1;
                segmentNormals.push([dh / length, -dr / length]);
            }
            const normalAt = (segment, end) => {
                const own = segmentNormals[segment];
                const other = end === 0 ? segment - 1 : segment + 1;
                if (smooth[end === 0 ? segment : segment + 1] && other >= 0 && other < segmentNormals.length) {
                    const blended = segmentNormals[other];
                    const length = Math.hypot(own[0] + blended[0], own[1] + blended[1]) || 1;
                    return [(own[0] + blended[0]) / length, (own[1] + blended[1]) / length];
                }
                return own;
            };
            const point = (r, h, i) => {
                const angle = i * TAU / segments;
                return [0, 1, 2].map((k) => center[k] + d[k] * h + r * (u[k] * Math.cos(angle) + v[k] * Math.sin(angle)));
            };
            const normal = (nr, nh, i) => {
                const angle = i * TAU / segments;
                return [0, 1, 2].map((k) => d[k] * nh + nr * (u[k] * Math.cos(angle) + v[k] * Math.sin(angle)));
            };
            for (let s = 0; s < profile.length - 1; s += 1) {
                const [r0, h0] = profile[s];
                const [r1, h1] = profile[s + 1];
                if (r0 < 1e-7 && r1 < 1e-7) continue;
                const n0 = normalAt(s, 0);
                const n1 = normalAt(s, 1);
                for (let i = 0; i < segments; i += 1) {
                    const j = (i + 1) % segments;
                    poly(
                        [point(r0, h0, i), point(r0, h0, j), point(r1, h1, j), point(r1, h1, i)],
                        [normal(n0[0], n0[1], i), normal(n0[0], n0[1], j), normal(n1[0], n1[1], j), normal(n1[0], n1[1], i)],
                        m
                    );
                }
            }
        }

        // 把二维轮廓沿坐标轴挤出成柱体。axis: "z"（轮廓 [x, y]）、"y"（轮廓 [x, z]）、"x"（轮廓 [z, y]）。
        function extrude(profile, t0, t1, m, opts = {}) {
            const axis = opts.axis || "z";
            let points = profile.map((p) => [p[0], p[1]]);
            if (signedArea(points) < 0) points = points.slice().reverse();
            const lo = Math.min(t0, t1);
            const hi = Math.max(t0, t1);
            const place = (p, t) => (axis === "y" ? [p[0], t, p[1]] : axis === "x" ? [t, p[1], p[0]] : [p[0], p[1], t]);
            const direction = axis === "y" ? [0, 1, 0] : axis === "x" ? [1, 0, 0] : [0, 0, 1];
            const opposite = direction.map((value) => -value);
            for (const [a, b, c] of triangulate(points)) {
                poly([place(points[a], hi), place(points[b], hi), place(points[c], hi)], direction, m);
                poly([place(points[a], lo), place(points[b], lo), place(points[c], lo)], opposite, m);
            }
            for (let i = 0; i < points.length; i += 1) {
                const p = points[i];
                const q = points[(i + 1) % points.length];
                const dx = q[0] - p[0];
                const dy = q[1] - p[1];
                const length = Math.hypot(dx, dy);
                if (length < 1e-9) continue;
                const n2 = [dy / length, -dx / length];
                const n = axis === "y" ? [n2[0], 0, n2[1]] : axis === "x" ? [0, n2[1], n2[0]] : [n2[0], n2[1], 0];
                poly([place(p, lo), place(q, lo), place(q, hi), place(p, hi)], n, m);
            }
        }

        // 沿折线（或 Catmull-Rom 曲线）生成圆管，用于线缆。
        function tube(path, radius, m, opts = {}) {
            const sides = opts.sides || 6;
            const points = opts.curve ? catmullRom(path, opts.curve) : path;
            const count = points.length;
            if (count < 2) return;
            const tangent = (i) => unit(sub(points[Math.min(i + 1, count - 1)], points[Math.max(i - 1, 0)]));
            const rings = [];
            const normals = [];
            let frame = null;
            for (let i = 0; i < count; i += 1) {
                const t = tangent(i);
                if (!frame) {
                    const reference = Math.abs(t[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
                    frame = unit(cross(t, reference));
                } else {
                    const projection = frame[0] * t[0] + frame[1] * t[1] + frame[2] * t[2];
                    frame = unit(frame.map((value, k) => value - t[k] * projection));
                }
                const binormal = cross(t, frame);
                const radial = Array.from({ length: sides }, (_, k) => {
                    const angle = k * TAU / sides;
                    return [0, 1, 2].map((c) => frame[c] * Math.cos(angle) + binormal[c] * Math.sin(angle));
                });
                rings.push(radial.map((n) => [0, 1, 2].map((c) => points[i][c] + radius * n[c])));
                normals.push(radial);
            }
            for (let i = 0; i < count - 1; i += 1) {
                for (let k = 0; k < sides; k += 1) {
                    const j = (k + 1) % sides;
                    poly(
                        [rings[i][k], rings[i][j], rings[i + 1][j], rings[i + 1][k]],
                        [normals[i][k], normals[i][j], normals[i + 1][j], normals[i + 1][k]],
                        m
                    );
                }
            }
            poly(rings[0], tangent(0).map((value) => -value), m);
            poly(rings[count - 1], tangent(count - 1), m);
        }

        return { out, box, cyl, sphere, lathe, extrude, tube };
    }

    function buildClawpi({ box, cyl, lathe, extrude, tube }) {
        const alu = material([188, 192, 196], 0.7, 0.32);
        const aluMid = material([136, 142, 148], 0.7, 0.36);
        const aluDark = material([56, 59, 64], 0.6, 0.4);
        const black = material([27, 30, 34], 0, 0.5);
        const blackGloss = material([15, 17, 20], 0, 0.15);
        const interior = material([13, 15, 18], 0, 0.8);
        const rubber = material([60, 63, 68], 0, 0.9);
        const rubberAlt = material([50, 53, 57], 0, 0.9);
        const hubPlastic = material([200, 204, 207], 0, 0.4);
        const pcb = material([24, 100, 66], 0, 0.45);
        const pcbDark = material([16, 70, 50], 0, 0.5);
        const chip = material([20, 22, 25], 0, 0.35);
        const tin = material([196, 200, 204], 0.9, 0.28);
        const wireBlack = material([18, 19, 22], 0, 0.5);
        const wireRed = material([190, 44, 40], 0, 0.5);
        const wireOrange = material([228, 120, 40], 0, 0.5);
        const wireYellow = material([228, 192, 52], 0, 0.5);
        const labelGreen = material([62, 190, 96], 0, 0.5);
        const labelWhite = material([238, 236, 228], 0, 0.6);
        const labelRed = material([202, 48, 44], 0, 0.55);
        const lens = material([20, 38, 70], 0, 0.07);

        // ---- 底盘：深色阳极氧化侧板（带 H 形镂空）、底板、银色顶板 ----
        box(-0.001, 0.038, 0, 0.180, 0.044, 0.098, interior, { bevel: 0 });
        for (const side of [-1, 1]) {
            box(-0.0005, 0.041, side * 0.0515, 0.188, 0.042, 0.003, aluDark, { bevel: 0.0006 });
            const zd = side * 0.0533;
            box(-0.0105, 0.041, zd, 0.0046, 0.020, 0.0006, interior, { bevel: 0 });
            box(0.0025, 0.041, zd, 0.0046, 0.020, 0.0006, interior, { bevel: 0 });
            box(-0.0040, 0.041, zd, 0.0130, 0.0046, 0.0006, interior, { bevel: 0 });
            box(0.0300, 0.041, zd, 0.0060, 0.0060, 0.0006, interior, { bevel: 0 });
            box(-0.0400, 0.041, zd, 0.0060, 0.0060, 0.0006, interior, { bevel: 0 });
            for (const x of [0.086, -0.086]) {
                cyl([x, 0.054, side * 0.053], [x, 0.054, side * 0.0538], 0.0022, tin, { segments: 8 });
            }
        }
        box(-0.0005, 0.0175, 0, 0.188, 0.003, 0.100, aluDark, { bevel: 0.0006 });
        box(0.022, 0.0635, 0, 0.144, 0.003, 0.106, alu, { bevel: 0.0008 });

        // ---- 前后保险杠：银色铝板、透气孔与标签 ----
        box(0.0945, 0.037, 0, 0.003, 0.050, 0.104, alu, { bevel: 0.0008 });
        box(0.0963, 0.046, 0, 0.0006, 0.020, 0.040, interior, { bevel: 0 });
        box(-0.0945, 0.027, 0, 0.003, 0.036, 0.104, alu, { bevel: 0.0008 });
        box(-0.0964, 0.026, 0, 0.0006, 0.016, 0.042, labelRed, { bevel: 0 });
        box(-0.0968, 0.026, 0, 0.0006, 0.0125, 0.037, labelWhite, { bevel: 0 });
        for (const side of [-1, 1]) {
            for (let i = 0; i < 3; i += 1) {
                for (let j = 0; j < 3; j += 1) {
                    box(-0.0962, 0.017 + j * 0.007, side * (0.030 + i * 0.007), 0.0006, 0.003, 0.003, interior, { bevel: 0 });
                }
            }
        }

        // ---- 车尾银色电机仓与黑色激光雷达塔 ----
        box(-0.0715, 0.0675, 0, 0.043, 0.045, 0.078, alu, { bevel: 0.0012 });
        for (const side of [-1, 1]) {
            box(-0.0932, 0.080, side * 0.019, 0.0006, 0.0042, 0.022, interior, { bevel: 0 });
            box(-0.0932, 0.055, side * 0.019, 0.0006, 0.0042, 0.022, interior, { bevel: 0 });
            for (const dz of [-0.005, 0, 0.005]) {
                box(-0.0932, 0.0675, side * 0.019 + dz, 0.0006, 0.003, 0.003, interior, { bevel: 0 });
            }
        }
        box(-0.069, 0.0915, 0, 0.058, 0.003, 0.088, alu, { bevel: 0.0008 });
        box(-0.069, 0.0935, 0, 0.054, 0.001, 0.084, black, { bevel: 0 });
        box(-0.069, 0.108, 0, 0.042, 0.030, 0.054, black, { bevel: 0.0015 });
        for (const y of [0.104, 0.110, 0.116]) {
            box(-0.0903, y, 0, 0.0006, 0.0028, 0.032, interior, { bevel: 0 });
        }
        for (const x of [-0.094, -0.044]) {
            for (const z of [-0.039, 0.039]) {
                cyl([x, 0.093, z], [x, 0.127, z], 0.003, black, { segments: 8 });
            }
        }
        box(-0.069, 0.1285, 0, 0.058, 0.003, 0.088, aluDark, { bevel: 0.0008 });
        cyl([-0.069, 0.130, 0], [-0.069, 0.138, 0], 0.0245, black, { segments: 22, bevel: 0.001 });
        cyl([-0.069, 0.138, 0], [-0.069, 0.166, 0], 0.021, blackGloss, { segments: 22, bevel: 0.0015 });
        cyl([-0.069, 0.166, 0], [-0.069, 0.168, 0], 0.0185, black, { segments: 22 });
        box(-0.0904, 0.147, 0, 0.0008, 0.012, 0.022, labelGreen, { bevel: 0 });

        // ---- 甲板：黑色罩壳、绿色电路板、主控与线束 ----
        box(-0.026, 0.0735, 0, 0.044, 0.017, 0.072, black, { bevel: 0.0015 });
        box(0.045, 0.0665, 0, 0.066, 0.002, 0.072, pcb, { bevel: 0.0004 });
        box(0.030, 0.0690, 0.016, 0.018, 0.003, 0.016, pcbDark, { bevel: 0.0004 });
        box(0.060, 0.0710, -0.018, 0.020, 0.007, 0.018, tin, { bevel: 0.0008 });
        box(0.040, 0.0700, -0.004, 0.010, 0.005, 0.014, chip, { bevel: 0.0004 });
        box(0.070, 0.0690, 0.026, 0.010, 0.005, 0.012, chip, { bevel: 0.0004 });
        for (const z of [-0.034, -0.026, -0.018]) {
            box(0.020, 0.0690, z, 0.006, 0.004, 0.004, tin, { bevel: 0.0004 });
        }
        for (const [x, z] of [[-0.044, 0.044], [-0.044, -0.044], [0.088, 0.047], [0.088, -0.047]]) {
            cyl([x, 0.065, z], [x, 0.0662, z], 0.0022, tin, { segments: 8 });
        }
        tube([[-0.010, 0.083, 0.030], [-0.030, 0.100, 0.046], [-0.052, 0.112, 0.042], [-0.060, 0.100, 0.030]], 0.0022, wireBlack, { curve: 3 });
        tube([[0.060, 0.072, -0.030], [0.080, 0.082, -0.036], [0.092, 0.080, -0.020]], 0.0018, wireOrange, { curve: 3 });
        tube([[0.058, 0.072, -0.026], [0.078, 0.080, -0.030], [0.092, 0.078, -0.016]], 0.0015, wireYellow, { curve: 3 });
        tube([[-0.052, 0.110, 0.028], [-0.040, 0.118, 0.058], [-0.070, 0.102, 0.068], [-0.090, 0.086, 0.060]], 0.002, wireRed, { curve: 3 });
        tube([[-0.050, 0.106, 0.030], [-0.036, 0.112, 0.060], [-0.066, 0.096, 0.070], [-0.088, 0.082, 0.062]], 0.0018, wireBlack, { curve: 3 });
        tube([[0.020, 0.070, -0.050], [0.000, 0.048, -0.086], [-0.050, 0.038, -0.082], [-0.082, 0.060, -0.060]], 0.0024, wireBlack, { curve: 4 });

        // ---- 前置云台摄像头：银色 U 形支架 + 黑色机身 ----
        const arm = [[0.050, 0.066], [0.084, 0.066], [0.084, 0.132], [0.074, 0.132], [0.050, 0.092]];
        for (const side of [-1, 1]) {
            extrude(arm, side * 0.0205, side * 0.0225, alu);
        }
        extrude(
            [[-0.0225, 0.086], [0.0225, 0.086], [0.0225, 0.126], [0.012, 0.134], [-0.012, 0.134], [-0.0225, 0.126]],
            0.0555, 0.0585, alu, { axis: "x" }
        );
        box(0.074, 0.120, 0, 0.024, 0.030, 0.038, black, { bevel: 0.0012 });
        cyl([0.086, 0.120, 0], [0.0872, 0.120, 0], 0.0135, tin, { segments: 18 });
        cyl([0.0872, 0.120, 0], [0.0945, 0.120, 0], 0.0118, blackGloss, { segments: 18, bevel: 0.0008 });
        cyl([0.0945, 0.120, 0], [0.0952, 0.120, 0], 0.0082, lens, { segments: 16 });
        box(0.090, 0.079, 0, 0.012, 0.020, 0.034, black, { bevel: 0.001 });
        tube([[0.090, 0.086, -0.016], [0.074, 0.090, -0.040], [0.044, 0.080, -0.044]], 0.0016, wireYellow, { curve: 3 });
        tube([[0.090, 0.084, -0.016], [0.072, 0.087, -0.042], [0.042, 0.078, -0.046]], 0.0016, wireRed, { curve: 3 });

        // ---- 前置双指夹爪：镂空铝夹板 + 舵机 ----
        box(0.099, 0.052, 0, 0.004, 0.044, 0.050, alu, { bevel: 0.0008 });
        for (const side of [-1, 1]) {
            extrude([[0.101, 0.030], [0.101, 0.074], [0.118, 0.030]], side * 0.0205, side * 0.0225, alu);
        }
        box(0.112, 0.058, 0, 0.020, 0.026, 0.024, black, { bevel: 0.001 });
        box(0.112, 0.0713, 0, 0.012, 0.0006, 0.014, labelWhite, { bevel: 0 });
        box(0.121, 0.057, 0, 0.006, 0.022, 0.058, alu, { bevel: 0.0008 });
        const finger = [[0.118, 0.004], [0.118, 0.028], [0.150, 0.034], [0.178, 0.028], [0.192, 0.012], [0.188, 0.004], [0.176, 0.012], [0.152, 0.016], [0.134, 0.012]];
        for (const side of [-1, 1]) {
            const outline = finger.map(([x, z]) => [x, z * side]);
            extrude(outline, 0.046, 0.050, alu, { axis: "y" });
            extrude(outline, 0.064, 0.068, alu, { axis: "y" });
            for (const [x, z] of [[0.124, 0.016], [0.150, 0.025], [0.174, 0.022]]) {
                cyl([x, 0.050, z * side], [x, 0.064, z * side], 0.0022, aluMid, { segments: 8 });
            }
            box(0.186, 0.057, side * 0.008, 0.008, 0.014, 0.005, rubber, { bevel: 0.0006 });
        }

        // ---- 四轮麦克纳姆轮：轮径 59 mm、胎宽 30 mm，12 个 45° 斜向滚子 ----
        const roller = [[0.0001, -0.0125], [0.0042, -0.0125], [0.0064, -0.0075], [0.0072, 0], [0.0064, 0.0075], [0.0042, 0.0125], [0.0001, 0.0125]];
        const rollerSmooth = [false, false, true, true, true, false, false];
        const wheel = (x, zc, side) => {
            const y = 0.0295;
            const zi = zc - side * 0.015;
            const zo = zc + side * 0.015;
            cyl([x, y, zi + side * 0.003], [x, y, zo - side * 0.003], 0.0125, black, { segments: 12 });
            const gear = gearProfile(x, y, 12, 0.0245, 0.0035);
            extrude(gear, zo - side * 0.003, zo, hubPlastic);
            extrude(gear, zi, zi + side * 0.003, hubPlastic);
            cyl([x, y, zo], [x, y, zo + side * 0.0006], 0.0160, interior, { segments: 16 });
            for (let i = 0; i < 8; i += 1) {
                const angle = i * TAU / 8;
                box(
                    x + 0.0102 * Math.cos(angle), y + 0.0102 * Math.sin(angle), zo + side * 0.0009,
                    0.0105, 0.0024, 0.0008, hubPlastic, { rot: [0, 0, angle], bevel: 0 }
                );
            }
            cyl([x, y, zo], [x, y, zo + side * 0.0022], 0.0050, hubPlastic, { segments: 10 });
            cyl([x, y, zo + side * 0.0022], [x, y, zo + side * 0.0026], 0.0024, interior, { segments: 8 });
            for (let i = 0; i < 12; i += 1) {
                const angle = i * TAU / 12;
                const axis = [-Math.sin(angle) * 0.7071, Math.cos(angle) * 0.7071, 0.7071 * side];
                lathe(
                    [x + 0.0222 * Math.cos(angle), y + 0.0222 * Math.sin(angle), zc],
                    axis, roller, i % 2 ? rubber : rubberAlt,
                    { segments: 8, smooth: rollerSmooth }
                );
            }
        };
        for (const x of [0.06315, -0.07182]) {
            for (const side of [-1, 1]) {
                cyl([x, 0.0295, side * 0.049], [x, 0.0295, side * 0.0555], 0.0105, black, { segments: 12 });
                wheel(x, side * 0.06977, side);
            }
        }
    }

    function buildLegacy({ box, cyl, lathe, extrude }) {
        const shell = material([218, 216, 208], 0, 0.42);
        const seam = material([150, 149, 143], 0, 0.6);
        const glass = material([22, 26, 31], 0, 0.1);
        const tire = material([21, 22, 24], 0, 0.88);
        const tread = material([33, 34, 36], 0, 0.9);
        const rim = material([20, 21, 23], 0.25, 0.36);
        const gold = material([198, 162, 86], 1, 0.3);
        const brass = material([178, 148, 80], 1, 0.36);
        const black = material([24, 26, 29], 0, 0.5);
        const blackGloss = material([14, 15, 18], 0, 0.14);
        const pcb = material([24, 92, 62], 0, 0.45);
        const blue = material([28, 76, 166], 0, 0.42);
        const white = material([238, 238, 232], 0, 0.5);
        const red = material([192, 46, 42], 0, 0.5);
        const dark = material([13, 14, 16], 0, 0.85);
        const lens = material([18, 34, 62], 0, 0.07);
        const tin = material([190, 194, 198], 0.9, 0.3);

        const SILL = 0.026;
        const HOOD = 0.081;
        const ROOF = 0.140;
        const FRONT = 0.141;
        const REAR = -0.155;
        const HALF = 0.085;
        const SLANT = Math.atan2(0.017, 0.059);

        // ---- 白色车壳：带前后轮拱缺口的侧面轮廓整体挤出，轮拱内衬与车内为深色 ----
        const body = [[REAR, SILL]];
        body.push(...archOutline(-0.115, -0.035, SILL, 0.084, 0.010));
        body.push(...archOutline(0.030, 0.125, SILL, 0.078, 0.010));
        body.push([FRONT, SILL], [FRONT, HOOD], [0.095, HOOD], [0.078, ROOF], [REAR, ROOF]);
        extrude(body, -HALF, HALF, shell);
        const liner = (x0, x1, top) => {
            const outer = archOutline(x0 - 0.0003, x1 + 0.0003, SILL, top + 0.0003, 0.0103);
            const inner = archOutline(x0 + 0.0007, x1 - 0.0007, SILL, top - 0.0007, 0.0093);
            extrude(outer.concat(inner.reverse()), -HALF + 0.0005, HALF - 0.0005, dark);
        };
        liner(-0.115, -0.035, 0.084);
        liner(0.030, 0.125, 0.078);
        box(-0.040, 0.082, 0, 0.220, 0.104, 0.128, dark, { bevel: 0 });
        box(0.103, 0.054, 0, 0.066, 0.048, 0.128, dark, { bevel: 0 });
        box(-0.007, 0.022, 0, 0.280, 0.010, 0.120, dark, { bevel: 0 });

        // ---- 侧面：三块深色车窗、车门缝、铰链与螺钉 ----
        const windows = [
            roundPolygon([[0.006, 0.100], [0.074, 0.100], [0.060, 0.125], [0.006, 0.125]], 0.003),
            roundRect(-0.045, 0.1125, 0.062, 0.025, 0.003),
            roundRect(-0.114, 0.1125, 0.040, 0.025, 0.003)
        ];
        for (const side of [-1, 1]) {
            const z0 = side > 0 ? HALF - 0.0004 : -HALF - 0.0005;
            const z1 = side > 0 ? HALF + 0.0005 : -HALF + 0.0004;
            for (const windowProfile of windows) extrude(windowProfile, z0, z1, glass);
            const zd = side * (HALF + 0.0003);
            box(-0.002, 0.113, zd, 0.001, 0.054, 0.0006, seam, { bevel: 0 });
            box(0.014, 0.086, zd, 0.032, 0.001, 0.0006, seam, { bevel: 0 });
            box(-0.036, 0.1375, side * (HALF + 0.0008), 0.014, 0.004, 0.0016, tin, { bevel: 0.0004 });
            box(-0.128, 0.1375, side * (HALF + 0.0008), 0.014, 0.004, 0.0016, tin, { bevel: 0.0004 });
            for (const [x, y] of [[0.074, 0.134], [0.084, 0.098]]) {
                cyl([x, y, side * HALF], [x, y, side * (HALF + 0.0008)], 0.0022, tin, { segments: 8 });
            }
        }

        // ---- 车头：圆形喇叭网、横向格栅、蓝色牌照与前置摄像头 ----
        const xf = FRONT + 0.0003;
        for (const side of [-1, 1]) {
            cyl([FRONT, 0.062, side * 0.060], [FRONT + 0.0006, 0.062, side * 0.060], 0.0155, black, { segments: 22 });
        }
        for (const y of [0.053, 0.062, 0.071]) {
            box(xf, y, 0, 0.0006, 0.0036, 0.066, black, { bevel: 0 });
        }
        box(xf, 0.042, 0, 0.0006, 0.0018, 0.156, black, { bevel: 0 });
        for (const y of [0.030, 0.0345, 0.039]) {
            box(xf, y, 0, 0.0006, 0.0022, 0.060, black, { bevel: 0 });
            for (const side of [-1, 1]) {
                for (const z of [0.058, 0.064, 0.070]) {
                    box(xf, y, side * z, 0.0006, 0.0026, 0.0034, black, { bevel: 0 });
                }
            }
        }
        for (const side of [-1, 1]) {
            for (const z of [0.044, 0.048]) {
                box(xf, 0.0345, side * z, 0.0006, 0.011, 0.0016, black, { bevel: 0 });
            }
            box(0.132, HOOD + 0.0003, side * 0.060, 0.003, 0.0006, 0.003, tin, { bevel: 0 });
            box(0.122, 0.084, side * 0.026, 0.010, 0.006, 0.008, black, { bevel: 0.0008 });
        }
        const plateNormal = [Math.cos(SLANT), Math.sin(SLANT)];
        const plateAt = (height, offset) => [
            0.095 - 0.017 * height + plateNormal[0] * offset,
            HOOD + 0.059 * height + plateNormal[1] * offset
        ];
        const [px, py] = plateAt(0.55, 0.0005);
        box(px, py, 0, 0.001, 0.030, 0.082, white, { rot: [0, 0, SLANT], bevel: 0 });
        const [bx, by] = plateAt(0.55, 0.0011);
        box(bx, by, 0, 0.0008, 0.026, 0.076, blue, { rot: [0, 0, SLANT], bevel: 0 });
        const [tx, ty] = plateAt(0.55, 0.0017);
        for (const z of [-0.024, 0.024]) {
            box(tx, ty, z, 0.0006, 0.012, 0.012, white, { rot: [0, 0, SLANT], bevel: 0 });
        }
        box(0.120, 0.108, 0, 0.022, 0.040, 0.044, black, { bevel: 0.0015 });
        cyl([0.131, 0.108, 0], [0.1325, 0.108, 0], 0.0155, tin, { segments: 20 });
        cyl([0.1325, 0.108, 0], [0.1385, 0.108, 0], 0.0135, blackGloss, { segments: 20, bevel: 0.0008 });
        cyl([0.1385, 0.108, 0], [0.1392, 0.108, 0], 0.0090, lens, { segments: 18 });

        // ---- 车尾：深色后窗、铭牌与两侧黑色凹槽 ----
        extrude(roundRect(0, 0.111, 0.124, 0.034, 0.004), REAR - 0.0005, REAR + 0.0004, glass, { axis: "x" });
        box(REAR - 0.0004, 0.067, 0, 0.0008, 0.030, 0.066, white, { bevel: 0 });
        box(REAR - 0.0009, 0.075, 0, 0.0006, 0.003, 0.040, red, { bevel: 0 });
        box(REAR - 0.0009, 0.066, 0, 0.0006, 0.0015, 0.056, red, { bevel: 0 });
        box(REAR - 0.0009, 0.059, 0, 0.0006, 0.0015, 0.056, red, { bevel: 0 });
        for (const side of [-1, 1]) {
            box(REAR - 0.0004, 0.044, side * 0.066, 0.0008, 0.016, 0.016, black, { bevel: 0 });
        }
        box(REAR - 0.0004, 0.030, 0, 0.0008, 0.006, 0.012, black, { bevel: 0 });

        // ---- 车顶：铜柱架高的绿色电路板平台、激光雷达、双天线 ----
        cyl([0.030, ROOF, 0], [0.030, 0.144, 0], 0.0245, black, { segments: 22, bevel: 0.001 });
        cyl([0.030, 0.144, 0], [0.030, 0.170, 0], 0.0215, black, { segments: 22, bevel: 0.0015 });
        cyl([0.030, 0.150, 0], [0.030, 0.163, 0], 0.0221, blackGloss, { segments: 22 });
        cyl([0.030, 0.170, 0], [0.030, 0.172, 0], 0.0190, black, { segments: 22 });
        box(-0.085, 0.150, 0, 0.110, 0.012, 0.120, black, { bevel: 0.0015 });
        box(-0.081, 0.160, 0, 0.138, 0.0016, 0.136, pcb, { bevel: 0.0004 });
        box(-0.120, 0.1625, 0.030, 0.022, 0.003, 0.018, black, { bevel: 0.0006 });
        box(-0.050, 0.1625, -0.030, 0.030, 0.003, 0.022, black, { bevel: 0.0006 });
        box(-0.080, 0.1625, -0.010, 0.026, 0.003, 0.016, tin, { bevel: 0.0006 });
        box(-0.020, 0.1625, 0.040, 0.010, 0.003, 0.022, tin, { bevel: 0.0006 });
        box(-0.020, 0.1625, -0.045, 0.008, 0.003, 0.016, black, { bevel: 0.0006 });
        box(-0.110, 0.1625, -0.035, 0.016, 0.003, 0.016, black, { bevel: 0.0006 });
        box(-0.075, 0.1625, 0.045, 0.030, 0.003, 0.010, tin, { bevel: 0.0006 });
        for (const x of [-0.146, -0.081, -0.016]) {
            for (const z of [-0.064, 0.064]) {
                cyl([x, ROOF, z], [x, 0.1592, z], 0.003, brass, { segments: 8 });
            }
        }
        for (const side of [-1, 1]) {
            cyl([-0.140, 0.1608, side * 0.040], [-0.140, 0.170, side * 0.040], 0.0055, black, { segments: 10 });
            cyl([-0.140, 0.170, side * 0.040], [-0.140, 0.245, side * 0.040], 0.0034, black, { segments: 8 });
            cyl([-0.140, 0.245, side * 0.040], [-0.140, 0.249, side * 0.040], 0.0038, black, { segments: 8 });
        }

        // ---- 四轮：轮径约 66 mm、胎宽 26 mm，前/后轮距 164.25/159.53 mm ----
        const tireProfile = [[0.0200, -0.013], [0.0300, -0.013], [0.0320, -0.010], [0.0320, 0.010], [0.0300, 0.013], [0.0200, 0.013], [0.0200, -0.013]];
        const tireSmooth = [false, false, true, true, true, false, false];
        const wheel = (x, zc, side) => {
            const y = 0.0332;
            lathe([x, y, zc], [0, 0, 1], tireProfile, tire, { segments: 22, smooth: tireSmooth });
            for (let i = 0; i < 16; i += 1) {
                for (const row of [-1, 1]) {
                    const angle = (i + (row > 0 ? 0.5 : 0)) * TAU / 16;
                    const lx = x + 0.0312 * Math.cos(angle);
                    const ly = y + 0.0312 * Math.sin(angle);
                    cyl([lx, ly, zc + row * 0.0015 - 0.0055], [lx, ly, zc + row * 0.0015 + 0.0055], 0.0022, tread, { segments: 5 });
                }
            }
            const drum = side > 0 ? [[0.0188, 0.008], [0, 0.008]] : [[0, -0.008], [0.0188, -0.008]];
            lathe([x, y, zc], [0, 0, 1], drum, dark, { segments: 20 });
            const lip = side > 0
                ? [[0.0205, 0.0135], [0.0185, 0.0135], [0.0185, 0.008]]
                : [[0.0185, -0.008], [0.0185, -0.0135], [0.0205, -0.0135]];
            lathe([x, y, zc], [0, 0, 1], lip, rim, { segments: 20 });
            for (let i = 0; i < 10; i += 1) {
                const angle = i * TAU / 10;
                box(
                    x + 0.0118 * Math.cos(angle), y + 0.0118 * Math.sin(angle), zc + side * 0.0105,
                    0.0135, 0.0026, 0.003, rim, { rot: [0, 0, angle], bevel: 0.0005 }
                );
            }
            cyl([x, y, zc + side * 0.008], [x, y, zc + side * 0.0135], 0.0062, rim, { segments: 12 });
            cyl([x, y, zc + side * 0.0135], [x, y, zc + side * 0.0165], 0.0036, gold, { segments: 8 });
        };
        wheel(0.068, 0.0817, 1);
        wheel(0.068, -0.0817, -1);
        wheel(-0.075, 0.0793, 1);
        wheel(-0.075, -0.0793, -1);
    }

    function compile(build, extra) {
        const builder = createBuilder();
        build(builder);
        const vertices = new Float32Array(builder.out);
        const min = [Infinity, Infinity, Infinity];
        const max = [-Infinity, -Infinity, -Infinity];
        for (let i = 0; i < vertices.length; i += STRIDE) {
            for (let k = 0; k < 3; k += 1) {
                min[k] = Math.min(min[k], vertices[i + k]);
                max[k] = Math.max(max[k], vertices[i + k]);
            }
        }
        return Object.freeze({
            vertices,
            triangles: vertices.length / STRIDE / 3,
            pivot: [(min[0] + max[0]) / 2, (min[2] + max[2]) / 2],
            ...extra
        });
    }

    window.AppRoverModels = Object.freeze({
        clawpi: compile(buildClawpi, { phase: -2.25, shadow: [-0.100, 0.100, -0.086, 0.086] }),
        legacy: compile(buildLegacy, { phase: -2.35, shadow: [-0.160, 0.146, -0.096, 0.096] })
    });
})();
