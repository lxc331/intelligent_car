// 左上角两辆车的实时渲染：优先 WebGL2（逐像素深度、PBR 风格光照、环境反射与地面阴影），
// 浏览器不支持 WebGL2 时退回 Canvas 2D 平面着色。模型数据来自 rover-brand-models.js。
(function () {
    "use strict";

    const brand = document.querySelector(".rover-brand");
    const catalog = window.AppRoverModels;
    if (!brand || !catalog) return;

    const STRIDE = 12;
    const TILT = 0.42;
    const FOV = 0.22;

    const VERTEX_SOURCE = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;
layout(location = 3) in vec3 aMat;
uniform mat4 uModel;
uniform mat4 uProj;
out vec3 vPos;
out vec3 vNormal;
out vec3 vColor;
out vec3 vMat;
out float vHeight;
void main() {
    vec4 p = uModel * vec4(aPos, 1.0);
    vPos = p.xyz;
    vNormal = mat3(uModel) * aNormal;
    vColor = aColor / 255.0;
    vMat = aMat;
    vHeight = aPos.y;
    gl_Position = uProj * p;
}`;

    const FRAGMENT_SOURCE = `#version 300 es
precision highp float;
in vec3 vPos;
in vec3 vNormal;
in vec3 vColor;
in vec3 vMat;
in float vHeight;
uniform vec3 uCamera;
uniform vec3 uUp;
out vec4 outColor;
const float PI = 3.14159265;

vec3 environment(vec3 dir, float rough) {
    float up = dot(dir, uUp);
    vec3 ground = vec3(0.06, 0.07, 0.09);
    vec3 horizon = vec3(0.32, 0.40, 0.50);
    vec3 sky = vec3(0.72, 0.82, 0.94);
    vec3 c = mix(ground, horizon, smoothstep(-0.45, 0.12, up));
    c = mix(c, sky, smoothstep(0.12, 0.95, up));
    float width = mix(0.05, 0.55, rough);
    float key = dot(dir, normalize(vec3(-0.45, 0.72, 0.52)));
    c += vec3(1.0, 0.97, 0.92) * 1.5 * smoothstep(0.92 - width, 0.985, key) * (1.0 - 0.75 * rough);
    float rim = dot(dir, normalize(vec3(0.62, 0.42, -0.66)));
    c += vec3(0.40, 0.72, 1.0) * 0.8 * smoothstep(0.90 - width, 0.97, rim) * (1.0 - 0.75 * rough);
    return c;
}

void main() {
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamera - vPos);
    if (dot(N, V) < 0.0) N = -N;

    vec3 base = pow(vColor, vec3(2.2));
    float metal = clamp(vMat.x, 0.0, 1.0);
    float rough = clamp(vMat.y, 0.08, 1.0);
    vec3 diffuse = base * (1.0 - metal);
    vec3 f0 = mix(vec3(0.04), base, metal);
    float alpha = rough * rough;
    float alpha2 = alpha * alpha;
    float ndv = max(dot(N, V), 1e-3);

    // 靠近地面的部位与朝下的面按环境遮蔽压暗
    float ao = mix(0.42, 1.0, smoothstep(0.0, 0.085, vHeight));
    ao *= 1.0 - 0.3 * clamp(-dot(N, uUp), 0.0, 1.0);

    vec3 lights[3] = vec3[3](
        normalize(vec3(-0.45, 0.72, 0.52)),
        normalize(vec3(0.72, 0.20, 0.66)),
        normalize(vec3(0.30, 0.50, -0.81))
    );
    vec3 radiance[3] = vec3[3](
        vec3(3.05, 2.95, 2.78),
        vec3(0.50, 0.58, 0.72),
        vec3(0.70, 0.90, 1.15)
    );
    vec3 color = vec3(0.0);
    for (int i = 0; i < 3; i++) {
        vec3 L = lights[i];
        float ndl = max(dot(N, L), 0.0);
        if (ndl <= 0.0) continue;
        vec3 H = normalize(L + V);
        float ndh = max(dot(N, H), 0.0);
        float vdh = max(dot(V, H), 0.0);
        float d = ndh * ndh * (alpha2 - 1.0) + 1.0;
        float distribution = alpha2 / (PI * d * d);
        float visibility = 0.5 / max(mix(2.0 * ndl * ndv, ndl + ndv, alpha), 1e-3);
        vec3 fresnel = f0 + (1.0 - f0) * pow(1.0 - vdh, 5.0);
        color += (diffuse / PI + distribution * visibility * fresnel) * radiance[i] * ndl;
    }

    float hemi = dot(N, uUp) * 0.5 + 0.5;
    vec3 irradiance = mix(vec3(0.10, 0.12, 0.16), vec3(0.44, 0.50, 0.60), hemi);
    color += diffuse * irradiance * ao;

    vec3 R = reflect(-V, N);
    vec3 envF = f0 + (max(vec3(1.0 - rough), f0) - f0) * pow(1.0 - ndv, 5.0);
    color += environment(R, rough) * envF * ao * mix(1.0, 0.5, rough);

    color += base * vMat.z;

    color = color / (color + vec3(0.85)) * 1.85;
    outColor = vec4(pow(clamp(color, 0.0, 1.0), vec3(1.0 / 2.2)), 1.0);
}`;

    const SHADOW_VERTEX_SOURCE = `#version 300 es
layout(location = 0) in vec2 aXZ;
uniform mat4 uSpin;
uniform mat4 uView;
uniform mat4 uProj;
out vec2 vXZ;
void main() {
    vXZ = aXZ;
    gl_Position = uProj * uView * (uSpin * vec4(aXZ.x, 0.0, aXZ.y, 1.0));
}`;

    const SHADOW_FRAGMENT_SOURCE = `#version 300 es
precision highp float;
in vec2 vXZ;
uniform vec4 uBox;
uniform float uRadius;
uniform float uSoft;
out vec4 outColor;
void main() {
    vec2 q = abs(vXZ - uBox.xy) - uBox.zw + uRadius;
    float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - uRadius;
    float a = (1.0 - smoothstep(-uSoft * 0.35, uSoft, d)) * 0.5;
    outColor = vec4(vec3(0.0, 0.012, 0.03) * a, a);
}`;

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

    const multiply = (a, b) => {
        const out = new Float32Array(16);
        for (let column = 0; column < 4; column += 1) {
            for (let row = 0; row < 4; row += 1) {
                let sum = 0;
                for (let k = 0; k < 4; k += 1) sum += a[k * 4 + row] * b[column * 4 + k];
                out[column * 4 + row] = sum;
            }
        }
        return out;
    };
    const rotationX = (angle) => {
        const c = Math.cos(angle);
        const s = Math.sin(angle);
        return new Float32Array([1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, 0, 0, 0, 1]);
    };
    const rotationY = (angle) => {
        const c = Math.cos(angle);
        const s = Math.sin(angle);
        return new Float32Array([c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0, 0, 0, 1]);
    };
    const translation = (x, y, z) => new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1]);
    const perspective = (fov, aspect, near, far) => {
        const f = 1 / Math.tan(fov / 2);
        const range = 1 / (near - far);
        return new Float32Array([
            f / aspect, 0, 0, 0,
            0, f, 0, 0,
            0, 0, (far + near) * range, -1,
            0, 0, 2 * far * near * range, 0
        ]);
    };

    // 统计模型旋转一周后在屏幕平面内的包围范围，用来把车充满画布。
    function measure(model) {
        const vertices = model.vertices;
        const cosTilt = Math.cos(TILT);
        const sinTilt = Math.sin(TILT);
        let halfW = 0;
        let yMin = Infinity;
        let yMax = -Infinity;
        const steps = 24;
        for (let s = 0; s < steps; s += 1) {
            const angle = s * Math.PI * 2 / steps;
            const c = Math.cos(angle);
            const s2 = Math.sin(angle);
            for (let i = 0; i < vertices.length; i += STRIDE * 6) {
                const x = vertices[i] - model.pivot[0];
                const y = vertices[i + 1];
                const z = vertices[i + 2] - model.pivot[1];
                const ax = c * x + s2 * z;
                const az = -s2 * x + c * z;
                const sy = cosTilt * y - sinTilt * az;
                if (Math.abs(ax) > halfW) halfW = Math.abs(ax);
                if (sy < yMin) yMin = sy;
                if (sy > yMax) yMax = sy;
            }
        }
        return { halfW, yMin, yMax };
    }

    function compileShader(gl, type, source) {
        const shader = gl.createShader(type);
        gl.shaderSource(shader, source);
        gl.compileShader(shader);
        if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
            console.error("车模着色器编译失败", gl.getShaderInfoLog(shader));
            gl.deleteShader(shader);
            return null;
        }
        return shader;
    }

    function linkProgram(gl, vertexSource, fragmentSource) {
        const vertex = compileShader(gl, gl.VERTEX_SHADER, vertexSource);
        const fragment = compileShader(gl, gl.FRAGMENT_SHADER, fragmentSource);
        if (!vertex || !fragment) return null;
        const program = gl.createProgram();
        gl.attachShader(program, vertex);
        gl.attachShader(program, fragment);
        gl.linkProgram(program);
        gl.deleteShader(vertex);
        gl.deleteShader(fragment);
        if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
            console.error("车模着色器链接失败", gl.getProgramInfoLog(program));
            gl.deleteProgram(program);
            return null;
        }
        return program;
    }

    function createGlRenderer(canvas, model, fit) {
        const gl = canvas.getContext("webgl2", { antialias: true, alpha: true, premultipliedAlpha: true });
        if (!gl) return null;
        const program = linkProgram(gl, VERTEX_SOURCE, FRAGMENT_SOURCE);
        const shadowProgram = linkProgram(gl, SHADOW_VERTEX_SOURCE, SHADOW_FRAGMENT_SOURCE);
        if (!program || !shadowProgram) return null;

        const uniforms = {
            model: gl.getUniformLocation(program, "uModel"),
            proj: gl.getUniformLocation(program, "uProj"),
            camera: gl.getUniformLocation(program, "uCamera"),
            up: gl.getUniformLocation(program, "uUp")
        };
        const shadowUniforms = {
            spin: gl.getUniformLocation(shadowProgram, "uSpin"),
            view: gl.getUniformLocation(shadowProgram, "uView"),
            proj: gl.getUniformLocation(shadowProgram, "uProj"),
            box: gl.getUniformLocation(shadowProgram, "uBox"),
            radius: gl.getUniformLocation(shadowProgram, "uRadius"),
            soft: gl.getUniformLocation(shadowProgram, "uSoft")
        };

        const vao = gl.createVertexArray();
        gl.bindVertexArray(vao);
        const buffer = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
        gl.bufferData(gl.ARRAY_BUFFER, model.vertices, gl.STATIC_DRAW);
        [[0, 0], [1, 12], [2, 24], [3, 36]].forEach(([location, offset]) => {
            gl.enableVertexAttribArray(location);
            gl.vertexAttribPointer(location, 3, gl.FLOAT, false, STRIDE * 4, offset);
        });
        gl.bindVertexArray(null);

        const [x0, x1, z0, z1] = model.shadow;
        const margin = 0.16;
        const shadowVao = gl.createVertexArray();
        gl.bindVertexArray(shadowVao);
        const shadowBuffer = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, shadowBuffer);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([
            x0 - margin, z0 - margin, x1 + margin, z0 - margin, x1 + margin, z1 + margin,
            x0 - margin, z0 - margin, x1 + margin, z1 + margin, x0 - margin, z1 + margin
        ]), gl.STATIC_DRAW);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
        gl.bindVertexArray(null);

        const up = [0, Math.cos(TILT), Math.sin(TILT)];
        const shadowBox = [(x0 + x1) / 2, (z0 + z1) / 2, (x1 - x0) / 2, (z1 - z0) / 2];

        const render = function (angle) {
            const width = canvas.clientWidth;
            const height = canvas.clientHeight;
            if (!width || !height) return;
            // 至少 2 倍超采样，配合 MSAA 让细线与高光边缘更干净
            const ratio = Math.min(Math.max(window.devicePixelRatio || 1, 2), 3);
            const pixelWidth = Math.round(width * ratio);
            const pixelHeight = Math.round(height * ratio);
            if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
                canvas.width = pixelWidth;
                canvas.height = pixelHeight;
            }
            gl.viewport(0, 0, canvas.width, canvas.height);
            gl.depthMask(true);
            gl.clearColor(0, 0, 0, 0);
            gl.clearDepth(1);
            gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

            const aspect = canvas.width / canvas.height;
            const halfH = (fit.yMax - fit.yMin) / 2;
            const extent = Math.max(halfH, fit.halfW / aspect) / 0.94;
            const distance = extent / Math.tan(FOV / 2);
            const radius = Math.max(halfH, fit.halfW) * 1.6;
            const centerY = (fit.yMax + fit.yMin) / 2;

            const spin = multiply(rotationY(angle), translation(-model.pivot[0], 0, -model.pivot[1]));
            const view = multiply(translation(0, -centerY, -distance), rotationX(TILT));
            const proj = perspective(FOV, aspect, Math.max(0.05, distance - radius), distance + radius);

            gl.enable(gl.DEPTH_TEST);
            gl.depthFunc(gl.LEQUAL);
            gl.disable(gl.CULL_FACE);
            gl.enable(gl.BLEND);
            gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
            gl.depthMask(false);
            gl.useProgram(shadowProgram);
            gl.uniformMatrix4fv(shadowUniforms.spin, false, spin);
            gl.uniformMatrix4fv(shadowUniforms.view, false, view);
            gl.uniformMatrix4fv(shadowUniforms.proj, false, proj);
            gl.uniform4fv(shadowUniforms.box, shadowBox);
            gl.uniform1f(shadowUniforms.radius, 0.03);
            gl.uniform1f(shadowUniforms.soft, 0.05);
            gl.bindVertexArray(shadowVao);
            gl.drawArrays(gl.TRIANGLES, 0, 6);

            gl.disable(gl.BLEND);
            gl.depthMask(true);
            gl.enable(gl.CULL_FACE);
            gl.cullFace(gl.BACK);
            gl.useProgram(program);
            gl.uniformMatrix4fv(uniforms.model, false, multiply(view, spin));
            gl.uniformMatrix4fv(uniforms.proj, false, proj);
            gl.uniform3f(uniforms.camera, 0, 0, distance);
            gl.uniform3fv(uniforms.up, up);
            gl.bindVertexArray(vao);
            gl.drawArrays(gl.TRIANGLES, 0, model.triangles * 3);
            gl.bindVertexArray(null);
        };
        render.kind = "webgl2";
        return render;
    }

    // 兜底方案：Canvas 2D 软件光栅化（逐像素深度缓冲 + 平面着色），帧率降到约 9 fps 以免拖慢页面。
    function createCanvasRenderer(canvas, model, fit) {
        const context = canvas.getContext("2d");
        if (!context) return null;
        const source = model.vertices;
        const faces = [];
        for (let i = 0; i < source.length; i += STRIDE * 3) {
            const a = [source[i], source[i + 1], source[i + 2]];
            const b = [source[i + 12], source[i + 13], source[i + 14]];
            const c = [source[i + 24], source[i + 25], source[i + 26]];
            faces.push({
                points: [a, b, c],
                normal: unit(cross(sub(b, a), sub(c, a))),
                material: [source[i + 6], source[i + 7], source[i + 8], (1 - source[i + 10]) * 0.5]
            });
        }
        const keyLight = unit([-0.36, 0.62, 0.70]);
        const fillLight = unit([0.58, 0.22, 0.78]);
        const halfVector = unit([keyLight[0], keyLight[1], keyLight[2] + 1]);
        const cosTilt = Math.cos(TILT);
        const sinTilt = Math.sin(TILT);
        const centerY = (fit.yMax + fit.yMin) / 2;
        const screen = new Float64Array(9);
        let image = null;
        let depth = null;

        const render = function (angle) {
            const width = canvas.clientWidth;
            const height = canvas.clientHeight;
            if (!width || !height) return;
            // 固定 2 倍超采样，由浏览器缩回显示尺寸以平滑边缘
            const pixelWidth = Math.max(2, Math.round(width * 2));
            const pixelHeight = Math.max(2, Math.round(height * 2));
            if (canvas.width !== pixelWidth || canvas.height !== pixelHeight || !image) {
                canvas.width = pixelWidth;
                canvas.height = pixelHeight;
                image = context.createImageData(pixelWidth, pixelHeight);
                depth = new Float32Array(pixelWidth * pixelHeight);
            }
            const pixels = image.data;
            pixels.fill(0);
            depth.fill(-Infinity);
            const cos = Math.cos(angle);
            const sin = Math.sin(angle);
            const scale = Math.min(pixelWidth / (2 * fit.halfW), pixelHeight / (fit.yMax - fit.yMin)) * 0.94;
            const originX = pixelWidth / 2;
            const originY = pixelHeight / 2;
            for (const { points, normal, material } of faces) {
                const nx = cos * normal[0] + sin * normal[2];
                const nz = -sin * normal[0] + cos * normal[2];
                const normalY = cosTilt * normal[1] - sinTilt * nz;
                const normalZ = sinTilt * normal[1] + cosTilt * nz;
                if (normalZ <= 0) continue;
                let minX = Infinity;
                let minY = Infinity;
                let maxX = -Infinity;
                let maxY = -Infinity;
                for (let k = 0; k < 3; k += 1) {
                    const [x, y, z] = points[k];
                    const px = x - model.pivot[0];
                    const pz = z - model.pivot[1];
                    const ax = cos * px + sin * pz;
                    const az = -sin * px + cos * pz;
                    const sx = originX + ax * scale;
                    const sy = originY - (cosTilt * y - sinTilt * az - centerY) * scale;
                    screen[k * 3] = sx;
                    screen[k * 3 + 1] = sy;
                    screen[k * 3 + 2] = sinTilt * y + cosTilt * az;
                    if (sx < minX) minX = sx;
                    if (sx > maxX) maxX = sx;
                    if (sy < minY) minY = sy;
                    if (sy > maxY) maxY = sy;
                }
                const x0 = screen[0];
                const y0 = screen[1];
                const x1 = screen[3];
                const y1 = screen[4];
                const x2 = screen[6];
                const y2 = screen[7];
                const area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
                if (Math.abs(area) < 1e-9) continue;
                const left = Math.max(0, Math.floor(minX));
                const right = Math.min(pixelWidth - 1, Math.ceil(maxX));
                const top = Math.max(0, Math.floor(minY));
                const bottom = Math.min(pixelHeight - 1, Math.ceil(maxY));
                if (left > right || top > bottom) continue;
                const key = Math.max(0, nx * keyLight[0] + normalY * keyLight[1] + normalZ * keyLight[2]);
                const fill = Math.max(0, nx * fillLight[0] + normalY * fillLight[1] + normalZ * fillLight[2]);
                const light = 0.44 + 0.66 * key + 0.16 * fill;
                const highlight = Math.max(0, nx * halfVector[0] + normalY * halfVector[1] + normalZ * halfVector[2]);
                const specular = Math.pow(highlight, 28) * material[3] * 210;
                const red = Math.min(255, material[0] * light + specular);
                const green = Math.min(255, material[1] * light + specular);
                const blue = Math.min(255, material[2] * light + specular);
                const inverse = 1 / area;
                const z0 = screen[2];
                const z1 = screen[5];
                const z2 = screen[8];
                for (let y = top; y <= bottom; y += 1) {
                    const py = y + 0.5;
                    for (let x = left; x <= right; x += 1) {
                        const px = x + 0.5;
                        const w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) * inverse;
                        const w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) * inverse;
                        const w2 = 1 - w0 - w1;
                        if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                        const z = w0 * z0 + w1 * z1 + w2 * z2;
                        const index = y * pixelWidth + x;
                        if (z <= depth[index]) continue;
                        depth[index] = z;
                        const offset = index * 4;
                        pixels[offset] = red;
                        pixels[offset + 1] = green;
                        pixels[offset + 2] = blue;
                        pixels[offset + 3] = 255;
                    }
                }
            }
            context.putImageData(image, 0, 0);
        };
        render.kind = "canvas2d";
        return render;
    }

    const slots = [];
    for (const canvas of brand.querySelectorAll(".rover-brand-model")) {
        const model = catalog[canvas.dataset.rover];
        if (!model) continue;
        const fit = measure(model);
        const render = createGlRenderer(canvas, model, fit) || createCanvasRenderer(canvas, model, fit);
        if (render) slots.push({ render, phase: model.phase || 0 });
    }
    if (!slots.length) return;

    const reducedMotion = matchMedia("(prefers-reduced-motion: reduce)");
    const interval = slots.some((slot) => slot.render.kind !== "webgl2") ? 110 : 33;
    let rotation = 0;
    let last = null;
    let frame = null;
    let paused = false;

    function drawAll() {
        for (const slot of slots) slot.render(rotation + slot.phase);
    }

    function visible() {
        return !document.hidden && brand.getClientRects().length > 0;
    }

    function animate(time) {
        frame = null;
        if (paused || !visible() || reducedMotion.matches) {
            last = null;
            return;
        }
        if (last === null || time - last >= interval) {
            if (last !== null) rotation += Math.min(time - last, 120) * 0.00064;
            last = time;
            drawAll();
        }
        frame = requestAnimationFrame(animate);
    }

    function update() {
        if (frame !== null) cancelAnimationFrame(frame);
        frame = null;
        last = null;
        if (!visible()) return;
        drawAll();
        if (!paused && !reducedMotion.matches) frame = requestAnimationFrame(animate);
    }

    // 供页面内其他脚本或调试截图固定角度使用：renderAt(角度) 会暂停自转并重绘。
    window.AppRoverBrand = Object.freeze({
        renderAt(angle) {
            paused = true;
            if (frame !== null) cancelAnimationFrame(frame);
            frame = null;
            rotation = angle;
            drawAll();
        },
        play() {
            paused = false;
            update();
        },
        renderers: slots.map((slot) => slot.render.kind)
    });

    brand.closest(".brand-block")?.classList.add("has-rover");
    new ResizeObserver(update).observe(brand);
    reducedMotion.addEventListener("change", update);
    document.addEventListener("visibilitychange", update);
    update();
})();
