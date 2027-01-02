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

    // —— 平滑显示 + SSE 优先 / 自适应轮询回退（纯前端；时间单位 ms，速度 m/s，角速度 rad/s）——
    // 每组位姿来源优先连接 GET /api/fleet/poses/stream（SSE，5 Hz）；连接失败或流中断自动回退到
    // 自适应间隔的 /api/fleet/poses 轮询，并周期重试 SSE。渲染层按速度外推 + 指数收敛，使车模以
    // 60fps 连续移动，因此轮询（回退时）间隔可放宽：移动约 1 秒一拉，静止约 2.5 秒一拉。
    const RENDER_TAU_MS = 160;      // 显示位姿向目标位姿收敛的时间常数（越小跟得越紧、越大越柔）
    const EXTRAPOLATE_MS = 1400;    // 从收到样本时刻起的速度外推上限：覆盖 1 秒轮询间隔与定时抖动，超过后冻结等待新样本（仍早于 2 秒新鲜度过期）
    const SAMPLE_WINDOW_MS = 1600;  // 估算速度允许的样本间隔上限，间隔过大不外推
    const MAX_SPEED_MPS = 0.8;      // 合理车速上限，差分超速视为跳变（速度清零）
    const MAX_OMEGA_RPS = 3.5;      // 合理角速度上限
    const STOP_SPEED_MPS = 0.03;    // 静止死区：速度低于该值且角速度很小时按静止处理，滤掉定位微小抖动
    const STOP_OMEGA_RPS = 0.08;
    const SNAP_DISTANCE_M = 0.8;    // 新样本距显示位置超过该距离（重定位/传送）直接吸附
    const ACTIVE_POLL_MS = 1000;    // 回退轮询时：有车移动（或刚检测到移动）的间隔
    const IDLE_POLL_MS = 2500;      // 回退轮询时：四车均静止的间隔
    const MOTION_SPEED_MPS = 0.02;  // 判定“在动”的位移/速度阈值（2 cm/s）
    const MOTION_HOLD_MS = 8000;    // 最后一次检测到移动后，保持高频轮询的时长
    const SSE_PROBE_MS = 3500;      // 建连后超过该时长仍未收到首条位姿，判定 SSE 不可用并回退轮询
    const SSE_IDLE_MS = 4500;       // 已连 SSE 后超过该时长无任何消息视为流中断（服务端约 5 Hz 推送）
    const SSE_RECONNECT_GRACE_MS = 3500; // 已连接后瞬时出错，等待 EventSource 自动重连的宽限
    const SSE_RETRY_MS = 60000;     // SSE 不可用/中断回退轮询后，间隔一分钟再重试 SSE

    const tracks = new Map();       // vehicle_id -> 平滑轨迹（最新样本、速度、显示位姿）
    const channels = new Map();     // 位姿组名 -> { name, url, mode: "probe"|"poll"|"sse", 流与定时器 }
    const hasChannelModel = typeof window.AppWebApi?.getPoseStreams === "function";
    let viewport = null;
    let polling = false;
    let rafId = null;
    let pollTimer = null;
    let lastMotionAt = performance.now();

    function createSprite(url, meta) {
        const sprite = { ...meta, url, image: new Image(), ready: false };
        sprite.image.addEventListener("load", () => {
            sprite.ready = true;
            draw();
        });
        sprite.image.src = url;
        return sprite;
    }

    function wrapAngle(a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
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

    // 位姿样本进入轨迹：按位姿生产时刻的相邻样本差分估算速度，再把外推锚点前推到
    // “收到样本的时刻”（补偿 age_ms + 传输耗时）。这样 1 秒轮询周期内目标位姿连续匀速前进，
    // 不会因为 age_ms 吃掉外推额度而在周期后半段停顿、再在样本到达时猛冲。
    function ingestPose(group, pose, now, elapsed, detectMotion = true) {
        const age = Math.max(0, pose.age_ms);
        const transport = Math.max(0, elapsed || 0);
        // age_ms 是后端生成响应时距位姿产生的时间；用“收到时刻 - age_ms”作为样本时刻，
        // 网络往返抖动在相邻样本差分中自然抵消（新鲜度过期仍按 age + transport 计算）。
        const sampleAt = now - age;
        const lead = age / 1000;
        const track = tracks.get(pose.vehicle_id);
        if (!track) {
            tracks.set(pose.vehicle_id, {
                groupId: group,
                number: pose.number,
                raw: { x: pose.x, y: pose.y, yaw: pose.yaw, at: sampleAt },
                anchor: { x: pose.x, y: pose.y, yaw: pose.yaw, at: now },
                velocity: { vx: 0, vy: 0, omega: 0 },
                display: { x: pose.x, y: pose.y, yaw: pose.yaw },
                displayAt: now,
                expiresAt: now + maximumAge - age - transport
            });
            return;
        }
        const dx = pose.x - track.raw.x;
        const dy = pose.y - track.raw.y;
        const dyaw = wrapAngle(pose.yaw - track.raw.yaw);
        const dt = (sampleAt - track.raw.at) / 1000;
        const moved = Math.hypot(dx, dy);
        const turned = Math.abs(dyaw);

        // 同一底层位姿被高频推送（SSE 约 5 Hz，仅 age_ms 增长）时只刷新过期时间，
        // 保留速度与外推锚点；否则每次重复快照都会把锚点拉回旧位姿，造成停顿/抖动。
        if (dt <= 0.05 && moved < 1e-4 && turned < 1e-6) {
            track.expiresAt = now + maximumAge - age - transport;
            return;
        }

        let vx = 0, vy = 0, omega = 0;
        if (dt > 0.05 && dt <= SAMPLE_WINDOW_MS / 1000) {
            vx = dx / dt;
            vy = dy / dt;
            omega = dyaw / dt;
            if (Math.hypot(vx, vy) > MAX_SPEED_MPS || Math.abs(omega) > MAX_OMEGA_RPS) {
                vx = vy = omega = 0; // 差分异常（跳变/重定位），不做外推
            } else if (Math.hypot(vx, vy) < STOP_SPEED_MPS && Math.abs(omega) < STOP_OMEGA_RPS) {
                vx = vy = omega = 0; // 静止死区：定位微小抖动不外推
            }
        }
        // 任意相邻样本出现真实位移或转向，即视为“在动”，维持高频轮询（仅回退轮询组需要）。
        if (detectMotion && (moved > MOTION_SPEED_MPS || turned > 0.05)) {
            lastMotionAt = now;
        }
        track.groupId = group;
        track.number = pose.number || track.number;
        track.velocity = { vx, vy, omega };
        track.raw = { x: pose.x, y: pose.y, yaw: pose.yaw, at: sampleAt };
        track.anchor = {
            x: pose.x + vx * lead,
            y: pose.y + vy * lead,
            yaw: pose.yaw + omega * lead,
            at: now
        };
        track.expiresAt = now + maximumAge - age - transport;
        if (Math.hypot(track.anchor.x - track.display.x, track.anchor.y - track.display.y) > SNAP_DISTANCE_M) {
            track.display = { x: track.anchor.x, y: track.anchor.y, yaw: track.anchor.yaw };
            track.displayAt = now;
        }
    }

    // 更新各车显示位姿（从收到时刻起外推 + 指数收敛）并绘制一帧。
    function renderAt(now) {
        if (!viewport) return;
        const active = [];
        for (const track of tracks.values()) {
            if (track.expiresAt <= now) continue;
            const t = Math.min(Math.max(now - track.anchor.at, 0), EXTRAPOLATE_MS) / 1000;
            const targetX = track.anchor.x + track.velocity.vx * t;
            const targetY = track.anchor.y + track.velocity.vy * t;
            const targetYaw = track.anchor.yaw + track.velocity.omega * t;
            const alpha = 1 - Math.exp(-Math.max(0, now - track.displayAt) / RENDER_TAU_MS);
            track.display.x += (targetX - track.display.x) * alpha;
            track.display.y += (targetY - track.display.y) * alpha;
            track.display.yaw += wrapAngle(targetYaw - track.display.yaw) * alpha;
            track.displayAt = now;
            active.push(track);
        }
        context.clearRect(0, 0, viewport.width, viewport.height);
        for (const track of active) {
            drawMarker({
                x: track.display.x,
                y: track.display.y,
                yaw: track.display.yaw,
                number: track.number
            }, viewport);
        }
        const label = `定位 ${active.length}/4`;
        if (count.textContent !== label) count.textContent = label;
    }

    function renderFrame(now) {
        rafId = null;
        if (!viewport || !isVisible()) return; // 隐藏时停止循环，恢复可见时由 draw()/visibilitychange 重启
        renderAt(now);
        rafId = requestAnimationFrame(renderFrame);
    }

    function startRenderLoop() {
        if (viewport && isVisible() && rafId === null) {
            rafId = requestAnimationFrame(renderFrame);
        }
    }

    function draw() {
        if (!viewport || !isVisible()) return;
        renderAt(performance.now());
        startRenderLoop();
    }

    function setViewport(data, project, bounds, width, height, ratio) {
        if (viewport?.data.project_id !== data.project_id) tracks.clear();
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

    function handleSnapshot(group, snapshot, elapsed) {
        if (!viewport) return;
        const projectId = viewport.data.project_id;
        const now = performance.now();
        const matching = snapshot?.project_id === projectId && snapshot.frame_id === "map";
        if (!matching) {
            // 该组没有与当前工程匹配的定位：立即清掉该组旧标记（另一组不受影响）。
            for (const [id, track] of tracks) {
                if (track.groupId === group) tracks.delete(id);
            }
            return;
        }
        const channel = channels.get(group);
        const detectMotion = !hasChannelModel || channel?.mode === "poll";
        const seen = new Set();
        for (const pose of snapshot.vehicles) {
            if (!pose || typeof pose.vehicle_id !== "string" || seen.has(pose.vehicle_id)) continue;
            if (![pose.x, pose.y, pose.yaw, pose.age_ms].every(Number.isFinite)) continue;
            if (!(pose.age_ms >= 0) || pose.age_ms + (elapsed || 0) >= maximumAge) continue;
            seen.add(pose.vehicle_id);
            ingestPose(group, pose, now, elapsed || 0, detectMotion);
        }
        for (const [id, track] of tracks) {
            if (track.expiresAt < now - 5000) tracks.delete(id);
        }
        if (isVisible()) startRenderLoop();
    }

    function clearChannelTimer(channel, key) {
        if (channel[key] !== null) {
            clearTimeout(channel[key]);
            channel[key] = null;
        }
    }

    function pollingGroups() {
        if (!hasChannelModel) return null;
        return Array.from(channels.values())
            .filter((channel) => channel.mode === "poll")
            .map((channel) => channel.name);
    }

    function hasPollingWork() {
        const groups = pollingGroups();
        return groups === null || groups.length > 0;
    }

    function scheduleStreamRetry(channel) {
        clearChannelTimer(channel, "retryTimer");
        if (!channel.url) return;
        channel.retryTimer = setTimeout(() => {
            channel.retryTimer = null;
            if (channel.mode === "poll" && !channel.pendingStream) connectStream(channel);
        }, SSE_RETRY_MS);
    }

    function resetStreamIdle(channel, stream) {
        clearChannelTimer(channel, "idleTimer");
        channel.idleTimer = setTimeout(() => {
            channel.idleTimer = null;
            if (channel.stream !== stream) return;
            if (document.visibilityState !== "visible") {
                resetStreamIdle(channel, stream); // 后台标签页定时器可能被节流，不做误判
                return;
            }
            failStream(channel, stream);
        }, SSE_IDLE_MS);
    }

    function failStream(channel, stream) {
        clearChannelTimer(channel, "probeTimer");
        clearChannelTimer(channel, "graceTimer");
        clearChannelTimer(channel, "idleTimer");
        if (channel.stream === stream) channel.stream = null;
        if (channel.pendingStream === stream) channel.pendingStream = null;
        if (stream) {
            try {
                stream.close();
            } catch {
                // 流已关闭时忽略
            }
        }
        if (channel.mode !== "poll") {
            channel.mode = "poll";
            scheduleNextPoll(0);
        }
        scheduleStreamRetry(channel);
    }

    function connectStream(channel) {
        if (!channel.url || channel.mode === "sse" || channel.pendingStream) return;
        const api = window.AppWebApi;
        if (typeof api.openPoseStream !== "function") {
            channel.mode = "poll";
            scheduleNextPoll(0);
            return;
        }
        let confirmed = false;
        const stream = api.openPoseStream(channel.name, {
            onMessage(group, snapshot) {
                if (channel.stream !== stream && channel.pendingStream !== stream) return;
                if (!confirmed) {
                    confirmed = true;
                    clearChannelTimer(channel, "probeTimer");
                    clearChannelTimer(channel, "retryTimer");
                    clearChannelTimer(channel, "graceTimer");
                    channel.pendingStream = null;
                    channel.stream = stream;
                    channel.mode = "sse";
                    scheduleNextPoll(0); // 仅保留仍在轮询的组；全部走 SSE 时清掉轮询定时器
                } else {
                    clearChannelTimer(channel, "graceTimer");
                }
                resetStreamIdle(channel, stream);
                handleSnapshot(group, snapshot, 0);
            },
            onOpen() {
                if (confirmed && channel.stream === stream) clearChannelTimer(channel, "graceTimer");
            },
            onError() {
                if (channel.stream !== stream && channel.pendingStream !== stream) return;
                if (!confirmed) {
                    failStream(channel, stream);
                    return;
                }
                // 已建立后的瞬时错误：浏览器 EventSource 会按 retry 自动重连，给一个宽限窗口
                if (channel.graceTimer === null) {
                    channel.graceTimer = setTimeout(() => {
                        channel.graceTimer = null;
                        if (channel.stream === stream) failStream(channel, stream);
                    }, SSE_RECONNECT_GRACE_MS);
                }
            }
        });
        if (!stream) {
            channel.mode = "poll";
            scheduleNextPoll(0);
            return;
        }
        channel.pendingStream = stream;
        clearChannelTimer(channel, "probeTimer");
        channel.probeTimer = setTimeout(() => {
            channel.probeTimer = null;
            if (channel.pendingStream === stream && channel.stream !== stream) failStream(channel, stream);
        }, SSE_PROBE_MS);
    }

    async function poll() {
        if (!isVisible() || polling) return;
        const names = pollingGroups();
        if (names && !names.length) return;
        polling = true;
        const projectId = viewport.data.project_id;
        try {
            await window.AppWebApi.loadFleetPoses((group, snapshot, elapsed) => {
                if (!viewport || viewport.data.project_id !== projectId) return;
                const channel = channels.get(group);
                if (channel?.mode === "sse") return;
                handleSnapshot(group, snapshot, elapsed);
            }, names || undefined);
        } finally {
            polling = false;
        }
    }

    function currentPollInterval(now) {
        return now - lastMotionAt < MOTION_HOLD_MS ? ACTIVE_POLL_MS : IDLE_POLL_MS;
    }

    function scheduleNextPoll(delay) {
        if (pollTimer !== null) {
            clearTimeout(pollTimer);
            pollTimer = null;
        }
        if (!hasPollingWork()) return;
        pollTimer = setTimeout(runPollCycle, delay ?? currentPollInterval(performance.now()));
    }

    async function runPollCycle() {
        pollTimer = null;
        try {
            if (isVisible()) await poll();
        } finally {
            scheduleNextPoll();
        }
    }

    window.AppWebOverviewPoses = Object.freeze({ setViewport });
    if (hasChannelModel) {
        for (const source of window.AppWebApi.getPoseStreams()) {
            channels.set(source.name, {
                name: source.name,
                url: source.url,
                mode: source.url ? "probe" : "poll",
                stream: null,
                pendingStream: null,
                probeTimer: null,
                retryTimer: null,
                idleTimer: null,
                graceTimer: null
            });
        }
        for (const channel of channels.values()) {
            if (channel.url) connectStream(channel);
        }
    }
    document.addEventListener("visibilitychange", () => {
        if (document.visibilityState === "visible") {
            startRenderLoop();
            if (hasPollingWork()) runPollCycle();
        } else {
            if (rafId !== null) {
                cancelAnimationFrame(rafId);
                rafId = null;
            }
            if (pollTimer !== null) {
                clearTimeout(pollTimer);
                pollTimer = null;
            }
        }
    });
    if (hasPollingWork()) scheduleNextPoll(500);
})();
