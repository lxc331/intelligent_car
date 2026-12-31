import { bindManualDrive } from "./manual_drive.js";
import {
  FEEL_PROFILES,
  GamepadShaper,
  SPEED_GEARS_MM,
  normalizeGamepad,
  pulseGamepad,
  pulseGamepadPattern,
} from "./gamepad_mapper.js";

const el = id => document.getElementById(id);
const fmt = (v, i) => i + "=" + v.toFixed(2);
const INPUT_MS = 250;
const POLL_GAP_MS = 600;
const neutral = p => p?.strictStandard && !p.deadman && !p.stop && !p.estop && !p.cruiseHold &&
  p.lt <= p.deadzone && p.rt <= p.deadzone && Math.abs(p.stickX) <= p.deadzone;

function bindCamera(getVehicle) {
  const toggle = el("cam-enable"), frame = el("cam-frame"), status = el("cam-state");
  let session, timer, url;
  function clear() {
    frame.hidden = true;
    frame.removeAttribute("src");
    if (url) URL.revokeObjectURL(url);
    url = null;
  }
  function update() {
    clearTimeout(timer);
    session?.abort();
    clear();
    status.textContent = "";
    if (!toggle.checked || document.hidden || el("view-manual").classList.contains("hidden")) return;
    const vid = getVehicle(), controller = session = new AbortController();
    const label = (vid === "wheeltec-01" ? "3" : "4") + " 号车";
    const path = "/api/v1/camera/frame.jpg?vehicle_id=" + encodeURIComponent(vid);
    let endpoint = path;
    status.textContent = label + " · 正在连接摄像头";
    async function read() {
      const start = performance.now();
      let next, delay = 1500;
      try {
        const res = await fetch(endpoint, {
          cache: "no-store", priority: "low",
          signal: AbortSignal.any([controller.signal, AbortSignal.timeout(url ? 900 : 9000)])
        });
        if (controller.signal.aborted) return;
        if (res.status === 404 && endpoint === path && location.port === "8780" &&
            ["127.0.0.1", "localhost"].includes(location.hostname)) {
          endpoint = "http://127.0.0.1:18890" + path;
          return read();
        }
        if (!res.ok) throw new Error("摄像头未连接");
        const probe = new Image();
        probe.src = next = URL.createObjectURL(await res.blob());
        await probe.decode();
        if (controller.signal.aborted || vid !== getVehicle()) return;
        const old = url;
        frame.src = url = next;
        next = null;
        frame.hidden = false;
        if (old) URL.revokeObjectURL(old);
        status.textContent = label + " · 摄像头已连接";
        delay = Math.max(0, 125 - (performance.now() - start));
      } catch {
        if (controller.signal.aborted) return;
        status.textContent = label + (url ? " · 画面中断，正在重连" : " · 摄像头未连接，正在重试");
        clear();
      } finally {
        if (next) URL.revokeObjectURL(next);
      }
      timer = setTimeout(read, delay);
    }
    void read();
  }
  toggle.onchange = update;
  document.addEventListener("visibilitychange", update);
  window.addEventListener("hashchange", () => setTimeout(update, 0));
  return () => { toggle.checked = false; update(); };
}

export class ReservedControlsDock {
  constructor(options) {
    this.drive = bindManualDrive(options);
    this.latestGamepad = null;
    this.lastShaped = { vx: 0, steer: 0, rawSteerDz: 0, targetVx: 0, mode: "idle" };
    this.shaper = new GamepadShaper("soft");
    const clearCamera = bindCamera(options.getActiveVehicleId);
    const clearDrive = this.drive.clear;
    const clearGamepad = this._bindGamepad(options);
    this.drive.clear = () => {
      clearGamepad();
      this.shaper.resetTrim();
      el("gp-limit").value = String(this.maxSpeedMm = 80);
      clearCamera();
      clearDrive();
    };
  }

  getGamepadTelemetry() {
    const p = this.latestGamepad;
    if (!p?.strictStandard) return null;
    return {
      enabled: Boolean(el("gp-enable")?.checked),
      feel: this.shaper.profileKey,
      trim: this.shaper.trim,
      limit_mps: Math.min(this.maxSpeedMm / 1000, this.drive.gamepadMaxMps()),
      lb: p.deadman,
      rb_hold: p.cruiseHold,
      rt_raw: Math.round(p.rt * 1000) / 1000,
      lt_raw: Math.round(p.lt * 1000) / 1000,
      stick_x_raw: Math.round(p.stickX * 1000) / 1000,
      steer_linear: Math.round(this.lastShaped.rawSteerDz * 1000) / 1000,
      steer: this.lastShaped.steer,
      shaped_vx: this.lastShaped.vx,
      stop: p.stop,
      estop: p.estop,
      mark_x: p.mark,
      rec_y: p.record,
    };
  }

  _bindGamepad({ getActiveVehicleId, apiPost, onTeachingAction, onCycleVehicle }) {
    const panel = el("gamepad-panel");
    const report = el("btn-gamepad-dryrun");
    const result = el("gamepad-result");
    const enable = el("gp-enable"), state = el("gp-state");
    const limit = el("gp-limit");
    const feel = el("gp-feel");

    this.maxSpeedMm = Number(limit.value) || 80;
    limit.onchange = () => {
      if (SPEED_GEARS_MM.includes(Number(limit.value))) this.maxSpeedMm = Number(limit.value);
      limit.value = String(this.maxSpeedMm);
      limit.blur();
    };
    if (feel) {
      feel.onchange = () => {
        this.shaper.setProfile(feel.value);
        feel.value = this.shaper.profileKey;
        feel.blur();
      };
    }

    const drive = this.drive;
    let current = null, ranges = null, lastDraw = -Infinity;
    let boundVehicle = null, reason = "";
    let lastPoll = 0, accepted = null;
    let native = null, checking = false, checkAt = 0, supported = true;

    // Windows can freeze the Gamepad timestamp while a control is held.
    // XInput may only corroborate an already accepted, unchanged browser sample.
    const matches = p => native && performance.now() - native.started < INPUT_MS &&
      native.lb === p.deadman && native.rb === p.cruiseHold && native.a === p.stop && native.b === p.estop &&
      Math.abs(native.lt - p.lt) < 0.01 && Math.abs(native.rt - p.rt) < 0.01 && Math.abs(native.x - p.stickX) < 0.02;
    async function readNative() {
      const started = performance.now(), device = ranges;
      checking = true;
      try {
        const response = await fetch("/api/gamepad/sample", {cache:"no-store", signal:AbortSignal.timeout(1000)});
        const data = await response.json();
        if (device !== ranges) return;
        if (data.enabled === false) supported = false;
        native = response.ok && data.sample ? { ...data.sample, started } : null;
      } catch {
        native = null;
      } finally {
        checking = false;
      }
    }

    const disarm = (message = "") => {
      if (message) reason = message;
      enable.checked = false;
      enable.dispatchEvent(new Event("change"));
    };

    enable.addEventListener("change", () => {
      this.shaper.resetMotion();
      accepted = null;
      if (enable.checked && neutral(current) && !document.hidden && document.hasFocus() && drive.gamepadReady()) {
        boundVehicle = getActiveVehicleId();
        checkAt = 0;
        reason = "";
      } else {
        enable.checked = false;
        boundVehicle = null;
        drive.releaseGamepad();
      }
    });

    const stepGear = (dir, rawPad) => {
      const capMm = Math.round(drive.gamepadMaxMps() * 1000);
      const avail = SPEED_GEARS_MM.filter(g => g <= capMm);
      if (!avail.length) return;
      let idx = avail.indexOf(this.maxSpeedMm);
      if (idx === -1) idx = avail.length - 1;
      const next = avail[Math.max(0, Math.min(avail.length - 1, idx + dir))];
      if (next !== this.maxSpeedMm) {
        this.maxSpeedMm = next;
        limit.value = String(next);
        pulseGamepad(rawPad, 55, 0.18, 0.35);
      }
    };

    const control = (p, now, message) => {
      const onManualPage = !el("view-manual").classList.contains("hidden");
      const focused = !document.hidden && document.hasFocus();
      const active = p?.strictStandard && focused && drive.gamepadReady();
      // Stop wins over Select, Start, recording, stale input and the release path.
      if (p?.strictStandard && boundVehicle && boundVehicle === getActiveVehicleId() && (p.estop || p.stop)) {
        accepted = null;
        this.shaper.resetMotion();
        if (p.estop) {
          boundVehicle = null;
          void drive.stopGamepad(true);
          disarm("B · 已请求急停");
          state.textContent = "B · 已请求急停";
          pulseGamepad(p.rawPad, 220, 0.6, 0.6);
        } else {
          if (!current?.stop) {
            void drive.stopGamepad(false);
            pulseGamepad(p.rawPad, 90, 0.6, 0.6);
          } else {
            drive.releaseGamepad();
          }
          state.textContent = "A · 已停车，保持手柄启用";
        }
        return;
      }
      if (boundVehicle) {
        const mustDisarm = !enable.checked || getActiveVehicleId() !== boundVehicle ||
          !onManualPage || document.hidden || !p?.strictStandard;
        if (mustDisarm) {
          disarm(drive.gamepadReason() || "手柄驾驶已退出");
        } else if (!active) {
          accepted = null;
          this.shaper.resetMotion();
          drive.releaseGamepad();
        }
      }
      enable.disabled = (!active && !enable.checked) || (!enable.checked && !neutral(p));
      if (supported && p?.strictStandard && focused && !checking && now >= checkAt) {
        checkAt = now + (enable.checked || p.deadman ? 60 : 1000);
        void readNative();
      }

      const capMm = Math.round(drive.gamepadMaxMps() * 1000);
      for (const opt of limit.options) {
        opt.disabled = Number(opt.value) > capMm;
      }
      const age = p ? performance.now() - p.timestamp : Infinity;
      const fresh = current && p && p.timestamp > current.timestamp && age >= 0 && age <= INPUT_MS;

      // Edge-triggered auxiliary buttons (work in preview and armed modes!)
      const auxReady = p?.strictStandard && focused && fresh && !p.estop && !p.stop;
      if (auxReady) {
        if (p.dpadUp && !current?.dpadUp) stepGear(+1, p.rawPad);
        if (p.dpadDown && !current?.dpadDown) stepGear(-1, p.rawPad);
        // D-Pad Left pushes steering trim left (+), Right pushes trim right (-); L3 resets trim
        if (p.dpadLeft && !current?.dpadLeft) {
          this.shaper.adjustTrim(+1);
          pulseGamepad(p.rawPad, 45, 0.1, 0.25);
        }
        if (p.dpadRight && !current?.dpadRight) {
          this.shaper.adjustTrim(-1);
          pulseGamepad(p.rawPad, 45, 0.1, 0.25);
        }
        if (p.resetTrim && !current?.resetTrim) {
          this.shaper.resetTrim();
          pulseGamepad(p.rawPad, 90, 0.25, 0.4);
        }
        if (onTeachingAction) {
          if (p.record && !current?.record) {
            const recording = onTeachingAction("toggle");
            if (recording) {
              pulseGamepad(p.rawPad, 220, 0.85, 1.0);
            } else {
              pulseGamepadPattern(p.rawPad, [
                { durationMs: 180, strong: 0.9, weak: 1.0, delayMs: 0 },
                { durationMs: 260, strong: 1.0, weak: 1.0, delayMs: 140 },
              ]);
            }
          }
          if (p.mark && !current?.mark) {
            if (onTeachingAction("mark")) pulseGamepad(p.rawPad, 70, 0.2, 0.45);
          }
        }
      }

      const effMax = Math.min(this.maxSpeedMm, capMm);
      const shaped = this.lastShaped = this.shaper.step(p, now, effMax);

      if (auxReady) {
        // Start / Menu button toggles Gamepad mode <-> Web UI mode when throttle is zero and centered
        if (p.toggleArm && !current.toggleArm && !p.switchCar && !shaped.vx && neutral(p) && !enable.disabled) {
          enable.checked = !enable.checked;
          enable.dispatchEvent(new Event("change"));
          pulseGamepad(p.rawPad, 80, 0.25, 0.45);
        }
        // Multi-vehicle switching (Select/View button when throttle is zero and centered)
        if (p.switchCar && !current?.switchCar && !shaped.vx && neutral(p) && onCycleVehicle) {
          disarm("已切换控制车辆");
          const switchedLabel = onCycleVehicle();
          pulseGamepad(p.rawPad, 110, 0.35, 0.5);
          if (switchedLabel) reason = "已切至 " + switchedLabel + " · 请确认后勾选驾驶";
          return;
        }
      }

      if (!p?.strictStandard) {
        state.textContent = p ? "仅预览 · 请使用有效标准映射" : message;
        return;
      }
      if (!focused) {
        state.textContent = enable.checked ? "页面未聚焦，已暂停输出（点回页面继续）" : "页面未聚焦，手柄驾驶已暂停";
        return;
      }
      if (!onManualPage) {
        state.textContent = "手柄已就绪（Y 录制 / X 打点可用；驾驶请切回手动驾驶页）";
        return;
      }
      if (!active) {
        state.textContent = enable.checked ? "状态暂未就绪，已暂停输出（保持启用）" : "手柄已就绪 · 当前车辆不可驾驶（请先连接或复位急停）";
        return;
      }
      if (!enable.checked || !boundVehicle) {
        state.textContent = reason || (neutral(p) ? "回中就绪 · 勾选手柄驾驶或按 Start" : "请松开按键并回中");
        return;
      }
      if (!current || !Number.isFinite(p.timestamp) || p.timestamp <= 0 || p.timestamp < current.timestamp) {
        return disarm("输入中断，请回中后重新启用");
      }
      if (now - lastPoll > POLL_GAP_MS) {
        accepted = null;
        this.shaper.resetMotion();
        drive.releaseGamepad();
        state.textContent = "轮询间隔超限，已安全停车（保持启用）";
        return;
      }
      if (shaped.mode === "conflict" || (accepted && shaped.vx && shaped.mode !== accepted.mode)) {
        return disarm("RT、LT、RB 请单独使用，先松开停稳再换挡");
      }
      if (!shaped.vx) {
        accepted = null;
        drive.releaseGamepad();
        state.textContent = `已启用（上限 ${(effMax / 1000).toFixed(2)} m/s）· RT 前进 / LT 倒车 / RB 恒速 / ↑↓切档 / A停 / B急停`;
        return;
      }
      if (fresh) accepted = { timestamp: p.timestamp, mode: shaped.mode };
      else if (!accepted || accepted.mode !== shaped.mode) {
        if (p.timestamp < current.timestamp)
          return disarm("手柄输入已过期，请回中后重新启用");
        accepted = { timestamp: p.timestamp, mode: shaped.mode };
      }
      if (shaped.vx > 0) {
        const tag = shaped.mode === "cruise_hold" ? "恒速前进" : "渐进前进";
        state.textContent = `${tag} ${shaped.vx.toFixed(3)} / ${(effMax / 1000).toFixed(2)} m/s · 转向 ${shaped.steer.toFixed(2)}`;
        drive.driveGamepad(shaped.vx, shaped.steer, now);
        return;
      }
      state.textContent = `倒车请求 ${shaped.vx.toFixed(3)} m/s · 转向 ${shaped.steer.toFixed(2)}`;
      drive.driveGamepad(shaped.vx, shaped.steer, now);
    };

    const reset = () => {
      disarm();
      this.latestGamepad = null;
      native = null;
      checkAt = 0;
      reason = "";
      current = ranges = null;
      result.textContent = "";
      state.textContent = "仅预览";
      enable.disabled = true;
      limit.disabled = false;
      el("gp-input").textContent = "";
      el("gp-native").textContent = "";
      report.disabled = true;
    };

    const draw = (p, message) => {
      const trimPct = Math.round(this.shaper.trim * 100);
      const trimTxt = trimPct === 0 ? "0%" : (trimPct > 0 ? "左+" + trimPct + "%" : "右" + trimPct + "%");
      el("gp-input").textContent = p?.standard
        ? `LB ${Number(p.deadman)}　RB恒速 ${Number(p.cruiseHold)}　LT ${p.lt.toFixed(2)}　RT ${p.rt.toFixed(2)}　输出转向 ${this.lastShaped.steer.toFixed(2)} (微调 ${trimTxt})`
        : "";
      el("gp-native").textContent = p?.standard
        ? FEEL_PROFILES[this.shaper.profileKey].label + (p.strictStandard ? " · 标准映射" : " · 兼容预览") +
          (!p.strictStandard || !supported ? "" : matches(p) ? " · XInput 一致" : " · XInput 未确认")
        : "";
      el("gamepad-pill").textContent = p ? (p.strictStandard ? "手柄就绪" : "仅原始输入") : message;
      el("gamepad-pill").className = p ? "chip chip-emerald" : "chip chip-slate";
      el("gamepad-info").textContent = p ? p.gamepad_id + " · " + (p.mapping || "非标准映射") : "等待本机手柄输入（按任意键唤醒）";
      for (const [id, value] of [["steer", p?.stickX], ["rt", p?.rt], ["lt", p?.lt]]) {
        el("gp-" + id).value = value ?? 0;
        el("gp-" + id + "-val").value = value?.toFixed(2) ?? "—";
      }
      el("gp-flags").textContent = p
        ? `LB ${Number(p.deadman)} · RB ${Number(p.cruiseHold)} · A停 ${Number(p.stop)} · B急停 ${Number(p.estop)} · X标记 ${Number(p.mark)} · Y录制 ${Number(p.record)} · 微调 ${trimTxt}`
        : "";
      el("gp-axes").textContent = p ? "Axes  " + p.axes.map(fmt).join("  ") : "";
      el("gp-buttons").textContent = p ? "Buttons  " + p.buttons.map(fmt).join("  ") : "";
      report.disabled = !p || enable.checked;
    };

    const poll = now => {
      requestAnimationFrame(poll);
      let pads = [];
      let message = "未检测到手柄（按手柄任意键唤醒）";
      try {
        if (!navigator.getGamepads) message = "Gamepad API 不可用";
        else pads = Array.from(navigator.getGamepads()).filter(p => p?.connected);
      } catch { message = "浏览器禁止访问手柄"; }
      if (pads.length > 1) message = "已连接多只手柄，请仅保留一只";
      const raw = pads.length === 1 ? pads[0] : null;
      const p = normalizeGamepad(raw, this.shaper.profile.deadzone);
      this.latestGamepad = p;
      if (p?.index !== current?.index || p?.gamepad_id !== current?.gamepad_id) {
        if (current) reset();
        this.latestGamepad = p;
      }
      if (p) {
        ranges ??= { min: p.axes.slice(), max: p.axes.slice(), peak: p.buttons.slice(), updates: 0 };
        p.axes.forEach((v, i) => {
          ranges.min[i] = Math.min(ranges.min[i], v);
          ranges.max[i] = Math.max(ranges.max[i], v);
        });
        p.buttons.forEach((v, i) => { ranges.peak[i] = Math.max(ranges.peak[i], v); });
        if (p.timestamp !== current?.timestamp) ranges.updates++;
      }
      control(p, now, message);
      lastPoll = now;
      current = p;
      if (now - lastDraw > 50) {
        el("gamepad-pill").textContent = p ? (p.strictStandard ? "手柄就绪" : "仅原始输入") : message;
        el("gamepad-pill").className = p ? "chip chip-emerald" : "chip chip-slate";
        el("gamepad-info").textContent = p ? p.gamepad_id + " · " + (p.mapping || "非标准映射") : "等待本机手柄输入（按任意键唤醒）";
        if (panel.open) draw(p, message);
        lastDraw = now;
      }
    };

    requestAnimationFrame(poll);
    window.addEventListener("gamepaddisconnected", reset);
    window.addEventListener("blur", () => {
      accepted = null;
      this.shaper.resetMotion();
      drive.releaseGamepad();
    });
    for (const name of ["pagehide", "hashchange"]) {
      window.addEventListener(name, () => disarm("页面切换，手柄驾驶已取消"));
    }
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) disarm("标签页切入后台，手柄驾驶已取消");
    });
    panel.addEventListener("toggle", () => {
      if (panel.open && current) draw(current, "");
    });
    report.addEventListener("click", async () => {
      const vid = getActiveVehicleId(), stats = ranges;
      if (!current || !vid) return;
      try {
        const { rawPad, ...preview } = current;
        const { body } = await apiPost("/api/v1/vehicles/" + vid + "/gamepad/state", { ...preview, ranges });
        if (stats === ranges) result.textContent = body.locked && body.preview?.executed === false
          ? "预览已上报 · 未下发控制" : "预览未确认";
      } catch { result.textContent = "上报失败"; }
    });
    return reset;
  }
}
