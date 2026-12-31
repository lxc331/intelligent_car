/**
 * Standalone Gamepad Mapping, Curve Shaping & Multi-Vehicle Action Engine.
 * Zero DOM coupling — directly reusable by both 8780 console and future Big-Screen Web.
 */

export const FEEL_PROFILES = {
  soft: {
    label: "柔和精控",
    deadzone: 0.12,
    steerExpo: 0.58,      // Gentle center micro-steer, fast corner-exit unwind, 100% full lock
    throttleExpo: 0.68,   // Progressive trigger: first 50% travel stays in low smooth speed range
    accelMps2: 0.14,
    steerSlewPerSec: 4.5, // Filters thumb micro-jitter without adding noticeable lag
    minMoveMps: 0.032,    // Shaping floor, not a measured chassis deadband.
  },
  balanced: {
    label: "均衡标准",
    deadzone: 0.12,
    steerExpo: 0.35,
    throttleExpo: 0.40,
    accelMps2: 0.24,
    steerSlewPerSec: 7.0,
    minMoveMps: 0.030,
  },
  linear: {
    label: "直通线性",
    deadzone: 0.12,
    steerExpo: 0.0,
    throttleExpo: 0.0,
    accelMps2: 10.0,
    steerSlewPerSec: 50.0,
    minMoveMps: 0.015,
  },
};

export const SPEED_GEARS_MM = [20, 40, 60, 80, 100, 120, 150];
const TRIM_STEP = 0.02;
const TRIM_MAX = 0.20;

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

export function applyDeadzone(value, dz = 0.12) {
  if (!Number.isFinite(value)) return 0;
  const mag = Math.abs(value);
  if (mag <= dz) return 0;
  return Math.sign(value) * Math.min(1, (mag - dz) / (1 - dz));
}

export function applyExpo(unitValue, expo = 0.55) {
  const x = clamp(unitValue, -1, 1);
  const k = clamp(expo, 0, 0.9);
  return (1 - k) * x + k * x * x * x;
}

export function shapeTrigger(unitTrigger, expo = 0.65) {
  const t = clamp(unitTrigger, 0, 1);
  const k = clamp(expo, 0, 0.9);
  return (1 - k) * t + k * t * t;
}

function btnVal(buttons, idx) {
  const b = buttons[idx];
  if (!b) return 0;
  return typeof b === "number" ? b : Number.isFinite(b.value) ? b.value : (b.pressed ? 1 : 0);
}

function btnPressed(buttons, idx, threshold = 0.5) {
  const b = buttons[idx];
  if (!b) return false;
  return typeof b === "object" && "pressed" in b ? Boolean(b.pressed) : Number(b) >= threshold;
}

/**
 * Normalize both W3C "standard" gamepads (Xbox / GameSir / 8BitDo / PS5 / Flydigi)
 * and generic non-standard USB/Bluetooth HID controllers into a unified control frame.
 */
export function normalizeGamepad(pad, dz = 0.12) {
  if (!pad || !pad.connected) return null;
  const axes = Array.from(pad.axes || [], v => (Number.isFinite(v) ? v : 0));
  const rawButtons = pad.buttons || [];
  const buttons = Array.from(rawButtons, (_, i) => btnVal(rawButtons, i));
  const isStandard = pad.mapping === "standard" && axes.length >= 2 && buttons.length >= 8 &&
    Number.isFinite(pad.axes[0]) && Math.abs(pad.axes[0]) <= 1 &&
    [0, 1, 4, 5, 6, 7].every(i => {
      const value = rawButtons[i]?.value ?? rawButtons[i];
      return Number.isFinite(value) && value >= 0 && value <= 1;
    });
  const isCompatibleFallback = !isStandard && axes.length >= 2 && buttons.length >= 8;
  const usable = isStandard || isCompatibleFallback;

  const stickX = axes[0] ?? 0;
  // Standard puts LT/RT on buttons[6]/[7]; some DInput/Linux drivers also expose axes[2]/axes[5] (-1..+1).
  let lt = buttons[6] ?? 0;
  let rt = buttons[7] ?? 0;
  if (!isStandard && lt === 0 && rt === 0 && axes.length >= 6) {
    if (axes[2] > -0.9 && axes[2] !== 0) lt = clamp((axes[2] + 1) / 2, 0, 1);
    if (axes[5] > -0.9 && axes[5] !== 0) rt = clamp((axes[5] + 1) / 2, 0, 1);
  }

  // D-Pad: standard buttons[12..15], fallback to hat axes[6]/[7] if present
  const dpadUp = btnPressed(rawButtons, 12) || (!isStandard && axes.length >= 8 && axes[7] < -0.5);
  const dpadDown = btnPressed(rawButtons, 13) || (!isStandard && axes.length >= 8 && axes[7] > 0.5);
  const dpadLeft = btnPressed(rawButtons, 14) || (!isStandard && axes.length >= 8 && axes[6] < -0.5);
  const dpadRight = btnPressed(rawButtons, 15) || (!isStandard && axes.length >= 8 && axes[6] > 0.5);

  return {
    rawPad: pad,
    gamepad_id: pad.id,
    mapping: pad.mapping || (isCompatibleFallback ? "compatible-fallback" : ""),
    index: pad.index,
    axes,
    buttons,
    timestamp: pad.timestamp,
    standard: usable,
    strictStandard: isStandard,
    deadzone: dz,
    stickX,
    lt,
    rt,
    deadman: btnPressed(rawButtons, 4),      // LB
    cruiseHold: btnPressed(rawButtons, 5),   // RB (constant-speed hold when combined with LB)
    stop: btnPressed(rawButtons, 0),         // A / Cross
    estop: btnPressed(rawButtons, 1),        // B / Circle
    mark: btnPressed(rawButtons, 2),         // X / Square
    record: btnPressed(rawButtons, 3),       // Y / Triangle
    switchCar: btnPressed(rawButtons, 8),    // Select / View / Back
    toggleArm: btnPressed(rawButtons, 9),    // Start / Menu (toggle gamepad vs web control)
    resetTrim: btnPressed(rawButtons, 10),   // L3 (Left stick press)
    dpadUp,
    dpadDown,
    dpadLeft,
    dpadRight,
  };
}

export function pulseGamepad(pad, durationMs = 70, strong = 0.25, weak = 0.45) {
  const act = pad?.vibrationActuator;
  if (!act || typeof act.playEffect !== "function") return;
  try {
    void act.playEffect("dual-rumble", {
      startDelay: 0,
      duration: durationMs,
      weakMagnitude: clamp(weak, 0, 1),
      strongMagnitude: clamp(strong, 0, 1),
    }).catch(() => {});
  } catch {
    // Ignore unsupported browsers/controllers silently.
  }
}

export function pulseGamepadPattern(pad, steps = []) {
  const act = pad?.vibrationActuator;
  if (!act || typeof act.playEffect !== "function" || !Array.isArray(steps) || !steps.length) return;
  let offsetMs = 0;
  for (const step of steps) {
    if (!step) continue;
    const durationMs = Number.isFinite(step.durationMs) ? Math.max(0, step.durationMs) : 70;
    const strong = Number.isFinite(step.strong) ? step.strong : 0.25;
    const weak = Number.isFinite(step.weak) ? step.weak : 0.45;
    const delayMs = Number.isFinite(step.delayMs) ? Math.max(0, step.delayMs) : 0;
    offsetMs += delayMs;
    if (offsetMs === 0) {
      pulseGamepad(pad, durationMs, strong, weak);
    } else {
      const waitMs = offsetMs;
      setTimeout(() => pulseGamepad(pad, durationMs, strong, weak), waitMs);
    }
    offsetMs += durationMs;
  }
}

export class GamepadShaper {
  constructor(profileKey = "soft") {
    this.setProfile(profileKey);
    this.trim = 0;          // Steering zero trim in [-0.20, +0.20], positive = left (+Z)
    this.smoothedSpeed = 0; // Signed m/s
    this.smoothedSteer = 0; // Signed [-1, +1]
    this.lastStepMs = null;
  }

  setProfile(key) {
    this.profileKey = Object.hasOwn(FEEL_PROFILES, key) ? key : "soft";
    this.profile = FEEL_PROFILES[this.profileKey];
  }

  adjustTrim(deltaSteps) {
    this.trim = clamp(Math.round((this.trim + deltaSteps * TRIM_STEP) * 100) / 100, -TRIM_MAX, TRIM_MAX);
    return this.trim;
  }

  resetTrim() {
    this.trim = 0;
    return 0;
  }

  resetMotion() {
    this.smoothedSpeed = 0;
    this.smoothedSteer = 0;
    this.lastStepMs = null;
  }

  /**
   * Compute smoothed (vx, steer) for this frame.
   * Releasing deadman or triggers zeroes speed immediately with zero lag.
   */
  step(sample, nowMs, effMaxMm) {
    const p = this.profile;
    const dt = this.lastStepMs === null ? 0.016 : clamp((nowMs - this.lastStepMs) / 1000, 0.004, 0.12);
    this.lastStepMs = nowMs;

    if (!sample?.strictStandard || sample.stop || sample.estop ||
        !Number.isFinite(effMaxMm) || effMaxMm < 10 || effMaxMm > 150) {
      this.resetMotion();
      return { vx: 0, steer: 0, rawSteerDz: 0, targetVx: 0, mode: "idle" };
    }

    // Left stick left (negative axis 0) -> positive ROS angular.z (+steer)
    const rawSteerDz = -applyDeadzone(sample.stickX, p.deadzone);
    const curvedSteer = clamp(applyExpo(rawSteerDz, p.steerExpo) + this.trim, -1, 1);
    const maxSteerDelta = p.steerSlewPerSec * dt;
    this.smoothedSteer = clamp(
      curvedSteer,
      this.smoothedSteer - maxSteerDelta,
      this.smoothedSteer + maxSteerDelta
    );
    const steerOut = Math.round(this.smoothedSteer * 1000) / 1000;

    const rtDz = applyDeadzone(sample.rt, p.deadzone);
    const ltDz = applyDeadzone(sample.lt, p.deadzone);

    const conflict = Number(rtDz > 0) + Number(ltDz > 0) + Number(sample.cruiseHold) > 1;
    if (conflict) {
      this.smoothedSpeed = 0;
      return {
        vx: 0,
        steer: steerOut,
        rawSteerDz,
        targetVx: 0,
        mode: "conflict",
      };
    }

    const maxFwdMps = effMaxMm / 1000;
    const maxRevMps = Math.min(effMaxMm, 80) / 1000;
    let targetVx = 0;
    let mode = "ready";

    if (ltDz > 0 || rtDz > 0) {
      mode = ltDz > 0 ? "reverse" : "forward";
      const max = ltDz > 0 ? maxRevMps : maxFwdMps;
      const shaped = shapeTrigger(ltDz || rtDz, p.throttleExpo);
      // Leave proportional travel even on the lowest 0.02 m/s gear.
      const floor = Math.min(p.minMoveMps, max / 2);
      targetVx = (ltDz > 0 ? -1 : 1) * (floor + shaped * (max - floor));
    } else if (sample.cruiseHold) {
      // LB + RB constant-speed demonstration mode
      mode = "cruise_hold";
      targetVx = maxFwdMps;
    }

    if (targetVx === 0) {
      // Instant stop on trigger/bumper release!
      this.smoothedSpeed = 0;
      return { vx: 0, steer: steerOut, rawSteerDz, targetVx: 0, mode: "ready" };
    }

    // If flipping direction, drop through zero immediately rather than coasting across
    if (this.smoothedSpeed !== 0 && Math.sign(this.smoothedSpeed) !== Math.sign(targetVx)) {
      this.smoothedSpeed = 0;
    }

    const curMag = Math.abs(this.smoothedSpeed);
    const tgtMag = Math.abs(targetVx);
    let nextMag;
    if (tgtMag <= curMag) {
      // Decelerating follows trigger release immediately so the car never feels "runaway"
      nextMag = tgtMag;
    } else {
      const floor = Math.min(p.minMoveMps, tgtMag, (targetVx < 0 ? maxRevMps : maxFwdMps) / 2);
      nextMag = Math.min(tgtMag, Math.max(floor, curMag + p.accelMps2 * dt));
    }
    this.smoothedSpeed = Math.sign(targetVx) * nextMag;
    const vxOut = Math.sign(this.smoothedSpeed) * Math.max(0.01, Math.round(Math.abs(this.smoothedSpeed) * 1000) / 1000);

    return {
      vx: vxOut,
      steer: steerOut,
      rawSteerDz,
      targetVx: Math.round(targetVx * 1000) / 1000,
      mode,
    };
  }
}
