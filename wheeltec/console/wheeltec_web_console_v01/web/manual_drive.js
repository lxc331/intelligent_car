// A hold belongs to the vehicle that was selected at pointer/key down.
const el = id => document.getElementById(id);
const labels = {
  ok: "正常", reminder: "电量偏低", green: "绿灯", red: "红灯", yellow: "黄灯", unknown: "无有效灯色",
  monitor_only: "只读诊断，禁止运动", shutdown: "车端正在退出",
  offline: "车端未连接", plan_only: "离线规划 · 不连接车辆", idle: "待机", estop: "急停已锁存", paused: "暂停",
  cruising: "巡航中", teleop: "手动驾驶", obstacle: "前方有障碍", traffic_light: "等待绿灯",
  released: "已松开，输出零速", operator_stop: "已下发停车", operator_estop: "已急停停车", reset: "已复位，保持停车",
  localized: "重新定位完成，已待机",
  localizing: "正在定位", initial_pose_mismatch: "位置或朝向不符，请到运行监控 → 重置定位",
  localization_lost: "定位失效", scan_missing: "等待雷达", scan_stale_or_invalid: "雷达数据无效",
  odom_missing: "等待里程计", odom_stale: "里程计中断", imu_stale: "IMU 中断",
  cmd_vel_disconnected: "底盘未连接", cmd_vel_conflict: "检测到多个速度发布者，请现场停车并检查车端",
  sensor_stale: "传感器超时", heartbeat_timeout: "心跳中断，已下发零速，请核对停车",
  invalid: "电压数据无效", charge_stop: "电量不足，请充电", emergency: "电压过低，急停",
  OFF_TRACK_STOP: "偏离已装载路线，请核对位置", HEADING_ERROR_STOP: "车头朝向与行驶方向不符",
  GOAL_REACHED: "到达终点，已发零速，请确认停稳",
  lap_complete: "单圈完成，已发零速，请确认停稳", single_lap_unavailable: "当前车端或路线不支持单圈停车",
  red_demo_unavailable: "250 演示未就绪，请核对当前车、常规单圈和双向灯色",
  route_unavailable: "当前车端未启用路线装载", route_network_mismatch: "路网版本不匹配，请核对车端和 8780",
  route_start_position: "请先将车停在路线起点", stop_before_load: "请先停车，等轮速归零再装载",
  route_lights_unmapped: "已装载路线无灯控映射（需经过 250 / 296 / 281 路口）", route_load: "装载路线",
  boot_lights_unmapped: "开机灯控默认开启，不能将无映射路线设为默认",
  invalid_light_config: "灯控请求无效", invalid_stop_distance: "该路线或停车距离不适用",
  invalid_obstacle_stop: "前向避障距离须在 0.18–0.80 m 之间",
  red_bypass_296_unavailable: "当前路线不含 296 或未开启全局红绿灯检测",
  invalid_red_bypass: "296 闯红灯参数无效",
  stop_before_light_change: "请先结束驾驶或巡航，确认输出为零", wheels_not_stopped: "等待轮速归零并停稳",
  lights_unavailable: "车端灯控监听不可用，请检查 UDP 端口",
  single_vehicle_trial: "试验速度仅限单车，请先停止另一辆车",
  turn_speed_locked: "弯道速度不得超过直道或本车常规弯道上限", cruise_profile_locked: "本次巡航不允许调速",
  route_edits_unavailable: "请更新车端以装载微调路线",
  trial_clearance: "前方余量不足", trial_intersection: "路口禁止手动直行试验",
  manual_trial_locked: "本次连接未开放该直行试验档", cruise_trial_locked: "本次连接或路线未开放该巡航档",
  invalid_gamepad: "手柄输入无效或车端不支持",
  stale_sequence: "过期操作已拒绝", estop_or_stale: "急停中或状态过期", no_estop: "当前未锁存急停",
  stale_control: "操作已过期，请核对车端状态和轮速",
  vehicle_identity_mismatch: "车端身份与所选车辆不符，已拒绝连接",
  connection_refused: "控制端口未接通，请检查车端服务和 SSH 转发",
  status_timeout: "状态读取超时，正在重读", transport_interrupted: "控制链路中断，请检查转发并核对停车",
  heartbeat_reply_timeout: "巡航心跳回执超时，已停止续约，请核对停车",
  command_reply_timeout: "指令回执超时，执行结果未知，请核对停车",
  reverse_unavailable: "车端未提供倒车保护", invalid_reverse: "只支持按住低速直线倒车",
  rear_scan_invalid: "后方雷达覆盖不足或数据过期", rear_obstacle: "后方雷达限制倒车",
  stop_before_shift: "请先停车，等车停稳后再换方向或试验档",
};
export const driveLabel = value => labels[value] || value || "";
export const rollingAtZero = car => car?.linear_x === 0 && Math.abs(car.sensors?.odom?.vx) > 0;
export function inputLabel(car) {
  const input = car?.last_input;
  if (!input) return "暂无车端操作记录";
  const from = { keyboard: "键盘", ui_button: "页面", gamepad: "手柄" }[input.source] || "API";
  const action = { press: "按住遥控", release: "松开", teleop: "速度控制", cruise_start: "启动巡航",
    stop: "停车", estop: "急停", reset: "复位", relocalize: "重置定位", route_load: "装载路线",
    traffic_lights: "灯控配置", cruise_profile: "巡航调速", obstacle_stop: "前向避障距离",
    red_bypass_296: "296 闯红灯" }[input.action] || input.action;
  return from + " · " + action + " · " + (input.age_ms / 1000).toFixed(1) + " 秒前";
}
const signalAge = car => Number.isFinite(car.signal_lamps?.age_ms)
  ? car.signal_lamps.age_ms + (car.status_age_ms || 0) : null;
const flipRedGreen = c => (c === "red" ? "green" : c === "green" ? "red" : c);
export function renderLamps(car, prefix) {
  const age = signalAge(car);
  const lamps = car?.signal_lamps || {};
  // Older in-flight car processes report uncorrected raw UDP colors in h/v; align UI to physical sandbox lamps.
  const clientCorrect = !lamps.corrected && lamps.swap_red_green === true;
  for (const axis of ["h", "v"]) {
    const field = el(prefix + axis);
    const raw = age !== null && age < 3000 ? lamps[axis] : "unknown";
    const color = clientCorrect ? flipRedGreen(raw) : raw;
    field.dataset.lamp = color;
    field.textContent = color === "unknown" ? "未知" : driveLabel(color);
  }
  return age === null ? "未收到" : age >= 3000 ? "已超时" : (age / 1000).toFixed(1) + " 秒前";
}
export function lightLabel(car) {
  if (!car.traffic_lights && !car.manual_signals) return "检测关闭";
  const mapping = car.signal_lamps?.swap_red_green ? "红绿互换" :
    car.signal_lamps?.swap_signal_axes ? "H/V 互换" : "原色";
  const gate = car.signal;
  if (!car.signal_lamps) return gate ? "路口 " + gate.waypoint + " · " + driveLabel(gate.color) : "等待车端双向灯色";
  const age = signalAge(car);
  const stale = age === null || age >= 3000;
  if (!gate) return "UDP " + mapping + " · " + (car.signal_lamps.checkpoints?.map(
    a => a.waypoint + " " + a.axis.toUpperCase() + " 判" + driveLabel(stale ? "unknown" : a.color)
  ).join("，") || "271→250 看 H，278→296 看 V");
  const route = gate.source ? gate.source + "→" + gate.waypoint : gate.waypoint;
  const phase = stale ? "等待广播" : gate.demo ? "闯红灯演示" : gate.color === "green" ? "放行" :
    gate.at_stop === false ? "低速接近" : "等待";
  const range = Number.isFinite(gate.distance_m) ?
    " · 定位点距节点 " + (gate.distance_m * 100).toFixed(1) + " cm" : "";
  return "UDP " + route + " " + gate.axis.toUpperCase() + " · " + mapping + "判" +
    driveLabel(stale ? "unknown" : gate.color) + " · " + phase + range;
}
const unit = (value, suffix, digits = 2) => Number.isFinite(value) ? value.toFixed(digits) + suffix : "—";
const buttonFor = action => document.querySelector('[data-control="' + action + '"]');

export function bindManualDrive({ getActiveVehicleId, getNetworkId, apiPost, onControlState, onFleetState, canDrive }) {
  const pad = [...document.querySelectorAll("[data-teleop]")];
  const presets = [...document.querySelectorAll("[data-drive-speed]")];
  const speed = el("teleop-vx"), feedback = el("teleop-result"), alert = el("stop-feedback");
  const cruiseSpeed = el("cruise-speed");
  const turnSpeedSel = el("turn-speed-select");
  const obstacleStopSel = el("obstacle-stop-m");
  const singleLap = el("single-lap");
  const tlToggle = el("traffic-lights-toggle");
  const tlStopM = el("traffic-stop-m");
  const bypass296Btn = el("btn-bypass-296");
  const redDemo = el("red-demo-250");
  const tlFeedback = el("traffic-feedback");
  let tlBusy = false, speedBusy = false, obstacleBusy = false, bypass296Busy = false, lastConfigReceipt = 0;
  let lightConfirmation = null;
  const lapChoices = new Set();
  const gpEnable = el("gp-enable");
  const signals = el("gp-signals");
  const gpRadarGuard = el("gp-radar-guard");
  let requestedSignals = false;
  signals.addEventListener("change", () => { requestedSignals = signals.checked; });
  let gamepadError = "";
  let lastStopReceipt = null;
  let releaseBarrier = null;
  let trialSpeed = null;
  const keys = new Set();
  let sequence = 0, held = null, car = null, lastUpdate = 0, lastFeedback = 0;
  let measurement = null;
  let bothReady = false;
  const manual = () => !el("view-manual").classList.contains("hidden");
  const sameNetwork = state => !!state?.network_id && state.network_id === getNetworkId();
  const available = () => car?.vehicle_id === getActiveVehicleId() && car?.ready && car.motion_enabled && car.connected &&
    !car.estop && !!car.stop_id && performance.now() - lastUpdate < 2500 && canDrive();
  const waitingForRelease = () => releaseBarrier?.vid === getActiveVehicleId() &&
    releaseBarrier?.stopId === car?.stop_id;
  function reverseReady(gamepad = false) {
    if (!car?.stop_id || (car.mode !== "idle" && !keys.has("reverse"))) return false;
    const block = gamepad ? car.gamepad_reverse_block : car.reverse_block;
    if (gamepad && !gpRadarGuard?.checked) {
      return Boolean(car.sensors?.raw_fresh && (!block || block === "rear_obstacle" || block === "rear_scan_invalid"));
    }
    return block === "" && car.sensors?.raw_fresh && car.sensors.rear_clear &&
      Number.isFinite(car.sensors.rear_min_m) && car.sensors.rear_min_m >= 0.30;
  }
  const next = () => (sequence = Math.max(sequence + 1, Date.now() * 1000));
  const send = async (action, vid, fields = {}) => {
    const seq = next();
    const fleet = action.startsWith("fleet/");
    const stop = ["release", "stop", "estop", "fleet/estop"].includes(action);
    const body = { input_source: "ui_button", ...fields, sequence: seq };
    if (["start", "reset", "traffic_lights", "cruise_profile", "obstacle_stop", "red_bypass_296"].includes(action)) body.stop_id = car?.stop_id;
    if (action === "start") {
      body.network_id = car?.network_id;
      const wantC = Number(cruiseSpeed.value);
      const wantT = Math.min(wantC, Number(turnSpeedSel?.value ?? 0.08));
      body.cruise_speed = wantC;
      body.turn_speed = wantT;
      if (singleLap.checked) body.single_lap = true;
      if (redDemo.checked && !redDemo.disabled) {
        body.red_demo_250 = true;
        redDemo.checked = false;
        showCruiseActions();
      }
    }
    if (!fleet) body.vehicle_id = vid;
    const path = fleet ? "/api/" + action : "/api/control/" + action;
    let result;
    try {
      result = (await apiPost(path, body, stop)).body;
    } catch {
      result = { ok: false, reason: "通信中断，请确认车辆已停止" };
    }
    if (action !== "traffic_lights" && vid === getActiveVehicleId() && seq >= lastFeedback) {
      lastFeedback = seq;
      feedback.textContent = result.ok
        ? (action === "release" ? "车端已接收松开指令" : driveLabel(result.state) || "车端已确认")
        : result.state === "offline" ? "车端未确认，请现场核对停车" : driveLabel(result.reason) || "操作未确认";
    }
    return result;
  };
  const clearHold = () => {
    const previous = held;
    held = null;
    keys.clear();
    if (trialSpeed || previous) {
      trialSpeed = null;
      showSpeed();
    }
    if (previous) {
      clearInterval(previous.timer);
      // The chassis can coast for over a second. Only extend the odometry
      // display window, never the hold or its command renewal.
      if (measurement) measurement.until = performance.now() + 2000;
    }
    for (const button of pad) button.classList.remove("held");
    return previous;
  };
  async function endHold(action, source) {
    const previous = clearHold();
    if (!previous && action === "release") return;
    const vid = previous?.vid ?? getActiveVehicleId();
    const oldId = previous?.stopId ?? car?.stop_id;
    releaseBarrier = { vid, stopId: oldId };
    const result = await send(action, vid, { input_source: source ?? previous?.source, stop_id: oldId });
    if (result.ok && car?.stop_id === oldId && available() && result.vehicle_id === getActiveVehicleId()) {
      lastStopReceipt = { vid, oldId, received: performance.now() };
      render(result);
    }
  }
  function release() {
    void endHold("release");
  }
  const TRANSIENT_GAMEPAD_REASONS = new Set([
    "command_reply_timeout", "status_timeout", "transport_interrupted",
    "stale_control", "stale_sequence", "heartbeat_timeout", "stop_before_shift",
  ]);
  async function press() {
    // Do not queue a sample behind slow I/O. Only the next live sample may renew.
    const hold = held;
    if (!hold || hold.inFlight) return;
    if (!manual() || !available() || document.hidden || !document.hasFocus() ||
        hold.vid !== getActiveVehicleId() || hold.stopId !== car.stop_id) return release();
    const gamepad = hold.source === "gamepad";
    if (keys.has("reverse") && !reverseReady(gamepad)) return release();
    hold.inFlight = true;
    const reply = await send("press", hold.vid, {
      keys: [...keys], speed: hold.speed, input_source: hold.source, stop_id: hold.stopId,
      ...(gamepad ? { steer: hold.steer, deadman: true, manual_signals: hold.signals,
        radar_guard: Boolean(gpRadarGuard?.checked), control_time: car.control_time } : {}),
    });
    hold.inFlight = false;
    if (held !== hold) return;
    if (reply.ok && reply.vehicle_id === hold.vid && reply.stop_id === hold.stopId) return;
    if (gamepad) {
      if (TRANSIENT_GAMEPAD_REASONS.has(reply.reason)) {
        feedback.textContent = (driveLabel(reply.reason) || "瞬态抖动") + " · 已停车，松开重按继续";
        if (reply.reason === "stop_before_shift" || reply.reason === "stale_control" ||
            (reply.stop_id && reply.stop_id !== hold.stopId)) clearHold();
        else release();
        return;
      }
      gamepadError = driveLabel(reply.reason) || "车端未确认手柄指令";
      gpEnable.checked = false;
    }
    if (reply.reason === "stale_control" || (reply.stop_id && reply.stop_id !== hold.stopId)) clearHold();
    else release();
  }
  function startHold(source, pointerId, value) {
    redDemo.checked = false;
    held = { vid: getActiveVehicleId(), pointerId, source, stopId: car.stop_id, speed: value };
    // Only new gamepad samples may renew a gamepad hold.
    if (source !== "gamepad") held.timer = setInterval(press, 180);
    speed.disabled = true;
    for (const btn of presets) btn.disabled = true;
    const origin = car.sensors?.odom;
    measurement = origin ? { origin, stopId: held.stopId, until: Infinity } : null;
    el("drive-motion").textContent = origin ? "正在读取里程计…" : "没有可用的里程计读数";
  }
  function exitGamepadForWeb() {
    if (gpEnable.checked) {
      gpEnable.checked = false;
      gpEnable.dispatchEvent(new Event("change"));
    }
  }
  function holdKey(key, pointerId = null) {
    if (!manual() || !available() || document.hidden || waitingForRelease()) return;
    const wasGamepadHeld = held?.source === "gamepad";
    exitGamepadForWeb();
    if (wasGamepadHeld) return release();
    if (held && (key === "reverse" || keys.has("reverse"))) return release();
    if (key === "reverse" && ((pointerId === null && !car.reverse_keyboard) || !reverseReady())) return;
    if (trialSpeed && key !== "w") {
      release();
      feedback.textContent = "直行试验档已取消，停稳后重新操作";
      return;
    }
    if (held && held.pointerId !== pointerId) return release();
    keys.add(key);
    if (keys.has("a") && keys.has("d")) return release();
    if (!held) {
      startHold(pointerId === null ? "keyboard" : "ui_button", pointerId,
        key === "reverse" ? 0.04 : trialSpeed || Number(speed.value));
    }
    for (const btn of pad) btn.classList.toggle("held", keys.has(btn.dataset.teleop));
    void press();
  }
  for (const btn of pad) {
    btn.addEventListener("pointerdown", e => {
      if (!e.isPrimary || e.button !== 0 || btn.disabled) return;
      e.preventDefault();
      btn.setPointerCapture(e.pointerId);
      holdKey(btn.dataset.teleop, e.pointerId);
    });
    btn.addEventListener("contextmenu", e => e.preventDefault());
  }
  for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
    window.addEventListener(name, e => { if (held?.pointerId === e.pointerId) release(); }, true);
  }
  function showEstopReceipt(vehicles) {
    alert.hidden = false;
    const replies = vehicles?.map(v => {
      const carLabel = v.display_number ? v.display_number + " 号车" : "";
      if (!v.ok || v.running) return carLabel + "未确认，请现场停车";
      if (!v.motion_enabled) return carLabel + "只读，需现场确认停车";
      return carLabel + "已急停停车";
    });
    alert.textContent = new Date().toLocaleTimeString("zh-CN") + " 急停回执　" +
      (replies?.join(" · ") || "未确认，请现场停车");
  }
  const stopCar = async (action, source = "ui_button") => {
    redDemo.checked = false;
    if (!(source === "gamepad" && action === "stop")) gpEnable.checked = false;
    if (action === "stop") return endHold(action, source);
    clearHold();
    const vid = getActiveVehicleId();
    const result = await send(action, vid, { input_source: source });
    if (action === "estop") showEstopReceipt([result]);
  };
  const stopAll = async (source = "ui_button") => {
    redDemo.checked = false;
    gpEnable.checked = false;
    clearHold();
    alert.hidden = false;
    alert.textContent = "正在发送双车急停…";
    const result = await send("fleet/estop", getActiveVehicleId(), { input_source: source });
    showEstopReceipt(result.vehicles);
  };
  const gamepadReady = () => manual() && available() && Number.isFinite(car?.gamepad_limit) &&
    car.gamepad_limit > 0 && typeof car.gamepad_signals_available === "boolean" &&
    Number.isFinite(car.control_time) && performance.now() - lastUpdate + (car.status_age_ms || 0) < 2500 &&
    !trialSpeed && (!held || held.source === "gamepad");
  const gamepadMaxMps = () => Number.isFinite(car?.gamepad_limit) && car.gamepad_limit > 0 ?
    Math.min(0.15, car.gamepad_limit) : 0.08;
  function releaseGamepad() {
    if (held?.source === "gamepad") release();
  }
  function reverseIssue() {
    if (!car?.reverse_gamepad) return "本次连接未开放 LT";
    if (reverseReady(true)) return "";
    return driveLabel(car.gamepad_reverse_block) || "请先停稳并核对后方";
  }
  function driveGamepad(v, steer, now) {
    if (waitingForRelease()) return;
    const reverse = v < 0;
    const modeKey = reverse ? "reverse" : "gamepad";
    const issue = !gamepadReady() || !gpEnable.checked ? "等待停车确认，请回中后重新启用" :
      held && (!keys.has(modeKey) || held.stopId !== car.stop_id) ? labels.stop_before_shift :
      reverse ? reverseIssue() : "";
    if (issue) {
      if (issue === labels.stop_before_shift) {
        releaseGamepad();
        return;
      }
      gamepadError = issue;
      gpEnable.checked = false;
      releaseGamepad();
      return;
    }
    if (!held) {
      gamepadError = "";
      keys.clear();
      keys.add(modeKey);
      startHold("gamepad", undefined, Math.abs(v));
      held.signals = !car.traffic_lights && signals.checked;
    }
    held.speed = Math.abs(v);
    held.steer = steer;
    if (now >= (held.nextPress || 0)) {
      held.nextPress = now + 100;
      void press();
    }
  }
  el("btn-teleop-stop").addEventListener("click", () => stopCar("estop"));
  el("fleet-stop").addEventListener("click", () => stopAll());
  function showSpeed() {
    const selected = trialSpeed || Number(speed.value);
    const padActive = Boolean(gpEnable?.checked);
    const padHeld = held?.source === "gamepad";
    const gpLabel = el("gp-enable-label");
    if (gpLabel) gpLabel.textContent = padActive ? "手柄驾驶中（再点切回网页）" : "手柄驾驶";
    speed.disabled = Boolean(held);
    el("teleop-vx-val").textContent = (trialSpeed ? "仅直行试验 " : "") + unit(selected, " m/s") +
      (padActive && !padHeld ? "（操作此处自动切回网页控制）" : "");
    for (const btn of presets) {
      const value = Number(btn.dataset.driveSpeed);
      btn.disabled = !!held || (value > Number(speed.max) &&
        (!available() || car.manual_trial !== value || car.route_block || car.manual_trial_block || car.mode !== "idle"));
      btn.setAttribute("aria-pressed", value === selected);
    }
  }
  for (const btn of presets) btn.addEventListener("click", () => {
    if (held || btn.disabled) return;
    exitGamepadForWeb();
    trialSpeed = Number(btn.dataset.driveSpeed) > Number(speed.max) ? Number(btn.dataset.driveSpeed) : null;
    if (!trialSpeed) speed.value = btn.dataset.driveSpeed;
    showSpeed();
  });
  speed.addEventListener("input", () => {
    if (!held) exitGamepadForWeb();
    trialSpeed = null;
    showSpeed();
  });
  showSpeed();
  speed.addEventListener("change", () => speed.blur());
  function speedOptions(select, speeds, selected, normalVal) {
    const values = [...new Set(speeds)].sort((a,b) => a-b);
    const key = values.join(",") + ":" + normalVal;
    if (select.dataset.values !== key) {
      select.dataset.values = key;
      select.replaceChildren(...values.map(v =>
        new Option((v === normalVal ? "常规 " : "") + v.toFixed(2) + " m/s", String(v))));
    }
    select.value = String(values.includes(selected) ? selected : (values.includes(normalVal) ? normalVal : values[0]));
  }
  function showProfiles(reset = false) {
    const normal = car?.cruise_default ?? .10, bend = car?.turn_default ?? Math.min(normal,.08);
    const moving = car?.mode === "cruising";
    const adjustable = car?.cruise_speed_adjustable !== false;
    const locked = !available() || !sameNetwork(car) || speedBusy || !!held ||
      car.fleet_cruise || car.demo_run || car.red_demo_250 || car.paused || car.mode === "teleop";
    const straights = adjustable ? [.06, .08, .10, .12, .15, .18, .20, .25, .28, .30] : [normal];
    if (!straights.includes(normal)) straights.push(normal);
    const savedC = Number.isFinite(car?.cruise_speed) && car.cruise_speed > 0 ? car.cruise_speed : normal;
    const savedT = Number.isFinite(car?.turn_speed) && car.turn_speed > 0 ? car.turn_speed : bend;
    const actual = moving && !speedBusy;
    const prevS = Number(cruiseSpeed.value);
    const target = actual ? car.cruise_speed : (reset || !Number.isFinite(prevS) || prevS <= 0) ? savedC : prevS;
    if (Number.isFinite(target) && !straights.includes(target)) straights.push(target);
    speedOptions(cruiseSpeed, straights, straights.includes(target) ? target : savedC, normal);
    const curStraight = Number(cruiseSpeed.value) || savedC;
    const maxTurn = Math.min(.16, curStraight);
    const turns = adjustable ? [.05, .06, .08, .10, .12, .15].filter(v => v <= maxTurn + 1e-9) : [Math.min(savedT, curStraight)];
    if (!turns.length) turns.push(Math.min(savedT, curStraight));
    const defTurn = Math.min(savedT, curStraight);
    if (!turns.includes(defTurn)) turns.push(defTurn);
    const prevT = Number(turnSpeedSel.value);
    const targetTurn = actual ? car.turn_speed : (reset || !Number.isFinite(prevT) || prevT <= 0) ? defTurn : Math.min(prevT, maxTurn);
    if (Number.isFinite(car?.turn_speed) && car.turn_speed <= maxTurn + 1e-9 && !turns.includes(car.turn_speed)) turns.push(car.turn_speed);
    speedOptions(turnSpeedSel, turns, turns.includes(targetTurn) ? targetTurn : defTurn, Math.min(bend, curStraight));
    cruiseSpeed.disabled = locked || !adjustable;
    turnSpeedSel.disabled = locked || !adjustable;
    const hint = car?.fleet_cruise ? "双车联合仅用常规速度" : car?.demo_run ? "单次演示锁定原速" :
      moving ? "巡航中可实时切换直道与弯道速度" : "支持单车原线及微调路线测试直道/弯道分级提速";
    cruiseSpeed.title = turnSpeedSel.title = hint;
  }
  async function applyCruiseSpeeds() {
    const vid = getActiveVehicleId(), stopId = car?.stop_id;
    if (!car?.connected || !car.motion_enabled || speedBusy) return;
    if (car.mode !== "cruising" || !car.cruise_speed_adjustable) {
      showProfiles();
      showCruiseActions();
      return;
    }
    speedBusy = true;
    const straight = Number(cruiseSpeed.value);
    const turn = Math.min(straight, Number(turnSpeedSel.value));
    cruiseSpeed.disabled = turnSpeedSel.disabled = true;
    const reply = await send("cruise_profile", vid, {cruise_speed:straight, turn_speed:turn});
    speedBusy = false;
    if (reply.ok && reply.vehicle_id === getActiveVehicleId() && car?.stop_id === stopId) {
      lastConfigReceipt = performance.now();
      render(reply);
    } else showProfiles();
  }
  cruiseSpeed.addEventListener("change", () => {
    cruiseSpeed.blur();
    showCruiseActions();
    void applyCruiseSpeeds();
  });
  turnSpeedSel?.addEventListener("change", () => {
    turnSpeedSel.blur();
    void applyCruiseSpeeds();
  });
  obstacleStopSel?.addEventListener("change", async () => {
    obstacleStopSel.blur();
    const vid = getActiveVehicleId(), stopId = car?.stop_id;
    if (!car?.connected || !car.motion_enabled || obstacleBusy) return;
    const stopM = Number(obstacleStopSel.value);
    obstacleBusy = true;
    obstacleStopSel.disabled = true;
    const reply = await send("obstacle_stop", vid, { stop_m: stopM });
    obstacleBusy = false;
    if (reply.ok && reply.vehicle_id === getActiveVehicleId()) {
      lastConfigReceipt = performance.now();
      feedback.textContent = "前向避障已设为 " + stopM.toFixed(2) + " m";
      if (car?.stop_id === stopId) render(reply);
    } else if (car) {
      render(car);
    }
  });
  const driveKey = event => ({ KeyW: "w", KeyA: "a", KeyD: "d", KeyS: "reverse" })[event.code] || event.key.toLowerCase();
  window.addEventListener("keydown", event => {
    if (event.key === "Escape") {
      event.preventDefault();
      if (!event.repeat) void stopAll("keyboard");
      return;
    }
    if (!manual()) return;
    if (event.code === "Space" || event.key === " ") {
      event.preventDefault();
      if (!event.repeat) void stopCar("stop", "keyboard");
      return;
    }
    if (event.ctrlKey || event.altKey || event.metaKey || event.isComposing) return release();
    if (event.target.closest?.("input, textarea, select, [contenteditable=true]")) return;
    const key = driveKey(event);
    if (!["w", "a", "d", "reverse"].includes(key)) return;
    if (key === "reverse" && !car?.reverse_keyboard) return release();
    event.preventDefault();
    if (!event.repeat && !keys.has(key)) holdKey(key);
  });
  window.addEventListener("keyup", event => {
    if (!held || held.pointerId !== null || !keys.delete(driveKey(event))) return;
    if (!keys.size) return release();
    for (const btn of pad) btn.classList.toggle("held", keys.has(btn.dataset.teleop));
    void press();
  });
  gpEnable.addEventListener("change", showSpeed);
  for (const name of ["blur", "pagehide", "hashchange"]) window.addEventListener(name, release);
  document.addEventListener("visibilitychange", () => { if (document.hidden) release(); });
  function showCruiseActions() {
    const vid = getActiveVehicleId();
    const open = car?.route_closed === false;
    const supportsLap = car?.route_closed && "stop_at_lap" in car;
    const cruising = car?.mode === "cruising";
    if (cruising && Number.isInteger(car.stop_at_lap)) lapChoices.add(vid);
    singleLap.checked = !open && (cruising ? Number.isInteger(car.stop_at_lap) : lapChoices.has(vid));
    // A failed poll or a manual takeover must not turn one lap into continuous cruise.
    singleLap.disabled = !car?.motion_enabled || car.running || (!supportsLap && !singleLap.checked);
    const unavailable = singleLap.checked && !supportsLap;
    const lamps = car?.traffic_lights && car.signal_lamps;
    const age = lamps && signalAge(car);
    const demoPanel = el("demo-panel");
    demoPanel.hidden = vid !== "wheeltec-02";
    const why = !car?.standard_loop ? "仅限未微调的沙盘小圈" :
      !singleLap.checked ? "先选择跑一圈停车" :
      Number(cruiseSpeed.value) !== car.cruise_default || Number(turnSpeedSel.value) !== car.turn_default ?
        "请选常规直道和急弯原速" :
      !lamps || age == null || age >= 3000 ? "须开启全局检测并核对双向灯色" :
      !available() || !sameNetwork(car) || !car.red_demo_250_available || held ?
        "请在路口外停稳，确认前方、定位和双向灯色正常" : "";
    redDemo.disabled = demoPanel.hidden || !!why || cruising;
    if (redDemo.disabled) redDemo.checked = !!car?.red_demo_250 && cruising;
    el("demo-reason").textContent = cruising && car.demo_run ?
      (car.red_demo_250 ? "单次演示中" : "本圈演示已结束") :
      why || "仅 250 有效红灯低速通过；黄灯、失效灯色、296 及遇障保护保留";
    renderLights();
    const start = buttonFor("start");
    start.textContent = open ? "启动至终点" : redDemo.checked ? "启动闯红灯演示" :
      singleLap.checked ? "启动单圈" : "启动连续巡航";
    start.disabled = !available() || !sameNetwork(car) || car.running || !!car.route_start_block || !!unavailable || tlBusy || speedBusy;
    start.title = car?.connected && !sameNetwork(car) ? labels.route_network_mismatch :
      unavailable && car?.connected ? labels.single_lap_unavailable : "";
    const fleet = buttonFor("fleet");
    fleet.disabled = !available() || !bothReady || car.running || singleLap.checked || tlBusy || speedBusy;
    fleet.title = singleLap.checked ? "单圈停车仅适用于当前车" : "两辆车均按常规速度连续巡航";
  }
  el("demo-panel").addEventListener("toggle", () => {
    if (!el("demo-panel").open && car?.mode !== "cruising") { redDemo.checked = false; showCruiseActions(); }
  });
  redDemo.addEventListener("change", () => { redDemo.blur(); showCruiseActions(); });
  singleLap.addEventListener("change", () => {
    if (singleLap.checked) lapChoices.add(getActiveVehicleId());
    else lapChoices.delete(getActiveVehicleId());
    singleLap.blur();
    showCruiseActions();
  });
  const cm = m => Number.isFinite(m) ? Number((100*m).toFixed(2)) + " cm" : "未知";
  function lightRestriction() {
    if (!car?.connected) return driveLabel(car?.reason) || "车端未连接";
    if (car.vehicle_id !== getActiveVehicleId() || !canDrive()) return "请退出回放或只读采集";
    if (!car.motion_enabled) return labels.monitor_only;
    if (!("traffic_lights_supported" in car)) return "旧版车端不支持切换，请更新并重连";
    if (!car.traffic_lights_supported) return labels.lights_unavailable;
    if (!car.stop_id || performance.now()-lastUpdate+(car.status_age_ms || 0) >= 1000)
      return labels.stale_control;
    if (held || car.running) return labels.stop_before_light_change;
    if (car.traffic_light_block || car.block) return driveLabel(car.traffic_light_block || car.block);
    if (!car.traffic_light_configurable) return car.sensors?.raw_fresh ?
      labels.wheels_not_stopped : labels.odom_stale;
    if (!car.traffic_lights && car.traffic_light_mapped === false) return labels.route_lights_unmapped;
    return "";
  }
  function renderLights() {
    const reason = lightRestriction();
    const online = car?.connected && typeof car.traffic_lights === "boolean";
    if (!tlBusy) {
      tlToggle.indeterminate = !online;
      tlToggle.checked = online && car.traffic_lights;
    }
    tlToggle.disabled = !!reason || !!tlBusy;
    const boot = typeof car?.boot_lights_enabled === "boolean" ?
      "开机默认" + (car.boot_lights_enabled ? "开" : "关") : "";
    el("traffic-reason").textContent = [reason, boot].filter(Boolean).join(" · ");
    tlToggle.parentElement.title = reason || "仅更改本次连接的全局检测，不修改开机策略或预览路线";
    if (lightConfirmation && online && !tlBusy && car.traffic_lights !== lightConfirmation.enabled) {
      tlFeedback.textContent = "车端状态已变化，当前检测" + (car.traffic_lights ? "开启" : "关闭") + "，请核对";
      lightConfirmation = null;
    }
    const choices = car?.traffic_light_stop_choices_m || [];
    const a = car?.traffic_light_stop_m, b = car?.traffic_light_stop_296_m;
    const value = a === b && choices.includes(a) ? String(a) : "";
    const placeholder = !online ? "待回传" : !choices.length ? "不可调" : "两路口不同";
    const key = [placeholder, ...choices].join(",");
    if (!tlBusy && key !== tlStopM.dataset.choices) {
      tlStopM.dataset.choices = key;
      const blank = new Option(placeholder, "");
      blank.disabled = true;
      tlStopM.replaceChildren(blank, ...choices.map(m => new Option(cm(m), String(m))));
    }
    if (!tlBusy) tlStopM.value = value;
    tlStopM.disabled = tlToggle.disabled || !car?.traffic_lights || !choices.length;
    const base = car?.traffic_light_base_m ?? car?.signal_lamps?.stop_offset_m;
    const lap = choices.length && singleLap.checked && !car?.active_trial &&
      Number(cruiseSpeed.value) <= car?.cruise_default;
    const pair = (x,y) => x === y ? "250、296 均为 " + cm(x) : "250：" + cm(x) + " / 296：" + cm(y);
    const separate = choices.length && (a !== base || b !== base);
    const effective = lap ? (car.mode === "cruising" ? "单圈 " : "单圈计划 ") + pair(a,b) : pair(base,base);
    const preset = !lap && separate ? "；常规单圈预设 " + pair(a,b) : "";
    const gate = car?.signal;
    const cps = (car?.signal_lamps?.checkpoints || []).filter(c => c.active_on_route !== false);
    const cpSummary = cps.length
      ? cps.map(c => `${c.waypoint}:${cm(c.stop_m ?? c.single_lap_offset_m ?? base)}`).join(" · ")
      : pair(a ?? base, b ?? base);
    el("traffic-distance").textContent = !online || !car.traffic_lights ? "" :
      (gate?.color === "unknown" ? "未收到 UDP 8765 广播，观察区内停车" : "车端停线 " + cpSummary) +
      "（定位点至节点，正值=节点前停）";
    tlStopM.title = !choices.length ? "仅未微调原小圈的非试验单圈可使用；其余按基础距离" :
      "同时改写 250 和 296 的常规单圈预设；不改连续巡航或开机设置";
    if (bypass296Btn) {
      const supported = online && "red_bypass_296" in car;
      const active = Boolean(supported && car.red_bypass_296);
      const has296 = Array.isArray(car?.route_nodes) &&
        car.route_nodes.some((n, i) => n === 278 && car.route_nodes[i + 1] === 296);
      const why = !online ? "车端未连接" :
        !canDrive() ? "请退出回放或只读采集" :
        !car.motion_enabled ? labels.monitor_only :
        !supported ? "旧版车端不支持 296 闯红灯预约，请更新并重连" :
        !car.stop_id ? labels.stale_control :
        !active && !car.traffic_lights ? "请先开启全局红绿灯检测" :
        !active && !has296 ? "当前已装载路线不含中心路口 296 (278→296)" : "";
      bypass296Btn.disabled = !!why || bypass296Busy;
      bypass296Btn.classList.toggle("btn-amber", active);
      bypass296Btn.classList.toggle("btn-subtle", !active);
      bypass296Btn.textContent = active ? "已预约 296 闯红灯（点取消）" : "中心路口(296) 闯红灯";
      bypass296Btn.title = why || (active
        ? "已预约：经过中心路口 296 遇红灯将低速通过，过完 296 自动恢复（雷达遇障与急停保留）；点击可取消"
        : "预约单次中心路口 296 闯红灯（待机或巡航中均可点击，过完 296 自动恢复）");
    }
  }
  async function applyTrafficLights(patch) {
    const vid = getActiveVehicleId(), oldId = car?.stop_id;
    const reason = lightRestriction();
    if (reason || tlBusy) {
      if (reason) tlFeedback.textContent = reason;
      renderLights();
      return;
    }
    tlBusy = true;
    tlFeedback.textContent = "等待车端确认…";
    showCruiseActions();
    const reply = await send("traffic_lights", vid, patch);
    tlBusy = false;
    if (vid !== getActiveVehicleId()) { renderLights(); return; }
    const confirmed = reply?.ok && reply.vehicle_id === vid && reply.stop_id && reply.stop_id !== oldId &&
      ("enabled" in patch ? reply.traffic_lights === patch.enabled :
       reply.traffic_light_stop_m === patch.stop_m && reply.traffic_light_stop_296_m === patch.stop_m);
    if (confirmed) {
      lastConfigReceipt = performance.now();
      lightConfirmation = {enabled:reply.traffic_lights};
      tlFeedback.textContent = "enabled" in patch ? "车端已确认：" + (patch.enabled ? "开启" : "关闭") :
        "车端已确认：常规单圈两路口 " + cm(patch.stop_m);
      if (car?.stop_id === oldId || car?.stop_id === reply.stop_id) render(reply);
    } else {
      lightConfirmation = null;
      tlFeedback.textContent = "未确认 · " + (driveLabel(reply?.reason || reply?.detail) || "请核对最新车端状态");
    }
    showCruiseActions();
  }
  tlToggle?.addEventListener("change", () => {
    tlToggle.blur();
    void applyTrafficLights({ enabled: Boolean(tlToggle.checked) });
  });
  tlStopM?.addEventListener("change", () => {
    tlStopM.blur();
    void applyTrafficLights({ stop_m: Number(tlStopM.value) });
  });
  bypass296Btn?.addEventListener("click", async () => {
    bypass296Btn.blur();
    const vid = getActiveVehicleId(), stopId = car?.stop_id;
    if (!car?.connected || !car.motion_enabled || bypass296Busy) return;
    const nextEnabled = !car.red_bypass_296;
    bypass296Busy = true;
    bypass296Btn.disabled = true;
    const reply = await send("red_bypass_296", vid, { enabled: nextEnabled });
    bypass296Busy = false;
    if (reply.ok && reply.vehicle_id === getActiveVehicleId()) {
      lastConfigReceipt = performance.now();
      feedback.textContent = reply.red_bypass_296 ? "已预约 296 闯红灯（过完自动恢复）" : "已取消 296 闯红灯预约";
      if (car?.stop_id === stopId) render(reply);
    } else if (car) {
      render(car);
    }
  });
  for (const btn of document.querySelectorAll("[data-control]")) {
    btn.addEventListener("click", async () => {
      const action = btn.dataset.control;
      if (action === "stop") return stopCar("stop");
      gpEnable.checked = false;
      if (held) { release(); return; }
      const vid = getActiveVehicleId();
      if (action !== "reset" && !available()) return;
      if (action === "fleet" && (!bothReady || singleLap.checked)) return;
      if (action === "start" && redDemo.checked && redDemo.disabled) return;
      const reply = action === "fleet"
        ? await send("fleet/cruise/start", vid, { request_id: crypto.randomUUID?.() || "web-" + next() })
        : await send(action, vid);
      if (action === "reset" && reply.ok) alert.hidden = true;
    });
  }
  function render(state) {
    const wasConnected = car?.connected, priorStop = car?.stop_id;
    if (state?.connected && state !== car) lastUpdate = performance.now();
    car = state;
    const online = Boolean(car?.connected);
    const allowed = available();
    if (!allowed || priorStop !== car?.stop_id) redDemo.checked = false;
    if (!online || car.estop || !car.motion_enabled || !canDrive()) gpEnable.checked = false;
    const extraSignals = online && car.motion_enabled && car.gamepad_signals_available && !car.traffic_lights;
    if (!online || !car.gamepad_signals_available) requestedSignals = false;
    if (car?.traffic_lights) requestedSignals = false;
    signals.checked = requestedSignals;
    signals.disabled = !extraSignals || !!held || gpEnable.checked;
    el("gp-light-status").textContent = !online ? "" :
      typeof car.gamepad_signals_available !== "boolean" || !Number.isFinite(car.control_time) ?
        "旧版车端 · 手柄仅预览" : car.traffic_lights ? "全局灯控已开启，手柄不能绕过" :
        !extraSignals ? "灯控不可用或路线未映射" : signals.checked ? "仅手柄驾驶时检测" : "";
    el("gp-reverse").textContent = !online ? "LT 倒车 · 离线" :
      "LT 倒车 · " + (reverseIssue() || (car.linear_x < 0 ? "倒车中" : "≤ 0.08 m/s · 可转向"));
    if (!allowed || priorStop !== car?.stop_id || trialSpeed !== car?.manual_trial || (!held && car?.running))
      trialSpeed = null;
    showSpeed();
    const trial = el("drive-trial");
    trial.hidden = !online || !car.manual_trial || !Number.isFinite(car.manual_trial_start_m);
    if (!trial.hidden) {
      const status = car.estop ? "已锁存" : car.running ? driveLabel(car.state) :
        driveLabel(car.block || car.manual_trial_block) || "可选";
      trial.textContent = "直行 " + unit(car.manual_trial," m/s") + " · 起步回波 ≥ " +
        Math.ceil(car.manual_trial_start_m*1000)/10 + " cm · " + status;
    }
    showProfiles(!online || priorStop !== car?.stop_id);
    if (obstacleStopSel) {
      const supported = online && Number.isFinite(car.obstacle_stop_m);
      if (supported && !obstacleBusy) {
        const val = car.obstacle_stop_m.toFixed(2);
        if (![...obstacleStopSel.options].some(o => o.value === val)) {
          obstacleStopSel.add(new Option(val + " m", val));
        }
        obstacleStopSel.value = val;
      }
      obstacleStopSel.disabled = !supported || !car.motion_enabled || !canDrive() || obstacleBusy;
      obstacleStopSel.title = !online ? "车端未连接" : !supported ? "旧版车端不支持调整前向避障距离" : "巡航及开启前向避障时生效";
    }
    showCruiseActions();
    el("turn-speed").textContent = online ? "车端限速：直道 " + unit(car.cruise_speed, " m/s") +
      " · 急弯 " + unit(car.turn_speed, " m/s") : "车端限速待回传";
    if (wasConnected && !online) feedback.textContent = "连接中断，当前停车状态未知，请现场核对";
    if (held && online && car.stop_id !== held.stopId) {
      if (held.source === "gamepad") gamepadError = driveLabel(car.block || car.reason) || labels.stale_control;
      clearHold();
      feedback.textContent = labels.stale_control;
    }
    if (!allowed) release();
    for (const btn of pad) btn.disabled = !allowed || (btn.dataset.teleop === "reverse" && !reverseReady());
    const resetBtn = buttonFor("reset");
    if (resetBtn) resetBtn.disabled = !online || !car.estop || !car.motion_enabled || Boolean(car.block) || !canDrive();
    // Releasing the trigger clears paused, but the front interlock can remain active.
    const frontBlocked = allowed && !(gpEnable.checked && !gpRadarGuard?.checked) &&
      (car.front_blocked || car.reverse_block === "obstacle" ||
      (car.paused && car.reason === "obstacle"));
    const lightWait = allowed && (car.paused && car.reason === "traffic_light" ||
      (car.mode === "idle" && (car.traffic_lights || (gpEnable.checked && signals.checked)) &&
       car.signal?.at_stop && car.signal.color !== "green"));
    const reason = !online ? (labels[car?.reason] || "请检查车端服务和转发") : !canDrive() ? "请退出回放或只读采集" :
      rollingAtZero(car) ? "已下发零速，轮速仍非零，请核对实车" :
      car.block ? driveLabel(car.block) : car.estop ? "复位后仍保持停车" :
      frontBlocked && lightWait ? "前方有障碍，且未获绿灯放行" :
      frontBlocked ? "前方有障碍，前进已暂停" :
      lightWait ? "前进等待绿灯" :
      car.mode === "idle" && ["rear_obstacle", "rear_scan_invalid"].includes(car.reason) ? "倒车已停止" :
      car.mode === "idle" && car.reason === "traffic_light" ? "已停车" :
      driveLabel(car.reason) || "按住行驶，松开停车";
    el("drive-permission").textContent = !online ? "未连接" : !car.motion_enabled ? "只读诊断" : car.estop ? "急停已锁存" :
      !allowed ? "暂不可驾驶" : frontBlocked ? "前方保护" : lightWait ? "信号灯限制" : car.paused ? "暂停" : "可手动驾驶";
    el("drive-permission").parentElement.classList.toggle("ready", Boolean(allowed && !frontBlocked && !lightWait && !car.paused && !rollingAtZero(car)));
    el("drive-reason").textContent = reason + (car?.voltage_level === "reminder" ? " · 电量偏低，≤10.5 V 停车充电" : "");
    el("cruise-state").textContent = online ? car.display_number + " 号车 · " + driveLabel(car.state) + " · " +
      car.laps + " 圈" + (car.stop_at_lap ? " · 第 " + car.stop_at_lap + " 圈停车" : "") : "车端未连接";
    const route = car?.route_nodes;
    el("drive-route").textContent = online && route?.length ? "已装载 · " + (car.route_name || "沙盘小圈") +
      "　" + (car.route_closed === false ? "终点停车" : "闭环") + "\n" +
      (!sameNetwork(car) ? labels.route_network_mismatch :
       car.route_start_block && !car.running ? driveLabel(car.route_start_block) :
       singleLap.checked && !("stop_at_lap" in car) ? labels.single_lap_unavailable :
       route[0] + " → " + route[1] + " … " + route.at(-1) + "　" + unit(car.route_length_m, " m") +
       "　路网 " + (car.network_id?.slice(0, 8) || "未知")) : "车端路线待确认";
    el("drive-link").textContent = online ? (car.simulated ? "模拟" : "实车在线") : "离线";
    el("drive-link").className = "chip " + (online ? "chip-emerald" : "chip-slate");
    el("drive-voltage").textContent = unit(car?.battery_voltage, " V", 3);
    el("drive-battery-note").textContent = driveLabel(car?.voltage_level);
    el("drive-voltage").parentElement.classList.toggle("low", online && car.voltage_level !== "ok");
    el("drive-range").textContent = unit(car?.front_min_m, " m");
    el("drive-stop-range").textContent = online && Number.isFinite(car.front_stop_m)
      ? "暂停 " + unit(car.front_stop_m, " m") : "";
    const rear = car?.sensors?.rear_min_m;
    const reverseNote = !online ? "" :
      car.reverse_block === undefined ? "更新车端后可用倒车" :
      car.estop ? "急停已锁存" : car.block ? driveLabel(car.block) :
      car.linear_x < 0 ? "倒车中，松开停车" :
      car.reverse_block ? "按钮倒车受限 · " + driveLabel(car.reverse_block) : "按钮倒车可用";
    el("drive-rear").textContent = (Number.isFinite(rear) ? "后方最近回波 " + unit(rear, " m") + " · " : "") + reverseNote;
    document.querySelector('[data-teleop="reverse"]').textContent =
      car?.reverse_keyboard ? "↓ 按住倒车 · S" : "↓ 按住倒车";
    el("drive-velocity").textContent = unit(car?.sensors?.odom?.vx, " m/s", 3);
    el("drive-request").textContent = unit(car?.linear_x, " m/s");
    el("drive-last-input").textContent = online ? "车端最近接收　" + inputLabel(car) : "";
    const p = car?.pose;
    el("drive-pose").textContent = p ? (car.simulated ? "模拟" : "AMCL") + "  " + unit(p.x, " m") + " / " +
      unit(p.y, " m") + " / " + unit(p.yaw * 180 / Math.PI, "°", 1) : "暂无地图定位";
    const s = car?.sensors;
    // The last cruise snapshot can arrive even after a short takeover ends.
    // A new cruise following release has a different stop_id.
    if (measurement && (!s?.odom || (car.mode === "cruising" && car.stop_id !== measurement.stopId) ||
        performance.now() > measurement.until)) {
      if (!s?.odom) el("drive-motion").textContent = "里程计读数中断，无法核对位移";
      measurement = null;
    }
    if (measurement) {
      const { origin } = measurement;
      const distance = Math.hypot(s.odom.x - origin.x, s.odom.y - origin.y);
      el("drive-motion").textContent = (held ? "本次" : "上次") + "遥控 · 里程计位移 " +
        (distance < 0.01 ? unit(distance * 1000, " mm", 1) : unit(distance * 100, " cm", 1));
    }
    el("drive-sensors").textContent = s ? [["雷达", s.scan], ["IMU", s.imu], ["里程计", s.odom], ["融合", s.ekf]]
      .map(([label, ok]) => label + (ok ? " ✓" : " —")).join("　") : "等待传感器数据";
    el("drive-lamps").hidden = true;
    el("drive-light").textContent = online && (car.traffic_lights || car.manual_signals) ? lightLabel(car) : "";
    const bends = car?.bend_revision ? " · 旧车弯道 v" + car.bend_revision + " · " +
      (car.bend_anchors?.join("、") || "无匹配路段") : car?.bend_assist ? " · 弯道试验" : "";
    el("drive-start").textContent = online && car.start_node && car.start_toward
      ? "本次定位起点　" + car.start_node + " → " + car.start_toward + bends
      : online ? "当前车端未上报起点" : "单车测试 1 → 123 · 双车备用 278 → 296";
    onControlState(car);
  }
  async function refresh() {
    const vid = getActiveVehicleId();
    const started = performance.now();
    try {
      const response = await fetch("/api/control/state?vehicle_id=" + encodeURIComponent(vid),
        { cache: "no-store", signal: AbortSignal.timeout(1500) });
      const result = await response.json();
      if (vid === getActiveVehicleId() && started <= lastConfigReceipt && result.connected &&
          result.control_time < car?.control_time) return;
      if (lastStopReceipt?.vid === vid && started <= lastStopReceipt.received &&
          response.ok && result.ready && !result.estop && result.stop_id === lastStopReceipt.oldId) return;
      if (vid === getActiveVehicleId()) render(response.ok && result.vehicle_id === vid ? result : null);
    } catch {
      if (vid === getActiveVehicleId()) render(null);
    } finally { setTimeout(refresh, manual() ? 100 : 250); }
  }
  async function fleetStatus() {
    try {
      const res = await fetch("/api/fleet", {cache:"no-store", signal:AbortSignal.timeout(1200)});
      const fleet = await res.json();
      bothReady = fleet.vehicles?.length === 2 && fleet.vehicles.every(v => {
        const status = fleet.control?.[v.id];
        return status?.ready && sameNetwork(status) && !status.running && status.route_closed && !status.route_start_block;
      });
      onFleetState(fleet.control || {});
    } catch { bothReady = false; onFleetState({}); }
    finally { setTimeout(fleetStatus, 1500); }
  }
  render(null);
  refresh();
  fleetStatus();
  return { release, gamepadReady, gamepadMaxMps, releaseGamepad, driveGamepad,
    gamepadReason() {
      const reason = gamepadError;
      gamepadError = "";
      return reason;
    },
    stopGamepad: emergency => stopCar(emergency ? "estop" : "stop", "gamepad"), clear() {
    release();
    requestedSignals = false;
    lightConfirmation = null;
    tlFeedback.textContent = "";
    lastConfigReceipt = 0;
    render(null);
    measurement = null;
    el("drive-motion").textContent = "低速起步有延迟，松开后等轮速归零再核对位移";
    feedback.textContent = "等待操作";
  } };
}
