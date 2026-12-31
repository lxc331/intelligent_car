import { RoutePlanner } from "/route_planner.js";
import { posePanel } from "/pose_panel.js";
import { SandtableMapViewer } from "/map_canvas.js";
import { ReservedControlsDock } from "/reserved_controls.js";
import { driveLabel, inputLabel, lightLabel, renderLamps, rollingAtZero } from "/manual_drive.js";
import { TrafficCheckpointManager } from "/traffic_checkpoints.js";

const VALID_PAGES = new Set(["monitor", "plan", "manual", "diagnostics"]);

const state = {
  page: "monitor",
  vehicles: [],
  snapshots: {},
  activeVehicleId: "wheeltec-01",
  mapBundle: null,
  trafficSignal: null,
  unifiedSnapshot: null,
  control: null,
  fleetControl: {},
  voltageTrend: [],
  logs: [],
  logFilter: "all",
  labSshAudit: null,
  sseConnected: false,
  pendingConnections: new Set(),
};

const escapeHtml = (value) => String(value ?? "").replace(/[&<>"']/g, (ch) => ({
  "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
})[ch]);

async function apiGet(path) {
  const res = await fetch(path, { cache: "no-store" });
  const body = await res.json();
  return { status: res.status, body };
}

async function apiPost(path, payload, keepalive = false) {
  const res = await fetch(path, {
    method: "POST",
    keepalive,
    signal: /^\/api\/(control|fleet|routes)\//.test(path) ? AbortSignal.timeout(1800) : undefined,
    headers: { "Content-Type": keepalive ? "text/plain" : "application/json" },
    body: JSON.stringify(payload || {}),
  });
  const body = await res.json();
  return { status: res.status, body };
}

const mapViewer = new SandtableMapViewer(document.getElementById("map-canvas"), {
  onCursorWorld: ({ x_m, y_m }) => {
    document.getElementById("map-cursor").textContent = `x=${x_m.toFixed(2)} m, y=${y_m.toFixed(2)} m`;
  },
  onPickNode: id => planner.pick(id),
  onHandle: (key,edits) => planner.focusPoint(key,edits),
  onInsert: xy => planner.insert(xy),
  onMiss: () => planner.miss(),
  onCheckpointPick: (key, xy) => checkpoints.handleMapPick(key, xy),
  onCheckpointDrag: (key, xy, finished) => checkpoints.handleMapDrag(key, xy, finished),
});

function applyControlState(car) {
  state.control = car;
  if (car?.vehicle_id) {
    state.fleetControl = { ...state.fleetControl, [car.vehicle_id]: car };
  }
  localization.update();
  planner.updateCar(currentCar());
  checkpoints.onRouteOrCarChanged();
  if (state.page === "manual" && planner.bundle) {
    planner.teaching.update(currentCar(), controlsDock.getGamepadTelemetry());
  }
  const snap = state.snapshots[state.activeVehicleId];
  const cls = classifySourceState(snap);
  if (snap?.connection.source_mode === "disconnected") {
    renderTopbar(snap, cls);
    renderSpatialHud(snap, cls);
    renderTrafficSignal();
    if (car?.connected && Number.isFinite(car.battery_voltage)) {
      state.voltageTrend.push(car.battery_voltage);
      if (state.voltageTrend.length > 120) state.voltageTrend.shift();
    } else state.voltageTrend.length = 0;
    if (state.page === "diagnostics") renderDiagnostics(snap, cls);
  } else if (state.mapBundle) {
    renderSpatialHud(snap, cls);
  }
}

async function refreshActiveControlPose() {
  const vid = state.activeVehicleId;
  const res = await fetch("/api/control/state?vehicle_id=" + encodeURIComponent(vid),
    { cache: "no-store", signal: AbortSignal.timeout(1500) });
  const body = await res.json();
  if (vid !== state.activeVehicleId) return null;
  const car = res.ok && body?.vehicle_id === vid ? body : null;
  applyControlState(car);
  mapViewer.render();
  return currentCar();
}

const planner = new RoutePlanner(mapViewer, apiPost, () => state.activeVehicleId);
const localization = posePanel(mapViewer, currentCar, apiPost, driveLabel, refreshActiveControlPose);
const checkpoints = new TrafficCheckpointManager({
  mapViewer,
  apiGet,
  apiPost,
  getCar: () => currentCar(),
  getRouteNodes: () => {
    if (state.page === "plan" && planner.plan?.nodes?.length) return planner.plan.nodes;
    const car = currentCar();
    if (car?.route_nodes?.length) return car.route_nodes;
    return planner.plan?.nodes || state.mapBundle?.presets?.[0]?.nodes || [];
  },
  openPlanPanel: () => setPage("plan"),
});
planner.onPlanChange = () => {
  checkpoints.renderPanel();
  checkpoints.onRouteOrCarChanged();
};

const controlsDock = new ReservedControlsDock({
  getActiveVehicleId: () => state.activeVehicleId,
  getNetworkId: () => state.mapBundle?.map_meta.network_id,
  canDrive: () => state.snapshots[state.activeVehicleId]?.connection.source_mode === "disconnected",
  onFleetState: (cars) => {
    state.fleetControl = cars;
    if (!currentCar()) renderTrafficSignal();
    if (state.page === "diagnostics") void refreshUnifiedSnapshot();
  },
  apiPost,
  onCycleVehicle: () => {
    const list = state.vehicles || [];
    if (list.length < 2) return "";
    const idx = list.findIndex(v => v.vehicle_id === state.activeVehicleId);
    const next = list[(idx + 1) % list.length];
    void switchVehicle(next.vehicle_id);
    return next.display_name || next.vehicle_id;
  },
  onTeachingAction: (action) => {
    if (state.page !== "manual" || !planner.bundle) return false;
    if (action === "toggle") {
      planner.teaching.toggleFromGamepad();
      return Boolean(planner.teaching.run);
    }
    if (action === "mark") return planner.teaching.markCurrent("手柄");
    return false;
  },
  onControlState: applyControlState,
});

/**
 * Strictly classify vehicle connection & data provenance into unambiguous states:
 *   1. live          — Real physical vehicle read-only stream online & fresh (实车数据在线)
 *   2. ssh_connected — SSH ProxyJump connected & SN verified, no live ROS2 stream yet (SSH 已连接)
 *   3. history       — Authentic historical archive playback (历史回放 · 非当前实车)
 *   4. sim           — Local synthetic preview or Mock JSONL stream (模拟数据 · 非实车)
 *   5. interrupted   — SSH failure, abrupt disconnect, stale timeout, or identity mismatch (数据中断)
 *   6. offline       — Disconnected cleanly (离线)
 */
function classifySourceState(snap) {
  if (!snap) {
    return {
      kind: "offline",
      isConnectedAny: false,
      connBadgeText: "未连接",
      connBadgeClass: "badge-offline",
      topSourceText: "离线",
      topSourceClass: "badge-slate",
      modePillText: "离线 · 未连接",
      modePillClass: "mode-offline",
      voltLabel: "电池电压",
      voltValClass: "val-empty",
      chipClass: "chip-slate",
      shortTag: "离线",
    };
  }
  const conn = snap.connection || {};
  const volt = snap.telemetry?.voltage || {};
  const mode = conn.source_mode || "disconnected";
  const reason = String(conn.reason || "");

  if (mode === "live_ssh" && (conn.stream_open || conn.window_renewing)) {
    const renewing = Boolean(conn.window_renewing && !conn.telemetry_online);
    const stale = !renewing && (volt.status === "stale" || snap.telemetry?.raw_odom?.status === "stale");
    const online = Boolean(conn.telemetry_online);
    const winTag = conn.window_index ? ` (第${conn.window_index}窗)` : "";
    const label = renewing
      ? `只读续窗中${winTag}`
      : stale
      ? "数据过期清值"
      : online
      ? `实车数据在线${winTag}`
      : "等待有效 ROS 2 数据";
    const dataClass = stale ? "badge-invalid" : online ? "badge-live" : renewing ? "badge-ssh" : "badge-slate";
    return {
      kind: stale ? "stale" : online ? "live" : "waiting",
      isConnectedAny: true,
      connBadgeText: conn.ssh_connected ? "SSH 已连接" : "SSH 连接中…",
      connBadgeClass: conn.ssh_connected ? "badge-ssh" : "badge-slate",
      topSourceText: label,
      topSourceClass: dataClass,
      modePillText: `${label} · SSH 只读`,
      modePillClass: stale ? "mode-invalid" : "mode-history",
      voltLabel: "3S 实车电压",
      voltValClass: "val-live",
      chipClass: stale ? "chip-rose" : online ? "chip-emerald" : renewing ? "chip-cyan" : "chip-slate",
      shortTag: label,
    };
  }

  if (mode === "ssh_connected" && conn.ssh_connected) {
    const probe = conn.ssh_probe || {};
    const readyHint = conn.live_available ? "可启动本次授权采集" :
      probe.collector_deployed ? "实时采集待授权" : "车端采集器待部署";
    return {
      kind: "ssh_connected",
      isConnectedAny: true,
      connBadgeText: "SSH 核验通过",
      connBadgeClass: "badge-ssh",
      topSourceText: "无实时数据流",
      topSourceClass: "badge-slate",
      modePillText: `SSH 核验通过 · ${readyHint}`,
      modePillClass: "mode-history",
      voltLabel: "电池电压 (无实时流)",
      voltValClass: "val-empty",
      chipClass: "chip-cyan",
      shortTag: "SSH 核验通过",
    };
  }

  if (mode === "disconnected" || mode === "ssh_connecting") {
    const connecting = mode === "ssh_connecting";
    return {
      kind: connecting ? "connecting" : "offline",
      isConnectedAny: false,
      connBadgeText: connecting ? "连接中…" : "未连接",
      connBadgeClass: "badge-offline",
      topSourceText: "离线",
      topSourceClass: "badge-slate",
      modePillText: connecting ? "正在核验车辆只读入口" : "离线 · 未连接",
      modePillClass: "mode-offline",
      voltLabel: "电池电压",
      voltValClass: "val-empty",
      chipClass: "chip-slate",
      shortTag: "离线",
    };
  }

  const isStreamMode = mode === "local_mock" || mode === "proxyjump_mock";
  const isInterrupted =
    mode === "ssh_interrupted" ||
    mode === "live_ssh" ||
    (isStreamMode && (!conn.stream_open || volt.status === "stale"));

  if (isInterrupted) {
    const label = isStreamMode ? "模拟数据中断" :
      reason === "collector_stopped" ? "采集已结束" : "连接断开或异常";
    return {
      kind: "interrupted",
      isConnectedAny: false,
      connBadgeText: isStreamMode ? "未连接实车" : "连接断开",
      connBadgeClass: "badge-invalid",
      topSourceText: label,
      topSourceClass: "badge-invalid",
      modePillText: `${label} · 已清值`,
      modePillClass: "mode-invalid",
      voltLabel: "电压（数据中断 · 已清值）",
      voltValClass: "val-empty",
      chipClass: "chip-rose",
      shortTag: label,
    };
  }

  if (mode === "history_20261218" || mode === "history_20261202") {
    const dateTag = mode === "history_20261218" ? "2026-12-18" : "2026-12-02";
    const closed = !conn.stream_open;
    return {
      kind: "history",
      isConnectedAny: true,
      connBadgeText: "未连接实车",
      connBadgeClass: "badge-offline",
      topSourceText: `历史回放 (${dateTag})`,
      topSourceClass: "badge-history",
      modePillText: closed
        ? `历史回放 · ${dateTag} 会话结束（已清值 · 非当前实车）`
        : `历史回放 · ${dateTag} 录档（非当前实车状态）`,
      modePillClass: "mode-history",
      voltLabel: `历史电压 (${dateTag})`,
      voltValClass: closed ? "val-empty" : "val-history",
      chipClass: "chip-cyan",
      shortTag: `历史回放`,
    };
  }

  const simLabel =
    mode === "sim_loop4"
      ? "环线4模拟"
      : mode === "proxyjump_mock"
      ? "ProxyJump 模拟"
      : "本地模拟流";
  const closed = !conn.stream_open;
  return {
    kind: "sim",
    isConnectedAny: true,
    connBadgeText: "未连接实车",
    connBadgeClass: "badge-offline",
    topSourceText: `模拟数据 (${simLabel})`,
    topSourceClass: "badge-sim",
    modePillText: `离线模拟 · ${simLabel}（非实车数据）`,
    modePillClass: "mode-sim",
    voltLabel: `模拟电压 (${simLabel})`,
    voltValClass: closed ? "val-empty" : "val-sim",
    chipClass: "chip-amber",
    shortTag: simLabel,
  };
}

function getSelectedSourceId(snap) {
  if (!snap) return "disconnected";
  const mode = snap.connection.source_mode;
  if (mode === "local_mock") return `mock_${snap.connection.scenario}`;
  if (mode === "proxyjump_mock") return `proxyjump_mock_${snap.connection.scenario}`;
  return mode;
}

function setPage(page) {
  const next = VALID_PAGES.has(page) ? page : "monitor";
  if (state.page !== next) controlsDock.drive.release();
  if (state.page==="manual" && next!=="manual") {
    planner.teaching.finish("离开手动驾驶");
    document.getElementById("demo-panel").open = false;
  }
  if (next !== "monitor") localization.close();
  state.page = next;
  if (window.location.hash !== `#/${next}`) {
    history.replaceState(null, "", `#/${next}`);
  }

  document.querySelectorAll(".nav-tab").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.page === next);
  });

  const isSpatial = next === "monitor" || next === "plan";
  document.getElementById("view-spatial").classList.toggle("hidden", !isSpatial);
  document.getElementById("plan-sidebar").classList.toggle("hidden", next !== "plan");
  document.getElementById("monitor-hud").classList.toggle("hidden", next !== "monitor");
  document.getElementById("view-manual").classList.toggle("hidden", next !== "manual");
  document.getElementById("view-diagnostics").classList.toggle("hidden", next !== "diagnostics");
  if (next === "diagnostics" && state.snapshots[state.activeVehicleId]) renderAll();

  mapViewer.setPlanning(next === "plan");
  if (isSpatial) requestAnimationFrame(() => mapViewer.resize());
}

function currentCar() {
  const car = state.control;
  return car?.vehicle_id === state.activeVehicleId && car.connected &&
    state.snapshots[state.activeVehicleId]?.connection.source_mode === "disconnected" ? car : null;
}

const linkPanel = document.getElementById("car-link");
const linkNode = document.getElementById("link-node");
const linkErrors = new Map();
let links = {};
let linkRequest = 0;

function renderLink() {
  const vid = state.activeVehicleId;
  const link = links[vid];
  const primary = state.snapshots[vid]?.connection.source_mode === "disconnected";
  linkPanel.classList.toggle("hidden", !link || (!primary && !link.active));
  if (!link) return;
  document.getElementById("link-title").textContent = "车贴 " + vid.at(-1) + " 号 · 实车连接";
  if (linkNode.dataset.vehicle !== vid) {
    linkNode.dataset.vehicle = vid;
    linkNode.value = "1";
  }
  linkNode.options[1].disabled = vid !== "wheeltec-01";
  linkNode.disabled = link.active || link.connected;
  // A reload or vehicle switch must not label a running 278 session as node 1.
  if (linkNode.disabled && link.start_node != null) linkNode.value = String(link.start_node);
  const badge = document.getElementById("link-status");
  const external = link.connected && !link.active;
  badge.textContent = external ? "外部连接" : ({
    idle:"未连接", checking:"检测中", checked:"检测通过 · 未连接", starting:"启动中",
    stopping:"正在断开", verifying:"复核设备释放",
    online:link.mode === "monitor" ? "只读监测" : link.estop ? "在线 · 急停锁存" : "在线",
    interrupted:"响应中断", error:"连接失败"
  })[link.phase];
  badge.className = "chip " + (link.phase === "online" ? "chip-emerald" :
    ["error", "interrupted"].includes(link.phase) ? "chip-amber" : "chip-slate");
  const detail = external ? "由其他进程维护，请在原终端断开。" : link.detail;
  document.getElementById("link-detail").textContent = [linkErrors.get(vid),detail].filter(Boolean).join("\n");
  for (const button of linkPanel.querySelectorAll("button")) {
    button.disabled = button.dataset.link === "disconnect"
      ? !link.active || ["stopping", "verifying"].includes(link.phase)
      : link.active || external || !primary;
  }
}

async function refreshLinks() {
  const request = ++linkRequest;
  try {
    const {body, status} = await apiGet("/api/v1/connections");
    if (request !== linkRequest || status !== 200) return;
    links = body;
    renderLink();
  } catch {
    if (request === linkRequest) document.getElementById("link-detail").textContent = "连接管理服务不可达";
  }
}

linkPanel.addEventListener("click", async event => {
  const action = event.target.dataset.link;
  if (!action) return;
  const vid = state.activeVehicleId;
  const start_node = Number(linkNode.value);
  const rear_verified = action === "connect";
  if (["connect", "monitor"].includes(action) &&
      !confirm(`车贴 ${vid.at(-1)} 号 · ${linkNode.selectedOptions[0].textContent}\n`+
        `确认车辆静止、现场安全？将启动${action === "monitor" ? "只读监测" : "车端服务并锁存急停"}。`)) return;
  linkErrors.delete(vid);
  try {
    const {body} = await apiPost("/api/v1/connections", {vehicle_id:vid, action, start_node, rear_verified});
    if (!body.ok) linkErrors.set(vid, body.detail || body.reason || "操作失败");
  } catch {
    linkErrors.set(vid, "请求未确认，请核对连接状态");
  }
  await refreshLinks();
});

function renderTopbar(snap, cls) {
  const sel = document.getElementById("global-vehicle-select");
  if (sel.options.length !== state.vehicles.length) {
    sel.innerHTML = "";
    for (const v of state.vehicles) {
      const opt = document.createElement("option");
      opt.value = v.vehicle_id;
      opt.textContent = v.display_name;
      sel.appendChild(opt);
    }
  }
  sel.value = state.activeVehicleId;

  const realBadge = document.getElementById("real-conn-badge");
  const realText = document.getElementById("real-conn-text");
  realBadge.className = `status-badge ${cls.connBadgeClass}`;
  realText.textContent = cls.connBadgeText;

  const srcBadge = document.getElementById("source-state-badge");
  srcBadge.className = `status-badge ${cls.topSourceClass}`;
  document.getElementById("source-state-text").textContent = cls.topSourceText;
  const car = currentCar();
  if (car) {
    realBadge.className = "status-badge " + (car.simulated ? "badge-sim" : "badge-live");
    realText.textContent = car.simulated ? "隔离模拟" : "实车在线";
    srcBadge.className = "status-badge " + (car.estop || car.block || rollingAtZero(car) ? "badge-invalid" : "badge-live");
    document.getElementById("source-state-text").textContent = rollingAtZero(car) ? "零速指令 · 轮速非零" : driveLabel(car.state);
  }

  // Clear Connect / Disconnect entrypoints
  const connBtn = document.getElementById("btn-top-connect");
  const discBtn = document.getElementById("btn-top-disconnect");
  const primary = snap?.connection.source_mode === "disconnected";
  connBtn.classList.toggle("hidden", primary);
  document.getElementById("btn-source-menu").classList.toggle("hidden", primary);
  document.getElementById("btn-diag-ssh-connect").classList.toggle("hidden", Boolean(car));
  const showDisconnect = !primary && cls.kind !== "offline";
  discBtn.classList.toggle("hidden", !showDisconnect);
  const canStart = cls.kind === "ssh_connected" && snap?.connection.live_available;
  const pending = state.pendingConnections.has(state.activeVehicleId) || cls.kind === "connecting";
  const collecting = ["live", "waiting", "stale"].includes(cls.kind);
  const connectLabel = collecting ? "采集中" : canStart ? "启动只读采集" :
    cls.kind === "ssh_connected" ? "重检 SSH" : cls.kind === "interrupted" ? "重连 SSH" : "连接 SSH";
  for (const btn of [connBtn, document.getElementById("btn-mode-connect"), document.getElementById("btn-diag-ssh-connect")]) {
    btn.disabled = pending || collecting;
    btn.textContent = pending ? "连接中…" : connectLabel === "连接 SSH" ? "只读核查 SSH" : connectLabel;
  }

  if (primary && links[state.activeVehicleId]) {
    connBtn.classList.remove("hidden");
    connBtn.disabled = false;
    connBtn.textContent = connBtn.title = "车辆连接";
    document.getElementById("btn-mode-connect").textContent = "车辆连接";
  }

  // Source Popover Menu (Offline Replay / Mock)
  const meta = state.vehicles.find((v) => v.vehicle_id === state.activeVehicleId);
  if (meta) {
    document.getElementById("pop-car-label").textContent = meta.display_name;
    const list = document.getElementById("pop-source-list");
    const curId = getSelectedSourceId(snap);
    list.innerHTML = "";
    for (const src of meta.available_sources || []) {
      const item = document.createElement("button");
      item.className = `pop-item${src.id === curId ? " active" : ""}`;
      item.textContent = src.label;
      item.addEventListener("click", async () => {
        closePopovers();
        await selectSource(src.id);
      });
      list.appendChild(item);
    }
  }
}

function renderSpatialHud(snap, cls) {
  const modePill = document.getElementById("map-mode-pill");
  const modeText = document.getElementById("map-mode-text");
  const connBtn = document.getElementById("btn-mode-connect");
  const modeBtn = document.getElementById("btn-mode-action");

  modePill.className = `mode-pill ${cls.modePillClass}`;
  modeText.textContent = cls.modePillText;
  if (["offline", "interrupted", "connecting", "ssh_connected"].includes(cls.kind)) {
    connBtn.classList.remove("hidden");
    modeBtn.textContent = "历史/模拟";
    modeBtn.dataset.action = "open-source";
    modeBtn.classList.remove("hidden");
  } else {
    connBtn.classList.add("hidden");
    modeBtn.textContent = "断开清值";
    modeBtn.dataset.action = "disconnect";
    modeBtn.classList.remove("hidden");
  }

  // 3S Voltage, Thresholds & Clear-on-Disconnect Status on Monitor HUD
  const volt = snap?.telemetry?.voltage;
  const voltEl = document.getElementById("hud-volt-val");
  const voltHealthEl = document.getElementById("hud-volt-health");
  const voltHintEl = document.getElementById("hud-volt-hint");
  document.getElementById("hud-volt-label").textContent = cls.voltLabel;
  if (volt && volt.value_v != null) {
    voltEl.textContent = `${Number(volt.value_v).toFixed(3)} V`;
    voltEl.className = `hud-value mono ${cls.voltValClass}`;
    const shortHealth = {
      normal: "3S正常",
      low_warn: "3S偏低",
      charge_stop: "停车充电",
      critical: "3S欠压!",
      high_warn: "超3S满电",
      abnormal_range: "量程异常",
    }[volt.health_level] || "有效";
    voltHealthEl.textContent = shortHealth;
    voltHealthEl.className = `chip chip-${volt.health_tone || "emerald"} chip-xs`;
    voltHintEl.textContent = `TTL ${snap?.telemetry?.diagnostics?.clear_policy?.sample_ttl_s ?? 2.0}s (${volt.age_ms ?? "—"}ms) · ${volt.threshold_hint}`;
  } else {
    voltEl.textContent = cls.kind === "offline" ? "—" : "— (已清值)";
    voltEl.className = "hud-value mono val-empty";
    voltHealthEl.textContent = "已清值";
    voltHealthEl.className = "chip chip-slate chip-xs";
    voltHintEl.textContent = "断连或超期清值 · ≤10.5 V 停车充电 · <10.5 V 急停";
  }

  let pose = snap?.map_pose_preview;
  const locEl = document.getElementById("hud-loc-val");
  if (pose && pose.synthetic) {
    locEl.textContent = `模拟车标 (${pose.from_node}→${pose.to_node})`;
    locEl.style.color = "#fcd34d";
  } else {
    locEl.textContent = "未对齐 (不绘假车标)";
    locEl.style.color = "#94a3b8";
  }

  const diag = snap?.telemetry?.diagnostics;
  const diagMiniEl = document.getElementById("hud-diag-mini");
  if (diag && diag.link) {
    const cnt = diag.counters || {};
    diagMiniEl.textContent = `${diag.link.category_label} · 清值${cnt.stale_clear_count ?? 0}/空档${cnt.gap_count ?? 0}`;
  } else {
    diagMiniEl.textContent = "链路离线 · 读数已清零";
  }

  // Raw Odometry vs Fused Odometry on Monitor HUD (Unmistakable provenance distinction)
  const raw = snap?.telemetry?.raw_odom;
  const flt = snap?.telemetry?.filtered_odom;
  const odomStatus = document.getElementById("hud-odom-status");
  if (raw && raw.data) {
    const d = raw.data;
    document.getElementById("hud-x").textContent = `${d.x_m.toFixed(3)}`;
    document.getElementById("hud-y").textContent = `${d.y_m.toFixed(3)}`;
    document.getElementById("hud-z").textContent = `${d.z_m.toFixed(3)}`;
    document.getElementById("hud-yaw").textContent = `${d.yaw_deg.toFixed(1)}°`;
    document.getElementById("hud-vx").textContent = d.vx_m_s.toFixed(2);
    document.getElementById("hud-wz").textContent = d.wz_rad_s.toFixed(2);
    odomStatus.textContent = "有效 (父帧名≠EKF)";
    odomStatus.title = raw.frame_warning || "原始底盘轮速里程计 /odom，非 EKF 融合输出";
  } else {
    ["hud-x", "hud-y", "hud-z", "hud-yaw", "hud-vx", "hud-wz"].forEach(
      (id) => (document.getElementById(id).textContent = "—")
    );
    const status = {
      offline: "离线已清值",
      connecting: "核验中",
      ssh_connected: "无实时流",
      waiting: snap?.connection?.window_renewing ? "续窗清值中" : "等待数据",
      interrupted: "断连已清值",
    };
    odomStatus.textContent = raw?.status === "stale" && cls.kind !== "interrupted"
      ? "超期已清值" : status[cls.kind] || "无有效数据";
  }

  const fusedEl = document.getElementById("hud-fused-status");
  if (flt && flt.data) {
    const isLive = snap?.connection?.source_mode === "live_ssh";
    const prefix = isLive ? "" : "[模拟/非实车] ";
    fusedEl.textContent = `${prefix}EKF (${flt.data.x_m.toFixed(2)}, ${flt.data.y_m.toFixed(2)}) · ${flt.data.age_ms ?? "—"}ms`;
  } else if (snap?.connection?.source_mode === "live_ssh") {
    const obsReason = flt?.collector_observed_reason || flt?.reason || "ekf_not_requested";
    fusedEl.textContent = `未采信 (${obsReason})`;
  } else {
    fusedEl.textContent = "未启用 · 非当前源";
  }

  const car = currentCar();
  if (!car && snap?.connection.source_mode === "disconnected") {
    connBtn.classList.add("hidden");
    modeBtn.classList.add("hidden");
    modeText.textContent = state.planOnly ? "离线规划 · 不连接车辆" : "等待车端服务和转发";
    locEl.textContent = "暂无车辆定位";
    diagMiniEl.textContent = "等待车端连接";
    fusedEl.textContent = "等待车端连接";
  }
  if (car) {
    connBtn.classList.add("hidden");
    modeBtn.classList.add("hidden");
    modeText.textContent = `${car.display_number} 号车 · ${driveLabel(car.state)} · ${car.laps} 圈`;
    modePill.className = "mode-pill " + (car.simulated ? "badge-sim" : "badge-live");
    diagMiniEl.textContent = rollingAtZero(car) ? "请核对实车是否停稳" : driveLabel(car.block || car.reason) || "车端 HTTP 在线";
    document.getElementById("hud-volt-label").textContent = car.simulated ? "模拟电压" : "实车电压";
    if (car.battery_voltage != null) {
      voltEl.textContent = car.battery_voltage.toFixed(3) + " V";
      voltEl.className = "hud-value mono val-live";
      voltHealthEl.textContent = driveLabel(car.voltage_level);
      voltHealthEl.className = "chip chip-xs " + (car.voltage_level === "ok" ? "chip-emerald" : "chip-amber");
      voltHintEl.textContent = "≤10.5 V 停车充电 · <10.5 V 急停";
    }
    const sensors = car.sensors;
    const odom = sensors?.odom;
    odomStatus.textContent = odom ? "底盘里程计" : "无有效数据";
    odomStatus.title = "车端 /odom";
    if (odom) {
      for (const key of ["x", "y", "vx", "wz"]) {
        document.getElementById("hud-" + key).textContent = Number.isFinite(odom[key]) ? odom[key].toFixed(3) : "—";
      }
      document.getElementById("hud-yaw").textContent = Number.isFinite(odom.yaw) ?
        (odom.yaw * 180 / Math.PI).toFixed(1) + "°" : "—";
    }
    fusedEl.textContent = ["ekf", "imu"].map(k => k.toUpperCase() + (sensors?.[k] ? " 正常" : " —")).join(" · ");
    if (car.pose && state.mapBundle) {
      const {x, y, yaw} = car.pose;
      pose = {...mapViewer.worldToMapPx(x, y), yaw_rad: yaw,
        source: car.pose.source, synthetic: Boolean(car.simulated), number: car.display_number};
      locEl.textContent = `${car.simulated ? "模拟" : "AMCL"} (${x.toFixed(2)}, ${y.toFixed(2)})`;
      locEl.style.color = "#67e8f9";
    }
  }

  mapViewer.loaded = car && car.network_id === state.mapBundle?.map_meta.network_id ? car.route_nodes : [];
  mapViewer.loadedEdits = mapViewer.loaded?.length ? car.route_edits : {};
  mapViewer.recordTrace(car);
  const track = document.querySelector(".hud-track");
  track.hidden = !car?.pose || car.simulated || !mapViewer.loaded?.length;
  if (!track.hidden) {
    document.getElementById("hud-route").textContent = car.route_name || "已装载路线";
    document.getElementById("hud-index").textContent = "路径点 " + car.nearest_idx;
    const offset = m => !Number.isFinite(m) ? "—" : (m > 0 ? "左 " : m < 0 ? "右 " : "") +
      (Math.abs(m) * 100).toFixed(1) + " cm";
    document.getElementById("hud-lateral").textContent = "横偏 " + offset(car.lateral_m) +
      (Number.isFinite(car.peak_lateral_m) ? "　巡航峰值 " + offset(car.peak_lateral_m) + " · 点 " + car.peak_index : "");
    track.querySelector(".hud-track-key").hidden = !mapViewer.layers.trace;
    document.getElementById("btn-peak").hidden = !mapViewer.peak;
  }
  mapViewer.setPosePreview(pose);

  // Floating Replay Bar (Visible ONLY in archive/sim replay mode)
  const replay = snap?.replay;
  const replayWrap = document.getElementById("floating-replay");
  if (replay) {
    replayWrap.classList.remove("hidden");
    document.getElementById("replay-tag").textContent =
      cls.kind === "history" ? "历史回放" : "模拟预览";
    document.getElementById("replay-count").textContent = `${replay.cursor + 1}/${replay.total_frames}`;
    const slider = document.getElementById("replay-slider");
    slider.max = String(Math.max(0, replay.total_frames - 1));
    slider.value = String(replay.cursor);
    document.getElementById("btn-play").textContent = replay.playing ? "暂停" : "播放";
  } else {
    replayWrap.classList.add("hidden");
  }
}

function renderSparkline(values, kind) {
  const svg = document.getElementById("volt-sparkline");
  if (!values || values.length < 2) {
    svg.innerHTML = `<text x="110" y="32" text-anchor="middle" fill="#64748b" font-size="11" font-family="monospace">离线或无趋势样本</text>`;
    return;
  }
  const color = kind === "live" ? "#22c55e" : kind === "history" ? "#38bdf8" : "#f59e0b";
  const min = Math.min(...values) - 0.05;
  const max = Math.max(...values) + 0.05;
  const span = Math.max(0.1, max - min);
  const pts = values
    .map((v, i) => {
      const x = (i / (values.length - 1)) * 210 + 5;
      const y = 50 - ((v - min) / span) * 42;
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(" ");
  svg.innerHTML = `<polyline fill="none" stroke="${color}" stroke-width="2" points="${pts}" />`;
}

function renderDiagnostics(snap, cls) {
  // Vehicle names and physical stickers come from the gateway catalog.
  const fleetHost = document.getElementById("diag-fleet-grid");
  fleetHost.innerHTML = "";
  for (const v of state.vehicles) {
    const vSnap = state.snapshots[v.vehicle_id];
    const vCls = classifySourceState(vSnap);
    const vVolt = vSnap?.telemetry?.voltage;
    const linked = v.vehicle_id === state.activeVehicleId ? currentCar() : state.fleetControl[v.vehicle_id];
    const live = linked?.connected && vSnap?.connection.source_mode === "disconnected";
    const voltVal = live ? linked.battery_voltage : vVolt?.value_v;
    const tag = live ? (linked.simulated ? "模拟" : "实车在线") + " · " + driveLabel(linked.state) : vCls.shortTag;
    const health = live ? driveLabel(linked.voltage_level) : vVolt?.health_label || "3S";
    const card = document.createElement("section");
    card.className = `card fleet-card${v.vehicle_id === state.activeVehicleId ? " active" : ""}`;
    card.innerHTML = `
      <div class="card-head">
        <h3>${escapeHtml(v.display_name)}</h3>
        <span class="chip ${live ? "chip-emerald" : vCls.chipClass}">${escapeHtml(tag)}</span>
      </div>
      <div class="fleet-meta mono">
        <span>${live ? escapeHtml(lightLabel(linked)) : "等待车端连接"}</span>
        <strong>${voltVal != null ? `${Number(voltVal).toFixed(3)} V (${escapeHtml(health)})` : "—"}</strong>
      </div>
      <div class="note-muted">${escapeHtml(v.baseline_note)}</div>
    `;
    card.addEventListener("click", () => switchVehicle(v.vehicle_id));
    fleetHost.appendChild(card);
  }

  if (!snap) return;
  const meta = state.vehicles.find((v) => v.vehicle_id === state.activeVehicleId);
  document.getElementById("diag-active-car").textContent = meta?.display_name || "—";

  const sel = document.getElementById("source-select");
  if (sel.dataset.vehicleId !== state.activeVehicleId && meta) {
    sel.innerHTML = "";
    for (const s of meta.available_sources || []) {
      const opt = document.createElement("option");
      opt.value = s.id;
      opt.textContent = s.label;
      sel.appendChild(opt);
    }
    sel.dataset.vehicleId = state.activeVehicleId;
  }
  const curId = getSelectedSourceId(snap);
  if (Array.from(sel.options).some((o) => o.value === curId)) sel.value = curId;

  document.getElementById("diag-summary").textContent = snap.summary_note || "";

  const streamPill = document.getElementById("diag-stream-pill");
  streamPill.textContent = cls.shortTag;
  streamPill.className = `chip ${cls.chipClass}`;
  const car = currentCar();
  document.getElementById("legacy-source-controls").classList.toggle("hidden", state.planOnly || Boolean(car));
  const checkCommand = document.getElementById("diag-check-command");
  renderLink();
  checkCommand.hidden = state.planOnly || Boolean(links[state.activeVehicleId]) || Boolean(car) || snap.connection.source_mode !== "disconnected" || !meta;
  if (!checkCommand.hidden) {
    checkCommand.textContent = "python3 -B robot/wheeltec_sandbox_trial_20261223/connect_car.py " +
      meta.physical_number + " --check" +
      (state.activeVehicleId === "wheeltec-01" ? " --known-hosts .work/known_hosts_sticker1" : "");
  }
  const rows = pairs => pairs.map(([k, v]) => `<dt>${k}</dt><dd class="diagnostic-code">${escapeHtml(v ?? "—")}</dd>`).join("");
  if (!car && snap.connection.source_mode === "disconnected") {
    document.getElementById("diag-alert-banner").className = "diag-alert-bar diag-alert-slate";
    document.getElementById("diag-alert-cat").textContent = "车端未连接";
    document.getElementById("diag-alert-detail").textContent = state.planOnly ? "离线规划 · 不连接车辆" :
      driveLabel(state.control?.reason) || "等待车端服务和 SSH 转发";
    document.getElementById("diag-summary").textContent = state.planOnly ? "仅提供本机路线预览，请在正式上位机管理车辆。" : links[state.activeVehicleId]
      ? "在上方检测或连接车辆。检测不会启动驱动。" : "请在工位终端检查连接。";
    document.getElementById("diag-conn-kv").innerHTML = rows([
      ["当前车辆", meta?.display_name], ["控制状态", "不可驾驶"], ["急停状态", "未确认"],
      ["地图定位", "暂无"], ["最近指令", "暂无"],
    ]);
    document.getElementById("diag-sensor-kv").innerHTML = rows([
      ["电压", null], ["底盘轮速", null], ["外置 IMU", null], ["融合里程计", null], ["雷达扫描", null],
    ]);
    renderSparkline([], "offline");
    return;
  }
  if (car) {
    streamPill.textContent = car.simulated ? "模拟" : "车端 HTTP 在线";
    streamPill.className = "chip chip-emerald";
    const blocked = car.block || car.estop || car.paused || rollingAtZero(car);
    document.getElementById("diag-alert-banner").className = "diag-alert-bar diag-alert-" + (blocked ? "amber" : "emerald");
    document.getElementById("diag-alert-cat").textContent = driveLabel(car.state);
    document.getElementById("diag-alert-detail").textContent = rollingAtZero(car)
      ? "零速指令下仍有轮速，请现场核实停车" : driveLabel(car.block || car.reason) || "传感器在线";
    document.getElementById("diag-summary").textContent = car.motion_enabled
      ? "已连接车端服务。请在手动驾驶页操作。" : "只读诊断中，已隔离底盘速度输入。";
    document.getElementById("diag-conn-kv").innerHTML = rows([
      ["控制状态", car.motion_enabled ? driveLabel(car.state) : "只读诊断"],
      ["车端最近接收", inputLabel(car)],
      ["上次非零输出", Number.isFinite(car.last_nonzero_age_ms) ? (car.last_nonzero_age_ms / 1000).toFixed(1) + " 秒前" : "暂无"],
      ["速度发布者", car.sensors?.cmd_vel_publishers],
      ["链路往返", Number.isFinite(car.round_trip_ms) ? car.round_trip_ms + " ms" : "—"],
      ["车端路网", car.network_id?.slice(0, 8)], ["已装载", car.route_name],
      ["当前路径点", car.nearest_idx], ["路径偏差", Number.isFinite(car.cte_m) ? (car.cte_m * 100).toFixed(1) + " cm" : "—"],
      ["地图定位", car.pose ? (car.simulated ? "模拟" : "AMCL") + " · " + car.pose.age_ms + " ms" : "暂无"],
      ["前方距离", Number.isFinite(car.front_min_m) ? car.front_min_m.toFixed(3) + " m" : "—"],
      ["红绿灯", lightLabel(car)], ["巡航圈数", car.laps],
    ]);
    const sensors = car.sensors || {};
    document.getElementById("diag-sensor-kv").innerHTML = rows([
      ["电压", Number.isFinite(car.battery_voltage) ? car.battery_voltage.toFixed(3) + " V" : "—"],
      ["底盘里程计", sensors.odom ? sensors.odom.vx.toFixed(3) + " m/s" : "无数据"],
      ["外置 IMU", sensors.imu ? "正常" : "无数据"], ["融合里程计", sensors.ekf ? "正常" : "无数据"],
      ["雷达扫描", sensors.scan ? (Number.isFinite(sensors.scan_count)
        ? sensors.scan_count + " 帧 · 车端帧龄 " + sensors.scan_age_ms + " ms" : "已收到") : "无数据"],
      ["初始扫描匹配", Number.isFinite(sensors.initial_match) ? (sensors.initial_match * 100).toFixed(1) + "%" : "—"],
    ]);
    renderSparkline(state.voltageTrend, car.simulated ? "mock" : "live");
    return;
  }

  const conn = snap.connection;
  const id = snap.identity;
  const probe = conn.ssh_probe;
  const diag = snap.telemetry.diagnostics || {};
  const linkDiag = diag.link || { category: "link_identity", category_label: "状态", detail: conn.reason };
  const preflight = diag.preflight;
  const counters = diag.counters || {};

  const alertBar = document.getElementById("diag-alert-banner");
  const alertTone =
    linkDiag.category === "ok"
      ? "emerald"
      : ["clock_preflight", "publisher_discovery", "source_time", "sample_stale"].includes(linkDiag.category)
      ? "amber"
      : cls.kind === "interrupted"
      ? "rose"
      : "slate";
  alertBar.className = `diag-alert-bar diag-alert-${alertTone}`;
  document.getElementById("diag-alert-cat").textContent = `[${linkDiag.category_label}]`;
  document.getElementById("diag-alert-detail").textContent = linkDiag.detail || conn.reason || "—";

  const preflightTxt = preflight
    ? `${preflight.ok ? "通过" : `拒绝(${preflight.code})`} · 尝试 ${preflight.attempts} 次${preflight.rtt_ms != null ? ` (${preflight.rtt_ms}ms)` : ""}`
    : "未触发实车预检";
  const windowTxt = conn.source_mode === "live_ssh"
    ? `第 ${conn.window_index || 1} 窗 (已完成 ${conn.windows_completed || 0} 窗 · ${conn.continuous_renewal ? "自动续窗" : "单窗"})`
    : `已完成 ${conn.windows_completed || 0} 窗`;

  document.getElementById("diag-conn-kv").innerHTML = `
    <dt>当前车辆 / 沙盘映射</dt><dd>${id.display_name} (${escapeHtml(id.mapping_label || "—")})</dd>
    <dt>历史内部标识 (仅诊断)</dt><dd>${id.vehicle_id} / ${id.legacy_alias}</dd>
    <dt>ssh_connected / 实时流</dt><dd>${String(Boolean(conn.ssh_connected))} / ${String(Boolean(conn.vehicle_connected))}</dd>
    <dt>source_mode</dt><dd>${conn.source_mode}</dd>
    <dt>时钟/入口预检</dt><dd class="diagnostic-code">${escapeHtml(preflightTxt)}</dd>
    <dt>30s 采集窗续期</dt><dd>${escapeHtml(windowTxt)}</dd>
    <dt>连接详情码</dt><dd class="diagnostic-code ${cls.kind === "interrupted" ? "warn" : ""}">${escapeHtml(conn.reason ?? "—")}</dd>
    <dt>board_sn / Domain</dt><dd>${id.board_sn} / Domain ${id.domain_id}</dd>
    <dt>lab_ipv4 / alias</dt><dd>${id.lab_ipv4} / ${id.host_key_alias}</dd>
    <dt>车端采集器</dt><dd>${probe ? (probe.collector_deployed ? "已部署" : "未部署") : "未探测"}</dd>
  `;

  const volt = snap.telemetry.voltage;
  const raw = snap.telemetry.raw_odom;
  const flt = snap.telemetry.filtered_odom;
  const sen = snap.telemetry.sensors;
  renderSparkline(volt.history, cls.kind);

  const rawGateTxt = raw.source_gate ? ` · gate=${raw.source_gate}` : "";
  const fltObsTxt = flt.collector_observed_reason ? ` · ekf=${flt.collector_observed_reason}` : "";

  document.getElementById("diag-sensor-kv").innerHTML = `
    <dt>3S 电池 /PowerVoltage</dt><dd class="${volt.health_tone === "rose" ? "warn" : ""}">${volt.value_v != null ? `${Number(volt.value_v).toFixed(3)} V (${volt.age_ms ?? "—"}ms · ${escapeHtml(volt.health_label)})` : `— 已清值 (${escapeHtml(volt.reason)})`}</dd>
    <dt>原始 /odom (底盘非融合)</dt><dd class="diagnostic-code">${raw.data ? `wheeltec_robot 有效 (${raw.age_ms ?? "—"}ms · 父帧名≠EKF)` : `— 已清值 (${escapeHtml(raw.reason)}${escapeHtml(rawGateTxt)})`}</dd>
    <dt>融合 /odom_combined (EKF)</dt><dd class="diagnostic-code">${flt.data ? `${snap.connection?.source_mode === "live_ssh" ? "" : "[非实车] "}ekf_filter_node (${flt.data.x_m.toFixed(2)}, ${flt.data.y_m.toFixed(2)}) · ${flt.data.age_ms ?? "—"}ms` : `— 未采信 (${escapeHtml(flt.reason)}${escapeHtml(fltObsTxt)})`}</dd>
    <dt>清值/空档/波动统计</dt><dd>超期清值=${counters.stale_clear_count ?? 0} · 空档=${counters.gap_count ?? 0} · 发布波动=${counters.publisher_fluctuation_count ?? 0} · 源时=${counters.source_time_alert_count ?? 0}</dd>
    <dt>双 IMU</dt><dd title="${sen.imu_summary}">${sen.imu_summary}</dd>
    <dt>LSN10P 雷达</dt><dd class="${sen.lidar_fault ? "warn" : ""}" title="${sen.lidar_summary}">${sen.lidar_summary}</dd>
  `;
}

function renderTrafficSignal() {
  const car = currentCar();
  const lampCar = car?.signal_lamps ? car : null;
  const sig = state.trafficSignal || { mode_label: "等待信号" };
  const gate = sig.safety_gate || { default_prohibit: true, verdict_label: "默认禁行 (HOLD)", reason_label: "未收到广播 · 默认禁行", action: "HOLD_BEFORE_STOP_LINE" };
  const prohibit = gate.default_prohibit !== false;
  const chipClass = prohibit ? "chip chip-rose" : "chip chip-emerald";
  const cdTxt = sig.countdown_s != null ? `${sig.countdown_s}s` : sig.stale && sig.has_sample ? "已超时" : "—";

  // Monitor spatial mini-card
  document.querySelector("#monitor-hud .hud-sig-lamps").classList.toggle("hidden", Boolean(car && !lampCar));
  document.querySelector(".hud-sig-title").textContent = car ? "本车灯色 · UDP 8765" : "诊断信号源 · 只读";
  const hudGate = document.getElementById("hud-sig-gate");
  hudGate.textContent = car ? (car.traffic_lights ? "全局检测开" : car.manual_signals ? "手柄检测" : "检测关") :
    gate.verdict_label || "默认禁行";
  hudGate.className = car ? "chip chip-slate chip-xs" : `${chipClass} chip-xs`;
  document.getElementById("hud-sig-time-label").textContent = lampCar ? "接收" : "倒计时";
  if (lampCar) {
    document.getElementById("hud-sig-cd").textContent = renderLamps(lampCar, "hud-sig-");
  } else {
    for (const axis of ["h", "v"]) {
      const field = document.getElementById("hud-sig-" + axis);
      delete field.dataset.lamp;
      field.textContent = sig[axis + "_label"] || "—";
    }
    document.getElementById("hud-sig-cd").textContent = cdTxt;
  }
  document.getElementById("hud-sig-reason").textContent = car ?
    (car.traffic_lights || car.manual_signals ? lightLabel(car) : "") :
    `${sig.mode_label} · ${gate.reason_label}`;

  // Diagnostics full card
  if (!state.trafficSignal) return;
  const diagChip = document.getElementById("sig-gate-chip");
  diagChip.textContent = gate.verdict_label || "默认禁行 (HOLD)";
  diagChip.className = chipClass;

  const dotClass = (c) => (["red", "yellow", "green"].includes(c) ? `sig-dot sig-${c}` : "sig-dot sig-unknown");
  document.getElementById("sig-dot-h").className = dotClass(sig.active_h);
  document.getElementById("sig-dot-v").className = dotClass(sig.active_v);
  document.getElementById("sig-val-h").textContent = sig.h_label || "—";
  document.getElementById("sig-val-v").textContent = sig.v_label || "—";
  const ageTxt = sig.age_ms != null ? `${sig.age_ms}ms` : "无样本";
  document.getElementById("sig-val-cd").textContent = `${cdTxt} (${ageTxt})`;

  document.getElementById("sig-meta-kv").innerHTML = `
    <dt>接收源模式</dt><dd>${escapeHtml(sig.mode_label)}${sig.error ? ` · ${escapeHtml(sig.error)}` : ""}</dd>
    <dt>报文序号 / 相位 / 掩码</dt><dd>seq=${sig.seq ?? "—"} · phase=${escapeHtml(sig.phase ?? "—")} · mask=${escapeHtml(sig.mask_hex ?? "—")}</dd>
    <dt>发送端 / 收包统计</dt><dd>peer=${escapeHtml(sig.peer ?? "—")} · 有效=${sig.valid_packets ?? 0} · 坏包=${sig.bad_packets ?? 0}</dd>
    <dt>现场灯色映射核实</dt><dd>${sig.mapping_verified ? "已核实" : "未核实 (mapping_verified=false · 默认禁行)"}</dd>
  `;
  const verdictBox = document.getElementById("sig-verdict-box");
  verdictBox.textContent = `#${gate.checkpoint_node || 296} 路口门禁裁决: ${gate.action} · ${gate.reason_label}`;
  verdictBox.className = prohibit ? "result-box result-prohibit mono" : "result-box mono";
}

function renderUnifiedSnapshot() {
  const uni = state.unifiedSnapshot;
  if (!uni) return;
  const v3 = (uni.vehicles || []).find((v) => v.display_number === 3);
  const v4 = (uni.vehicles || []).find((v) => v.display_number === 4);
  const status = (v) => v?.simulated ? "隔离模拟" : v?.online ? "实车在线" : "离线";
  document.getElementById("unified-summary-kv").innerHTML = `
    <dt>沙盘工程 / 坐标系</dt><dd>project_id=${escapeHtml(uni.sandbox?.project_id)} · frame_id=${escapeHtml(uni.sandbox?.frame_id)}</dd>
    <dt>3 号车</dt><dd>${escapeHtml(v3?.physical_label)}</dd>
    <dt>4 号车</dt><dd>${escapeHtml(v4?.physical_label)}</dd>
    <dt>3 / 4 号车在线与电压</dt><dd>3号=${status(v3)} (${escapeHtml(v3?.battery?.battery_label)}) · 4号=${status(v4)} (${escapeHtml(v4?.battery?.battery_label)})</dd>
    <dt>3 / 4 号车位姿来源</dt><dd class="diagnostic-code">3号=${escapeHtml(v3?.pose?.pose_source)} · 4号=${escapeHtml(v4?.pose?.pose_source)} (map定位=${String(Boolean(v3?.pose?.map_localized))})</dd>
    <dt>车端控制</dt><dd>3号=${escapeHtml(v3?.control?.state)} · 4号=${escapeHtml(v4?.control?.state)}</dd>
  `;
  document.getElementById("unified-json-box").textContent = JSON.stringify(uni, null, 2);
}

function renderLogs() {
  const list = document.getElementById("log-list");
  const filtered = state.logs.filter(
    (item) => state.logFilter === "all" || item.category === state.logFilter
  );
  const nameById = Object.fromEntries(state.vehicles.map((v) => [v.vehicle_id, v.display_name]));
  list.innerHTML = "";
  for (const entry of filtered.slice(-150)) {
    const row = document.createElement("div");
    row.className = `log-line log-lvl-${entry.level}`;
    const vidTag = entry.vehicle_id ? `[${nameById[entry.vehicle_id] || entry.vehicle_id}] ` : "";
    row.innerHTML = `
      <span class="log-ts">${entry.ts}</span>
      <span class="log-cat">${entry.category}</span>
      <span class="log-msg">${escapeHtml(vidTag + entry.message)}</span>
    `;
    list.appendChild(row);
  }
  list.scrollTop = list.scrollHeight;
}

function renderAll() {
  const snap = state.snapshots[state.activeVehicleId];
  const cls = classifySourceState(snap);
  renderTopbar(snap, cls);
  renderSpatialHud(snap, cls);
  renderDiagnostics(snap, cls);
  renderTrafficSignal();
  renderUnifiedSnapshot();
  renderLogs();
}

function clearBrowserLiveValues(snap) {
  const reason = "浏览器推流断开";
  Object.assign(snap.connection, {
    stream_open: false, ssh_connected: false, vehicle_connected: false,
    telemetry_online: false, reason,
  });
  Object.assign(snap.telemetry.voltage, { value_v: null, history: [], age_ms: null, status: "unavailable", reason });
  Object.assign(snap.telemetry.raw_odom, { data: null, status: "unavailable", reason });
}

function storeSnapshot(id, snap) {
  if ((state.snapshots[id]?.observed_mono_us ?? -1) > snap.observed_mono_us) return;
  if (!state.sseConnected && snap.connection.source_mode === "live_ssh" && snap.connection.stream_open) {
    clearBrowserLiveValues(snap);
  }
  state.snapshots[id] = snap;
}

async function switchVehicle(vid) {
  if (!vid || vid === state.activeVehicleId) return;
  localization.close();
  planner.teaching.finish("切换车辆");
  planner.teaching.reset();
  controlsDock.drive.clear();
  state.voltageTrend.length = 0;
  state.activeVehicleId = vid;
  state.control = null;
  planner.updateCar(null);
  planner.trajectory.refresh();
  planner.survey?.refresh();
  renderAll();
  await loadControlContract();
}

async function connectSshReadonly() {
  controlsDock.drive.clear();
  const vid = state.activeVehicleId;
  if (state.pendingConnections.has(vid)) return;
  const conn = state.snapshots[vid]?.connection;
  const action = conn?.source_mode === "ssh_connected" && conn.live_available ? "live_ssh" : "ssh_connect";
  state.pendingConnections.add(vid);
  renderAll();
  try {
    const result = await apiPost(`/api/v1/vehicles/${vid}/source`, { action });
    await refreshOverview();
    if (!result.body.ok) throw new Error(result.body.detail || "连接请求被拒绝");
  } catch (error) {
    document.getElementById("map-mode-text").textContent = error.message;
  } finally {
    state.pendingConnections.delete(vid);
    renderTopbar(state.snapshots[state.activeVehicleId], classifySourceState(state.snapshots[state.activeVehicleId]));
  }
}

async function disconnectVehicle() {
  await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/source`, {
    action: "disconnect",
  });
  await refreshOverview();
}

async function selectSource(sourceId) {
  controlsDock.drive.clear();
  await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/source`, {
    action: "select",
    source_id: sourceId,
  });
  await refreshOverview();
}

async function loadControlContract() {
  const resp = await apiGet(`/api/v1/vehicles/${state.activeVehicleId}/control/contract`);
  document.getElementById("api-contract-box").textContent = JSON.stringify(resp.body, null, 2);
}

async function runProxyJumpAudit() {
  const resp = await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/ssh-plan`, {
    audit_lab_config: true,
  });
  document.getElementById("proxyjump-output").textContent = JSON.stringify(resp.body, null, 2);
}

function closePopovers() {
  document.getElementById("source-popover").classList.add("hidden");
  document.getElementById("layer-popover").classList.add("hidden");
  document.getElementById("btn-source-menu").setAttribute("aria-expanded", "false");
  document.getElementById("btn-layer-menu").setAttribute("aria-expanded", "false");
}

function bindUI() {
  // Primary 4-page navigation
  document.querySelectorAll(".nav-tab").forEach((tab) => {
    tab.addEventListener("click", () => {
      closePopovers();
      setPage(tab.dataset.page);
      checkpoints.renderPanel();
      checkpoints.onRouteOrCarChanged();
    });
  });

  window.addEventListener("hashchange", () => {
    const h = window.location.hash.replace(/^#\/?/, "");
    if (VALID_PAGES.has(h) && h !== state.page) setPage(h);
  });

  document.getElementById("global-vehicle-select").addEventListener("change", (e) => {
    e.target.blur();
    switchVehicle(e.target.value);
  });

  // Popover toggles
  const srcBtn = document.getElementById("btn-source-menu");
  const srcPop = document.getElementById("source-popover");
  srcBtn.addEventListener("click", (e) => {
    e.stopPropagation();
    const opening = srcPop.classList.contains("hidden");
    closePopovers();
    if (opening) {
      srcPop.classList.remove("hidden");
      srcBtn.setAttribute("aria-expanded", "true");
    }
  });

  const layerBtn = document.getElementById("btn-layer-menu");
  const layerPop = document.getElementById("layer-popover");
  layerBtn.addEventListener("click", (e) => {
    e.stopPropagation();
    const opening = layerPop.classList.contains("hidden");
    closePopovers();
    if (opening) {
      layerPop.classList.remove("hidden");
      layerBtn.setAttribute("aria-expanded", "true");
    }
  });

  [srcPop, layerPop].forEach((p) => p.addEventListener("click", (e) => e.stopPropagation()));
  document.addEventListener("click", closePopovers);

  // Topbar & Map & Diagnostics Connect / Disconnect controls
  function openConnection() {
    if (!links[state.activeVehicleId] || state.snapshots[state.activeVehicleId]?.connection.source_mode !== "disconnected")
      return connectSshReadonly();
    setPage("diagnostics");
    linkPanel.scrollIntoView({block:"nearest"});
  }
  document.getElementById("btn-top-connect").addEventListener("click", openConnection);
  document.getElementById("btn-top-disconnect").addEventListener("click", disconnectVehicle);
  document.getElementById("btn-mode-connect").addEventListener("click", (e) => {
    e.stopPropagation();
    openConnection();
  });
  document.getElementById("btn-diag-ssh-connect").addEventListener("click", connectSshReadonly);

  // Map mode overlay quick action
  document.getElementById("btn-mode-action").addEventListener("click", async (e) => {
    e.stopPropagation();
    const act = e.currentTarget.dataset.action;
    if (act === "open-source") {
      srcPop.classList.remove("hidden");
      srcBtn.setAttribute("aria-expanded", "true");
    } else if (act === "disconnect") {
      await disconnectVehicle();
    }
  });

  // Map layers & zoom
  for (const key of ["map", "roads", "keepout", "graph", "labels", "trace"]) {
    document.getElementById(`layer-${key}`).addEventListener("change", (e) => {
      mapViewer.setLayerVisible(key, e.target.checked);
    });
  }
  document.getElementById("btn-reset-map").addEventListener("click", () => mapViewer.resetView());
  document.getElementById("btn-peak").addEventListener("click", () => mapViewer.focusPeak());
  document.getElementById("btn-zoom-in").addEventListener("click", () => mapViewer.zoomBy(1.22));
  document.getElementById("btn-zoom-out").addEventListener("click", () => mapViewer.zoomBy(0.82));

  // Floating replay scrubber
  document.getElementById("btn-prev").addEventListener("click", async () => {
    await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/source`, { action: "step", delta: -1 });
  });
  document.getElementById("btn-next").addEventListener("click", async () => {
    await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/source`, { action: "step", delta: 1 });
  });
  document.getElementById("btn-play").addEventListener("click", async () => {
    const playing = Boolean(state.snapshots[state.activeVehicleId]?.replay?.playing);
    await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/source`, {
      action: playing ? "pause" : "play",
    });
  });
  document.getElementById("replay-slider").addEventListener("input", async (e) => {
    await apiPost(`/api/v1/vehicles/${state.activeVehicleId}/source`, {
      action: "seek",
      index: Number(e.target.value),
    });
  });

  // Diagnostics page controls
  document.getElementById("btn-apply-source").addEventListener("click", async () => {
    await selectSource(document.getElementById("source-select").value);
  });
  document.getElementById("btn-disconnect").addEventListener("click", disconnectVehicle);
  document.querySelectorAll("[data-quick-source]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      await selectSource(btn.dataset.quickSource);
    });
  });
  document.getElementById("btn-refresh").addEventListener("click", refreshOverview);
  document.getElementById("btn-run-ssh-audit").addEventListener("click", runProxyJumpAudit);
  document.getElementById("btn-refresh-unified").addEventListener("click", refreshUnifiedSnapshot);

  // Traffic signal read-only controls
  document.querySelectorAll("[data-sig-action]").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const res = await apiPost("/api/v1/traffic-signal/source", { action: btn.dataset.sigAction });
      if (res.body?.traffic_signal) {
        state.trafficSignal = res.body.traffic_signal;
      }
      await refreshUnifiedSnapshot();
      renderAll();
    });
  });

  // Logs filter & clear
  document.querySelectorAll(".filter-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".filter-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      state.logFilter = btn.dataset.cat;
      renderLogs();
    });
  });
  document.getElementById("btn-log-clear").addEventListener("click", async () => {
    await apiPost("/api/v1/logs/clear", {});
    const res = await apiGet("/api/v1/logs");
    state.logs = res.body.logs || [];
    renderLogs();
  });
}

async function refreshUnifiedSnapshot() {
  const uniRes = await apiGet("/api/v1/fleet/snapshot");
  if (uniRes.status === 200) {
    state.unifiedSnapshot = uniRes.body;
    if (uniRes.body?.traffic_signal) {
      state.trafficSignal = uniRes.body.traffic_signal;
    }
    renderUnifiedSnapshot();
    renderTrafficSignal();
  }
}

async function refreshOverview() {
  const [ovRes, logRes, uniRes] = await Promise.all([
    apiGet("/api/v1/overview"),
    apiGet("/api/v1/logs"),
    apiGet("/api/v1/fleet/snapshot"),
  ]);
  state.vehicles = ovRes.body.vehicles || [];
  for (const [id, snap] of Object.entries(ovRes.body.snapshots || {})) storeSnapshot(id, snap);
  if (ovRes.body.traffic_signal) state.trafficSignal = ovRes.body.traffic_signal;
  if (uniRes.status === 200) state.unifiedSnapshot = uniRes.body;
  state.labSshAudit = ovRes.body.lab_ssh_audit || null;
  state.logs = logRes.body.logs || [];
  if (state.labSshAudit) {
    document.getElementById("proxyjump-output").textContent = JSON.stringify(state.labSshAudit, null, 2);
  }
  renderAll();
}

function connectSSE() {
  const pill = document.getElementById("diag-sse-pill");
  const es = new EventSource("/api/v1/events");
  es.onopen = () => {
    state.sseConnected = true;
    pill.textContent = "SSE 实时推流在线";
    pill.className = "chip chip-emerald";
  };
  es.onerror = () => {
    state.sseConnected = false;
    pill.textContent = "SSE 重连中…";
    pill.className = "chip chip-amber";
    for (const snap of Object.values(state.snapshots)) {
      if (snap.connection.source_mode === "live_ssh" && snap.connection.stream_open) {
        clearBrowserLiveValues(snap);
      }
    }
    renderAll();
  };
  es.addEventListener("overview", (ev) => {
    const data = JSON.parse(ev.data);
    state.vehicles = data.vehicles || state.vehicles;
    if (data.traffic_signal) state.trafficSignal = data.traffic_signal;
    for (const [id, snap] of Object.entries(data.snapshots || {})) storeSnapshot(id, snap);
    renderAll();
  });
  es.addEventListener("traffic_signal", (ev) => {
    state.trafficSignal = JSON.parse(ev.data);
    renderTrafficSignal();
  });
  es.addEventListener("snapshot", (ev) => {
    const data = JSON.parse(ev.data);
    if (data.vehicle_id && data.snapshot) {
      storeSnapshot(data.vehicle_id, data.snapshot);
      if (data.vehicle_id === state.activeVehicleId || state.page === "diagnostics") {
        renderAll();
      }
    }
  });
  es.addEventListener("log", (ev) => {
    const entry = JSON.parse(ev.data);
    state.logs.push(entry);
    if (state.logs.length > 300) state.logs = state.logs.slice(-300);
    if (state.page === "diagnostics") renderLogs();
  });
}

async function bootstrap() {
  bindUI();
  void refreshLinks();
  setInterval(() => { if (state.page === "diagnostics") void refreshLinks(); }, 1200);
  const initialHash = window.location.hash.replace(/^#\/?/, "");
  setPage(VALID_PAGES.has(initialHash) ? initialHash : "monitor");
  const [mapRes] = await Promise.all([apiGet("/api/v1/map"), refreshOverview(), loadControlContract()]);
  state.mapBundle = mapRes.body;
  await mapViewer.setBundle(mapRes.body);
  planner.setBundle(mapRes.body);
  await checkpoints.load();
  renderAll();
  apiGet("/api/v1/health").then(({body}) => {
    state.planOnly = body.plan_only === true;
    localization.setVehicles(body.pose_reset_vehicles);
    if (state.planOnly) {
      document.getElementById("map-mode-text").textContent = "离线规划 · 不连接车辆";
      document.getElementById("fleet-stop").classList.add("hidden");
      document.getElementById("plan-only-badge").classList.remove("hidden");
      document.getElementById("pose-toggle").classList.add("hidden");
      document.getElementById("fold-proxyjump").classList.add("hidden");
      document.getElementById("traffic-signal-card").classList.add("hidden");
    }
    const node = document.getElementById("console-build");
    node.textContent = (body.plan_only ? "离线规划 " : "") + location.port + " v" + body.version + " · 路网 " + (body.network_id?.slice(0, 8) || "未知");
    if (body.network_id !== state.mapBundle.map_meta.network_id) node.textContent += " · 请刷新页面";
  }).catch(() => { document.getElementById("console-build").textContent = "后端版本未确认"; });
  connectSSE();
}

bootstrap();
