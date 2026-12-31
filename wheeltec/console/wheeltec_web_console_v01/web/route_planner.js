// Map edits and loading a saved draft only change the preview.
import { Survey } from "./survey.js";
import { Teaching } from "./teaching.js";
import { RouteNodes } from "./route_nodes.js";
import { locate } from "./route_location.js";
import { driveLabel } from "./manual_drive.js";
import { hasEdits, insertPoint, movePoint, revertPoint } from "./route_geometry.js";
import { TrajectoryPanel } from "./trajectory_panel.js";
const el = id => document.getElementById("route-" + id);
const angle = yaw => Math.round(yaw * 180 / Math.PI) + "°";
const metres = m => Number.isFinite(m) ? m.toFixed(2) + " m" : "—";
const same = (a, b) => a && b && a.length === b.length && a.every((n, i) => n === b[i]);
const matches = (plan, car) => same(plan?.nodes, car.route_nodes) &&
  JSON.stringify(plan.edits || {}) === JSON.stringify(car.route_edits || {});
const option = (text, value) => new Option(text, value);
const routeName = () => el("name").value.replaceAll("　"," ").trim();
const scopes = {shared:"共用", "wheeltec-01":"1 号", "wheeltec-02":"2 号"};
const prefix = scope => scope === "shared" ? "" : "【" + scopes[scope] + "】";
function carDraft(item) {
  const scope = Object.keys(scopes).find(key => key !== "shared" && item.name.startsWith(prefix(key))) || "shared";
  return {...item, name:item.name.slice(prefix(scope).length), scope};
}

function mergeRefinedEdits(nodes, edits, refined, suppressed = null) {
  const baseEdges = refined?.edges || {};
  const baseNodes = refined?.nodes || {};
  if (!Object.keys(baseEdges).length || !Array.isArray(nodes) || nodes.length < 2) return edits || {};
  const next = structuredClone(edits || {});
  const touched = new Set();
  for (let i = 0; i + 1 < nodes.length; i++) {
    const u = nodes[i], v = nodes[i + 1], key = `${u}:${v}`;
    if (suppressed?.has(key)) continue;
    if (Object.hasOwn(baseEdges, key)) {
      next.edges ??= {};
      if (!Object.hasOwn(next.edges, key)) next.edges[key] = structuredClone(baseEdges[key]);
      touched.add(String(u));
      touched.add(String(v));
    }
  }
  for (const nid of touched) {
    if (Object.hasOwn(baseNodes, nid)) {
      next.nodes ??= {};
      if (!Object.hasOwn(next.nodes, nid)) next.nodes[nid] = [...baseNodes[nid]];
    }
  }
  return next;
}

export class RoutePlanner {
  constructor(viewer, post, vehicle) {
    this.viewer = viewer;
    this.post = post;
    this.vehicle = vehicle;
    this.trajectory = new TrajectoryPanel(viewer,post,vehicle);
    this.points = [];
    this.filled = [];
    this.nodes = new RouteNodes(this);
    this.teaching = new Teaching(this);
    this.edits = {};
    this.useRefined = true;
    this.suppressedRefinedEdges = new Set();
    this.mode = "pick";
    this.section = "";
    this.undo = [];
    this.redo = [];
    this.revision = 0;
    this.car = null;
    this.saved = [];
    this.remote = [];
    this.pending = false;
    this.libraryRevision = 0;
    this.connectionRevision = 0;
    this.library = null;
    el("preset").onchange = () => { this.remember(); this.select(el("preset").value); };
    el("new").onclick = el("clear").onclick = () => { this.remember(); this.select(""); };
    el("undo").onclick = () => this.restore(this.undo,this.redo);
    el("redo").onclick = () => this.restore(this.redo,this.undo);
    this.modes = document.querySelectorAll("[data-route-mode]");
    for (const btn of this.modes) btn.onclick = () => {
      this.mode = btn.dataset.routeMode;
      const closed = this.points.length > 1 && this.points[0] === this.points.at(-1);
      this.nodes.reset(closed ? "view" : "append", closed ? -1 : this.points.length - 1);
      if (this.mode === "pick") this.section = "";
      this.focusPoint("");
    };
    el("section").onchange = () => {
      this.section = el("section").value;
      this.focusPoint("");
      if (this.section) {
        this.trajectory.focusSection(this.section);
        this.zoom();
      }
    };
    el("focus").onclick = () => this.zoom();
    el("reset-all").onclick = () => { this.useRefined = false; this.focusPoint("",{}); };
    el("reset-edge").onclick = () => {
      const edits = structuredClone(this.edits);
      const key = this.section || viewer.draft.handles.get(this.selected)?.key;
      if (!key) return;
      this.suppressedRefinedEdges.add(key);
      delete edits.edges?.[key];
      for (const id of key.split(":")) delete edits.nodes?.[id];
      for (const type of ["nodes","edges"]) if (!Object.keys(edits[type] || {}).length) delete edits[type];
      this.focusPoint("",edits);
    };
    el("scope").onchange = () => {
      el("feedback").textContent = "";
      this.renderCar();
    };
    el("handle").onchange = () => this.focusPoint(el("handle").value);
    el("revert").onclick = () => {
      const handle = viewer.draft.handles.get(this.selected);
      if (handle) this.focusPoint("",revertPoint(this.edits,handle,viewer.draft.segments));
    };
    for (const key of ["x","y"]) {
      const input = el(key);
      input.onchange = () => {
        const h = viewer.draft.handles.get(this.selected);
        if (!h) return;
        const xy = [el("x").valueAsNumber,el("y").valueAsNumber];
        if (!xy.every(Number.isFinite)) return this.focusPoint(this.selected);
        this.focusPoint(this.selected,movePoint(viewer.edges,this.edits,h,xy));
      };
      input.onkeydown = e => { if (e.key === "Enter") input.blur(); };
    }
    el("auto").onchange = () => {
      this.nodes.ticket = {};
      el("notice").replaceChildren();
    };
    el("labels").onchange = () => {
      const toggle = document.getElementById("layer-labels");
      toggle.checked = el("labels").checked;
      toggle.dispatchEvent(new Event("change"));
    };
    document.getElementById("layer-labels").addEventListener("change", e => {
      el("labels").checked = e.target.checked;
    });
    el("save").onclick = () => this.save();
    el("copy").onclick = () => this.save(true);
    el("load").onclick = () => this.load();
    el("apply").onclick = () => this.send("load");
    el("set-default").onclick = () => this.send("load", false, {set_default: true});
    el("clear-default").onclick = () => this.send("load", false, {clear_default: true});
    el("refresh").onclick = () => this.readCarRoutes();
  }

  setBundle(bundle) {
    if (!bundle.presets?.length) {
      el("version").textContent = "请更新 8780 后端";
      for (const item of document.querySelectorAll("#plan-sidebar :is(button, input, select)")) item.disabled = true;
      return;
    }
    this.bundle = bundle;
    this.network = bundle.map_meta.network_id;
    el("version").textContent = this.network.slice(0,8) + " · " + bundle.nodes.length + " 点 · " + bundle.edges.length + " 边";
    el("version").title = bundle.map_meta.map_version;
    el("preset").replaceChildren(...bundle.presets.map((p, i) =>
      option(p.name + "　" + p.length_m.toFixed(2) + " m", i)), option("全局路网（自定义选点）", ""));
    this.survey = this.viewer.survey = new Survey(this);
    this.teaching.init();
    this.select("0");
    this.refreshSaved();
    this.updateCar(this.car);
  }

  select(index) {
    if (!this.bundle) return;
    const p = this.bundle.presets[index];
    this.points = p ? [...p.nodes] : [];
    this.filled = this.points.map(()=>false);
    this.nodes.reset(p ? "view" : "append");
    this.edits = p?.edits ? structuredClone(p.edits) : {};
    this.useRefined = true;
    this.suppressedRefinedEdges = new Set();
    this.draftSpeeds = p && (Number.isFinite(p.cruise_speed) || Number.isFinite(p.turn_speed))
      ? { cruise_speed: p.cruise_speed, turn_speed: p.turn_speed } : null;
    this.selected = "";
    this.mode = "pick";
    this.section = "";
    el("scope").value = "shared";
    this.preset = index;
    el("auto").checked = true;
    el("preset").value = index;
    el("name").value = "";
    this.revision++;
    this.show(p || null);
  }

  snapshot() {
    return {points:[...this.points], filled:[...this.filled], edits:this.edits, selected:this.selected, mode:this.mode,
      append:this.nodes.action==="append",
      preset:this.preset, auto:el("auto").checked, name:el("name").value,
      section:this.section, scope:el("scope").value};
  }

  remember() {
    this.undo.push(this.snapshot());
    if (this.undo.length > 80) this.undo.shift();
    this.redo = [];
  }

  restore(from, to) {
    if (!from.length) return;
    to.push(this.snapshot());
    const {auto,name,scope,append,...state} = from.pop();
    Object.assign(this,state);
    this.nodes.reset(append ? "append" : "view",append ? this.points.length-1 : -1);
    el("auto").checked = auto;
    el("name").value = name;
    el("scope").value = scope;
    el("preset").value = this.preset;
    if (this.preset === "") this.preview();
    else { this.revision++; this.show(this.bundle.presets[this.preset]); }
  }

  focusPoint(key, edits) {
    if (edits) {
      const [minX,minY,maxX,maxY] = this.bundle.map_meta.extent_xy_m;
      const handle = this.viewer.draft.handles.get(key);
      if (handle) {
        const {type,id,key:edge,j} = handle;
        const [x,y] = type === "node" ? edits.nodes[id] : edits.edges[edge][j][type];
        if (!(x >= minX && x < maxX && y >= minY && y < maxY)) {
          this.draw();
          el("hint").textContent = "坐标超出地图范围，已保留原位置";
          return;
        }
      }
      this.remember();
      // Freeze auto-filled junctions so edits always refer to the same directed links.
      if (this.plan) this.points = [...this.plan.nodes];
      this.edits = edits;
    }
    this.selected = key;
    if (edits) this.preview();
    else this.draw();
  }

  insert(xy) {
    try {
      const segments = this.viewer.draft.segments.filter(s => !this.section || this.section === s.key);
      const {edits, selected} = insertPoint(this.viewer.edges, this.edits, segments, xy, el("snap").checked);
      this.focusPoint(selected, edits);
    } catch (err) { el("hint").textContent = err.message; }
  }

  zoom() {
    const {handles,segments} = this.viewer.draft;
    const h = handles.get(this.selected);
    if (h && !this.section) return this.viewer.focusPoints([h.xy]);
    this.viewer.focusPoints(segments.filter(s => s.key === this.section).flatMap(s => [s.a,s.b,s.ctrl].filter(Boolean)));
  }

  miss() {
    this.focusPoint("");
    el("hint").textContent = this.mode === "pick" ?
      (this.viewer.layers.graph ? "这里没有路网节点" : "路网图层已隐藏") : "此处没有可移动的点";
  }

  draw() {
    const ids = this.plan?.nodes || this.points;
    this.nodes.draw();
    this.viewer.setRoute(ids, ids.filter((_,i)=>!this.filled[i]), this.edits, this.mode, this.selected, this.section);
    const handles = this.viewer.draft.handles;
    for (const btn of this.modes) {
      const mode = btn.dataset.routeMode;
      btn.setAttribute("aria-pressed", this.mode === mode);
      btn.disabled = mode !== "pick" && (!this.bundle.map_meta.route_editable || !handles.size);
    }
    const h = handles.get(this.selected);
    el("editor").hidden = this.mode === "pick";
    const key = this.section || h?.key;
    el("reset-all").disabled = !hasEdits(this.edits);
    el("reset-edge").disabled = !key || !(this.edits.edges?.[key] ||
      key.split(":").some(id=>this.edits.nodes?.[id]));
    el("section").replaceChildren(option("全部路段", ""), ...[...new Set(this.viewer.draft.segments.map(s=>s.key))]
      .map(key => option("锁定 " + key.replace(":"," → "),key)));
    el("section").value = this.section;
    el("snap-row").hidden = this.mode !== "via";
    el("focus").disabled = !this.section && !h;
    el("handle").replaceChildren(option("未选择编辑点", ""), ...[...handles]
      .filter(([,p]) => this.mode !== "via" || p.type !== "ctrl").map(([k,p]) => option(p.label,k)));
    el("handle").value = this.selected;
    el("coords").hidden = !h;
    if (h) {
      [el("x"), el("y")].forEach((input,i) => {
        input.defaultValue = input.value = h.xy[i].toFixed(4);
      });
      const reset = el("revert");
      reset.disabled = h.type === "node" ? !this.edits.nodes?.[h.id] : !this.edits.edges?.[h.key];
      reset.title = h.type === "node" ? "还原节点位置" : h.type === "via" ? "删除经过点" : "还原整个路段";
      reset.setAttribute("aria-label",reset.title);
      reset.querySelector("use").setAttribute("href", "/route-icons.svg#" +
        (h.type === "via" ? "trash-2" : "rotate-ccw-square"));
    }
    const vias = [...handles.values()].filter(p => p.type === "via").length;
    el("hint").textContent = this.section ? "仅本段 · 两端节点固定" : hasEdits(this.edits) ?
      "微调副本 · " + vias + " 个经过点 · " + Object.keys(this.edits.nodes || {}).length + " 个节点已移位" : "";
    el("undo").disabled = !this.undo.length;
    el("redo").disabled = !this.redo.length;
    el("clear").disabled = !this.points.length;
  }

  pick(id) {
    if (this.bundle) this.nodes.pick(id);
  }

  async preview(saved = null, validated = null) {
    if (!this.bundle) return;
    const revision = ++this.revision;
    if (!saved) {
      this.preset = el("preset").value = "";
      this.show(null);
      if (this.points.length < 2) return;
    }
    const nodes = saved ? saved.nodes : this.points;
    let edits = saved ? saved.edits || {} : this.edits;
    if (!saved && this.useRefined && this.bundle?.refined_edits) {
      edits = mergeRefinedEdits(nodes, edits, this.bundle.refined_edits, this.suppressedRefinedEdges);
      this.edits = edits;
    }
    const fill = saved?.fill === true;
    try {
      const {status, body} = validated ? {status:200, body:validated} :
        await this.post("/api/routes/preview", {network_id:this.network, nodes, fill, edits});
      if (revision !== this.revision) return;
      if (status !== 200) throw new Error(body.reason || "路线不可用");
      if (hasEdits(edits) && !body.edits) throw new Error("请更新 8780 后端");
      if (saved) {
        // Validate stored edits before replacing the current draft or drawing its handles.
        this.remember();
        el("name").value = saved.name;
        el("scope").value = saved.scope || "shared";
        this.section = "";
        this.points = [...body.nodes];
        this.filled = this.points.map((_,i)=>i>0 && i<this.points.length-1 &&
          !fill && saved.filled?.[i]===true);
        this.nodes.reset(body.closed ? "view" : "append", body.closed ? -1 : this.points.length - 1);
        this.edits = body.edits || {};
        this.mode = hasEdits(this.edits) ? "edit" : "pick";
        this.selected = "";
        // fill describes the stored path, not how to join the next click.
        if (typeof saved.auto === "boolean") el("auto").checked = saved.auto;
        this.draftSpeeds = (Number.isFinite(saved.cruise_speed) || Number.isFinite(saved.turn_speed))
          ? { cruise_speed: saved.cruise_speed, turn_speed: saved.turn_speed } : null;
        this.preset = el("preset").value = "";
      }
      if (this.draftSpeeds) Object.assign(body, this.draftSpeeds);
      this.show(body);
    } catch (error) {
      if (revision === this.revision) {
        if (saved) {
          el("feedback").textContent = saved.name + " 加载失败 · " + error.message;
          return;
        }
        el("warnings").classList.add("blocked");
        el("warnings").textContent = error.message;
        this.trajectory.setPlan(null,error.message);
        el("state").textContent = "草稿待修正 · 无法预测或装载";
      }
    }
  }

  show(plan) {
    if (this.teaching.request) this.teaching.reset();
    this.plan = plan;
    const ids = plan?.nodes || this.points;
    this.draw();
    this.trajectory.setPlan(plan);
    this.survey?.refresh();
    el("title").textContent = plan ? (plan.closed ? "闭环巡航" : "到终点停车") : "路线预览";
    el("length").textContent = plan ? plan.length_m.toFixed(3) + " m" : "—";
    el("summary").textContent = plan ?
      "起点 " + ids[0] + " · " + angle(plan.start_yaw) + "　终点 " + ids.at(-1) + " · " + angle(plan.end_yaw) +
      "\n最窄 " + metres(plan.min_width_m) + "　最小半径 " + metres(plan.min_radius_m) :
      (ids.length ? "已选 " + ids.length + " 点" : "请选择起点");
    el("warnings").classList.toggle("blocked", !!plan?.blocked.length);
    el("warnings").textContent = plan ? [...plan.blocked, ...plan.warnings].join("\n") : "";
    el("feedback").textContent = "";
    this.renderCar();
    this.onPlanChange?.(plan);
  }

  updateCar(car) {
    this.car = car?.connected && car.vehicle_id === this.vehicle() ? car : null;
    locate(this,this.car);
    const library = this.car && this.car.network_id === this.network && this.car.route_block !== undefined &&
      this.car.route_block !== "route_unavailable" ? this.car.vehicle_id : null;
    if (library !== this.library && this.bundle) {
      this.library = library;
      this.connectionRevision++;
      el("feedback").textContent = "";
      this.libraryRevision++;
      this.remote = [];
      this.refreshSaved();
      if (library) this.readCarRoutes();
    }
    this.renderCar();
  }

  renderCar() {
    const car = this.car, plan = this.plan;
    const scope = el("scope").value;
    const wrongCar = scope !== "shared" && scope !== this.vehicle();
    el("name").maxLength = 32 - prefix(scope).length;
    const match = car && this.network && car.network_id === this.network;
    el("car").textContent = car ? car.display_number + " 号车 · " +
      (car.motion_enabled ? (car.estop ? "已锁存急停" : car.running ? "运行中" : "待机") : "只读") : "车端离线 · 可规划";
    const lightNodes = new Set((this.bundle?.nodes || []).filter(n => n.traffic_light).map(n => n.id));
    const signalEdges = (this.bundle?.edges || [])
      .filter(e => lightNodes.has(e.v))
      .map(e => [e.u, e.v]);
    if (!signalEdges.length) signalEdges.push([271, 250], [278, 296], [175, 281]);
    const unmapped = plan && !(Array.isArray(plan.nodes) &&
      plan.nodes.some((n, i) => signalEdges.some(([u, v]) => u === n && v === plan.nodes[i + 1])));
    const lampConflict = car?.traffic_lights && unmapped;
    const reason = !this.library ? "route_unavailable" : car.route_block ||
      (hasEdits(this.edits) && !("route_edits" in car) ? "route_edits_unavailable" :
      lampConflict ? "预览路线无灯控映射。请在驾驶页停稳后关闭全局检测，再返回装载" : "");
    const supportsBoot = match && typeof car.boot_default_error === "string" && "boot_default_route" in car;
    const bootNote = supportsBoot
      ? "\n开机默认 · " + (car.boot_default_error ? car.boot_default_error + "（未应用）" :
        car.boot_default_route || "沙盘左圈")
      : "";
    el("current").textContent = !car ? "" : !match ?
      "车端路网版本不匹配，请核对连接。" : "已装载 · " +
      (car.route_name || "沙盘左圈") + (matches(plan,car) ? "（与预览一致）" : "（与预览不同）") +
      bootNote + (supportsBoot && car.boot_lights_enabled && unmapped && !lampConflict ?
        "\n" + driveLabel("boot_lights_unmapped") : "") +
      (wrongCar ? "\n仅车贴 " + scopes[scope] + " 可装载此预览" :
        reason ? "\n" + driveLabel(reason) : plan?.blocked.length ? "\n此路线仅供预览" : "");
    const cannotLoad = this.pending || wrongCar || !match || !!reason || !plan || !!plan.blocked.length || !car.stop_id;
    el("apply").disabled = cannotLoad;
    el("set-default").disabled = cannotLoad || !supportsBoot;
    el("set-default").title = !supportsBoot ? "需连接支持默认快照的同路网车端" :
      "将当前预览路线、手动驾驶页选定的直道/弯道速度及红绿灯设置一并写入车端开机默认";
    const hasCustomBoot = supportsBoot && (car.boot_default_route || car.boot_default_error);
    el("clear-default").hidden = !hasCustomBoot;
    el("clear-default").disabled = this.pending || !hasCustomBoot || !match || Boolean(car?.route_block) || !car?.stop_id;
    el("state").textContent = plan ? (hasEdits(this.edits) ? "微调草稿" : "原始几何")+
      (plan.blocked.length ? " · 禁止装载" : el("apply").disabled ? " · 路线检查通过 · 暂不可装载" : " · 可装载") :
      this.points.length<2 ? "草稿 · 待选点" : "草稿待校验 · 不可装载";
    el("apply").textContent = car ? "装载到 " + car.display_number + " 号车 · 保持停车" : "装载到当前车";
    el("copy").disabled = el("save").disabled = this.pending || !plan;
    el("refresh").hidden = !this.library;
    el("storage").textContent = this.library && !car.route_block && !wrongCar ? "车端 + 本机" : "本机";
  }

  refreshSaved(selected) {
    const current = el("saved").selectedOptions[0]?.textContent;
    this.storage = "wheeltec.routes." + this.network;
    try {
      this.savedRaw = localStorage.getItem(this.storage);
      this.saved = JSON.parse(this.savedRaw ?? "[]");
      if (!Array.isArray(this.saved)) throw Error("路线库格式异常");
      this.storageValid = this.saved.every(p => typeof p?.name === "string" && Array.isArray(p.nodes)
        && (p.scope == null || Object.hasOwn(scopes,p.scope)));
      this.saved = this.saved.filter(p => typeof p?.name === "string" && Array.isArray(p.nodes))
        .map(p => ({...p,scope:Object.hasOwn(scopes,p.scope) ? p.scope : "shared"}));
    } catch { this.saved = []; this.storageValid = false; }
    this.all = [...this.remote.map(carDraft), ...this.saved];
    el("saved").replaceChildren(...(this.all.length ? this.all.map((p, i) =>
      option((i < this.remote.length ? "车端 · " : "本机 · ") + scopes[p.scope] + " · " + p.name, i)) :
      [option("暂无已保存路线", "")]));
    const index = [...el("saved").options].findIndex(o => o.textContent === (selected || current));
    if (index >= 0) el("saved").selectedIndex = index;
    el("load").disabled = !this.all.length;
    if (this.survey?.mode==="compare") this.survey.compare.refresh();
  }

  async readCarRoutes() {
    const vid = this.library, revision = ++this.libraryRevision;
    if (!vid) return;
    try {
      const query = new URLSearchParams({vehicle_id:vid, network_id:this.network});
      const res = await fetch("/api/routes?" + query, {cache:"no-store", signal:AbortSignal.timeout(1400)});
      const body = await res.json();
      if (revision !== this.libraryRevision || vid !== this.vehicle()) return;
      if (!res.ok || !body.ok || body.vehicle_id !== vid || body.network_id !== this.network ||
          !Array.isArray(body.saved_routes) || !body.saved_routes.every(p =>
            typeof p?.name === "string" && Array.isArray(p.nodes))) throw new Error();
      this.remote = body.saved_routes;
      this.refreshSaved();
    } catch {
      if (revision === this.libraryRevision) el("feedback").textContent = "车端路线读取失败，可点刷新重试";
    }
  }

  async send(action, local = false, extra = {}) {
    const car = this.car, revision = this.revision, connection = this.connectionRevision;
    const plan = extra.clear_default ? this.bundle?.presets?.[0] : this.plan;
    if (this.pending || !plan || !car || this.library !== this.vehicle() || car.route_block) return;
    const scope = extra.clear_default ? "shared" : el("scope").value;
    if (scope !== "shared" && scope !== car.vehicle_id) return;
    const title = extra.clear_default ? plan.name :
      routeName() || plan.name || ("自定义 " + plan.nodes[0] + " → " + plan.nodes.at(-1));
    const name = prefix(scope) + title;
    if (name.length > 32 || carDraft({name:title}).scope !== "shared") {
      el("feedback").textContent = "请缩短名称并去掉车贴前缀";
      return;
    }
    this.pending = true;
    this.renderCar();
    el("feedback").textContent = extra.clear_default ? "正在恢复默认并装载沙盘左圈…" :
      extra.set_default ? "正在写入车端开机默认并装载…" :
      action === "load" ? "正在装载…" : "正在保存…";
    try {
      const uiC = Number(document.getElementById("cruise-speed")?.value);
      const uiT = Number(document.getElementById("turn-speed-select")?.value);
      const cs = Number.isFinite(plan.cruise_speed) && plan.cruise_speed > 0 ? plan.cruise_speed :
        (Number.isFinite(uiC) && uiC > 0 ? uiC : car.cruise_speed);
      const ts = Number.isFinite(plan.turn_speed) && plan.turn_speed > 0 ? plan.turn_speed :
        (Number.isFinite(uiT) && uiT > 0 ? uiT : car.turn_speed);
      const speedPatch = (!extra.clear_default && Number.isFinite(cs) && Number.isFinite(ts))
        ? { cruise_speed: cs, turn_speed: Math.min(cs, ts) } : {};
      const {status, body} = await this.post("/api/routes/" + action, {
        vehicle_id:car.vehicle_id, network_id:this.network, stop_id:car.stop_id, input_source:"ui_button",
        name, nodes:plan.nodes, edits:plan.edits, ...speedPatch, ...extra,
      });
      if (this.connectionRevision !== connection || this.vehicle() !== car.vehicle_id) return;
      if (status !== 200 || !body.ok || body.vehicle_id !== car.vehicle_id || body.network_id !== this.network ||
          (action === "save" && !Array.isArray(body.saved_routes)) ||
          (action === "load" && (!matches(plan, body) || body.route_name !== name || body.running ||
            !body.stop_id || body.stop_id === car.stop_id)) ||
          (extra.set_default && body.boot_default_route !== name) ||
          (extra.clear_default && body.boot_default_route !== null) ||
          ((extra.set_default || extra.clear_default) && body.boot_default_error !== "")) {
        throw new Error(driveLabel(body.reason) || "未收到车端确认");
      }
      if (action === "save") {
        this.libraryRevision++;
        this.remote = body.saved_routes;
        this.refreshSaved("车端 · " + scopes[scope] + " · " + title);
      }
      if (action === "load") {
        if (this.car.stop_id === car.stop_id) this.car = body;
        else if (this.car.stop_id !== body.stop_id) throw new Error("车端状态已变更");
      }
      if (this.revision === revision) el("feedback").textContent = extra.clear_default
        ? "已恢复默认并装载沙盘左圈，保持停车" : extra.set_default
        ? "已装载并设为下次同路网接车默认，不自动发车"
        : action === "load" ? "已装载，启动请到手动驾驶页"
        : local ? "已保存至车端和本机" : "已保存至车端";
    } catch (error) {
      if (this.connectionRevision === connection && this.vehicle() === car.vehicle_id && this.revision === revision)
        el("feedback").textContent = (local ? "本机已保存，" : "") + "请核对车端状态 · " + error.message;
    } finally {
      this.pending = false;
      this.renderCar();
    }
  }

  save(copy = false) {
    if (!this.plan) return;
    const scope = el("scope").value;
    let name = routeName();
    if (!name) { el("name").focus(); el("feedback").textContent = "请输入路线名称"; return; }
    if (copy) {
      const base = name.replace(/ v\d+$/, "");
      let version = 2;
      do {
        const suffix = " v" + version++;
        name = base.slice(0,el("name").maxLength - suffix.length) + suffix;
      } while (this.all.some(p => p.scope === scope && p.name === name));
    }
    if (name.length > el("name").maxLength || carDraft({name}).scope !== "shared") {
      el("feedback").textContent = "请缩短名称并去掉车贴前缀";
      return;
    }
    let local = false;
    try {
      if (!this.storageValid) {
        el("feedback").textContent = "本机路线库不可用，未写入。请先导出草稿";
        return;
      }
      if (localStorage.getItem(this.storage) !== this.savedRaw) {
        this.refreshSaved();
        el("feedback").textContent = "其他页面已更新路线库，草稿未变。请核对名称后再保存";
        return;
      }
      el("name").value = name;
      const saved = [{name, scope, nodes:this.plan.nodes, filled:this.filled, auto:el("auto").checked,
        edits:this.plan.edits, fill:false}, ...this.saved.filter(p => p.name !== name || p.scope !== scope)];
      localStorage.setItem(this.storage, JSON.stringify(saved));
      this.refreshSaved("本机 · " + scopes[scope] + " · " + name);
      local = true;
      el("feedback").textContent = "本机已保存 · " + scopes[scope] + " · " + name;
    } catch { el("feedback").textContent = "浏览器未允许保存"; }
    if (this.library && !this.car.route_block) this.send("save", local);
  }

  load() {
    const item = this.all?.[el("saved").value];
    if (!item || !Array.isArray(item.nodes)) return;
    return this.preview(item);
  }
}
