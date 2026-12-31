/** Multi-junction traffic-light stop-line editor, map picker, and X-mark calibrator. */

const COLOR_LABEL = { red: "红灯", yellow: "黄灯", green: "绿灯", unknown: "无广播" };

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function fmtCm(m) {
  return Number.isFinite(m) ? Math.round(m * 100) : 27;
}

function computeGeometry(cp, { keepCustomXy = true } = {}) {
  const [wx, wy] = cp.waypoint_xy || [0, 0];
  const yaw = Number.isFinite(cp.yaw) ? cp.yaw : 0;
  const stopM = Number.isFinite(cp.stop_m) ? cp.stop_m : 0.27;
  const obsDist = Math.max(0.22, (Number.isFinite(cp.observe_m) ? cp.observe_m : 0.45) - Math.max(0, stopM));
  let sx, sy, syaw;
  if (keepCustomXy && Array.isArray(cp.stop_xy) && cp.stop_xy.length === 2 && cp.stop_xy.every(Number.isFinite)) {
    [sx, sy] = cp.stop_xy;
    syaw = Number.isFinite(cp.stop_yaw) ? cp.stop_yaw : yaw;
  } else {
    syaw = yaw;
    sx = wx - Math.cos(yaw) * stopM;
    sy = wy - Math.sin(yaw) * stopM;
  }
  const cx = Math.cos(syaw), cy = Math.sin(syaw);
  const ox = sx - cx * obsDist, oy = sy - cy * obsDist;
  const nx = -cy, ny = cx, halfW = 0.22;
  return {
    ...cp,
    stop_m: Number(stopM.toFixed(4)),
    stop_yaw: Number(syaw.toFixed(5)),
    stop_xy: [Number(sx.toFixed(4)), Number(sy.toFixed(4))],
    observe_xy: [Number(ox.toFixed(4)), Number(oy.toFixed(4))],
    line_p1: [Number((sx + nx * halfW).toFixed(4)), Number((sy + ny * halfW).toFixed(4))],
    line_p2: [Number((sx - nx * halfW).toFixed(4)), Number((sy - ny * halfW).toFixed(4))],
  };
}

function sampleRoutePolyline(mapViewer) {
  const segs = mapViewer?.draft?.segments;
  if (!Array.isArray(segs) || !segs.length) return null;
  const pts = [];
  for (const seg of segs) {
    const a = seg.a, b = seg.b, c = seg.ctrl;
    const steps = c ? 16 : 10;
    for (let i = 0; i < steps; i++) {
      const t = i / steps;
      if (c) {
        const omt = 1 - t;
        pts.push([
          omt * omt * a[0] + 2 * omt * t * c[0] + t * t * b[0],
          omt * omt * a[1] + 2 * omt * t * c[1] + t * t * b[1],
        ]);
      } else {
        pts.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
      }
    }
  }
  const last = segs.at(-1)?.b;
  if (last) pts.push([last[0], last[1]]);
  return pts.length >= 2 ? pts : null;
}

function snapToTrack(cp, xy, mapViewer) {
  const [wx, wy] = cp.waypoint_xy;
  const yaw = cp.yaw;
  const poly = sampleRoutePolyline(mapViewer);
  if (poly) {
    // Cumulative arc length along route
    const arc = [0];
    for (let i = 1; i < poly.length; i++) {
      arc.push(arc[i - 1] + Math.hypot(poly[i][0] - poly[i - 1][0], poly[i][1] - poly[i - 1][1]));
    }
    let wpIdx = 0, wpDist = Infinity;
    for (let i = 0; i < poly.length; i++) {
      const d = Math.hypot(poly[i][0] - wx, poly[i][1] - wy);
      if (d < wpDist) { wpDist = d; wpIdx = i; }
    }
    if (wpDist < 0.25) {
      let bestI = wpIdx, bestD = Infinity;
      const wpArc = arc[wpIdx];
      for (let i = 0; i < poly.length; i++) {
        // Signed distance before waypoint: positive = before wp, negative = past wp
        const signed = wpArc - arc[i];
        if (signed < -0.60 || signed > 0.80) continue;
        const d = Math.hypot(poly[i][0] - xy[0], poly[i][1] - xy[1]);
        if (d < bestD) { bestD = d; bestI = i; }
      }
      if (bestD < 0.55) {
        const prev = poly[Math.max(0, bestI - 1)];
        const next = poly[Math.min(poly.length - 1, bestI + 1)];
        const syaw = Math.atan2(next[1] - prev[1], next[0] - prev[0]);
        const signed = Number(clamp(wpArc - arc[bestI], -0.60, 0.80).toFixed(2));
        return { stop_xy: [poly[bestI][0], poly[bestI][1]], stop_yaw: syaw, stop_m: signed };
      }
    }
  }
  const proj = (wx - xy[0]) * Math.cos(yaw) + (wy - xy[1]) * Math.sin(yaw);
  const clamped = Number(clamp(proj, -0.60, 0.80).toFixed(2));
  return {
    stop_xy: [wx - Math.cos(yaw) * clamped, wy - Math.sin(yaw) * clamped],
    stop_yaw: yaw,
    stop_m: clamped,
  };
}

export class TrafficCheckpointManager {
  constructor({ mapViewer, apiGet, apiPost, getCar, getRouteNodes, openPlanPanel }) {
    this.mapViewer = mapViewer;
    this.apiGet = apiGet;
    this.apiPost = apiPost;
    this.getCar = getCar;
    this.getRouteNodes = getRouteNodes;
    this.openPlanPanel = openPlanPanel;

    this.items = [];
    this.savedSnapshot = [];
    this.dirty = false;
    this.showOnMap = true;
    this.routeOnly = true;
    this.activeKey = null;
    this.pickKey = null;
    this.pendingCalibration = null;
    this._previewSource = null;
    this.teachingFiles = [];
    this.uploadedTeaching = null;
    this._busy = false;
    this._editRev = 0;
    this._saveQueued = false;
    this._manualRenderSig = "";

    this._bindUI();
  }

  _bindUI() {
    const showCb = document.getElementById("tl-cp-show-map");
    if (showCb) {
      showCb.checked = true;
      showCb.addEventListener("change", () => {
        this.showOnMap = Boolean(showCb.checked);
        this.syncMap();
      });
    }
    const routeOnlyCb = document.getElementById("tl-cp-route-only");
    if (routeOnlyCb) {
      routeOnlyCb.checked = true;
      routeOnlyCb.addEventListener("change", () => {
        this.routeOnly = Boolean(routeOnlyCb.checked);
        this.renderPanel();
        this.syncMap();
      });
    }
    document.getElementById("tl-cp-save")?.addEventListener("click", () => void this.save());
    document.getElementById("tl-cp-reset")?.addEventListener("click", () => this.resetDefaults());
    document.getElementById("tl-cal-refresh")?.addEventListener("click", () => void this.loadTeachingFiles());
    document.getElementById("tl-cal-file-select")?.addEventListener("change", () => {
      this.uploadedTeaching = null;
      this._previewSource = null;
      const applyBtn = document.getElementById("tl-cal-apply-btn");
      if (applyBtn) applyBtn.disabled = true;
    });
    document.getElementById("tl-cal-preview-btn")?.addEventListener("click", () => void this.runCalibration(false));
    document.getElementById("tl-cal-apply-btn")?.addEventListener("click", () => void this.runCalibration(true));

    const uploadBtn = document.getElementById("tl-cal-upload-btn");
    const fileInput = document.getElementById("tl-cal-file");
    uploadBtn?.addEventListener("click", () => fileInput?.click());
    fileInput?.addEventListener("change", async () => {
      const f = fileInput.files?.[0];
      fileInput.value = "";
      if (!f) return;
      try {
        const parsed = JSON.parse(await f.text());
        const frames = Array.isArray(parsed?.frames) ? parsed.frames : [];
        const compactMarks = (Array.isArray(parsed?.marks) ? parsed.marks : []).map((m, idx) => {
          if (Number.isFinite(m?.x) && Number.isFinite(m?.y)) return m;
          let fr = null;
          if (Number.isInteger(m?.index) && m.index >= 0 && m.index < frames.length) fr = frames[m.index];
          else if (m?.time_ms != null && frames.length) {
            fr = frames.reduce((a, b) => Math.abs((b?.time_ms || 0) - m.time_ms) < Math.abs((a?.time_ms || 0) - m.time_ms) ? b : a, frames[0]);
          }
          return {
            note: m?.note || `标记 ${idx + 1}`,
            time_ms: m?.time_ms ?? fr?.time_ms ?? null,
            x: fr?.x ?? null,
            y: fr?.y ?? null,
            yaw: fr?.yaw ?? null,
          };
        });
        const compact = {
          frame: parsed?.frame ?? null,
          network_id: parsed?.network_id ?? null,
          marks: compactMarks,
        };
        this.uploadedTeaching = { name: f.name, data: compact };
        this._previewSource = null;
        this._setCalStatus(`已载入本地 JSON：${f.name}（marks=${compactMarks.length}），正在预览标定…`);
        await this.runCalibration(false);
      } catch (err) {
        this._setCalStatus("无法解析 JSON：" + (err?.message || err));
      }
    });

    document.getElementById("btn-manual-tl-map")?.addEventListener("click", () => {
      this.openPlanPanel?.();
      const panel = document.getElementById("tl-checkpoint-panel");
      if (panel) {
        panel.open = true;
        panel.scrollIntoView({ behavior: "smooth", block: "nearest" });
      }
      this.showOnMap = true;
      const cb = document.getElementById("tl-cp-show-map");
      if (cb) cb.checked = true;
      this.syncMap();
    });
    document.getElementById("btn-manual-tl-save")?.addEventListener("click", () => void this.save());
  }

  async load() {
    try {
      const res = await this.apiGet("/api/v1/traffic-checkpoints");
      if (res.status === 200 && Array.isArray(res.body?.checkpoints)) {
        this.items = res.body.checkpoints.map(computeGeometry);
        this.savedSnapshot = structuredClone(this.items);
        this.dirty = false;
        this.renderPanel();
        this.renderManualBar(true);
        this.syncMap();
      }
    } catch {
      this._setStatus("无法读取红绿灯检查点配置");
    }
    void this.loadTeachingFiles();
  }

  async loadTeachingFiles() {
    const sel = document.getElementById("tl-cal-file-select");
    if (!sel) return;
    try {
      const res = await this.apiGet("/api/v1/traffic-checkpoints/teaching-files");
      const files = res.body?.files || [];
      this.teachingFiles = files;
      const prev = sel.value;
      sel.replaceChildren();
      if (!files.length) {
        sel.add(new Option("test/小车测试/ 暂无录制 JSON", ""));
        return;
      }
      for (const f of files) {
        const tag = f.marks_count > 0 ? `★ ${f.marks_count}处X打点` : "0打点";
        sel.add(new Option(`${f.name} (${tag} · ${f.frames_count}帧)`, f.name));
      }
      if (files.some(f => f.name === prev)) sel.value = prev;
    } catch {
      sel.replaceChildren(new Option("读取录制列表失败", ""));
    }
  }

  _activeRouteEdgeSet() {
    const nodes = this.getRouteNodes?.() || [];
    const edges = new Set();
    for (let i = 0; i + 1 < nodes.length; i++) {
      edges.add(`${nodes[i]}:${nodes[i + 1]}`);
    }
    return edges;
  }

  _liveLampColor(cpOrAxis) {
    const car = this.getCar?.();
    const lamps = car?.signal_lamps;
    if (!lamps || lamps.age_ms == null) return "unknown";
    if (typeof cpOrAxis === "object" && cpOrAxis) {
      const matched = (lamps.checkpoints || []).find(
        c => c.key === cpOrAxis.key || c.waypoint === cpOrAxis.waypoint
      );
      if (matched?.color) return matched.color;
      return lamps[cpOrAxis.axis] || "unknown";
    }
    return lamps[cpOrAxis] || "unknown";
  }

  onRouteOrCarChanged() {
    this.syncMap();
    this.renderManualBar(false);
    const edgeSet = this._activeRouteEdgeSet();
    for (const cp of this.items) {
      const c = this._liveLampColor(cp);
      for (const dot of document.querySelectorAll(`[data-tl-dot="${cp.key}"], [data-manual-tl-dot="${cp.key}"]`)) {
        dot.className = `tl-dot tl-dot-${c}`;
        dot.title = `${cp.axis.toUpperCase()}轴 · ${COLOR_LABEL[c] || c}`;
      }
      const badge = document.querySelector(`[data-tl-route-badge="${cp.key}"]`);
      if (badge) badge.hidden = !edgeSet.has(cp.key);
    }
  }

  syncMap() {
    if (!this.mapViewer?.setTrafficCheckpoints) return;
    const routeEdges = this._activeRouteEdgeSet();
    const itemsWithColors = this.items.map(cp => ({ ...cp, live_color: this._liveLampColor(cp) }));
    this.mapViewer.setTrafficCheckpoints(itemsWithColors, {
      show: this.showOnMap,
      routeEdges,
      showAll: !this.routeOnly,
      highlightKey: this.activeKey,
      pickKey: this.pickKey,
      liveLamps: null,
    });
  }

  handleMapPick(key, xy) {
    this.pickKey = null;
    this.mapViewer?.pickCheckpoint?.(null);
    this.handleMapDrag(key, xy, true);
  }

  handleMapDrag(key, xy, finished) {
    const idx = this.items.findIndex(c => c.key === key);
    if (idx < 0 || !Array.isArray(xy)) return;
    const cp = this.items[idx];
    const snapped = snapToTrack(cp, xy, this.mapViewer);
    this.items[idx] = computeGeometry({
      ...cp,
      stop_m: snapped.stop_m,
      stop_xy: snapped.stop_xy,
      stop_yaw: snapped.stop_yaw,
      _customXy: true,
    }, { keepCustomXy: true });
    this.activeKey = key;
    this.dirty = true;
    this._editRev++;
    this._syncRowInputs(key, snapped.stop_m);
    this.syncMap();
    if (finished) {
      this._setStatus(`已拖动 ${cp.label} 至 ${fmtCm(snapped.stop_m)} cm，正在自动保存并同步车端…`);
      void this.save();
    } else {
      this._setStatus(`拖动中：${cp.label} 距节点 ${fmtCm(snapped.stop_m)} cm（黄线=车头前沿）`);
    }
  }

  _updateStopCm(key, cmVal) {
    const idx = this.items.findIndex(c => c.key === key);
    if (idx < 0) return;
    const stopM = Number(clamp(cmVal / 100, -0.60, 0.80).toFixed(2));
    this.items[idx] = computeGeometry({ ...this.items[idx], stop_m: stopM, stop_xy: null, stop_yaw: null, _customXy: false }, { keepCustomXy: false });
    this.activeKey = key;
    this.dirty = true;
    this._editRev++;
    this._syncRowInputs(key, stopM);
    this.syncMap();
  }

  _syncRowInputs(key, stopM) {
    const cm = fmtCm(stopM);
    const slider = document.querySelector(`[data-tl-slider="${key}"]`);
    if (slider && document.activeElement !== slider) slider.value = String(cm);
    const num = document.querySelector(`[data-tl-num="${key}"]`);
    if (num && document.activeElement !== num) num.value = String(cm);
    const mNum = document.querySelector(`[data-manual-tl-num="${key}"]`);
    if (mNum && document.activeElement !== mNum) mNum.value = String(cm);
    const saveBtn = document.getElementById("tl-cp-save");
    if (saveBtn) saveBtn.textContent = this.dirty ? "保存并同步车端 *" : "保存并同步车端";
    const mSaveBtn = document.getElementById("btn-manual-tl-save");
    if (mSaveBtn) mSaveBtn.textContent = this.dirty ? "保存停止线 *" : "保存停止线";
  }

  resetDefaults() {
    this.items = this.items.map(cp => computeGeometry({ ...cp, stop_m: 0.27, stop_xy: null, stop_yaw: null, enabled: true }, { keepCustomXy: false }));
    this.dirty = true;
    this._setStatus("已重置为默认 27 cm，点击“保存并同步车端”写入配置");
    this.renderPanel();
    this.renderManualBar(true);
    this.syncMap();
  }

  async save() {
    if (!this.items.length) return;
    if (this._busy) {
      this._saveQueued = true;
      return;
    }
    this._busy = true;
    this._saveQueued = false;
    const submittedRev = this._editRev;
    this._setStatus("正在保存并同步车端…");
    try {
      const payload = {
        checkpoints: this.items.map(c => ({
          key: c.key,
          stop_m: c.stop_m,
          stop_xy: c._customXy === false ? null : c.stop_xy,
          stop_yaw: c._customXy === false ? null : c.stop_yaw,
          observe_m: c.observe_m,
          enabled: c.enabled,
          calibrated: c.calibrated,
        })),
      };
      const res = await this.apiPost("/api/v1/traffic-checkpoints", payload);
      if (res.status === 200 && res.body?.ok) {
        if (this._editRev === submittedRev) {
          this.items = (res.body.checkpoints || this.items).map(computeGeometry);
          this.savedSnapshot = structuredClone(this.items);
          this.dirty = false;
        }
        const sync = res.body.sync_status || {};
        const notes = Object.entries(sync).map(([vid, info]) => {
          const tag = vid === "wheeltec-01" ? "3号车" : "4号车";
          return `${tag}:${info.detail || info.status}`;
        });
        this._setStatus("已保存 · " + (notes.join("；") || "配置已落盘"));
        this.renderPanel();
        this.renderManualBar(true);
        this.syncMap();
      } else {
        this._setStatus("保存失败：" + (res.body?.detail || res.body?.reason || "未知错误"));
      }
    } catch (err) {
      this._setStatus("保存请求异常：" + (err?.message || err));
    } finally {
      this._busy = false;
      if (this._saveQueued || this._editRev !== submittedRev) {
        this._saveQueued = false;
        void this.save();
      }
    }
  }

  async runCalibration(apply) {
    let source;
    if (apply) {
      source = this._previewSource;
      if (!source) {
        this._setCalStatus("请先点击“预览标定”核对当前所选录制文件后再应用");
        return;
      }
    } else {
      const sel = document.getElementById("tl-cal-file-select");
      const filename = sel?.value || "";
      source = this.uploadedTeaching
        ? { teaching_data: this.uploadedTeaching.data }
        : { filename };
      if (!source.teaching_data && !source.filename) {
        this._setCalStatus("请先选择或上传包含手柄 X 键打点的录制 JSON");
        return;
      }
    }
    const payload = { ...source, apply };
    this._setCalStatus(apply ? "正在应用标定并保存…" : "正在分析 X 键打点坐标…");
    try {
      const res = await this.apiPost("/api/v1/traffic-checkpoints/calibrate", payload);
      const body = res.body || {};
      if (!body.ok) {
        this._setCalStatus(body.detail || body.reason || "标定失败");
        return;
      }
      const matched = body.matched || [];
      const unmatched = body.unmatched || [];
      if (Array.isArray(body.checkpoints)) {
        this.items = body.checkpoints.map(computeGeometry);
        this.dirty = !(apply && body.applied);
        this.renderPanel();
        this.renderManualBar(true);
        this.syncMap();
      }
      const lines = matched.map(m =>
        `${m.label} (${m.key})：${fmtCm(m.old_stop_m)}cm → ${fmtCm(m.stop_m)}cm（横偏 ${(m.lateral_m * 100).toFixed(1)}cm${m.yaw_diff_deg != null ? ` · 航向差 ${m.yaw_diff_deg}°` : ""}）`
      );
      if (unmatched.length) lines.push(`未匹配打点：${unmatched.length} 处`);
      if (!matched.length) lines.push("未匹配到任何红绿灯路口（请确认打点靠近路口停止线）");
      let prefix;
      if (apply) {
        if (body.applied) {
          const syncNotes = Object.entries(body.sync_status || {}).map(([vid, info]) =>
            `${vid === "wheeltec-01" ? "3号车" : "4号车"}:${info.detail || info.status}`
          );
          prefix = `标定已保存${syncNotes.length ? "（" + syncNotes.join("；") + "）" : ""}：\n`;
        } else {
          prefix = "标定未写入（无匹配路口）：\n";
        }
      } else {
        prefix = "标定预览（已在地图高亮，确认后点“应用标定并保存”）：\n";
        this._previewSource = matched.length ? source : null;
      }
      this._setCalStatus(prefix + lines.join("\n"));
      const applyBtn = document.getElementById("tl-cal-apply-btn");
      if (applyBtn) applyBtn.disabled = !matched.length || Boolean(apply && body.applied);
      if (apply && body.applied) {
        this.uploadedTeaching = null;
        this._previewSource = null;
      }
    } catch (err) {
      this._setCalStatus("标定请求失败：" + (err?.message || err));
    }
  }

  _setStatus(text) {
    const out = document.getElementById("tl-cp-status");
    if (out) out.textContent = text;
    const mOut = document.getElementById("manual-tl-status");
    if (mOut) mOut.textContent = text;
  }

  _setCalStatus(text) {
    const out = document.getElementById("tl-cal-preview");
    if (out) out.textContent = text;
  }

  renderManualBar(force = false) {
    const wrap = document.getElementById("manual-tl-stops");
    if (!wrap) return;
    const edgeSet = this._activeRouteEdgeSet();
    const visible = this.items.filter(cp => edgeSet.size ? edgeSet.has(cp.key) : cp.loops?.includes("left"));
    const sig = visible.map(c => `${c.key}:${c.stop_m}:${c.enabled}`).join("|") + `|dirty:${this.dirty}`;
    if (!force && sig === this._manualRenderSig) return;
    this._manualRenderSig = sig;
    wrap.replaceChildren();
    if (!visible.length) {
      const span = document.createElement("span");
      span.className = "muted";
      span.textContent = "当前路线未经过红绿灯路口";
      wrap.append(span);
      return;
    }
    for (const cp of visible) {
      const item = document.createElement("label");
      item.className = "manual-tl-chip";
      item.title = `${cp.label} (${cp.source}→${cp.waypoint} · ${cp.axis.toUpperCase()}轴)，正值=节点前停，负值=越过节点`;
      const dot = document.createElement("span");
      const color = this._liveLampColor(cp);
      dot.className = `tl-dot tl-dot-${color}`;
      dot.dataset.manualTlDot = cp.key;
      const title = document.createElement("span");
      title.textContent = `${cp.waypoint}`;
      const num = document.createElement("input");
      num.type = "number";
      num.min = "-60";
      num.max = "80";
      num.step = "1";
      num.value = String(fmtCm(cp.stop_m));
      num.dataset.manualTlNum = cp.key;
      num.addEventListener("input", () => {
        if (Number.isFinite(num.valueAsNumber)) this._updateStopCm(cp.key, num.valueAsNumber);
      });
      const unit = document.createElement("span");
      unit.className = "muted";
      unit.textContent = "cm";
      item.append(dot, title, num, unit);
      wrap.append(item);
    }
    const mSaveBtn = document.getElementById("btn-manual-tl-save");
    if (mSaveBtn) mSaveBtn.textContent = this.dirty ? "保存停止线 *" : "保存停止线";
  }

  renderPanel() {
    const list = document.getElementById("tl-cp-list");
    if (!list) return;
    const edgeSet = this._activeRouteEdgeSet();
    const visible = this.routeOnly && edgeSet.size
      ? this.items.filter(cp => edgeSet.has(cp.key))
      : this.items;
    list.replaceChildren();
    if (!visible.length) {
      const empty = document.createElement("div");
      empty.className = "muted";
      empty.textContent = "当前路线无红绿灯路口（取消勾选“仅当前路线路口”可查看全部 9 个路口）";
      list.append(empty);
      return;
    }
    for (const cp of visible) {
      const card = document.createElement("div");
      card.className = "tl-cp-item" + (this.activeKey === cp.key ? " active" : "") + (this.pickKey === cp.key ? " picking" : "");

      const head = document.createElement("div");
      head.className = "tl-cp-head";
      const left = document.createElement("label");
      left.className = "tl-cp-title";
      const en = document.createElement("input");
      en.type = "checkbox";
      en.checked = cp.enabled;
      en.addEventListener("change", () => {
        const idx = this.items.findIndex(c => c.key === cp.key);
        if (idx >= 0) {
          this.items[idx] = computeGeometry({ ...this.items[idx], enabled: Boolean(en.checked) });
          this.dirty = true;
          this.syncMap();
          this._syncRowInputs(cp.key, this.items[idx].stop_m);
        }
      });
      const dot = document.createElement("span");
      const color = this._liveLampColor(cp);
      dot.className = `tl-dot tl-dot-${color}`;
      dot.dataset.tlDot = cp.key;
      const name = document.createElement("strong");
      name.textContent = cp.label;
      const meta = document.createElement("span");
      meta.className = "muted mono";
      meta.textContent = `${cp.source}→${cp.waypoint} · ${cp.axis.toUpperCase()}`;
      const routeBadge = document.createElement("span");
      routeBadge.className = "tl-route-badge";
      routeBadge.dataset.tlRouteBadge = cp.key;
      routeBadge.textContent = "本路线";
      routeBadge.hidden = !edgeSet.has(cp.key);
      left.append(en, dot, name);
      head.append(left, meta, routeBadge);

      const ctrl = document.createElement("div");
      ctrl.className = "tl-cp-ctrl";
      const slider = document.createElement("input");
      slider.type = "range";
      slider.min = "-60";
      slider.max = "80";
      slider.step = "1";
      slider.value = String(fmtCm(cp.stop_m));
      slider.dataset.tlSlider = cp.key;
      slider.addEventListener("input", () => this._updateStopCm(cp.key, slider.valueAsNumber));

      const num = document.createElement("input");
      num.type = "number";
      num.min = "-60";
      num.max = "80";
      num.step = "1";
      num.value = String(fmtCm(cp.stop_m));
      num.dataset.tlNum = cp.key;
      num.addEventListener("input", () => {
        if (Number.isFinite(num.valueAsNumber)) this._updateStopCm(cp.key, num.valueAsNumber);
      });
      const unit = document.createElement("span");
      unit.className = "muted";
      unit.textContent = "cm";
      ctrl.append(slider, num, unit);

      const btns = document.createElement("div");
      btns.className = "tl-cp-btns";
      const nudge = (delta, label) => {
        const b = document.createElement("button");
        b.type = "button";
        b.className = "btn btn-xs btn-subtle";
        b.textContent = label;
        b.addEventListener("click", () => {
          const cur = this.items.find(c => c.key === cp.key);
          if (cur) this._updateStopCm(cp.key, fmtCm(cur.stop_m) + delta);
        });
        return b;
      };
      const focusBtn = document.createElement("button");
      focusBtn.type = "button";
      focusBtn.className = "btn btn-xs btn-subtle";
      focusBtn.textContent = "聚焦";
      focusBtn.addEventListener("click", () => {
        this.activeKey = cp.key;
        this.syncMap();
        const cur = this.items.find(c => c.key === cp.key) || cp;
        this.mapViewer?.focusPoints?.([cur.waypoint_xy, cur.stop_xy, cur.observe_xy]);
        this.renderPanel();
      });
      const pickBtn = document.createElement("button");
      pickBtn.type = "button";
      pickBtn.className = "btn btn-xs " + (this.pickKey === cp.key ? "btn-amber" : "btn-subtle");
      pickBtn.textContent = this.pickKey === cp.key ? "取消点选" : "地图点选";
      pickBtn.addEventListener("click", () => {
        this.pickKey = this.pickKey === cp.key ? null : cp.key;
        this.activeKey = cp.key;
        this.mapViewer?.pickCheckpoint?.(this.pickKey);
        if (this.pickKey) {
          this._setStatus(`请在地图上点击 ${cp.label} (${cp.source}→${cp.waypoint}) 车道上的期望停止线位置`);
          const cur = this.items.find(c => c.key === cp.key) || cp;
          this.mapViewer?.focusPoints?.([cur.waypoint_xy, cur.stop_xy, cur.source_xy]);
        }
        this.renderPanel();
        this.syncMap();
      });
      btns.append(nudge(-2, "-2cm"), nudge(2, "+2cm"), focusBtn, pickBtn);

      card.append(head, ctrl, btns);
      list.append(card);
    }
    const saveBtn = document.getElementById("tl-cp-save");
    if (saveBtn) saveBtn.textContent = this.dirty ? "保存并同步车端 *" : "保存并同步车端";
  }
}
