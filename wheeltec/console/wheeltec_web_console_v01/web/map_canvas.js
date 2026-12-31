/** Preview geometry uses the Jetson map frame. Pointer events never send commands. */
import { geometry, movePoint } from "./route_geometry.js";
import { drawPreview } from "./vehicle_overlay.js";
export class SandtableMapViewer {
  constructor(canvas, opts) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.opts = opts;
    this.images = {};
    this.layers = {map:true, roads:true, keepout:false, graph:true, labels:false, trace:true};
    this.trace = [];
    this.scale = 1;
    this.offsetX = this.offsetY = 0;
    this.autoFit = true;
    this.route = [];
    this.picks = [];
    this.mode = "pick";
    this.edits = {};
    this.trafficCheckpoints = [];
    this.trafficCheckpointOpts = { show: true, routeEdges: new Set(), showAll: false, highlightKey: null, pickKey: null, liveLamps: null };
    this.checkpointPickKey = null;
    this.hoverCheckpoint = null;
    this._bindEvents();
    this.observer = new ResizeObserver(() => this.resize());
    this.observer.observe(canvas.parentElement);
    this.resize();
  }

  async setBundle(bundle) {
    this.bundle = bundle;
    this.nodes = new Map(bundle.nodes.map(n => [n.id, n]));
    this.edges = new Map(bundle.edges.map(e => [e.u + ":" + e.v, e]));
    // Fit the track, including Bezier handles, without the unused SLAM margin.
    const points = bundle.nodes.map(n => [n.px, n.py]);
    for (const e of bundle.edges) if (e.has_ctrl) points.push([e.cx, e.cy]);
    const xs = points.map(p => p[0]), ys = points.map(p => p[1]);
    this.bounds = [Math.min(...xs) - 9, Math.min(...ys) - 9, Math.max(...xs) + 9, Math.max(...ys) + 9];
    await Promise.all(Object.entries(bundle.layer_urls).map(async ([key, url]) => {
      const img = new Image();
      img.src = url;
      try { await img.decode(); this.images[key] = img; }
      catch { console.error("无法读取地图图层", key); }
    }));
    this.resetView();
  }

  setLayerVisible(name, visible) {
    this.layers[name] = visible;
    this.render();
  }

  setPlanning(active) {
    if (this.planning !== active) {
      this.planning = active;
      this.canvas.closest(".view-spatial").classList.toggle("planning", active);
      this.hover = this.drag = null;
      this.autoFit = true;
    }
  }

  setRoute(route, picks, edits, mode, selected, section) {
    this.route = [...route];
    this.picks = [...picks];
    this.edits = edits;
    this.mode = mode;
    this.selected = selected;
    this.section = section;
    this.hover = null;
    this.canvas.dataset.mode = mode;
    this.draft = geometry(this.nodes, this.edges, route, edits, section);
    this.render();
  }

  setPosePreview(pose) {
    this.posePreview = pose;
    this.render();
  }

  setTrafficCheckpoints(checkpoints, opts = {}) {
    this.trafficCheckpoints = Array.isArray(checkpoints) ? checkpoints : [];
    this.trafficCheckpointOpts = {
      show: opts.show !== false,
      routeEdges: opts.routeEdges instanceof Set ? opts.routeEdges : new Set(opts.routeEdges || []),
      showAll: Boolean(opts.showAll),
      highlightKey: opts.highlightKey || null,
      pickKey: opts.pickKey || null,
      liveLamps: opts.liveLamps || null,
    };
    this.render();
  }

  pickCheckpoint(key = null) {
    this.checkpointPickKey = key || null;
    this.canvas.classList.toggle("picking-pose", Boolean(this.checkpointPickKey || this.posePicker));
    this.render();
  }

  recordTrace(car) {
    const p = car?.pose;
    this.peak = null;
    if (car?.simulated || p?.source !== "amcl" || car.network_id !== this.bundle?.map_meta.network_id) {
      this.trace = [];
      this.traceKey = null;
      return;
    }
    if (Array.isArray(car.peak_xy) && car.peak_xy.length === 2 &&
        car.peak_xy.every(Number.isFinite) && Number.isFinite(car.peak_lateral_m)) {
      this.peak = this.worldToMapPx(...car.peak_xy);
    }
    const key = car.vehicle_id + "/" + car.route_nodes?.join(",") + JSON.stringify(car.route_edits);
    const cruising = car.mode === "cruising";
    if (key !== this.traceKey || (cruising && !this.cruising)) this.trace = [];
    this.traceKey = key;
    this.cruising = cruising;
    const point = this.worldToMapPx(p.x, p.y);
    const prev = this.trace.at(-1);
    if (prev) {
      const dist = Math.hypot(prev.px - point.px, prev.py - point.py) * this.bundle.map_meta.resolution_m;
      if (dist < 0.01) return;
      if (dist > 0.22) this.trace = [];
    }
    this.trace.push(point);
    if (this.trace.length > 600) this.trace.shift();
  }

  focusPeak() {
    if (!this.peak || this.planning || !this.layers.trace) return;
    this.autoFit = false;
    const left = this.w > 800 ? document.getElementById("monitor-hud").offsetWidth + 24 : 0;
    this.scale = Math.min(32, Math.min(this.w - left, this.h) * this.bundle.map_meta.resolution_m / 1.35);
    this.offsetX = (this.w + left)/2 - this.peak.px*this.scale;
    this.offsetY = this.h/2 - this.peak.py*this.scale;
    this.render();
  }

  focusPoints(points) {
    if (!points.length || !this.w || !this.h) return;
    const pixels = points.map(p => this.worldToMapPx(...p));
    const xs = pixels.map(p => p.px), ys = pixels.map(p => p.py);
    const left = Math.min(...xs), top = Math.min(...ys);
    const width = Math.max(...xs)-left, height = Math.max(...ys)-top;
    const margin = 0.50 / this.bundle.map_meta.resolution_m;
    this.autoFit = false;
    this.scale = Math.max(0.6, Math.min(72,(this.w-40)/(width+margin),(this.h-96)/(height+margin)));
    this.offsetX = this.w/2-(left+width/2)*this.scale;
    this.offsetY = this.h/2-(top+height/2)*this.scale;
    this.render();
  }

  centerOn(point) {
    const {px,py} = this.worldToMapPx(point.x,point.y);
    this.autoFit = false;
    this.offsetX = this.w/2-px*this.scale;
    this.offsetY = this.h/2-py*this.scale;
    this.render();
  }

  zoomBy(factor, x = this.w/2, y = this.h/2) {
    if (!this.bundle) return;
    const scale = Math.max(0.6, Math.min(this.planning ? 96 : 32, this.scale*factor));
    this.offsetX = x - (x - this.offsetX)*scale/this.scale;
    this.offsetY = y - (y - this.offsetY)*scale/this.scale;
    this.scale = scale;
    this.autoFit = false;
    this.render();
  }

  resize() {
    const {width, height} = this.canvas.parentElement.getBoundingClientRect();
    if (width < 20 || height < 20) return;
    this.dpr = window.devicePixelRatio || 1;
    this.canvas.width = Math.round(width * this.dpr);
    this.canvas.height = Math.round(height * this.dpr);
    this.offsetX += (width - (this.w || width))/2;
    this.offsetY += (height - (this.h || height))/2;
    this.w = width;
    this.h = height;
    if (this.autoFit) this.resetView();
    else this.render();
  }

  resetView() {
    this.autoFit = true;
    if (!this.bounds || !this.w) return;
    const [x0,y0,x1,y1] = this.bounds;
    const hud = document.getElementById("monitor-hud");
    const left = !this.planning && this.w > 800 ? hud.offsetWidth + 24 : 0;
    this.scale = Math.max(0.6, Math.min((this.w - left - 30)/(x1 - x0), (this.h - 85)/(y1 - y0)));
    this.offsetX = (this.w + left - (x1 + x0)*this.scale)/2;
    this.offsetY = (this.h + 5 - (y1 + y0)*this.scale)/2;
    this.render();
  }

  worldToMapPx(x, y) {
    const m = this.bundle.map_meta;
    return {px:(x-m.origin_x_m)/m.resolution_m, py:m.height_px-(y-m.origin_y_m)/m.resolution_m};
  }

  pickPose(callback = null) {
    this.posePicker = callback;
    this.poseArrow = null;
    this.canvas.classList.toggle("picking-pose", Boolean(callback));
    if (this.drag?.pose) this.drag = null;
    this.render();
  }

  _hitCheckpoint(px, py, maxPx) {
    const opts = this.trafficCheckpointOpts;
    if (!opts?.show || !this.trafficCheckpoints?.length) return null;
    if (this.posePicker || (this.planning && this.survey?.captures)) return null;
    const routeEdges = opts.routeEdges;
    let bestKey = null, bestD = maxPx;
    for (const cp of this.trafficCheckpoints) {
      if (!cp.stop_xy || !cp.line_p1 || !cp.line_p2) continue;
      const onRoute = !routeEdges?.size || routeEdges.has(cp.key);
      if (!onRoute && !opts.showAll && opts.highlightKey !== cp.key && opts.pickKey !== cp.key) continue;
      const sp = this.worldToMapPx(...cp.stop_xy);
      const dCenter = Math.hypot(sp.px - px, sp.py - py) * this.scale;
      const p1 = this.worldToMapPx(...cp.line_p1);
      const p2 = this.worldToMapPx(...cp.line_p2);
      const dx = p2.px - p1.px, dy = p2.py - p1.py;
      const len2 = dx * dx + dy * dy;
      let dSeg = dCenter;
      if (len2 > 1e-6) {
        const t = Math.max(0, Math.min(1, ((px - p1.px) * dx + (py - p1.py) * dy) / len2));
        dSeg = Math.hypot(px - (p1.px + t * dx), py - (p1.py + t * dy)) * this.scale;
      }
      const d = Math.min(dCenter, dSeg);
      if (d < bestD) { bestD = d; bestKey = cp.key; }
    }
    return bestKey;
  }

  _pointer(e) {
    const rect = this.canvas.getBoundingClientRect();
    const x = e.clientX - rect.left, y = e.clientY - rect.top;
    const px = (x - this.offsetX)/this.scale, py = (y - this.offsetY)/this.scale;
    const m = this.bundle.map_meta;
    const xy = [m.origin_x_m+px*m.resolution_m, m.origin_y_m+(m.height_px-py)*m.resolution_m];
    const cpHit = this._hitCheckpoint(px, py, e.pointerType === "touch" ? 22 : 14);
    let node = null, handle = null, best = e.pointerType === "touch" ? 18 : 11;
    if (!cpHit && this.planning && this.mode !== "pick" && this.draft) {
      for (const [key,h] of this.draft.handles) {
        if (this.mode === "via" && h.type === "ctrl") continue;
        const d = Math.hypot(xy[0]-h.xy[0],xy[1]-h.xy[1])*this.scale/m.resolution_m;
        if (d < best) { handle = key; best = d; }
      }
    } else if (!cpHit && this.planning && this.layers.graph) {
      for (const n of this.bundle.nodes) {
        const moved = this.edits?.nodes?.[n.id];
        const pos = moved ? this.worldToMapPx(...moved) : n;
        const d = Math.hypot(pos.px-px, pos.py-py)*this.scale;
        if (d < best) { node = n; best = d; }
      }
    }
    return {x,y,xy,node,handle,checkpoint:cpHit};
  }

  _bindEvents() {
    const c = this.canvas;
    c.addEventListener("wheel", e => {
      e.preventDefault();
      if (!this.bundle) return;
      const {x,y} = this._pointer(e);
      this.zoomBy(e.deltaY < 0 ? 1.15 : 1/1.15, x, y);
    }, {passive:false});
    c.addEventListener("pointerdown", e => {
      if (!this.bundle || !e.isPrimary || e.button !== 0) return;
      const {node,handle,xy,checkpoint} = this._pointer(e);
      if (this.posePicker && !this.planning) {
        this.drag = {id:e.pointerId, pose:xy};
        this.poseArrow = null;
        this.posePicker(null);
        c.setPointerCapture(e.pointerId);
        return;
      }
      if (checkpoint && !this.checkpointPickKey) {
        this.drag = {id:e.pointerId, x:e.clientX, y:e.clientY, checkpoint, moved:false};
        c.classList.add("grabbing");
        c.setPointerCapture(e.pointerId);
        return;
      }
      const survey = this.planning && this.survey?.begin(xy);
      this.drag = {id:e.pointerId, x:e.clientX, y:e.clientY, ox:this.offsetX, oy:this.offsetY, node,handle:survey ? null : handle,survey};
      c.setPointerCapture(e.pointerId);
    });
    c.addEventListener("pointermove", e => {
      if (!this.bundle || !e.isPrimary) return;
      if (this.drag?.id === e.pointerId) {
        if (this.drag.pose) {
          this.poseArrow = [this.drag.pose, this._pointer(e).xy];
          this.render();
          return;
        }
        if (this.drag.checkpoint) {
          const dx = e.clientX - this.drag.x, dy = e.clientY - this.drag.y;
          if (!this.drag.moved && Math.hypot(dx, dy) < 3) return;
          this.drag.moved = true;
          const {xy} = this._pointer(e);
          this.opts.onCursorWorld({x_m:xy[0], y_m:xy[1]});
          this.opts.onCheckpointDrag?.(this.drag.checkpoint, xy, false);
          return;
        }
        const dx = e.clientX-this.drag.x, dy = e.clientY-this.drag.y;
        if (!this.drag.moved && Math.hypot(dx,dy) < 5) return;
        this.drag.moved = true;
        if (this.drag.survey?.hit) {
          this.survey.marks.move(this.drag.survey.hit,this._pointer(e).xy);
          this.render();
          return;
        }
        if (this.drag.handle) {
          const h = this.draft.handles.get(this.drag.handle);
          if (!h) return;
          const k = this.bundle.map_meta.resolution_m / this.scale;
          this.drag.edits = movePoint(this.edges, this.edits, h, [h.xy[0]+dx*k,h.xy[1]-dy*k]);
          this.render();
          return;
        }
        this.autoFit = false;
        this.offsetX = this.drag.ox + dx;
        this.offsetY = this.drag.oy + dy;
        this.render();
      }
      const {xy,node,handle,checkpoint} = this._pointer(e);
      this.opts.onCursorWorld({x_m:xy[0], y_m:xy[1]});
      if (this.planning && this.survey?.captures) {
        c.classList.toggle("picking",["marks","measure"].includes(this.survey.mode));
        return;
      }
      if (checkpoint !== this.hoverCheckpoint) {
        this.hoverCheckpoint = checkpoint;
        c.classList.toggle("grab-cp", Boolean(checkpoint && !this.checkpointPickKey));
        this.render();
      }
      if ((node || handle) !== this.hover) {
        this.hover = node || handle;
        c.classList.toggle("picking", !!this.hover);
        this.render();
      }
    });
    c.addEventListener("pointerup", e => {
      const d = this.drag;
      if (d?.id !== e.pointerId) return;
      this.drag = null;
      c.classList.remove("grabbing");
      if (d.pose) {
        const [x,y] = d.pose, end = this._pointer(e).xy;
        const dx = end[0]-x, dy = end[1]-y;
        const valid = Math.hypot(dx,dy)*this.scale/this.bundle.map_meta.resolution_m >= 12;
        this.poseArrow = valid ? [d.pose, end] : null;
        this.posePicker?.(valid ? {x,y,yaw:Math.atan2(dy,dx)} : null);
        this.render();
        return;
      }
      if (d.checkpoint) {
        if (d.moved) {
          const {xy} = this._pointer(e);
          this.opts.onCheckpointDrag?.(d.checkpoint, xy, true);
        }
        return;
      }
      if (this.checkpointPickKey && !d.moved && Math.hypot(e.clientX-d.x,e.clientY-d.y) < 5) {
        const key = this.checkpointPickKey;
        const {xy} = this._pointer(e);
        this.pickCheckpoint(null);
        this.opts.onCheckpointPick?.(key, xy);
        return;
      }
      if (!this.planning) return;
      if (d.survey) return this.survey.finish(d,this._pointer(e).xy);
      if (d.handle && d.edits) return this.opts.onHandle(d.handle, d.edits);
      if (d.moved || Math.hypot(e.clientX-d.x,e.clientY-d.y) >= 5) return;
      const {node,xy} = this._pointer(e);
      if (d.handle) this.opts.onHandle(d.handle);
      else if (this.mode === "via") this.opts.onInsert(xy);
      else if (this.mode === "pick" && d.node && d.node === node) this.opts.onPickNode(d.node.id);
      else this.opts.onMiss();
    });
    for (const type of ["pointercancel", "lostpointercapture"]) c.addEventListener(type, () => {
      c.classList.remove("grabbing");
      if (this.drag?.pose) this.poseArrow = null;
      if (this.drag) { if (this.drag.survey) this.survey.marks.ghost=null; this.drag = null; this.render(); }
    });
    c.addEventListener("pointerleave", () => {
      this.hover = null;
      this.hoverCheckpoint = null;
      c.classList.remove("grab-cp");
      this.render();
    });
  }

  exits(id) {
    return this.bundle.edges.filter(e=>e.u===id).map(e=>e.v).join("、") || "无";
  }

  _edge(e, color, width, arrow) {
    const ctx = this.ctx, s = this.scale;
    ctx.beginPath();
    ctx.moveTo(e.x1,e.y1);
    if (e.has_ctrl) ctx.quadraticCurveTo(e.cx,e.cy,e.x2,e.y2);
    else ctx.lineTo(e.x2,e.y2);
    ctx.lineWidth = width/s;
    ctx.strokeStyle = color;
    ctx.stroke();
    if (!arrow || e.length_m*s/this.bundle.map_meta.resolution_m < 14) return;
    const cx = e.has_ctrl ? e.cx : (e.x1+e.x2)/2;
    const cy = e.has_ctrl ? e.cy : (e.y1+e.y2)/2;
    const t = 0.56, a = 1-t;
    const x = a*a*e.x1 + 2*t*a*cx + t*t*e.x2, y = a*a*e.y1 + 2*t*a*cy + t*t*e.y2;
    const dx = a*(cx-e.x1) + t*(e.x2-cx), dy = a*(cy-e.y1) + t*(e.y2-cy);
    ctx.save();
    ctx.translate(x,y);
    ctx.rotate(Math.atan2(dy,dx));
    ctx.scale(1/s,1/s);
    ctx.beginPath();
    ctx.moveTo(4.5,0); ctx.lineTo(-3.5,-3.7); ctx.lineTo(-3.5,3.7); ctx.closePath();
    ctx.fillStyle = arrow;
    ctx.fill();
    ctx.restore();
  }

  _label(text, x, y, color, align="left") {
    const ctx = this.ctx;
    ctx.save();
    ctx.translate(x,y);
    ctx.scale(1/this.scale,1/this.scale);
    ctx.font = "600 12px system-ui";
    ctx.lineWidth = 3.5;
    ctx.strokeStyle = "#0c1725";
    ctx.fillStyle = color;
    ctx.textAlign = align;
    ctx.strokeText(text, 0, 0);
    ctx.fillText(text, 0, 0);
    ctx.restore();
  }

  render() {
    const {ctx,dpr,w,h,scale:s,bundle} = this;
    if (!w || !h || !bundle) return;
    ctx.setTransform(dpr,0,0,dpr,0,0);
    ctx.fillStyle = "#0e1623";
    ctx.fillRect(0,0,w,h);
    ctx.translate(this.offsetX,this.offsetY);
    ctx.scale(s,s);
    ctx.imageSmoothingEnabled = false;
    for (const k of ["map","roads","keepout"]) {
      if (this.layers[k] && this.images[k]) ctx.drawImage(this.images[k],0,0);
    }
    ctx.lineJoin = ctx.lineCap = "round";
    const ids = this.planning ? this.route : (this.loaded || []);
    const selected = this.planning ? this.picks : [];
    const links = new Set(ids.slice(1).map((v,i) => ids[i] + ":" + v));
    const edits = this.planning ? this.drag?.edits || this.edits : this.loadedEdits || {};
    const shape = this.planning && !this.drag?.edits && this.draft ? this.draft :
      geometry(this.nodes,this.edges,ids,edits,this.planning ? this.section : "");
    for (const e of bundle.edges) {
      if (this.layers.graph && (this.planning || !links.has(e.u+":"+e.v))) {
        if (e.blocked) ctx.setLineDash([4/s,3/s]);
        this._edge(e,e.blocked ? "#f87378" : "#6eafc9",1.75,e.blocked ? "#f9878c" : "#b5e5f5");
        ctx.setLineDash([]);
      }
    }
    const overlay = this.planning && !this.drag?.edits && !["stop","compare"].includes(this.survey?.mode) && this.overlay;
    if (overlay) drawPreview(this,overlay,false);
    const comparing = this.planning && this.survey?.mode === "compare";
    const highlighted = comparing ? [] : shape.segments.map(({a,b,ctrl,edge,key}) => {
      const p = this.worldToMapPx(...a), q = this.worldToMapPx(...b);
      const c = ctrl && this.worldToMapPx(...ctrl);
      return {x1:p.px,y1:p.py,x2:q.px,y2:q.py,cx:c?.px,cy:c?.py,has_ctrl:!!ctrl,key,
        length_m:Math.hypot(b[0]-a[0],b[1]-a[1]),blocked:edge.blocked};
    });
    for (const e of highlighted) this._edge(e,"#102737",7);
    for (const e of highlighted) {
      const dim = this.planning && this.section && e.key !== this.section;
      this._edge(e,e.blocked ? "#fa5869" : dim ? "#55a99a" : "#3ae5ac",dim ? 2 : 4,"#f8fffb");
    }
    if (this.layers.trace && !this.planning && this.trace.length > 1) {
      ctx.beginPath();
      ctx.moveTo(this.trace[0].px, this.trace[0].py);
      for (const p of this.trace) ctx.lineTo(p.px, p.py);
      ctx.lineWidth = 2.4/s;
      ctx.strokeStyle = "#ffb665";
      ctx.stroke();
    }
    const editing = this.planning && !this.survey?.captures && this.mode !== "pick";
    const picking = this.planning && !this.survey?.captures && this.mode === "pick";
    const exits = new Set();
    if (picking && this.activeNode != null) {
      for (const e of bundle.edges) if (e.u === this.activeNode) {
        exits.add(e.v);
        this._edge(e,e.blocked ? "#fa5869" : "#ffc357",3,"#fff");
      }
    }
    for (const original of bundle.nodes) {
      const xy = edits.nodes?.[original.id];
      if (this.planning && xy && this.layers.graph) {
        ctx.beginPath();
        ctx.arc(original.px,original.py,4/s,0,Math.PI*2);
        ctx.fillStyle = "#12283b";
        ctx.fill();
        ctx.strokeStyle = "#93bfd5";
        ctx.lineWidth = 1.5/s;
        ctx.stroke();
        if (this.hover===original)
          this._label("公共 "+original.id,original.px+6/s,original.py+14/s,"#b0d9ed");
      }
      const n = xy ? {...original,...this.worldToMapPx(...xy)} : original;
      const chosen = selected.includes(n.id), active = this.hover === original;
      if (picking && (n.id===this.activeNode || exits.has(n.id))) {
        ctx.beginPath();
        ctx.arc(n.px,n.py,(n.id===this.activeNode ? 10 : 7)/s,0,Math.PI*2);
        ctx.strokeStyle = n.id===this.activeNode ? "#fff" : "#ffc357";
        ctx.lineWidth = 2/s;
        ctx.stroke();
      } else if (!this.layers.graph && !chosen && !ids.includes(n.id)) continue;
      ctx.beginPath();
      ctx.arc(n.px,n.py,(active ? 6.5 : chosen ? 4.7 : n.traffic_light ? 4.1 : 3.2)/s,0,Math.PI*2);
      ctx.fillStyle = active ? "white" : chosen ? "#42edb0" : "#12283b";
      ctx.fill();
      ctx.strokeStyle = n.in_blocked_cell ? "#fb7185" : n.traffic_light ? "#facc6b" : chosen ? "#072c29" : "#b0d9ed";
      ctx.lineWidth = (n.traffic_light ? 2.1 : 1.5)/s;
      ctx.stroke();
      if (active || exits.has(n.id) || (picking && n.id===this.activeNode) || this.layers.labels || (chosen && !editing && elIsCustom())) {
        this._label(String(n.id),n.px+5/s,n.py-6/s,active ? "#fff" : chosen ? "#88fcd8" : "#d6e6f3");
      }
    }
    if (picking && this.hover?.id != null) {
      const n = this.hover;
      const xy = edits.nodes?.[n.id] || [n.x_m,n.y_m];
      const pos = this.worldToMapPx(...xy);
      const tip = n.id+"  ("+xy[0].toFixed(3)+", "+xy[1].toFixed(3)+") m  → "+this.exits(n.id);
      const x = Math.max(8,Math.min(pos.px*s+this.offsetX,w-tip.length*8-12));
      const y = pos.py*s+this.offsetY;
      this._label(tip,(x-this.offsetX)/s,(y+(y<50 ? 32 : -28)-this.offsetY)/s,"#ffe4a2");
    }
    if (overlay) drawPreview(this,overlay,true);
    if (editing) {
      if (this.mode === "edit") {
        ctx.strokeStyle = "#f1bc70";
        ctx.lineWidth = 1.25/s;
        ctx.setLineDash([4/s,3/s]);
        for (const e of highlighted) if (e.has_ctrl && (!this.section || e.key === this.section)) {
          ctx.beginPath();
          ctx.moveTo(e.x1,e.y1); ctx.lineTo(e.cx,e.cy); ctx.lineTo(e.x2,e.y2);
          ctx.stroke();
        }
        ctx.setLineDash([]);
      }
      const focus = this.drag?.handle || this.hover || this.selected;
      for (const [key,handle] of shape.handles) {
        const control = handle.type === "ctrl";
        if (this.mode === "via" && control) continue;
        const {px,py} = this.worldToMapPx(...handle.xy);
        const active = key === focus;
        const size = (active ? 6 : 4.5)/s;
        ctx.beginPath();
        if (control) ctx.rect(px-size,py-size,2*size,2*size);
        else ctx.arc(px,py,size,0,Math.PI*2);
        ctx.fillStyle = control ? "#f4b350" : handle.type === "via" ? "#f68fb9" : "#42edb0";
        ctx.fill();
        ctx.strokeStyle = active ? "white" : "#072c29";
        ctx.lineWidth = (active ? 2.5 : 1.5)/s;
        ctx.stroke();
        if (active && !this.layers.labels) {
          const right = this.offsetX + px*s + 145 < w;
          const below = this.offsetY + py*s > h/2;
          this._label(handle.label, px+(right ? 10 : -10)/s, py+(below ? 20 : -12)/s,
            "#fff", right ? "left" : "right");
        }
      }
    }
    if (this.layers.graph && !editing && !overlay) for (const start of bundle.starts || []) {
      const n = this.nodes.get(start.node);
      ctx.beginPath();
      ctx.arc(n.px,n.py,8/s,0,Math.PI*2);
      ctx.strokeStyle = "#76c5ff";
      ctx.lineWidth = 1.6/s;
      ctx.stroke();
      this._label(start.node+" → "+start.toward,n.px-11/s,n.py+(start.node === 278 ? 16 : 5)/s,"#9bd9ff","right");
    }
    if (this.layers.trace && !this.planning && this.peak) {
      const {px, py} = this.peak;
      ctx.beginPath();
      ctx.arc(px, py, 6/s, 0, Math.PI*2);
      ctx.lineWidth = 4/s;
      ctx.strokeStyle = "#081827";
      ctx.stroke();
      ctx.lineWidth = 2/s;
      ctx.strokeStyle = "#ff9aad";
      ctx.stroke();
      this._label("峰值", px-9/s, py+16/s, "#ffafbd", "right");
    }
    if (this.planning) this.survey?.draw();
    this._drawTrafficCheckpoints();
    const p = this.planning ? this.planPose : this.posePreview;
    if (p?.source === "amcl" || p?.synthetic) {
      const live = !p.synthetic;
      ctx.save();
      ctx.translate(p.px,p.py);
      ctx.rotate(-p.yaw_rad);
      ctx.scale(1/s,1/s);
      ctx.beginPath();
      ctx.moveTo(14,0); ctx.lineTo(-9,-8); ctx.lineTo(-5,0); ctx.lineTo(-9,8); ctx.closePath();
      ctx.fillStyle = live ? "#3addff" : "#f9b44b";
      ctx.strokeStyle = "#081827";
      ctx.lineWidth = 2;
      ctx.fill(); ctx.stroke();
      ctx.restore();
      this._label(live ? p.number+(this.planning ? " 号实车" : " 号车") : "模拟",p.px+13/s,p.py+5/s,live ? "#78eaff" : "#f9b44b");
    }
    if (this.poseArrow && !this.planning) {
      const [a,b] = this.poseArrow.map(xy => this.worldToMapPx(...xy));
      const dx = b.px-a.px, dy = b.py-a.py, len = Math.hypot(dx,dy)*s;
      ctx.save();
      ctx.translate(a.px,a.py); ctx.rotate(Math.atan2(dy,dx)); ctx.scale(1/s,1/s);
      ctx.strokeStyle = "#ffbf52"; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.arc(0,0,6,0,Math.PI*2);
      ctx.moveTo(0,0); ctx.lineTo(len,0); ctx.lineTo(len-10,-6);
      ctx.moveTo(len,0); ctx.lineTo(len-10,6); ctx.stroke();
      ctx.restore();
    }
  }

  _drawTrafficCheckpoints() {
    const opts = this.trafficCheckpointOpts;
    if (!opts?.show || !this.trafficCheckpoints?.length) return;
    const ctx = this.ctx, s = this.scale;
    const routeEdges = opts.routeEdges;
    const colorMap = { red: "#fb7185", yellow: "#facc15", green: "#34d399", unknown: "#f59e0b" };
    for (const cp of this.trafficCheckpoints) {
      if (!cp.waypoint_xy || !cp.stop_xy || !cp.line_p1 || !cp.line_p2) continue;
      const onRoute = !routeEdges?.size || routeEdges.has(cp.key);
      if (!onRoute && !opts.showAll && opts.highlightKey !== cp.key && opts.pickKey !== cp.key) continue;
      const active = opts.highlightKey === cp.key || opts.pickKey === cp.key || this.hoverCheckpoint === cp.key || this.drag?.checkpoint === cp.key;
      const dragging = this.drag?.checkpoint === cp.key;
      const lamp = opts.liveLamps?.[cp.axis] || cp.live_color || "unknown";
      const color = !cp.enabled ? "#64748b" : (colorMap[lamp] || "#f59e0b");
      const p1 = this.worldToMapPx(...cp.line_p1);
      const p2 = this.worldToMapPx(...cp.line_p2);
      const sp = this.worldToMapPx(...cp.stop_xy);
      const wp = this.worldToMapPx(...cp.waypoint_xy);
      const op = cp.observe_xy ? this.worldToMapPx(...cp.observe_xy) : null;

      ctx.save();
      ctx.globalAlpha = !cp.enabled ? 0.45 : onRoute || active ? 0.96 : 0.42;
      if (op) {
        ctx.beginPath();
        ctx.moveTo(op.px, op.py);
        ctx.lineTo(sp.px, sp.py);
        ctx.strokeStyle = color;
        ctx.lineWidth = (active ? 2.4 : 1.6) / s;
        ctx.setLineDash([4 / s, 3 / s]);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      ctx.beginPath();
      ctx.moveTo(sp.px, sp.py);
      ctx.lineTo(wp.px, wp.py);
      ctx.strokeStyle = "rgba(255,255,255,0.35)";
      ctx.lineWidth = 1.2 / s;
      ctx.stroke();

      // Draw vehicle body & front-bumper ghost (FRONT=0.22m, REAR=0.10m, HALF_W=0.085m)
      if (active || (this.planning && onRoute && cp.enabled)) {
        const yaw = Number.isFinite(cp.stop_yaw) ? cp.stop_yaw : (cp.yaw || 0);
        const cy = Math.cos(yaw), sy = Math.sin(yaw);
        const [bx, by] = cp.stop_xy;
        const corner = (fwd, lat) => this.worldToMapPx(bx + fwd * cy - lat * sy, by + fwd * sy + lat * cy);
        const fl = corner(0.22, 0.085), fr = corner(0.22, -0.085);
        const rr = corner(-0.10, -0.085), rl = corner(-0.10, 0.085);
        const nose = corner(0.22, 0);
        ctx.beginPath();
        ctx.moveTo(fl.px, fl.py); ctx.lineTo(fr.px, fr.py);
        ctx.lineTo(rr.px, rr.py); ctx.lineTo(rl.px, rl.py); ctx.closePath();
        ctx.fillStyle = dragging ? "rgba(255, 226, 118, 0.22)" : "rgba(255, 226, 118, 0.11)";
        ctx.fill();
        ctx.strokeStyle = active ? "rgba(255, 226, 118, 0.85)" : "rgba(255, 226, 118, 0.45)";
        ctx.lineWidth = (active ? 1.6 : 1.1) / s;
        ctx.setLineDash([3 / s, 2.5 / s]);
        ctx.stroke();
        ctx.setLineDash([]);
        // Bright front bumper edge
        ctx.beginPath();
        ctx.moveTo(fl.px, fl.py); ctx.lineTo(fr.px, fr.py);
        ctx.strokeStyle = "#ffe276";
        ctx.lineWidth = (active ? 2.8 : 2.0) / s;
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(nose.px, nose.py, (active ? 3.0 : 2.2) / s, 0, Math.PI * 2);
        ctx.fillStyle = "#ffe276";
        ctx.fill();
      }

      ctx.beginPath();
      ctx.moveTo(p1.px, p1.py);
      ctx.lineTo(p2.px, p2.py);
      ctx.strokeStyle = "#081827";
      ctx.lineWidth = (active ? 6.8 : 5.2) / s;
      ctx.lineCap = "round";
      ctx.stroke();
      ctx.strokeStyle = color;
      ctx.lineWidth = (active ? 4.4 : 3.2) / s;
      ctx.stroke();

      // Draggable circular handle at stop_xy
      if (active) {
        ctx.beginPath();
        ctx.arc(sp.px, sp.py, (dragging ? 9.5 : 8.0) / s, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(255,255,255,0.75)";
        ctx.lineWidth = 1.6 / s;
        ctx.stroke();
      }
      ctx.beginPath();
      ctx.arc(sp.px, sp.py, (active ? 5.2 : 3.8) / s, 0, Math.PI * 2);
      ctx.fillStyle = active ? "#ffffff" : color;
      ctx.fill();
      ctx.strokeStyle = "#081827";
      ctx.lineWidth = 1.4 / s;
      ctx.stroke();

      const cm = Math.round((cp.stop_m ?? 0.27) * 100);
      const sign = cm > 0 ? "+" : "";
      this._label(`${cp.waypoint} 停线 ${sign}${cm}cm`, sp.px + 8 / s, sp.py - 7 / s, active ? "#ffffff" : color);
      ctx.restore();
    }
  }
}

function elIsCustom() {
  return document.getElementById("route-preset").value === "";
}
