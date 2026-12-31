import { distance, xy } from "./survey_geometry.js";
import { line } from "./vehicle_overlay.js";
import { fitTeaching } from "./teaching_fit.js";
import { displayNumbers, onMap, teachingBytes, teachingFrames, validateTeaching } from "./teaching_format.js";

const el = name => document.getElementById("teach-"+name);
const finite = Number.isFinite;
const stamp = () => Math.round(performance.timeOrigin+performance.now());
const encoder = new TextEncoder();
const bytes = item => encoder.encode(JSON.stringify(item)).byteLength + 1;
const color = "#ff68b7";

function storage(action) {
  return new Promise((resolve,reject)=>{
    const open = indexedDB.open("wheeltec.teaching",1);
    open.onupgradeneeded = ()=>open.result.createObjectStore("runs",{keyPath:"id"});
    open.onerror = ()=>reject(open.error);
    open.onsuccess = ()=>{
      const db = open.result;
      const tx = db.transaction("runs",action ? "readwrite" : "readonly");
      const store = tx.objectStore("runs");
      const req = action ? store.add(action) : store.getAll();
      tx.oncomplete = ()=>resolve(req.result);
      tx.onabort = ()=>reject(tx.error);
      db.close();
    };
  });
}

function download(run) {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([JSON.stringify(run)],{type:"application/json"}));
  a.download = "teaching-"+run.vehicle_id+"-"+run.started_ms+".json";
  a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}

function validate(run,planner) {
  validateTeaching(run,planner.survey.meta,planner.bundle.map_meta.extent_xy_m);
}

const roundN = (v, d = 4) => finite(v) ? Math.round(v * 10**d) / 10**d : null;

function sample(car,time_ms,pad=null) {
  const p = car?.pose, odom = car?.sensors?.odom;
  const vx = odom?.vx, wz = odom?.wz;
  const cmd_vx = car?.linear_x, cmd_wz = car?.angular_z;
  const status_age_ms = car?.status_age_ms;
  const valid = !!(car?.connected && !car.simulated && p?.source==="amcl" && p.frame_id==="map" &&
    [p.x,p.y,p.yaw,p.age_ms].every(finite) && p.age_ms>=0 && p.age_ms<2200 && (status_age_ms??0)<2200);
  return {
    time_ms,
    valid,
    x: valid ? roundN(p.x, 5) : null,
    y: valid ? roundN(p.y, 5) : null,
    yaw: valid ? roundN(p.yaw, 5) : null,
    age_ms: valid ? p.age_ms : null,
    nearest_idx: Number.isInteger(car?.nearest_idx) ? car.nearest_idx : null,
    lateral_m: roundN(car?.lateral_m, 4),
    cte_m: roundN(car?.cte_m, 4),
    odom_x: roundN(odom?.x, 5),
    odom_y: roundN(odom?.y, 5),
    odom_yaw: roundN(odom?.yaw, 5),
    vx: roundN(vx, 4),
    wz: roundN(wz, 4),
    odom_fresh: typeof car?.sensors?.raw_fresh === "boolean" ? car.sensors.raw_fresh : null,
    cmd_vx: roundN(cmd_vx, 4),
    cmd_wz: roundN(cmd_wz, 4),
    mode: car?.mode ?? null,
    state: car?.state ?? null,
    reason: car?.reason ?? null,
    front_m: roundN(car?.front_min_m, 4),
    rear_m: roundN(car?.sensors?.rear_min_m, 4),
    scan_count: Number.isInteger(car?.sensors?.scan_count) ? car.sensors.scan_count : null,
    scan_age_ms: finite(car?.sensors?.scan_age_ms) ? car.sensors.scan_age_ms : null,
    voltage_v: roundN(car?.battery_voltage, 3),
    rtt_ms: finite(car?.round_trip_ms) ? car.round_trip_ms : null,
    status_age_ms: finite(status_age_ms) ? status_age_ms : null,
    input: car?.last_input?.source ?? null,
    input_age_ms: finite(car?.last_input?.age_ms) ? car.last_input.age_ms : null,
    pad: pad ? {...pad} : null,
  };
}

function summarizeRun(run) {
  const frames = run.frames || [];
  let validFrames = 0, movingFrames = 0;
  let amclDist = 0, odomDist = null;
  let prevAmcl = null, prevOdom = null;
  let maxLeft = 0, maxRight = 0, maxVx = 0, maxWz = 0;
  let minFront = Infinity, minVolt = Infinity;
  let rttSum = 0, rttCount = 0, maxRtt = 0;
  let startIdx = null, endIdx = null;

  for (const f of frames) {
    if (f.valid) {
      validFrames++;
      if (prevAmcl && f.time_ms - prevAmcl.time_ms <= 1500) {
        const d = Math.hypot(f.x - prevAmcl.x, f.y - prevAmcl.y);
        if (d < 0.35) amclDist += d;
      }
      prevAmcl = f;
    } else {
      prevAmcl = null;
    }
    if (f.odom_fresh!==false && finite(f.odom_x) && finite(f.odom_y)) {
      if (prevOdom && f.time_ms - prevOdom.time_ms <= 1500) {
        const d = Math.hypot(f.odom_x - prevOdom.odom_x, f.odom_y - prevOdom.odom_y);
        if (d < 0.35) odomDist = (odomDist ?? 0) + d;
      }
      prevOdom = f;
    } else prevOdom = null;
    if (Number.isInteger(f.nearest_idx)) {
      if (startIdx === null) startIdx = f.nearest_idx;
      endIdx = f.nearest_idx;
    }
    if (finite(f.lateral_m)) {
      if (f.lateral_m > maxLeft) maxLeft = f.lateral_m;
      if (-f.lateral_m > maxRight) maxRight = -f.lateral_m;
    }
    if (f.odom_fresh!==false && finite(f.vx)) {
      if (Math.abs(f.vx) > 0.005) movingFrames++;
      if (Math.abs(f.vx) > maxVx) maxVx = Math.abs(f.vx);
    }
    if (f.odom_fresh!==false && finite(f.wz) && Math.abs(f.wz) > maxWz) maxWz = Math.abs(f.wz);
    if (finite(f.front_m) && f.front_m < minFront) minFront = f.front_m;
    if (finite(f.voltage_v) && f.voltage_v < minVolt) minVolt = f.voltage_v;
    if (finite(f.rtt_ms)) {
      rttSum += f.rtt_ms;
      rttCount++;
      if (f.rtt_ms > maxRtt) maxRtt = f.rtt_ms;
    }
  }
  const duration_s = frames.length ? roundN((frames.at(-1).time_ms - run.started_ms) / 1000, 2) : 0;
  return {
    duration_s,
    total_frames: frames.length,
    valid_frames: validFrames,
    moving_frames: movingFrames,
    amcl_distance_m: roundN(amclDist, 3),
    odom_distance_m: roundN(odomDist, 3),
    start_idx: startIdx,
    end_idx: endIdx,
    max_left_cm: roundN(maxLeft * 100, 2),
    max_right_cm: roundN(maxRight * 100, 2),
    max_vx_mps: roundN(maxVx, 3),
    max_abs_wz_rps: roundN(maxWz, 3),
    min_front_m: Number.isFinite(minFront) ? roundN(minFront, 3) : null,
    min_voltage_v: Number.isFinite(minVolt) ? roundN(minVolt, 3) : null,
    avg_rtt_ms: rttCount ? Math.round(rttSum / rttCount) : null,
    max_rtt_ms: rttCount ? maxRtt : null,
  };
}

export class Teaching {
  constructor(planner) {
    this.p = planner;
    this.runs = [];
    this.disconnectSince = null;
    el("start").onclick = ()=>this.start();
    el("end").onclick = ()=>this.finish("已结束");
    el("mark").onclick = ()=>this.markCurrent("页面");
    el("download").onclick = ()=>download(this.last);
    el("export").onclick = ()=>download(this.selected);
    el("list").onchange = ()=>this.select(this.runs[el("list").selectedIndex],true);
    el("visible").onchange = ()=>this.p.viewer.render();
    el("focus").onclick = ()=>this.focus(this.selected.frames.filter(f=>f.valid).map(xy));
    el("marks").onchange = ()=>{
      const frame = this.selected.frames[el("marks").value];
      if (frame) this.focus([xy(frame)]);
    };
    el("import").onclick = ()=>el("file").click();
    el("file").onchange = async ()=>{
      const file = el("file").files[0];
      if (!file) return;
      el("file").value = "";
      try {
        if (file.size>teachingBytes) throw Error("文件超过 20 MB");
        const run = JSON.parse(await file.text());
        validate(run,this.p);
        run.id = crypto.randomUUID();
        await this.save(run,true);
      } catch (e) { el("result").textContent = "导入失败 · "+e.message; }
    };
    el("fit").onclick = ()=>this.fit();
    el("dismiss").onclick = ()=>this.reset();
    el("use").onclick = ()=>{
      const c = this.candidate;
      if (c && this.p.plan===c.base && this.p.vehicle()===c.vehicle) this.p.preview(c.saved);
    };
  }

  markCurrent(origin = "页面") {
    if (!this.run || !this.fresh()) return false;
    const tag = el("tags").value;
    const text = el("note").value.trim();
    const defaultLabel = origin === "手柄" ? "手柄X标记 " + (this.run.marks.length + 1) : "标记 " + (this.run.marks.length + 1);
    const note = [tag, text].filter(Boolean).join(" · ") || defaultLabel;
    if (this.frame !== this.run.frames.at(-1)) this.append(this.run.frames,this.frame);
    this.append(this.run.marks,{
      index: this.run.frames.length - 1,
      note: note.slice(0, 60),
      time_ms: stamp(),
      nearest_idx: this.frame.nearest_idx,
      lateral_m: this.frame.lateral_m,
    });
    if (origin !== "手柄") el("note").value = "";
    this.checkSize();
    this.render();
    return true;
  }

  toggleFromGamepad() {
    if (this.run) this.finish("手柄Y结束");
    else this.start();
  }

  async init() {
    try {
      const runs = await storage();
      this.runs.push(...runs.filter(r=>{
        try { validate(r,this.p); } catch { return false; }
        return !this.runs.some(s=>s.id===r.id);
      })
        .sort((a,b)=>b.started_ms-a.started_ms));
    } catch { el("info").textContent = "本机记录库不可用"; }
    this.select(this.runs[0],false);
  }

  fresh() {
    return !!(this.frame?.valid && this.car && this.car.vehicle_id===this.p.vehicle() &&
      stamp()-this.frame.time_ms<Math.min(2200-(this.car.status_age_ms??0),2200-this.frame.age_ms));
  }

  append(items,item) {
    this.recordBytes += bytes(item);
    items.push(item);
  }

  checkSize() {
    // Leave space for the last mark and summary; never export a run the lab cannot import.
    if (this.run.frames.length>=teachingFrames || this.recordBytes>=teachingBytes-8192)
      this.finish("已达单条记录上限");
  }

  update(car,pad=null) {
    if (car?.simulated || !car?.connected || car.network_id!==this.p.network || car.vehicle_id!==this.p.vehicle()) car=null;
    this.car = car;
    const nowMs = stamp();
    this.frame = sample(car,nowMs,pad);
    if (this.frame.valid && !onMap(this.frame.x,this.frame.y,this.p.bundle.map_meta.extent_xy_m))
      this.frame.valid = false;
    if (this.run) {
      if (this.disconnectSince!==null && nowMs-this.disconnectSince>=3500)
        return this.finish("连接持续中断");
      if (car) {
        this.disconnectSince = null;
        if (car.vehicle_id!==this.run.vehicle_id) {
          return this.finish("车辆切换");
        }
        const prev = this.run.frames.at(-1);
        const dt = this.frame.time_ms - prev.time_ms;
        const stateChanged = this.frame.valid !== prev.valid ||
          this.frame.scan_count !== prev.scan_count ||
          this.frame.cmd_vx !== prev.cmd_vx ||
          this.frame.cmd_wz !== prev.cmd_wz;
        if (dt >= 80 || (dt >= 35 && stateChanged)) {
          this.append(this.run.frames,this.frame);
        }
      } else if (this.disconnectSince===null) {
        this.disconnectSince = nowMs;
        // A short interruption may recover; never fit a chord across it.
        this.append(this.run.frames,this.frame);
      }
      this.checkSize();
    }
    this.render();
  }

  render() {
    const run = this.run, ok = this.fresh();
    el("start").disabled = !!run || !ok;
    el("end").disabled = !run;
    el("mark").disabled = !run || !ok;
    el("download").disabled = !this.last;
    if (run) {
      const dur = ((stamp() - run.started_ms) / 1000).toFixed(1);
      const lat = finite(this.frame?.lateral_m)
        ? (this.frame.lateral_m >= 0 ? "左 " : "右 ") + (Math.abs(this.frame.lateral_m) * 100).toFixed(1) + " cm"
        : "—";
      const idxTxt = Number.isInteger(this.frame?.nearest_idx) ? "点#" + this.frame.nearest_idx + " · 偏" + lat : "";
      el("status").textContent = `录制中 ${dur}s · ${run.frames.length} 帧 · ${run.marks.length} 标记` +
        (idxTxt ? " · " + idxTxt : "") +
        (ok ? "" : " · 短暂重读中") +
        (run.marks.length ? " · 最近: " + run.marks.at(-1).note : "");
    } else {
      el("status").textContent = this.message ||
        (ok ? "AMCL 就绪（支持巡航/手柄全程录制，可点开始或按手柄 Y 键）" : "等待实车 AMCL");
    }
  }

  start() {
    if (this.run || !this.fresh()) return;
    this.disconnectSince = null;
    const vehicle_id = this.car.vehicle_id;
    this.run = {
      ...this.p.survey.meta,
      kind: "teaching",
      schema_rev: 2,
      id: crypto.randomUUID(),
      vehicle_id,
      display_number: displayNumbers[vehicle_id],
      route_name: this.car.route_name || "沙盘小圈",
      route_nodes: Array.isArray(this.car.route_nodes) ? [...this.car.route_nodes] : null,
      route_edits: this.car.route_edits ? structuredClone(this.car.route_edits) : {},
      started_ms: this.frame.time_ms,
      frames: [this.frame],
      marks: [],
    };
    this.recordBytes = bytes(this.run);
    this.render();
  }

  finish(reason) {
    if (!this.run) return;
    this.disconnectSince = null;
    const run = this.last = this.run;
    run.ended_ms = stamp();
    run.end_reason = reason;
    run.summary = summarizeRun(run);
    this.run = null;
    const distTxt = finite(run.summary?.odom_distance_m) ? ` · 里程 ${run.summary.odom_distance_m.toFixed(2)}m` : "";
    this.message = `${reason} · ${run.frames.length} 帧${distTxt}`;
    this.render();
    this.save(run,false);
  }

  async save(run,imported) {
    this.runs.unshift(run);
    this.select(run,true);
    let result = "已保存到本机";
    try { await storage(run); }
    catch { result = "本机保存失败，请导出 JSON"; }
    if (!imported && this.last===run) {
      const distTxt = finite(run.summary?.odom_distance_m) ? ` · ${run.summary.odom_distance_m.toFixed(2)}m` : "";
      this.message = `${run.end_reason} · ${run.frames.length} 帧${distTxt} · ${result}`;
      this.render();
    }
    if (this.selected===run) el("result").textContent = result;
  }

  select(run,visible) {
    this.selected = run;
    this.reset();
    el("list").replaceChildren(...this.runs.map(r=>new Option((r.simulated?"模拟 · ":"")+r.display_number+" 号车 · "+
      new Date(r.started_ms).toLocaleString(),r.id)));
    el("count").textContent = this.runs.length+" 条";
    el("visible").checked = visible;
    el("key").hidden = !run;
    for (const id of ["visible","export","fit","focus","list"]) el(id).disabled = !run;
    if (!run) return;
    el("list").value = run.id;
    const path = this.path = new Path2D();
    let prev, count = 0;
    for (const f of run.frames) {
      if (!f.valid) { prev = null; continue; }
      if (!prev || f.time_ms-prev.time_ms>1000 || distance(xy(prev),xy(f))>.22) path.moveTo(f.x,f.y);
      else path.lineTo(f.x,f.y);
      prev=f;
      count++;
    }
    const s = run.summary;
    const extra = s && finite(s.odom_distance_m)
      ? ` · 里程 ${s.odom_distance_m}m · 偏左${s.max_left_cm}/右${s.max_right_cm}cm`
      : "";
    el("info").textContent = count+"/"+run.frames.length+" 有效帧 · "+
      ((run.frames.at(-1).time_ms-run.started_ms)/1000).toFixed(1)+" s · "+run.marks.length+" 处标记"+extra;
    el("marks").hidden = !run.marks.length;
    el("marks").replaceChildren(new Option("选择标记",""),...run.marks.map(m=>new Option(m.note,m.index)));
    this.p.viewer.render();
  }

  focus(points) {
    el("visible").checked = true;
    this.p.trajectory.setFollow(false);
    this.p.viewer.focusPoints(points);
  }

  reset() {
    this.candidate = this.request = null;
    el("result").textContent = "";
    el("dismiss").hidden = el("use").hidden = true;
    this.p.viewer.render();
  }

  async fit() {
    this.reset();
    const p = this.p, base = p.plan, vehicle = p.vehicle(), request = this.request = {};
    el("result").textContent = "正在拟合…";
    try {
      if (!base) throw Error("当前草稿缺少有效路线");
      if (vehicle!==this.selected.vehicle_id) throw Error("请切换到录制车辆再拟合");
      const {edits,changed} = fitTeaching(this.selected,p.viewer.draft.segments,p.edits);
      const {body,status} = await p.post("/api/routes/preview",{network_id:p.network,nodes:base.nodes,
        edits,trajectory:{vehicle_id:vehicle,predict:true,bend_assist:false}});
      if (request!==this.request || base!==p.plan || vehicle!==p.vehicle()) return;
      if (status!==200 || !body.trajectory) throw Error(body.reason || "预测失败");
      const {samples,prediction,status:outcome} = body.trajectory;
      const saved = {nodes:base.nodes,edits,filled:p.filled,scope:vehicle,name:"示教 "+this.selected.started_ms};
      const coords = samples.map(([x,y])=>[x,y]);
      this.candidate = {saved,base,vehicle,path:line(coords),prediction:line(prediction.map(([,x,y])=>[x,y]))};
      const complete = ["complete","GOAL_REACHED"].includes(outcome);
      el("result").textContent = "拟合 "+changed+" 段 · "+(complete?"预测完成":"预测中止 "+outcome)+
        (body.blocked.length?"\n禁止装载 · "+body.blocked.join("，"):"")+"\n"+body.warnings.join("，");
      el("dismiss").hidden = el("use").hidden = false;
      this.focus(coords);
    } catch (e) { if (request===this.request) el("result").textContent = e.message; }
  }

  draw(g) {
    if (this.selected && el("visible").checked) {
      g.stroke(this.path,color,3);
      for (const m of this.selected.marks) {
        const pos = xy(this.selected.frames[m.index]);
        g.point(pos,color);
        const viewer=this.p.viewer, {px,py}=viewer.worldToMapPx(...pos);
        const x=px*viewer.scale+viewer.offsetX, y=py*viewer.scale+viewer.offsetY;
        if (x<0 || x>viewer.w || y<0 || y>viewer.h) continue;
        const text=m.note.length>18 ? m.note.slice(0,17)+"…" : m.note;
        g.label(pos,text,color,Math.min(8,viewer.w-x-14*text.length-6),y<24 ? 20 : -9);
      }
    }
    if (this.candidate) {
      g.stroke(this.candidate.path,"#f7dc63",3,[8,3]);
      g.stroke(this.candidate.prediction,"#91d9ff",2,[2,3]);
    }
  }
}
