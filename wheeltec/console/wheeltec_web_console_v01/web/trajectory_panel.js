import { geometry, hasEdits } from "./route_geometry.js";
import { deg, reference, footprint } from "./ackermann.js";
import { pathsFor, basePaths, line } from "./vehicle_overlay.js";
import { alignRun, atStation, lateral, recordText } from "./trajectory_history.js";

const el = id => document.getElementById("traj-" + id);
const pressed = (id,value) => el(id).setAttribute("aria-pressed",String(value));
const fmt = m => (m*100).toFixed(1) + " cm";
const radius = k => Math.abs(k) < 1e-5 ? "直线" : "R " + fmt(1/Math.abs(k));
const degrees = a => Math.abs(deg(a)).toFixed(1) + "°";
const label = key => key.replace(":"," → ");
const sticker = vid => Number(vid.slice(-2)) + " 号";
const jointRadius = m => m.kingpin_half_track + m.wheelbase/Math.tan(m.joint_limit);

function warning(p,model,limit) {
  if (Math.abs(p.delta) >= Math.PI/2) return "当前切向无法前进跟随";
  if (Math.abs(p.k) > 1/limit + 1e-5) return "所需半径小于控制器下限 " + fmt(limit);
  if (Math.abs(p.k) > 1/jointRadius(model)) return "内轮需求超出原厂关节参考角";
  return "";
}

function criticalPoints(points,model,limit) {
  const items = [];
  let previous;
  for (const p of points) {
    if (!warning(p,model,limit)) continue;
    if (!previous || p.s-previous.s > .04 || previous.key !== p.key) items.push(p);
    else if (Math.abs(p.delta)>Math.abs(items.at(-1).delta)) items[items.length-1] = p;
    previous = p;
  }
  return items;
}

export class TrajectoryPanel {
  constructor(viewer, post, vehicle) {
    this.viewer = viewer;
    this.post = post;
    this.vehicle = vehicle;
    this.revision = 0;
    this.enabled = this.predict = this.follow = false;
    el("toggle").onclick = () => {
      this.enabled = !this.enabled;
      pressed("toggle",this.enabled);
      el("panel").hidden = !this.enabled;
      viewer.canvas.closest(".view-spatial").classList.toggle("previewing",this.enabled);
      if (this.enabled) {
        const adv = el("panel").closest("details");
        if (adv) adv.open = true;
        el("panel").scrollIntoView({block:"start"});
      }
      this.refresh();
    };
    for (const id of ["ideal","predict"]) el(id).onclick = () => {
      this.predict = id === "predict";
      pressed("predict",this.predict);
      pressed("ideal",!this.predict);
      this.refresh();
    };
    el("bend").onchange = () => this.refresh();
    el("before").onchange = () => this.baseline();
    el("progress").oninput = () => this.position(el("progress").valueAsNumber,true);
    el("prev").onclick = () => this.position(this.index-1,true);
    el("next").onclick = () => this.position(this.index+1,true);
    el("section").onchange = () => this.jump(el("section").value);
    el("first").onclick = () => this.jump("123:271",0.62);
    el("second").onclick = () => this.jump("257:278",0.95);
    el("critical").onclick = () => this.zoom(this.nextCritical.index);
    el("locate").onclick = () => {
      this.setFollow(!this.follow);
      if (this.follow) this.zoom(this.index);
    };
    document.getElementById("btn-reset-map").addEventListener("click",()=>this.setFollow(false));
    viewer.canvas.addEventListener("pointerdown",()=>this.setFollow(false));
    for (const id of ["samples","original","tyres","sweep","road"]) {
      el(id).onchange = () => this.position(this.index);
    }
    el("history").onchange = () => this.loadRun();
    this.widths = {};
    for (const axle of ["front","rear"]) {
      const input = el(axle);
      input.onchange = () => {
        const width = input.valueAsNumber/1000;
        if (width >= this.traj.model[axle+"_track"] && width < 1) this.widths[axle+"_outer_width"] = width;
        this.prepare(this.traj);
        if (this.history) this.listRuns();
      };
      input.onkeydown = e => { if (e.key === "Enter") input.blur(); };
    }
    el("reset").onclick = () => {
      this.widths = {};
      this.prepare(this.traj);
      if (this.history) this.listRuns();
    };
  }

  setFollow(follow) {
    this.follow = follow;
    pressed("locate",follow);
  }

  setPlan(plan,error="") {
    this.plan = plan;
    this.error = error;
    this.refresh();
  }

  async baseline() {
    const {viewer,plan} = this, overlay = viewer.overlay;
    const output = el("baseline");
    output.textContent = "";
    if (!overlay) return;
    overlay.before = null;
    viewer.render();
    if (el("before-row").hidden || !el("before").checked) return;
    output.textContent = "正在计算原线预测…";
    try {
      const {status,body} = await this.post("/api/routes/preview",{
        network_id:plan.network_id,nodes:plan.nodes,trajectory:{vehicle_id:this.vehicle(),predict:true,bend_assist:false}
      });
      if (viewer.overlay!==overlay || !el("before").checked) return;
      if (status!==200 || !body.trajectory) throw Error(body.reason || "原线预测不可用");
      const {prediction,status:result} = body.trajectory;
      overlay.before = line(prediction.map(([,x,y])=>[x,y]));
      output.textContent = ["complete","GOAL_REACHED"].includes(result) ? "原线预测完成 · 无补偿" :
        "原线预测中止 · "+result;
      viewer.render();
    } catch (err) {
      if (viewer.overlay===overlay && el("before").checked) output.textContent = err.message;
    }
  }

  bendOption(reason,version=5) {
    el("bend").disabled = !!reason;
    if (reason) el("bend").checked = false;
    el("bend-label").textContent = "弯道补偿 v"+(version || 5)+(reason ? " · "+reason : "");
  }

  async refresh() {
    const revision = ++this.revision;
    const {plan,viewer,enabled} = this;
    viewer.overlay = null;
    viewer.render();
    el("dock").hidden = el("data").hidden = true;
    el("stop").hidden = true;
    if (!enabled) return;
    const vid = this.vehicle();
    el("car").textContent = "离线 · 车贴 " + sticker(vid);
    el("status").textContent = plan ? "正在计算…" : this.error ?
      this.error+"。请调整该段端点、控制点或恢复当前路段。" : "等待有效路线";
    if (!plan) this.bendOption("需有效路线和控制预测");
    if (!plan) return;
    if (!this.predict) this.bendOption("切换至控制预测后可用");
    try {
      const options = {vehicle_id:vid,predict:this.predict,bend_assist:el("bend").checked};
      const {status,body} = await this.post("/api/routes/preview", {
        network_id:plan.network_id,nodes:plan.nodes,edits:plan.edits,trajectory:options,
      });
      if (revision !== this.revision) return;
      if (status !== 200 || !body.trajectory) throw new Error(body.reason || "请更新 8780 预览服务");
      this.prepare(body.trajectory);
      if (!this.history) {
        const res = await fetch("/small_loop_history.json");
        if (!res.ok) throw new Error("历史轨迹文件不可用");
        this.history = await res.json();
      }
      if (revision === this.revision) this.listRuns();
    } catch (err) {
      if (revision === this.revision) el("status").textContent += "\n"+err.message+"，请检查路线或重试";
    }
  }

  prepare(traj) {
    this.traj = traj;
    const {samples,status,prediction,bend_revision,anchors,min_radius} = traj;
    const model = {...traj.model,...this.widths};
    for (const axle of ["front","rear"]) el(axle).value = (model[axle+"_outer_width"]*1000).toFixed(2);
    el("reset").disabled = !Object.keys(this.widths).length;
    const {viewer,plan} = this;
    const publicRoute = geometry(viewer.nodes,viewer.edges,plan.nodes);
    const {points,sections} = reference(viewer.draft.segments,samples,model,plan.closed);
    const predicted = prediction.map(([index,x,y,yaw,k,error])=>({index,x,y,yaw,k,error}));
    const frames = this.predict ? predicted : points;
    this.completedLoop = status === "complete";
    this.maxError = predicted.reduce((m,p)=>Math.max(m,Math.abs(p.error)),0);
    this.critical = criticalPoints(points,model,min_radius);
    this.sections = sections;
    this.minRadius = min_radius;
    this.predicted = predicted;
    viewer.overlay = {base:basePaths(publicRoute.segments),paths:pathsFor(frames,model),points,model};
    el("data").hidden = el("dock").hidden = false;
    el("section").replaceChildren(...sections.map(s=>new Option(label(s.key),s.key)));
    el("progress").max = points.length-1;
    el("first").disabled = !sections.some(s=>s.key==="123:271");
    el("second").disabled = !sections.some(s=>s.key==="257:278");
    el("jumps").hidden = el("first").disabled && el("second").disabled;
    this.bendOption(
      !bend_revision ? "当前路网缺少补偿配置，需匹配的路网版本" :
      traj.bend_available===false ? "没有匹配弯道，需包含未微调的配置弯段" :
      !this.predict ? "切换至控制预测后可用" : "",bend_revision);
    if (el("bend").checked && anchors.length) el("bend-label").textContent += " · "+anchors.join("、");
    el("before-row").hidden = !this.predict || !hasEdits(plan.edits);
    let summary = "定位点沿线 · 后轴无侧滑";
    if (this.predict) {
      const stop = traj.stop || {};
      const reasons = {blocked:"旧版预览服务跳过受限路线，请更新离线服务",
        GOAL_REACHED:"进入终点容差",complete:"闭环完成",
        OFF_TRACK_STOP:"偏离路线 "+(stop.cte_m!=null ? fmt(stop.cte_m) : "")+"，请增大弯道半径",
        HEADING_ERROR_STOP:"目标角超限 "+(stop.heading_err_deg ?? "")+"°，请减小接缝转角",
        incomplete:"达到预测步数上限，请检查折返或重复路段"};
      summary = "离线预测 · "+(reasons[status] || status);
      if (!["complete","GOAL_REACHED","blocked"].includes(status)) {
        const index = stop.nearest_idx ?? predicted.at(-1)?.index ?? 0;
        if (points[index]) {
          summary += "\n中止于 "+label(points[index].key)+" · 采样 "+index;
          el("stop").hidden = false;
          el("stop").onclick = ()=>this.zoom(index);
        }
      }
    }
    if (plan.blocked.length) summary += "\n禁止装载 · "+plan.blocked.join("，")+
      "\n请检查弯道、接缝和道路边界，或恢复问题路段";
    el("status").textContent = summary;
    el("geometry").textContent = (el("reset").disabled ? "原厂模型" : "本页临时外宽") +
      " · 轴距 " + (model.wheelbase*1000).toFixed(2) + " mm" +
      "\n手测车身 " + fmt(model.body_length) + " × " + fmt(model.body_width) +
      "\n后轴至定位 " + fmt(model.rear_axle_to_base_link) + " · 至雷达 " + fmt(model.rear_axle_to_base_link+model.base_to_laser) +
      "\n原厂内轮 " + degrees(model.joint_limit) + " 对应后轴 R ≈ " + fmt(jointRadius(model)) +
      "\n25 cm 直道居中 · 前轮单侧约 " + ((.25-model.front_outer_width)*50).toFixed(2) + " cm";
    const section = sections.find(s=>s.key===this.cursor?.key);
    if (viewer.section && !section) this.focusSection(viewer.section);
    else this.position(section ? this.indexAt(section,this.cursor.ratio) : 0);
    this.baseline();
  }

  listRuns() {
    const {history,plan} = this;
    const same = history.compatible.includes(plan.network_id) &&
      history.nodes.join() === plan.nodes.join();
    const select = el("history"), old = select.value;
    select.disabled = !same;
    select.replaceChildren(new Option(same ? "不叠加实跑" : "仅有原小圈记录",""));
    if (!same) return;
    for (const run of history.runs) {
      const version = run.revision ? "弯道 v"+run.revision : "原始";
      select.add(new Option("车贴 "+sticker(run.vehicle_id)+" · "+version,run.revision));
    }
    select.value = old;
    this.loadRun();
  }

  loadRun() {
    const {overlay} = this.viewer;
    if (!overlay) return;
    const run = this.history.runs[el("history").value];
    overlay.log = run ? alignRun(run,this.history,overlay.points,this.sections,overlay.model) : null;
    this.position(this.index);
  }

  indexAt({start,end},ratio) {
    const points = this.viewer.overlay.points;
    const s = points[start].s + ratio*(points[end].s-points[start].s);
    let i = start;
    while (i<end && points[i+1].s-s < s-points[i].s) i++;
    return i;
  }

  focusSection(key) {
    if (!key || !this.viewer.overlay) return;
    const section = this.sections.find(s=>s.key===key);
    if (section) this.position(this.indexAt(section,0.5));
  }

  jump(key,ratio=0) {
    const section = this.sections.find(s=>s.key===key);
    if (section) this.zoom(this.indexAt(section,ratio));
  }

  zoom(index) {
    this.setFollow(true);
    this.position(index);
    const {point,points} = this.viewer.overlay;
    const {x,y} = point || points[index];
    this.viewer.focusPoints([[x-.24,y-.24],[x+.24,y+.24]]);
  }

  position(index,advance=false) {
    const {viewer,predicted,predict} = this;
    const o = viewer.overlay;
    if (!o) return;
    const {points,model,log} = o;
    const p = points[index];
    if (!p) return;
    const section = this.sections.find(s=>s.start<=index && s.end>index) || this.sections.at(-1);
    this.index = index;
    this.cursor = {key:section.key,ratio:(p.s-points[section.start].s)/(points[section.end].s-points[section.start].s)};
    const distance = p.s.toFixed(2) + " m";
    el("distance").textContent = distance;
    el("progress").value = index;
    el("progress").setAttribute("aria-valuetext",label(p.key)+" · "+distance);
    el("section").value = section.key;
    el("prev").disabled = index===0;
    el("next").disabled = index===points.length-1;
    const layers = {predict,road:el("road").value};
    for (const id of ["samples","original","tyres","sweep"]) layers[id] = el(id).checked;
    o.layers = layers;
    // Only a completed loop has a repeated endpoint. Never extrapolate after a stop.
    const closing = this.completedLoop && index === points.length-1;
    o.point = !predict ? p : closing ? predicted.at(-1) : predicted.find(r=>r.index>=index);
    el("curve").textContent = "采样 " + index + " · κ " + p.curve.toFixed(2) + " m⁻¹ · " + radius(p.curve);
    el("axle").textContent = "后轴需求 " + radius(p.k) +
      (Math.abs(p.join) > .001 ? " · 接缝 " + degrees(p.join) : "");
    if (o.point) {
      const turns = footprint(o.point,model).wheels.slice(0,2).map(w=>Math.abs(w.turn));
      el("angles").textContent = (predict ? "预测" : "所需") + "内 / 外轮 " +
        degrees(Math.max(...turns)) + " / " + degrees(Math.min(...turns));
    } else el("angles").textContent = "";
    el("forecast").textContent = !predict ? "" : o.point ?
      (closing ? "末帧横偏 " : "预测横偏 ") + lateral(o.point.error) + " · 峰值 " + fmt(this.maxError) :
      "此处无预测轨迹";
    el("risk").textContent = warning(p,model,this.minRadius);
    this.nextCritical = this.critical.find(r=>r.index>index) || this.critical[0];
    el("critical").hidden = !this.nextCritical;
    if (this.nextCritical) el("critical").textContent = "转向风险 " + this.critical.length + " 处 · 下一处 " + label(this.nextCritical.key);
    o.record = log && atStation(log,points,p);
    el("record").textContent = log ? recordText(log,o.record,hasEdits(this.plan.edits),layers.tyres) : "";
    if (advance && this.follow) viewer.centerOn(o.point || p);
    else viewer.render();
  }
}
