import { footprint, deg } from "./ackermann.js";
import { pathsFor, sweepHull } from "./vehicle_overlay.js";
import { xy, cm, gap, between } from "./survey_geometry.js";
import { analysisRoute } from "./analysis_route.js";
import { sides } from "./road_marks.js";

const el=id=>document.getElementById("compare-"+id);
const colors=["#ffad73","#62deff"];
const names=["A","B"];
const groups=[[],["123:271","271:250"],["250:257","257:278"],["278:296"]];
const wheels=["车身","左前轮","右前轮","左后轮","右后轮"];
const edges=poly=>poly.map((p,i)=>[p,poly[(i+1)%poly.length]]);
function bounds(poly) {
  const xs=poly.map(p=>p[0]),ys=poly.map(p=>p[1]);
  return {l:Math.min(...xs),r:Math.max(...xs),b:Math.min(...ys),t:Math.max(...ys)};
}
function contains(poly,p) {
  let neg=false,pos=false;
  for (const [a,b] of edges(poly)) {
    const cross=(b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]);
    if (cross<0) neg=true;
    if (cross>0) pos=true;
  }
  return !(neg&&pos);
}

// Use the full band, including its end caps, and all five swept polygons.
function nearestBoundary(frames,model,marks) {
  const bands=marks.filter(m=>m.type==="edge"&&m.source==="measured").map(m=>{
    const [[a,b],[c,d]]=sides(m);
    const band=[a,b,d,c];
    return {band,box:bounds(band),lines:edges(band)};
  });
  if (!bands.length) return;
  let best,previous;
  for (const frame of frames) {
    const car=footprint(frame,model);
    const contours=[car.body,...car.wheels.map(w=>w.outline)];
    for (const [i,outline] of contours.entries()) {
      const hull=sweepHull(outline,previous?.[i]);
      const h=bounds(hull);
      for (const {band,box,lines} of bands) {
        if (best && Math.max(box.l-h.r,h.l-box.r,box.b-h.t,h.b-box.t)>=best.d) continue;
        if (contains(band,hull[0]) || contains(hull,band[0]))
          return {d:0,p:xy(frame),part:wheels[i]};
        for (const [a,b] of edges(hull)) for (const [c,d] of lines) {
          const pair=gap(a,b,c,d);
          if (!best||pair.d<best.d) best={...pair,part:wheels[i]};
          if (best.d===0) return best;
        }
      }
    }
    previous=contours;
  }
  return best;
}

// Same quadratic extremum as RoadNetwork.curve_radius. Keep its map position.
function tightest(segments) {
  let best;
  for (const {a,ctrl:b,b:c,key} of segments) {
    if (!b) continue;
    const x=b[0]-a[0], y=b[1]-a[1], u=c[0]-2*b[0]+a[0], v=c[1]-2*b[1]+a[1];
    const cross=Math.abs(x*v-y*u);
    if (cross<1e-12) continue;
    const t=Math.min(1,Math.max(0,-(x*u+y*v)/(u*u+v*v)));
    const r=2*Math.hypot(x+t*u,y+t*v)**3/cross;
    if (!best||r<best.r) best={r,p:between(between(a,b,t),between(b,c,t),t),key};
  }
  return best;
}

export function compareSection(data,group,marks) {
  const {points,sections,segments,predicted,model,plan}=data;
  const keys=groups[group];
  const index=keys.length?sections.findIndex((_,i)=>keys.every((k,j)=>sections[i+j]?.key===k)):0;
  if (index<0) return {status:"缺少选段"};
  const start=sections[index].start, end=keys.length?sections[index+keys.length-1].end:points.length-1;
  const ref=points.slice(start,end+1);
  const frames=predicted.filter(p=>p.index>=start&&p.index<=end);
  const radius=tightest(segments.filter(s=>!keys.length||keys.includes(s.key)));
  const joint=ref.reduce((a,p)=>Math.abs(p.join)>Math.abs(a.join)?p:a);
  const jump=Math.abs(deg(joint.join));
  const status=plan.trajectory.status;
  const complete=status==="complete"||status==="GOAL_REACHED";
  return {length:points[end].s-points[start].s,ref:ref.map(xy),radius,
    joint:jump>.05?{p:xy(joint),jump,key:joint.key}:null,
    boundary:complete?nearestBoundary(frames,model,marks):null,
    paths:frames.length?pathsFor(frames,model):null,
    status:status==="blocked"?"不可装载，仅参考线":!frames.length?"未预测到该段":
      !complete?"预测提前中止":status==="GOAL_REACHED"?"预测至终点容差":"闭环预测"};
}

export class RouteCompare {
  constructor(planner,marks) {
    this.planner=planner; this.marks=marks;
    this.viewer=planner.viewer;
    this.selectors=[el("a"),el("b")];
    this.revision=0;
    this.selectors.forEach(s=>s.onchange=()=>this.refresh());
    el("part").onchange=()=>this.calculate(true);
    el("focus").onclick=()=>this.focus();
    el("layer").onchange=()=>this.viewer.render();
    el("show").onchange=()=>this.viewer.render();
  }
  options() {
    this.selectors.forEach((s,i)=>{
      const old=s.selectedOptions[0]?.textContent;
      const lib=[...document.getElementById("route-saved").options].filter(o=>o.value!=="");
      s.replaceChildren(new Option("公共原线 · 同节点","public"),new Option("当前编辑草稿","draft"),
        new Option("公共沙盘小圈","loop"),...lib.map(o=>new Option(o.textContent,o.value)));
      const selected=[...s.options].findIndex(o=>o.textContent===old);
      s.selectedIndex=selected<0?i:selected;
    });
  }
  route(value) {
    const p=this.planner;
    if (value==="draft") return p.plan;
    if (value==="public") return p.plan&&{nodes:p.plan.nodes};
    if (value==="loop") return p.bundle.presets[0];
    return p.all[value];
  }
  async refresh(focus=false) {
    this.options();
    const rev=++this.revision;
    this.items=[]; this.data=null; this.marker=null;
    el("stats").replaceChildren();
    el("spot").textContent="";
    el("hint").textContent="正在计算…";
    this.viewer.render();
    const data=await Promise.all(this.selectors.map(async s=>{
      try { return await analysisRoute(this.planner,this.route(s.value)); }
      catch(e) { return {error:e.message}; }
    }));
    if (rev!==this.revision) return;
    this.data=data;
    this.calculate(focus);
  }
  calculate(focus) {
    if (!this.data) return;
    this.marker=null;
    this.items=this.data.map(data=>data.error?{status:data.error}:compareSection(data,+el("part").value,this.marks.items));
    const table=el("stats");
    table.replaceChildren();
    const row=(name,render)=>{
      const label=document.createElement("span"); label.textContent=name; table.append(label);
      this.items.forEach((item,i)=>{
        const [text,point]=item.ref?render(item):["—"];
        const cell=document.createElement(point?"button":"span");
        cell.textContent=text;
        if (point) cell.onclick=()=>{
          this.marker={...point,color:colors[i],label:names[i]+" "+name+" "+text};
          this.viewer.focusPoints([point.p]);
          el("spot").textContent=this.marker.label+" · "+(point.part||point.key.replace(":"," → "));
        };
        table.append(cell);
      });
    };
    row("长度",o=>[cm(o.length)]);
    row("最小半径",o=>o.radius?[cm(o.radius.r),o.radius]:["直线"]);
    row("最大接缝角",o=>o.joint?[o.joint.jump.toFixed(1)+"°",o.joint]:["平顺"]);
    row("实测边界",o=>o.boundary?[cm(o.boundary.d),o.boundary]:["—"]);
    el("spot").textContent="点数值定位最急弯、最大接缝或最小间隙";
    el("hint").textContent="车贴 "+Number(this.planner.vehicle().slice(-2))+" 号 · "+this.items.map((o,i)=>names[i]+" "+o.status).join(" · ")+
      "\n"+(this.items.some(o=>o.boundary)?"仅量到已标实测边界，0 表示预测包络相交或接触。":"无有效实测边界间隙，不判断压线。");
    if (focus) this.focus();
    this.viewer.render();
  }
  focus() {
    this.marker=null;
    el("spot").textContent="点数值定位最急弯、最大接缝或最小间隙";
    this.viewer.focusPoints(this.items.flatMap(o=>o.ref||[]));
  }
  draw(g) {
    const layer=el("layer").value;
    this.items?.forEach(({paths,ref},i)=>{
      if (!ref || (el("show").value!=="both" && +el("show").value!==i)) return;
      const color=colors[i];
      if (paths && layer==="sweep") {
        g.fill(paths.body,color+"36"); g.fill(paths.tyres,color+"68");
      }
      g.stroke(ref,color,2,i?[2,4]:[9,5]);
      if (!paths || layer==="ref") return;
      if (layer==="wheels" || layer==="sweep") {
        paths.wheels.forEach((path,j)=>g.stroke(path,color,1.6,j<2?[]:[4,4]));
      }
      g.stroke(paths.centres,color,2.6);
    });
    if (this.marker) {
      const {p,q,label,color}=this.marker;
      if (q) g.stroke([p,q],color,3);
      g.point(p,color,6); g.label(p,label,color);
    }
  }
}
