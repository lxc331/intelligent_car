import { line } from "./vehicle_overlay.js";
import { world } from "./ackermann.js";

export const lateral = m => Math.abs(m) < 0.0005 ? "居中" :
  (m > 0 ? "左 " : "右 ") + (Math.abs(m)*100).toFixed(1) + " cm";

// Align runs by distance along each directed road, so splitting or lengthening a
// bend cannot shift all later records. Never reassign the logged lateral error.
export function alignRun(run, history, points, sections, model) {
  const {indices,station_m} = history;
  const frames = run.samples.map(([index,x,y,yaw,error]) => {
    const j = indices.findIndex(i=>i>index)-1;
    const t = (station_m[index]-station_m[indices[j]]) /
      (station_m[indices[j+1]]-station_m[indices[j]]);
    const {start,end} = sections[j];
    const s = points[start].s + t*(points[end].s-points[start].s);
    const p = {index,x,y,yaw,error,s,k:0};
    // No actual steering angle was logged. Only infer rigid points from AMCL.
    const d = model.rear_axle_to_base_link;
    p.frontCorner = world(p,model.rear_axle_to_front-d,-model.body_width/2);
    p.leftRear = world(p,-d,model.rear_outer_width/2);
    return p;
  });
  const paths = list => line(list.map(p=>[p.x,p.y]));
  const review = run.vehicle_id === "wheeltec-01" ? [[37,72],[118,142]] : [[37,72]];
  const issues = review.map(([a,b])=>paths(frames.filter(p=>p.index>=a && p.index<=b)));
  const corners = line(frames.filter(p=>p.index>=37 && p.index<=72).map(p=>p.frontCorner));
  const rear = line(frames.filter(p=>p.index>=118 && p.index<=150).map(p=>p.leftRear));
  return {run,frames,line:paths(frames),issues,corners,rear};
}

// Same signed lateral convention as AckermannPurePursuit (left positive).
export function atStation(log, points, point) {
  const total = points.at(-1).s;
  const delta = p => Math.min(Math.abs(p.s-point.s), total-Math.abs(p.s-point.s));
  const p = log.frames.reduce((best,r)=>delta(r)<delta(best) ? r : best);
  let best = Infinity, projection, draft;
  for (let i=1; i<points.length; i++) {
    const a = points[i-1], b = points[i];
    if (delta(a)>0.40) continue;
    const dx = b.x-a.x, dy = b.y-a.y, length = Math.hypot(dx,dy);
    if (length < 1e-8) continue;
    const t = Math.max(0,Math.min(1,((p.x-a.x)*dx+(p.y-a.y)*dy)/length**2));
    const x = a.x+t*dx, y = a.y+t*dy, distance = Math.hypot(x-p.x,y-p.y);
    if (distance < best) {
      projection = [x,y];
      best = distance;
      draft = ((p.y-a.y)*dx-(p.x-a.x)*dy)/length;
    }
  }
  return {...p,projection,draft};
}

export function recordText({run}, record, edited, tyres) {
  const {index,error,draft} = record;
  const {vx,wz,n} = run.first_turn;
  let text = "AMCL · 当圈横偏 " + lateral(error);
  if (edited) text += " · 距草稿 " + lateral(draft);
  if (index >= 30 && index <= 79) {
    text += "\n首弯里程计 R ≈ " + (vx/wz*100).toFixed(1) + " cm · " + n + " 帧";
    if (tyres && index >= 37 && index <= 72) text += "\n首弯复核 · 右前车角推算轨迹";
  } else if (tyres && index >= 118 && index <= 150) {
    text += "\n出弯复核 · 左后轮外缘推算轨迹";
  }
  return text;
}
