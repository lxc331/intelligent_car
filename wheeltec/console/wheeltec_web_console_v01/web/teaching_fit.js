import { between, distance, heading, project, xy } from "./survey_geometry.js";
import { rounded } from "./route_geometry.js";

// Resample each uninterrupted forward pass at 2 cm, then smooth over 8 cm.
function* passes(frames) {
  let prev, remaining=.02, points=[];
  for (const f of [...frames,null]) {
    const usable = f?.valid && f.age_ms<750 && f.odom_fresh!==false && !(f.cmd_vx<0) &&
      Number.isFinite(f.vx) && f.vx>0 && f.vx<=.3;
    const dt = prev && usable ? (f.time_ms-prev.time_ms)/1000 : 0;
    const gap = !usable || !prev || dt<=0 || dt>1 || distance(xy(f),xy(prev))>.035+dt*.32 ||
      Math.cos(f.yaw-prev.yaw)<.8;
    if (gap) {
      if (points.length>=5) yield points.map((p,i)=>{
        if (i<2 || i>=points.length-2) return p;
        return [0,1].map(j=>points.slice(i-2,i+3).reduce((s,q)=>s+q[j],0)/5);
      });
      prev=null;
      points=[];
      remaining=.02;
    }
    if (!usable) continue;
    if (!prev) points.push(xy(f));
    else {
      const a=xy(prev), b=xy(f), length=distance(a,b);
      for (;remaining<=length;remaining+=.02) points.push(between(a,b,remaining/length));
      remaining-=length;
    }
    prev=f;
  }
}

function curve({a,b,ctrl},t) {
  return ctrl ? between(between(a,ctrl,t),between(ctrl,b,t),t) : between(a,b,t);
}

// Fit only the control vector. Junctions and existing via points are fixed.
export function fitTeaching(run,segments,original) {
  const edits=structuredClone(original);
  edits.edges ??= {};
  const chords=segments.flatMap(s=>Array.from({length:20},(_,i)=>{
    const a=curve(s,i/20), b=curve(s,(i+1)/20);
    return {s,i,a,b,yaw:heading(a,b)};
  }));
  const best=new Map();
  for (const points of passes(run.frames)) {
    const groups=new Map();
    for (let i=1;i<points.length-1;i++) {
      const p=points[i], yaw=heading(points[i-1],points[i+1]);
      let hit=null, d=.12;
      for (const c of chords) {
        if (Math.cos(yaw-c.yaw)<.75) continue;
        const r=project(p,c.a,c.b);
        if (r.d<d) { d=r.d; hit={s:c.s,t:(c.i+r.t)/20}; }
      }
      if (!hit) continue;
      const {s,t}=hit;
      let group=groups.get(s);
      if (!group || t<group.at(-1).t-.05 || i-group.at(-1).i>3) {
        group=[];
        groups.set(s,group);
      }
      group.push({p,t,i});
      if (group.length>=5 && group[0].t<.28 && t>.72 && group.length>(best.get(s)?.length||0)) best.set(s,group);
    }
  }
  let changed=0;
  for (const [s,group] of best) {
    let weight=0, dx=0, dy=0;
    for (const {p,t} of group) {
      const q=curve(s,t), w=2*t*(1-t);
      weight+=w*w;
      dx+=w*(p[0]-q[0]);
      dy+=w*(p[1]-q[1]);
    }
    if (!weight || Math.hypot(dx,dy)/weight<.002) continue;
    const scale=Math.min(1/weight,.08/Math.hypot(dx,dy));
    const ctrl=s.ctrl || between(s.a,s.b);
    const next=rounded([ctrl[0]+dx*scale,ctrl[1]+dy*scale]);
    const parts=edits.edges[s.key] ??= [{ctrl:null}];
    parts[s.j].ctrl=next;
    changed++;
  }
  if (!changed) throw Error("未找到可调整的同向路段，请核对草稿方向、轮速和轨迹覆盖范围");
  return {edits,changed};
}
