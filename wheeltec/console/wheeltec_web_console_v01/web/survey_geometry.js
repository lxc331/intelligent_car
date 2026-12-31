// All geometry, including hit testing, uses map metres. Only the painter uses pixels.
import { line } from "./vehicle_overlay.js";

export const distance = (a,b) => Math.hypot(a[0]-b[0],a[1]-b[1]);
export const between = (a,b,t=.5) => a.map((v,i)=>v+(b[i]-v)*t);
export const xy = p => [p.x,p.y];
export const cm = d => (100*d).toFixed(1)+" cm";
export const coords = a => a.map(v=>v.toFixed(4)).join(", ")+" m";
export const heading = (a,b) => Math.atan2(b[1]-a[1],b[0]-a[0]);
export const shift = (p,yaw,d) => [p[0]+Math.cos(yaw)*d,p[1]+Math.sin(yaw)*d];
export const dot = (p,a,yaw) => (p[0]-a[0])*Math.cos(yaw)+(p[1]-a[1])*Math.sin(yaw);
export function project(p,a,b,clamp=true) {
  const x=b[0]-a[0], y=b[1]-a[1];
  let t = ((p[0]-a[0])*x+(p[1]-a[1])*y)/(x*x+y*y || 1);
  if (clamp) t=Math.max(0,Math.min(1,t));
  const foot=between(a,b,t);
  return {foot,t,d:distance(p,foot)};
}

// Minimum between finite segments, including an interior crossing.
export function gap(a,b,c,d) {
  const x=b[0]-a[0], y=b[1]-a[1], u=d[0]-c[0], v=d[1]-c[1], det=x*v-y*u;
  if (det) {
    const t=((c[0]-a[0])*v-(c[1]-a[1])*u)/det;
    const s=((c[0]-a[0])*y-(c[1]-a[1])*x)/det;
    if (t>=0 && t<=1 && s>=0 && s<=1) {
      const hit=between(a,b,t);
      return {d:0,p:hit,q:hit};
    }
  }
  let best={d:Infinity};
  for (const p of [a,b]) {
    const r=project(p,c,d);
    if (r.d<best.d) best={d:r.d,p,q:r.foot};
  }
  for (const q of [c,d]) {
    const r=project(q,a,b);
    if (r.d<best.d) best={d:r.d,p:r.foot,q};
  }
  return best;
}

export function painter(viewer) {
  const {ctx,scale,bundle:{map_meta:m}}=viewer;
  const unit=m.resolution_m/scale;
  ctx.save();
  ctx.translate(-m.origin_x_m/m.resolution_m,m.height_px+m.origin_y_m/m.resolution_m);
  ctx.scale(1/m.resolution_m,-1/m.resolution_m);
  function stroke(path,color,width=2,dash=[]) {
    ctx.strokeStyle=color;
    ctx.lineWidth=width*unit;
    ctx.setLineDash(dash.map(v=>v*unit));
    ctx.stroke(Array.isArray(path)?line(path):path);
    ctx.setLineDash([]);
  }
  function fill(path,color) {
    ctx.fillStyle=color;
    ctx.fill(Array.isArray(path)?line(path):path);
  }
  function point(p,color,r=4) {
    ctx.beginPath(); ctx.arc(...p,r*unit,0,Math.PI*2);
    ctx.fillStyle=color; ctx.fill();
    ctx.strokeStyle="#061825"; ctx.lineWidth=1.5*unit; ctx.stroke();
  }
  function label(p,text,color="#fff",dx=8,dy=-9) {
    ctx.save(); ctx.translate(...p); ctx.scale(unit,-unit);
    ctx.font="600 12px system-ui"; ctx.lineWidth=4; ctx.strokeStyle="#0c1725";
    ctx.strokeText(text,dx,dy); ctx.fillStyle=color; ctx.fillText(text,dx,dy); ctx.restore();
  }
  return {unit,stroke,fill,point,label,done:()=>ctx.restore()};
}
