// Offline, map-frame metres. Never snap samples to the existing road graph.
const xy = p => [p.x,p.y];
const dist = (a,b) => Math.hypot(a[0]-b[0],a[1]-b[1]);
const mix = (a,b,t=.5) => a.map((x,j)=>x+(b[j]-x)*t);
const along = (a,yaw,s) => [a[0]+s*Math.cos(yaw),a[1]+s*Math.sin(yaw)];
const bezier = (a,b,c,t) => mix(mix(a,b,t),mix(b,c,t),t);
const finite = Number.isFinite;

// Uniform 2 cm stations prevent a wait or a slow turn from dominating the fit.
function stations(points) {
  const s = [0];
  for (let i=1;i<points.length;i++) s.push(s[i-1]+dist(points[i],points[i-1]));
  const length = s.at(-1);
  if (length<.12) return null;
  const n = Math.ceil(length/.02);
  let j=1;
  const raw = Array.from({length:n+1},(_,i)=>{
    const x = i/n*length;
    while (j<s.length-1 && s[j]<x) j++;
    return mix(points[j-1],points[j],(x-s[j-1])/(s[j]-s[j-1]));
  });
  const smooth = raw.map((p,i)=>{
    const k=Math.min(i,n-i,3);
    return p.map((_,d)=>raw.slice(i-k,i+k+1).reduce((v,r)=>v+r[d],0)/(2*k+1));
  });
  return {raw,smooth,length,n};
}

// Exact minimum radius on a quadratic. A collinear reversal is not a straight.
function radius(a,b,c) {
  const x=b[0]-a[0], y=b[1]-a[1], dx=c[0]-b[0]-x, dy=c[1]-b[1]-y;
  const cross=Math.abs(x*dy-y*dx);
  const t=Math.max(0,Math.min(1,-(x*dx+y*dy)/(dx*dx+dy*dy || 1)));
  const speed=Math.hypot(x+t*dx,y+t*dy);
  return speed<1e-6 ? 0 : cross<1e-10 ? Infinity : 2*speed**3/cross;
}

function fit(points, first, last, startYaw, endYaw) {
  const data=stations(points);
  if (!data) return null;
  const {raw,smooth,length,n}=data;
  const start=points[0],end=points.at(-1);
  const base={start,end,startYaw,endYaw,first,last};
  const chord=Math.atan2(end[1]-start[1],end[0]-start[0]);
  const error=raw.reduce((v,p,i)=>Math.max(v,dist(p,mix(start,end,i/n))),0);
  if (error<.012 && [startYaw,endYaw].every(a=>Math.cos(a-chord)>.995))
    return {...base,parts:[{ctrl:null}],length:dist(start,end),minRadius:null,error};

  // C1 quadratic spline: each seam is the midpoint of adjacent handles.
  // Fix the endpoint tangents, then compensate the interior for corner shrinkage.
  // Prefer fewer handles when the error is comparable; do not hide tight turns.
  let best, score=Infinity;
  for (const spacing of [.42,.32,.28,.22,.18]) {
    const count=Math.max(2,Math.min(96,Math.round(length/spacing)));
    const mid=Array.from({length:count},(_,i)=>{
      const t=(i+.5)*n/count, j=Math.floor(t);
      return mix(smooth[j],smooth[j+1],t-j);
    });
    const arm=length/(2*count);
    let ctrl=mid.slice();
    ctrl[0]=along(start,startYaw,arm);
    ctrl[count-1]=along(end,endYaw,-arm);
    for (let k=0;k<3;k++) ctrl=ctrl.map((p,i)=>!i || i===count-1 ? p :
      mid[i].map((x,d)=>(8*x-ctrl[i-1][d]-ctrl[i+1][d])/6));
    const parts=ctrl.map((p,i)=>i===count-1 ? {ctrl:p} : {ctrl:p,via:mix(p,ctrl[i+1])});
    let minRadius=Infinity, maxError=0, arc=0, prev=start;
    parts.forEach(({ctrl:b,via:c=end},i)=>{
      const a=parts[i-1]?.via ?? start;
      minRadius=Math.min(minRadius,radius(a,b,c));
      for (let k=1;k<=16;k++) {
        const q=bezier(a,b,c,k/16);
        arc+=dist(prev,q);
        prev=q;
      }
    });
    // Maximum residual at matching arc-length fractions (not a nearest-point fit).
    raw.forEach((p,j)=>{
      const t=j/n*count, i=Math.min(count-1,Math.floor(t));
      const q=bezier(parts[i-1]?.via ?? start,parts[i].ctrl,parts[i].via ?? end,t-i);
      maxError=Math.max(maxError,dist(p,q));
    });
    const cost=maxError+.0006*count+.25*Math.max(0,.30-minRadius);
    if (cost<score) {
      score=cost;
      best={...base,parts,length:arc,error:maxError,minRadius:finite(minRadius)?minRadius:null};
    }
  }
  return best;
}

export function fitRuns(frames) {
  const passes=[], notes=[];
  let points=[], prev, first, last, reverse=false, stopped=false;
  let backwards=0, breaks=0, short=0;
  function finish() {
    if (points.length>1) {
      const result=fit(points,first,last,frames[first].yaw,frames[last].yaw);
      if (result) passes.push(result);
      else short++;
    }
    points=[];
    stopped=false;
  }
  frames.forEach((f,i)=>{
    if (!f || f.valid===false || ![f.x,f.y,f.yaw].every(finite) ||
        (f.age_ms!=null && !(f.age_ms>=0 && f.age_ms<750))) {
      if (prev) breaks++;
      finish();
      prev=null;
      return;
    }
    const p=xy(f);
    if (prev) {
      const dt=(f.time_ms-prev.time_ms)/1000;
      const limit=finite(dt) ? Math.min(.22,.045+.32*Math.max(0,dt)) : .22;
      if (dt<0 || dt>1 || dist(p,xy(prev))>limit || Math.cos(f.yaw-prev.yaw)<.77) {
        breaks++;
        finish();
      }
    }
    prev=f;
    const velocity=f.odom_fresh===false ? null : f.vx;
    // Do not stitch a stationary localisation drift to the next moving frame.
    if (stopped && points.length && dist(points.at(-1),p)>.06) {
      breaks++;
      finish();
    }
    const a=points.at(-1);
    const forward=a && (p[0]-a[0])*Math.cos(f.yaw)+(p[1]-a[1])*Math.sin(f.yaw);
    // Check measured motion AND operator intent, including reverse while coasting.
    if (velocity<-.002 || f.cmd_vx<-.002 || forward<-.015) {
      if (!reverse) backwards++;
      reverse=true;
      finish();
      return;
    }
    const waiting=finite(velocity) && Math.abs(velocity)<.002 && !(f.cmd_vx>.002);
    if (waiting && stopped) return;
    stopped=waiting;
    if (reverse && waiting) return;
    reverse=false;
    // With no odometry, integrate small negative displacements against the
    // last accepted anchor until they are distinguishable from position noise.
    if (a && (dist(a,p)<.008 || forward<0)) return;
    if (!a) first=i;
    last=i;
    points.push(p);
  });
  finish();
  if (backwards) notes.push('检测到倒车或反向位移，已分段并排除反向采样');
  if (breaks) notes.push('定位失效、跳变或采样中断：'+breaks+' 处，未跨段连线');
  if (short) notes.push('忽略不足 12 cm 的短段：'+short+' 段');
  if (!passes.length) notes.push('没有足够长的连续前进轨迹');
  if (passes.some(p=>p.minRadius!==null && p.minRadius<.30)) notes.push('存在半径不足 30 cm 的曲线，请调控制点');
  if (passes.some(p=>p.error>.04)) notes.push('存在拟合偏差超过 4 cm 的片段，请对照原轨迹');
  return {passes,notes};
}
