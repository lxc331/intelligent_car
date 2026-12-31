// All distances in metres. The calling preview splits discontinuous records.
import {footprint} from './ackermann.js';

const STEP=.005, EPS=1e-10;
const parts=['车身','左前轮','右前轮','左后轮','右后轮'];
const clamp=(x,h)=>Math.max(-h,Math.min(x,h));
const sq=(x,y)=>x*x+y*y;

// An oriented rectangle in either winding order. u,v are orthonormal.
function box(poly){
  const [[ax,ay],[bx,by],[cx,cy],[dx,dy]]=poly;
  const w=Math.hypot(bx-ax,by-ay),h=Math.hypot(dx-ax,dy-ay);
  const u=(bx-ax)/w,v=(by-ay)/w;
  if(!(w>EPS&&h>EPS&&Math.abs((dx-ax)*u+(dy-ay)*v)<1e-7&&
      Math.hypot(ax+cx-bx-dx,ay+cy-by-dy)<1e-7))
    throw Error('轮廓须按边界顺序提供有面积的矩形');
  return {poly,x:(ax+cx)/2,y:(ay+cy)/2,u,v,a:w/2,b:h/2,
    hx:(Math.abs(u)*w+Math.abs(v)*h)/2,hy:(Math.abs(v)*w+Math.abs(u)*h)/2};
}

// Signed separation on the 4 separating axes. If overlapping, its absolute
// value is the minimum translation needed to separate the two rectangles.
function separation(p,q){
  const x=q.x-p.x,y=q.y-p.y,c=Math.abs(p.u*q.u+p.v*q.v),s=Math.abs(p.u*q.v-p.v*q.u);
  return Math.max(
    Math.abs(x*p.u+y*p.v)-p.a-q.a*c-q.b*s,
    Math.abs(y*p.u-x*p.v)-p.b-q.b*c-q.a*s,
    Math.abs(x*q.u+y*q.v)-q.a-p.a*c-p.b*s,
    Math.abs(y*q.u-x*q.v)-q.b-p.b*c-p.a*s);
}

// Positive SAT gaps alone underestimate diagonal clearances. For disjoint
// rectangles a closest pair contains at least one vertex, on either polygon.
function closest(p,q){
  let best=Infinity,xy,other;
  for(let pass=0;pass<2;pass++){
    const r=pass?p:q;
    for(const point of (pass?q:p).poly){
      const x=point[0]-r.x,y=point[1]-r.y;
      const a=x*r.u+y*r.v,b=y*r.u-x*r.v;
      const da=clamp(a,r.a)-a,db=clamp(b,r.b)-b;
      const d=sq(da,db);
      if(d>=best)continue;
      best=d;
      const foot=[point[0]+da*r.u-db*r.v,point[1]+da*r.v+db*r.u];
      xy=pass?foot:point;other=pass?point:foot;
    }
  }
  return {distance:Math.sqrt(best),xy,obstacleXY:other};
}

// Also locate edge-on crossings with no vertex inside the other object.
function contact(p,q){
  for(const r of [p,q])for(const [x,y] of r.poly){
    const a=r===p?q:p;
    if(Math.abs((x-a.x)*a.u+(y-a.y)*a.v)<=a.a+EPS&&
       Math.abs((y-a.y)*a.u-(x-a.x)*a.v)<=a.b+EPS)return [x,y];
  }
  for(let i=0;i<4;i++)for(let j=0;j<4;j++){
    const [x,y]=p.poly[i], [ax,ay]=p.poly[(i+1)%4], [u,v]=q.poly[j], [bx,by]=q.poly[(j+1)%4];
    const dx=ax-x,dy=ay-y,du=bx-u,dv=by-v;
    const det=dx*dv-dy*du;
    if(Math.abs(det)<1e-16)continue;
    const t=((u-x)*dv-(v-y)*du)/det,s=((u-x)*dy-(v-y)*dx)/det;
    if(t>=-EPS&&t<=1+EPS&&s>=-EPS&&s<=1+EPS)return [x+t*dx,y+t*dy];
  }
  return closest(p,q).xy;
}

// A grid cell is a square, not just its centre. The cell index bounds already
// test the two map axes; the remaining SAT axes are those of the footprint.
function raster(p,grid,index,part,first){
  const {width,height,resolution:r,origin:[ox,oy],cells}=grid;
  const i0=Math.floor((p.x-p.hx-ox-EPS)/r),i1=Math.floor((p.x+p.hx-ox+EPS)/r);
  const j0=Math.floor((p.y-p.hy-oy-EPS)/r),j1=Math.floor((p.y+p.hy-oy+EPS)/r);
  const half=r*.5*(Math.abs(p.u)+Math.abs(p.v))+EPS;
  let flags=0;
  for(let j=j0;j<=j1;j++){
    const y=oy+(j+.5)*r,dy=y-p.y;
    for(let i=i0;i<=i1;i++){
      const outside=i<0||j<0||i>=width||j>=height;
      const bits=outside?2:cells[(height-1-j)*width+i]??2;
      if(!(bits&~flags))continue;
      const x=ox+(i+.5)*r,dx=x-p.x;
      if(Math.abs(dx*p.u+dy*p.v)>p.a+half||Math.abs(dy*p.u-dx*p.v)>p.b+half)continue;
      flags|=bits;
      for(const bit of [1,2,4,8])if(bits&bit&&!first.has(bit))
        first.set(bit,{bit,index,xy:[x,y],part,outside});
    }
  }
  return flags;
}

// Instantaneous-turn envelopes including nominal straight half-widths:
// front = outer front tyre's furthest corner outside the base_footprint circle;
// rear = innermost rear tyre edge inside that same circle;
// tail = rear body corner outside the rear axle centre's circle. The rear axle
// is the pivot for tail swing; using base instead would hide rear overhang.
// swingExtra subtracts each matching nominal half-width. These diagnostics
// use instantaneous curvature, never replace the world-space polygon tests.
function swingAt(s,car,p,m){
  if(Math.abs(p.k)<1e-7)return;
  const r=1/p.k,R=Math.abs(r),base=Math.hypot(R,m.rear_axle_to_base_link);
  const cx=car.rear[0]-Math.sin(p.yaw)*r,cy=car.rear[1]+Math.cos(p.yaw)*r;
  for(const [x,y] of car.wheels[r>0?1:0].outline)
    s.front=Math.max(s.front,Math.hypot(x-cx,y-cy)-base);
  const inner=m.rear_outer_width/2;
  s.nose=Math.max(s.nose,Math.hypot(R+m.body_width/2,m.rear_axle_to_front)-base);
  s.rear=Math.max(s.rear,base-Math.max(0,R-inner,inner-m.tire_width-R));
  s.tail=Math.max(s.tail,Math.hypot(R+m.body_width/2,m.rear_axle_to_rear)-R);
}

// Upper bound on the corner motion between interpolated samples. Interpolate
// virtual steering angle atan(L*k) to avoid excessive subdivisions near very
// large ideal k. Kingpin steering is a shear of that unit direction vector.
function bounds(m){
  const d=m.rear_axle_to_base_link,b=m.kingpin_half_track,L=m.wheelbase;
  const arm=m.front_outer_width/2-b;
  const wheel=Math.hypot(m.wheel_diameter/2,Math.max(Math.abs(arm),Math.abs(arm-m.tire_width)));
  const radius=Math.max(Math.hypot(Math.max(d+m.rear_axle_to_rear,m.rear_axle_to_front-d),m.body_width/2),
    Math.hypot(d+m.wheel_diameter/2,m.rear_outer_width/2),Math.hypot(L-d,b)+wheel);
  const shear=(Math.hypot(2,b/L)+Math.abs(b/L))*.5;
  return {radius,steering:wheel*shear*shear};
}

// Inputs are continuous map poses, convex rectangular obstacles, and a PGM
// row-major bit grid. Positive distance is Euclidean; negative is penetration
// of the worst single part (not an escape manoeuvre for the whole vehicle).
// Each interpolated pose contributes to the nearest input frame's bucket.
// For straight x/y, wrapped yaw and virtual steering angle interpolation,
// maxStep/2 (<= 2.5 mm) bounds displacement to the nearest sample. Sub-mm
// grazes can therefore be missed. This is not a bound on actual tracking,
// AMCL, SLAM resolution, map registration or unmeasured obstacle dimensions.
export function analyze(frames,model,obstacles,grid){
  if(grid&&(!(grid.resolution>0)||grid.cells?.length!==grid.width*grid.height))
    throw Error('无效的停车场掩膜');
  const shapes=obstacles.map(o=>box(o.poly));
  const hits=obstacles.map(({id,name,kind})=>({id,name,kind,distance:Infinity,
    body:Infinity,tyre:Infinity}));
  const flags=Array(frames.length).fill(0),margins=Array(frames.length).fill(null);
  const first=new Map();
  const straight={front:model.front_outer_width/2,rear:model.rear_outer_width/2,tail:model.body_width/2,nose:model.body_width/2};
  const swing={...straight};
  const {radius,steering}=bounds(model),L=model.wheelbase;
  let samples=0,maxStep=0;
  function sample(p,index){
    samples++;
    const car=footprint(p,model);
    swingAt(swing,car,p,model);
    let margin=Infinity;
    if(!grid){
      flags[index]|=2;
      if(!first.has(2))first.set(2,{bit:2,index,xy:car.base,part:'无栅格'});
    }
    for(let h=0;h<5;h++){
      const part=parts[h],shape=box(h?car.wheels[h-1].outline:car.body);
      if(grid)flags[index]|=raster(shape,grid,index,part,first);
      for(let j=0;j<shapes.length;j++){
        const obj=shapes[j],hit=hits[j];
        const gap=separation(shape,obj);
        // The SAT gap is a lower bound on Euclidean separation.
        if(gap>=margin&&gap>=(h?hit.tyre:hit.body))continue;
        const pair=gap>EPS?closest(shape,obj):null;
        const d=pair?pair.distance:gap>=-EPS?0:gap;
        if(h)hit.tyre=Math.min(hit.tyre,d);
        else hit.body=Math.min(hit.body,d);
        margin=Math.min(margin,d);
        if(d<hit.distance){
          const xy=pair?pair.xy:contact(shape,obj);
          Object.assign(hit,{distance:d,index,xy,obstacleXY:pair?pair.obstacleXY:xy,part});
        }
      }
    }
    if(margin<(margins[index]??Infinity))margins[index]=margin;
  }
  for(let i=0;i<frames.length;i++){
    const b=frames[i];
    if(![b.x,b.y,b.yaw,b.k??0].every(Number.isFinite))throw Error('轨迹含无效姿态，请先分段');
    if(i){
      const a=frames[i-1],dx=b.x-a.x,dy=b.y-a.y;
      const yaw=Math.atan2(Math.sin(b.yaw-a.yaw),Math.cos(b.yaw-a.yaw));
      const steer=Math.atan(L*(a.k??0)),delta=Math.atan(L*(b.k??0))-steer;
      const travel=Math.hypot(dx,dy)+radius*Math.abs(yaw)+steering*Math.abs(delta);
      const count=Math.max(1,Math.ceil(travel/STEP));
      if(samples+count>400000)throw Error('轨迹过长或姿态不连续，请分段分析');
      maxStep=Math.max(maxStep,travel/count);
      for(let j=1;j<count;j++){
        const t=j/count;
        sample({x:a.x+dx*t,y:a.y+dy*t,yaw:a.yaw+yaw*t,k:Math.tan(steer+delta*t)/L},
          t<.5?i-1:i);
      }
    }
    sample(b.k==null?{...b,k:0}:b,i);
  }
  const swingExtra={};
  for(const key in swing)swingExtra[key]=swing[key]-straight[key];
  if(!samples)hits.length=0;
  hits.sort((a,b)=>a.distance-b.distance);
  return {min:hits[0]?.distance??null,hits,flags,margins,gridHits:[...first.values()],samples,
    maxStep,swing:samples?swing:null,swingExtra:samples?swingExtra:null};
}
