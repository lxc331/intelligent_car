// Geometry is in map metres. Positive lateral displacement is left of travel.
const wrap = a => Math.atan2(Math.sin(a),Math.cos(a));
const dist = (p,q) => Math.hypot(p[0]-q[0],p[1]-q[1]);
export const deg = angle => angle*180/Math.PI;

function tangent({a,b,ctrl}, t) {
  if (!ctrl) return {angle:Math.atan2(b[1]-a[1],b[0]-a[0]), k:0};
  const dx = ctrl[0]-a[0], dy = ctrl[1]-a[1];
  const ax = b[0]-2*ctrl[0]+a[0], ay = b[1]-2*ctrl[1]+a[1];
  const u = dx+t*ax, v = dy+t*ay;
  return {angle:Math.atan2(v,u), k:(dx*ay-dy*ax)/(2*Math.hypot(u,v)**3)};
}

// Endpoints in dense_path are exact waypoints. Keep its indices even after via splits.
export function reference(segments, samples, model, closed) {
  const points = [], sections = [];
  const offset = model.rear_axle_to_base_link;
  let yaw = tangent(segments[0],0).angle;
  let incoming = closed ? tangent(segments.at(-1),1).angle : yaw;
  let distance = 0;
  for (const segment of segments) {
    const start = points.length;
    let end = start+1;
    while (end < samples.length && dist(samples[end],segment.b)>1e-8) end++;
    if (end >= samples.length) throw new Error("采样点与路段不一致");
    const {key} = segment;
    if (sections.at(-1)?.key !== key) sections.push({key, start});
    sections.at(-1).end = end;
    const count = end-start;
    for (let i=start; i<end; i++) {
      const [x,y] = samples[i];
      const {angle,k} = tangent(segment,(i-start)/count);
      const join = i === start ? wrap(angle-incoming) : 0;
      const delta = wrap(angle-yaw);
      const rearK = Math.tan(delta)/offset;
      points.push({x,y,yaw,angle,k:rearK,curve:k,join,key,index:i,s:distance,delta});
      // B = rear + d * heading. No lateral slip at rear gives d*yaw' = sin(tangent-yaw).
      // Integrate exactly along each short chord, without rotating the body at a junction.
      const ds = dist(samples[i],samples[i+1]), alpha = samples[i][2];
      yaw = alpha - 2*Math.atan(Math.tan(wrap(alpha-yaw)/2)*Math.exp(-ds/offset));
      distance += ds;
    }
    incoming = tangent(segment,1).angle;
  }
  const last = segments.at(-1), [x,y] = samples.at(-1);
  const {angle,k} = tangent(last,1), delta = wrap(angle-yaw);
  points.push({x,y,yaw,angle,k:Math.tan(delta)/offset,curve:k,join:0,
    key:last.key,index:points.length,s:distance,delta});
  if (points.length !== samples.length) throw new Error("路线采样未对齐");
  return {points,sections};
}

export function world(p, forward, left=0) {
  const c = Math.cos(p.yaw), s = Math.sin(p.yaw);
  return [p.x+c*forward-s*left,p.y+s*forward+c*left];
}

function rectangle(p, from, to, width) {
  return [world(p,from,-width/2),world(p,to,-width/2),
          world(p,to,width/2),world(p,from,width/2)];
}

// Wheel centres rotate about the front kingpins. Outer STL bounds and tyre
// width locate each contact envelope independently of the URDF joint centres.
export function footprint(point, m) {
  const d = m.rear_axle_to_base_link, L = m.wheelbase;
  const body = rectangle(point,-d-m.rear_axle_to_rear,m.rear_axle_to_front-d,m.body_width);
  const wheels = [];
  for (const front of [true,false]) for (const side of [1,-1]) {
    const pivotY = side*(front ? m.kingpin_half_track : m.rear_track/2);
    const turn = front ? Math.atan2(L*point.k,1-pivotY*point.k) : 0;
    const [x,y] = world(point,(front ? L : 0)-d,pivotY);
    const pivot = {x,y,yaw:point.yaw+turn};
    const axle = side*(front ? m.front_track : m.rear_track)/2 - pivotY;
    const joint = world(pivot,0,axle);
    const outer = side*(front ? m.front_outer_width : m.rear_outer_width)/2-pivotY;
    const [cx,cy] = world(pivot,0,outer-side*m.tire_width/2);
    const outline = rectangle({x:cx,y:cy,yaw:pivot.yaw},-m.wheel_diameter/2,m.wheel_diameter/2,m.tire_width);
    wheels.push({front,side,turn,joint,pivot:[x,y],outline,outer:world(pivot,0,outer)});
  }
  return {body,wheels,base:[point.x,point.y],laser:world(point,m.base_to_laser),
    rear:world(point,-d),front:world(point,L-d),nose:world(point,m.rear_axle_to_front-d)};
}
