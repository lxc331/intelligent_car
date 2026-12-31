import { footprint, world } from "./ackermann.js";

const poly = (path, points) => {
  path.moveTo(...points[0]);
  for (let i=1; i<points.length; i++) path.lineTo(...points[i]);
  path.closePath();
};

export function line(points) {
  const path = new Path2D();
  if (points.length) path.moveTo(...points[0]);
  for (let i=1; i<points.length; i++) path.lineTo(...points[i]);
  return path;
}

// Convex hull of consecutive footprints avoids slots between sparse frames.
export function sweepHull(current, previous) {
  if (!previous) return current;
  const corners = [...previous,...current].sort((a,b) => a[0]-b[0] || a[1]-b[1]);
  const cross = (a,b,p) => (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0]);
  const half = () => {
    const chain = [];
    for (const p of corners) {
      while (chain.length > 1 && cross(chain.at(-2),chain.at(-1),p) <= 0) chain.pop();
      chain.push(p);
    }
    return chain.slice(0,-1);
  };
  const lower = half();
  corners.reverse();
  return [...lower,...half()];
}

// Cached map-space shapes. Zoom and the progress slider only repaint them.
export function pathsFor(frames, model) {
  const body = new Path2D(), tyres = new Path2D();
  const centres = [], wheels = [[],[],[],[]];
  let previous;
  for (const p of frames) {
    const car = footprint(p,model);
    poly(body,sweepHull(car.body,previous?.body));
    centres.push(car.base);
    car.wheels.forEach((w,i) => {
      wheels[i].push(w.outer);
      poly(tyres,sweepHull(w.outline,previous?.wheels[i].outline));
    });
    previous = car;
  }
  return {body,tyres,centres:line(centres),wheels:wheels.map(line)};
}

export function basePaths(segments) {
  const original = new Path2D(), widths = new Path2D(), straight = new Path2D();
  for (const {a,b,ctrl,edge} of segments) {
    original.moveTo(...a);
    if (ctrl) original.quadraticCurveTo(...ctrl,...b);
    else original.lineTo(...b);
    // Map widths are attached to the public road, never to the edited path.
    if (!(edge.width_m > 0)) continue;
    const p = ctrl || a, q = ctrl || b;
    const count = ctrl ? 40 : 1;
    for (const sign of [-1,1]) for (let j=0; j<=count; j++) {
      const t = j/count, u = 1-t;
      const dx = u*(q[0]-a[0])+t*(b[0]-p[0]), dy = u*(q[1]-a[1])+t*(b[1]-p[1]);
      const d = sign/(2*Math.hypot(dx,dy));
      const x = u*u*a[0]+u*t*(p[0]+q[0])+t*t*b[0], y = u*u*a[1]+u*t*(p[1]+q[1])+t*t*b[1];
      widths[j ? "lineTo" : "moveTo"](x-dy*d*edge.width_m,y+dx*d*edge.width_m);
      if (!ctrl) straight[j ? "lineTo" : "moveTo"](x-dy*d*0.25,y+dx*d*0.25);
    }
  }
  return {original,widths,straight};
}

export function vehicle(ctx, size, car, p, model, ink) {
  const {body,base,rear,front,laser,wheels} = car;
  const polygon = (points,color,edge,width) => {
    const path = new Path2D();
    poly(path,points);
    ctx.fillStyle = color; ctx.fill(path);
    if (edge) ink(path,edge,width);
  };
  const dot = (point,color,r) => {
    ctx.beginPath();
    ctx.arc(...point,r*size,0,Math.PI*2);
    ctx.fillStyle = color; ctx.fill();
    ctx.strokeStyle = "#051923"; ctx.lineWidth = size; ctx.stroke();
  };
  polygon(body,"rgba(24,74,94,.77)","#031823",3.5);
  ink(line([...body,body[0]]),"#c5f6ff",1.5);
  const offset = model.rear_axle_to_base_link;
  const xy = (x,y=0) => world(p,x-offset,y);
  // Windscreen and a forward arrow stay at physical scale.
  polygon([xy(.174,-.062),xy(.204,-.052),xy(.204,.052),xy(.174,.062)],"#5596a8");
  polygon([xy(.184,-.018),xy(.221),xy(.184,.018)],"#f1ffff");
  ink(line([wheels[0].pivot,wheels[1].pivot]),"#c3dfe9",1.5);
  ink(line([wheels[2].joint,wheels[3].joint]),"#c3dfe9",1.5);
  ink(line([rear,front]),"#95d5eb",1,[3,3]);
  for (const w of wheels) {
    const color = w.front ? "#ffbf67" : "#ed99da";
    ink(line([w.pivot,w.joint]),"#c3dfe9",1.5);
    polygon(w.outline,"#09131c",color,1.25);
    if (size < 0.005) {
      const tyre = {x:w.joint[0],y:w.joint[1],yaw:p.yaw+w.turn};
      ink(line([world(tyre,-.021),world(tyre,.021)]),color,1);
    }
  }
  dot(rear,"#ed99da",size > .006 ? 2 : 3.5);
  dot(front,"#ffbf67",size > .006 ? 2 : 3);
  dot(laser,"#ffe465",size > .006 ? 2 : 4);
  dot(base,"#ffffff",size > .006 ? 3 : 5);
  dot(base,"#1399c8",1.5);
}

export function drawPreview(viewer, overlay, top) {
  const {ctx,scale,bundle:{map_meta:m}} = viewer;
  const size = m.resolution_m / scale;
  const {paths,base,model,point,layers,points,log,record} = overlay;
  ctx.save();
  ctx.translate(-m.origin_x_m/m.resolution_m,m.height_px+m.origin_y_m/m.resolution_m);
  ctx.scale(1/m.resolution_m,-1/m.resolution_m);
  const ink = (path,color,width,dash=[]) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = width*size;
    ctx.setLineDash(dash.map(d=>d*size));
    ctx.stroke(path);
    ctx.setLineDash([]);
  };
  if (!top) {
    if (layers.road === "width") ink(base.widths,"#eddfb5",1.5,[6,5]);
    if (layers.road === "straight") ink(base.straight,"#eddfb5",1.5,[6,5]);
    if (layers.sweep) {
      ctx.fillStyle = "rgba(87,201,250,.20)";
      ctx.fill(paths.body);
      ctx.fillStyle = "rgba(249,184,105,.18)";
      ctx.fill(paths.tyres);
    }
    if (layers.tyres) paths.wheels.forEach((path,i) =>
      ink(path,i<2 ? "#ffbf67" : "#ed99da",1.65,i<2 ? [] : [5,4]));
    if (log) {
      for (const issue of log.issues) ink(issue,"rgba(255,111,104,.48)",11);
    }
  } else {
    if (layers.original) ink(base.original,"#d9dbe9",1.55,[6,5]);
    if (layers.samples) {
      ctx.fillStyle = "#f5fffa";
      const radius = Math.min(2.6*size,Math.max(1.25*size,0.0038));
      ctx.beginPath();
      for (const {x,y} of points) {
        ctx.moveTo(x+radius,y);
        ctx.arc(x,y,radius,0,Math.PI*2);
      }
      ctx.fill();
    }
    if (layers.predict && overlay.before) ink(overlay.before,"#dfa3ff",3,[3,5]);
    if (layers.predict) ink(paths.centres,"#55deff",2.5,[7,4]);
    if (log) ink(log.line,"#ff885e",2.8);
    if (point) vehicle(ctx,size,footprint(point,model),point,model,ink);
    if (record) {
      ink(line([[record.x,record.y],record.projection]),"#ffb99f",1.6,[3,2]);
      const outline = footprint(record,model).body;
      ink(line([...outline,outline[0]]),"#ff885e",1.5,[2,4]);
      const markers = [[record.x,record.y]];
      if (layers.tyres) {
        ink(log.corners,"#ff9c79",2,[7,4]);
        ink(log.rear,"#ff9c79",2,[7,4]);
        if (record.index>=37 && record.index<=72) markers.push(record.frontCorner);
        if (record.index>=118 && record.index<=150) markers.push(record.leftRear);
      }
      ctx.fillStyle = "#ff885e";
      for (const marker of markers) {
        ctx.beginPath();
        ctx.arc(...marker,3.5*size,0,Math.PI*2);
        ctx.fill();
      }
    }
  }
  ctx.restore();
}
