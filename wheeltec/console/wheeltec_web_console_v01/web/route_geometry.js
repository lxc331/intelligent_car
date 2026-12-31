// All stored points are in map metres. Screen coordinates never reach the car.
const mix = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
export const rounded = xy => xy.map(v => Number(v.toFixed(4)));
export const hasEdits = edits => Object.keys(edits || {}).length > 0;

export function geometry(nodes, edges, ids, edits = {}, locked = "") {
  const segments = [], handles = new Map();
  function node(id) {
    const n = nodes.get(id), xy = edits.nodes?.[id] || [n.x_m, n.y_m];
    if (!locked && !n.traffic_light) handles.set("n" + id, {type:"node", id, xy, label:"路网节点 " + id});
    return xy;
  }
  for (let i = 1; i < ids.length; i++) {
    const u = ids[i - 1], v = ids[i], key = u + ":" + v, edge = edges.get(key);
    if (!edge) continue;
    let a = node(u);
    const end = node(v);
    const parts = edits.edges?.[key] || [{ctrl:edge.ctrl_m || null}];
    parts.forEach(({ctrl, via}, j) => {
      const b = via || end, label = u + " → " + v, midpoint = mix(a,b,0.5);
      segments.push({a, b, ctrl, key, j, edge});
      a = b;
      if (locked && key !== locked) return;
      if (via) handles.set(key + "/v" + j, {type:"via", key, j, xy:via, label:label + " · 经过点 " + (j+1)});
      handles.set(key + "/c" + j, {type:"ctrl", key, j, xy:ctrl || midpoint,
        label:label + " · 控制点" + (parts.length > 1 ? " " + (j+1) : "")});
    });
  }
  return {segments, handles};
}

function partsFor(edges, edits, key) {
  edits.edges ??= {};
  return edits.edges[key] ??= [{ctrl:edges.get(key).ctrl_m || null}];
}

export function movePoint(edges, edits, handle, xy) {
  const next = structuredClone(edits);
  if (handle.type === "node") {
    next.nodes ??= {};
    next.nodes[handle.id] = rounded(xy);
  } else {
    const parts = partsFor(edges, next, handle.key);
    parts[handle.j][handle.type] = rounded(xy);
  }
  return next;
}

export function insertPoint(edges, edits, segments, xy, snap = false) {
  let best = 0.30, chosen;
  for (const seg of segments) {
    const {a,b,ctrl} = seg;
    // Project onto short chords to avoid moving a bend when a point lands on it.
    const count = ctrl ? 64 : 1;
    let from = a;
    for (let i = 1; i <= count; i++) {
      const t = i / count;
      const to = ctrl ? mix(mix(a,ctrl,t),mix(ctrl,b,t),t) : b;
      const dx = to[0]-from[0], dy = to[1]-from[1];
      const part = Math.max(0, Math.min(1, ((xy[0]-from[0])*dx+(xy[1]-from[1])*dy)/(dx*dx+dy*dy)));
      const d = dist(xy, mix(from,to,part));
      if (d < best) { best = d; chosen = {...seg, t:(i-1+part)/count}; }
      from = to;
    }
  }
  if (!chosen) throw new Error("当前位置离预览路线超过 30 cm");
  const {a,b,ctrl,key,j,t} = chosen;
  if (snap) xy = ctrl ? mix(mix(a,ctrl,t),mix(ctrl,b,t),t) : mix(a,b,t);
  if (Math.min(dist(a,xy),dist(b,xy)) < 0.02 || t <= 0 || t >= 1)
    throw new Error("经过点过于靠近路段端点");
  const next = structuredClone(edits), parts = partsFor(edges, next, key);
  // Split a quadratic at t using de Casteljau. The new point is the actual cursor position.
  parts.splice(j, 1, {via:snap ? xy : rounded(xy), ctrl:ctrl && mix(a,ctrl,t)},
    {...parts[j], ctrl:ctrl && mix(ctrl,b,t)});
  return {edits:next, selected:key + "/v" + j};
}

export function revertPoint(edits, handle, segments) {
  const next = structuredClone(edits);
  if (handle.type === "node") {
    delete next.nodes[handle.id];
    if (!Object.keys(next.nodes).length) delete next.nodes;
  } else {
    const parts = next.edges[handle.key];
    if (handle.type === "via") {
      const pair = segments.filter(s => s.key === handle.key);
      const {a, b:via, ctrl:left, edge} = pair[handle.j];
      const {b, ctrl:right} = pair[handle.j+1];
      // Invert a quadratic split exactly for an on-curve via. After a drag,
      // project onto the control chord to estimate the original split ratio.
      let ctrl = null;
      if (left || right) {
        const p = left || mix(a, via, 0.5), q = right || mix(via,b,0.5);
        const span = dist(p,q)**2;
        const t = span < 1e-12 ? 0.5 : Math.max(0,Math.min(1,
          ((via[0]-p[0])*(q[0]-p[0])+(via[1]-p[1])*(q[1]-p[1]))/span));
        ctrl = mix(a,b,t).map((v,i) => p[i] + q[i] - v);
      }
      parts.splice(handle.j, 2, {...parts[handle.j+1], ctrl});
      if (parts.length > 1 || (ctrl && edge.ctrl_m ? dist(ctrl,edge.ctrl_m) > 1e-8 :
          Boolean(ctrl) !== Boolean(edge.ctrl_m))) return next;
    }
    delete next.edges[handle.key];
    if (!Object.keys(next.edges).length) delete next.edges;
  }
  return next;
}
