import { geometry } from "./route_geometry.js";
import { between, cm, distance, heading, project } from "./survey_geometry.js";

// Only project onto the vehicle's loaded geometry, including its own via points.
function match(viewer,car,xy) {
  const ids = car.route_nodes;
  if (!ids?.length || !ids.every(id=>viewer.nodes.has(id)) ||
      ids.slice(1).some((v,i)=>!viewer.edges.has(ids[i]+":"+v))) return null;
  const {segments} = geometry(viewer.nodes,viewer.edges,ids,car.route_edits || {});
  let best;
  for (const {key,a,b,ctrl} of segments) {
    let prev = a;
    const steps = ctrl ? Math.ceil((distance(a,ctrl)+distance(ctrl,b)) / 0.01) : 1;
    for (let k=1;k<=steps;k++) {
      const t = k/steps;
      const next = ctrl ? between(between(a,ctrl,t),between(ctrl,b,t),t) : b;
      const {d,foot} = project(xy,prev,next);
      if (!best || d < best.d) {
        const yaw = heading(prev,next);
        const lateral = Math.cos(yaw)*(xy[1]-foot[1])-Math.sin(yaw)*(xy[0]-foot[0]);
        const diff = car.pose.yaw-yaw;
        best = {d,key,lateral,angle:Math.acos(Math.cos(diff))*180/Math.PI};
      }
      prev = next;
    }
  }
  return best;
}

export function locate(planner,car) {
  const viewer = planner.viewer, pose = car?.pose;
  const button = document.getElementById("route-locate"), info = document.getElementById("route-match");
  clearTimeout(planner.poseTimer);
  const ttl = Math.min(2000-pose?.age_ms,1000-(car?.status_age_ms ?? 0));
  button.disabled = true;
  viewer.planPose = null;
  info.textContent = "暂无新鲜实车定位";
  if (!planner.bundle || !car?.connected || car.simulated || car.network_id !== planner.network ||
      pose?.source !== "amcl" || pose.frame_id !== "map" || !(ttl>0) || pose.age_ms<0 ||
      ![pose.x,pose.y,pose.yaw,pose.age_ms].every(Number.isFinite)) {
    if (viewer.planning) viewer.render();
    return;
  }
  const xy = [pose.x,pose.y];
  viewer.planPose = {...viewer.worldToMapPx(...xy),source:"amcl",number:car.display_number,yaw_rad:pose.yaw};
  if (viewer.planning) viewer.render();
  planner.poseTimer = setTimeout(()=>locate(planner,null),ttl);
  button.disabled = false;
  button.onclick = ()=>{
    planner.trajectory.setFollow(false);
    viewer.focusPoints([xy]);
  };
  let min = Infinity, node;
  for (const n of viewer.nodes.values()) {
    const d = distance(xy,[n.x_m,n.y_m]);
    if (d < min) { min = d; node = n.id; }
  }
  const m = match(viewer,car,xy);
  const lines = ["最近公共节点 "+node+" · "+cm(min)];
  if (!m) lines.push("已装载路线不可用");
  else if (m.d>0.30) lines.push("距已装载路线超过 30 cm，暂不匹配");
  else {
    lines.push("已装载 · "+m.key.replace(":"," → "),
      "横偏 "+(Math.abs(m.lateral)<0.0005 ? "" : m.lateral>0 ? "左 " : "右 ")+cm(Math.abs(m.lateral))+
      " · 车头夹角 "+m.angle.toFixed(1)+"°");
    if (Number.isInteger(car.nearest_idx) && car.nearest_idx>=0) lines.push("控制器采样索引 "+car.nearest_idx);
  }
  info.textContent = lines.join("\n");
}
