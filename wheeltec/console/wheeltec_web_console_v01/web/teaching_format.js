// Shared by the dashboard, the offline planner and both lab import paths.
export const displayNumbers = {"wheeltec-01":3,"wheeltec-02":4};
export const teachingBytes = 20_000_000, teachingFrames = 50_000;

export function onMap(x,y,[x0,y0,x1,y1]) {
  return Number.isFinite(x) && Number.isFinite(y) && x>=x0 && x<x1 && y>=y0 && y<y1;
}

export function validateTeaching(run,meta,extent) {
  if (run?.kind!=="teaching" || !Object.entries(meta).every(([k,v])=>run[k]===v) ||
      ![1,2].includes(run.schema_rev ?? 1))
    throw Error("示教格式、地图或路网版本不匹配");
  if (!Object.hasOwn(displayNumbers,run.vehicle_id) || displayNumbers[run.vehicle_id]!==run.display_number)
    throw Error("示教车辆 ID 与展示号不符");
  const {frames,started_ms,marks} = run;
  if (!Number.isSafeInteger(started_ms) || !Array.isArray(frames) || !frames.length || frames.length>teachingFrames)
    throw Error("示教开始时间或帧数无效");
  const i=frames.findIndex((f,i)=>!Number.isSafeInteger(f?.time_ms) ||
    f.time_ms<(frames[i-1]?.time_ms ?? started_ms) || typeof f.valid!=="boolean" ||
    (f.vx!==null && !Number.isFinite(f.vx)) || (f.odom_fresh!=null && typeof f.odom_fresh!=="boolean") ||
    [f.wz,f.cmd_vx,f.cmd_wz,f.odom_x,f.odom_y,f.odom_yaw].some(v=>v!=null && !Number.isFinite(v)) ||
    (f.valid && (!onMap(f.x,f.y,extent) || !Number.isFinite(f.yaw) ||
      !Number.isFinite(f.age_ms) || f.age_ms<0 || f.age_ms>=2500)));
  if (i>=0) throw Error("第 "+(i+1)+" 帧无效，请检查时间、位姿及速度");
  if (!Array.isArray(marks) || marks.some(m=>!Number.isInteger(m?.index) ||
      !frames[m.index]?.valid || typeof m.note!=="string" || m.note.length>60))
    throw Error("示教标记未关联有效帧或备注过长");
}
