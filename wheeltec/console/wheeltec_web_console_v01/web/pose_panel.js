// Staging a pose is local to the canvas. Only the confirmation button posts it.
export function posePanel(viewer, currentCar, apiPost, label, refreshPose) {
  const el = id => document.getElementById("pose-" + id);
  const panel = el("panel"), toggle = el("toggle"), apply = el("apply"), refresh = el("refresh");
  const degrees = rad => (rad * 180 / Math.PI).toFixed(1) + "°";
  const coords = p => `(${p.x.toFixed(3)}, ${p.y.toFixed(3)}) m · ${degrees(p.yaw)}`;
  let draft, picking, sending, refreshing, message, generation = 0;
  let vehicles;

  function clear() {
    draft = null;
    picking = false;
    viewer.pickPose();
  }

  function close() {
    generation++;
    sending = false;
    refreshing = false;
    message = "";
    clear();
    panel.classList.add("hidden");
    toggle.setAttribute("aria-expanded", "false");
  }

  function update() {
    if (panel.classList.contains("hidden")) return;
    const car = currentCar(), loc = car?.localization;
    const start = car ? `${car.start_node} → ${car.start_toward}` : "起点";
    el("title").textContent = car ? `车贴 ${car.vehicle_id.at(-1)} 号 · 重置定位` : "重置定位";
    el("live").textContent = car?.pose ? "AMCL " + coords(car.pose) : "暂无有效地图位姿";
    el("start").textContent = "重置到 " + start;
    const blocked = !car || car.simulated ? "请先连接实车" :
      !car.motion_enabled ? "只读监测不支持重置定位" :
      !vehicles ? "请停车断开，重启上位机后刷新页面，并重新连接一次。" :
      !vehicles.includes(car.vehicle_id) ? "请使用本机 SSH 转发模式" :
      !loc ? "本次连接为旧版车端。请停车后断开并重新连接一次。" :
      car.network_id !== viewer.bundle?.map_meta.network_id ? "车端与地图版本不一致" :
      loc.phase === "pending" ? "已锁存急停，等待新的 AMCL 位姿及雷达匹配…" :
      car.running || !car.sensors?.stopped ? "请先停车，等待轮速归零" : "";
    if ((blocked || (draft && draft.stop_id !== car?.stop_id)) && (draft || picking)) clear();
    el("start").disabled = el("pick").disabled = Boolean(blocked || sending);
    if (refresh) refresh.disabled = Boolean(sending || refreshing);
    el("pick").setAttribute("aria-pressed", String(picking));
    apply.classList.toggle("hidden", !draft);
    apply.disabled = Boolean(blocked || sending || !draft);
    const comparison = Number.isFinite(loc?.distance_m)
      ? `\n距目标 ${(loc.distance_m*100).toFixed(1)} cm · 角差 ${loc.angle_deg}°` +
        (Number.isFinite(loc.match) ? ` · 匹配 ${Math.round(loc.match*100)}%` : "") : "";
    const statusNote = sending ? "正在提交…" : refreshing ? "正在刷新位姿…" : message;
    el("info").textContent = (blocked ? (statusNote ? statusNote + "\n" + blocked : blocked) : statusNote) ||
      (draft ? (draft.target === "start" ? "确认车已放在起点，车头朝向 " + car.start_toward + "。" :
        "目标 " + coords(draft)) + "\n仅修改定位，不移动车辆。" :
      picking ? "在车身定位点按下，朝车头方向拖出箭头后松开。可重新拖动。" :
      loc?.phase === "failed" ? "未通过：" + loc.reason + comparison :
      loc?.phase === "verified" ? "上次重置已通过核验，已待机。" + comparison + "\n请核对地图和实车位置。" :
      "选择本次连接的起点，或在地图上拖动指定位置与车头方向。");
  }

  toggle.onclick = () => {
    if (!panel.classList.contains("hidden")) return close();
    panel.classList.remove("hidden");
    toggle.setAttribute("aria-expanded", "true");
    update();
  };
  el("close").onclick = close;
  if (refresh) {
    refresh.onclick = async () => {
      if (sending || refreshing || !refreshPose) return;
      const token = generation;
      refreshing = true;
      message = "";
      update();
      try {
        const car = await refreshPose();
        if (token === generation) {
          message = car?.pose ? "已刷新位姿" : "车端暂无有效定位";
        }
      } catch {
        if (token === generation) message = "刷新失败，请检查车端连接";
      } finally {
        if (token === generation) { refreshing = false; update(); }
      }
    };
  }
  document.addEventListener("keydown", e => {
    if (e.key === "Escape" && !panel.classList.contains("hidden")) close();
  });
  el("start").onclick = () => {
    clear();
    message = "";
    draft = {target:"start", stop_id:currentCar()?.stop_id};
    update();
  };
  el("pick").onclick = () => {
    const cancel = picking;
    clear();
    message = "";
    if (!cancel) {
      picking = true;
      viewer.pickPose(p => {
        draft = p && {target:"map", ...p, stop_id:currentCar()?.stop_id};
        update();
      });
    }
    update();
  };
  apply.onclick = async () => {
    update();
    const car = currentCar();
    if (!car || !draft || apply.disabled) return;
    const token = generation;
    const body = {...draft, vehicle_id:car.vehicle_id, network_id:car.network_id, input_source:"ui_button"};
    sending = true;
    clear();
    update();
    try {
      const {body:result} = await apiPost("/api/control/relocalize", body);
      if (token === generation) message = result.ok ? "" : label(result.detail || result.reason) || "请求未确认";
      if (result.ok && refreshPose) {
        try { await refreshPose(); } catch {}
      }
    } catch {
      if (token === generation) message = "通信中断，请核对车端急停和定位状态";
    } finally {
      if (token === generation) { sending = false; update(); }
    }
  };
  return {close, update, setVehicles(ids) { vehicles = ids; update(); }};
}
