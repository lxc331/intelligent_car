const el = key => document.getElementById("route-" + key);
const link = (a,b) => a + ":" + b;

function button(parent, label, click) {
  const b = document.createElement("button");
  b.type = "button";
  b.textContent = label;
  b.onclick = click;
  parent.append(b);
  return b;
}

function retain(edits, ids) {
  const kept = {}, lost = [];
  const edges = new Set(ids.slice(1).map((id,i) => link(ids[i],id)));
  for (const type of ["nodes","edges"]) {
    for (const [key,value] of Object.entries(edits[type] || {})) {
      if (type === "nodes" ? ids.includes(Number(key)) : edges.has(key)) {
        (kept[type] ??= {})[key] = value;
      } else lost.push(key.replace(":"," → "));
    }
  }
  return {kept,lost};
}

export class RouteNodes {
  constructor(planner) {
    this.p = planner;
    this.viewer = planner.viewer;
    this.reset();
  }

  reset(action = "view", index = -1, id = this.p.points[index]) {
    this.action = action;
    this.index = index;
    this.id = id;
    this.end = null;
    this.via = [];
    this.ticket = {};
    el("notice").replaceChildren();
  }

  start(action, index = this.index, id = this.p.points[index]) {
    this.reset(action,index,id);
    this.p.draw();
  }

  select(i, zoom = false) {
    const id = this.p.points[i];
    if (this.action === "range" && i > this.index) {
      this.end = i;
      this.action = "replace";
      this.p.draw();
    } else this.start("view",i);
    if (zoom) {
      const n = this.viewer.nodes.get(id);
      this.p.trajectory.setFollow(false);
      this.viewer.focusPoints([this.p.edits.nodes?.[id] || [n.x_m,n.y_m]]);
    }
  }

  pick(id) {
    const ids = this.p.points, i = ids.indexOf(id);
    switch (this.action) {
      case "append":
        if (ids.at(-1) !== id) this.change(ids.length,0,[id],"append");
        break;
      case "insert": {
        const at = this.index+1;
        let end = at;
        while (end < ids.length-1 && this.p.filled[end]) end++;
        this.change(at,end-at,[id]);
        break;
      }
      case "replace":
        this.via.push(id);
        this.ticket = {};
        el("notice").replaceChildren();
        this.p.draw();
        break;
      case "range":
        if (ids.indexOf(id,this.index+1) >= 0) this.select(ids.indexOf(id,this.index+1));
        else el("notice").textContent = "请选择序列中位于起点之后的节点";
        break;
      default: {
        const closed = ids.length > 1 && ids[0] === ids.at(-1);
        if (!closed) {
          if (ids.length === 0) {
            this.change(0,0,[id],"append");
            break;
          }
          if ((ids.length >= 2 && id === ids[0]) || i < 0) {
            this.change(ids.length,0,[id],"append");
            break;
          }
        }
        this.start("view",i,id);
      }
    }
  }

  draw() {
    const p = this.p, ids = p.points, last = ids.length-1, i = this.index;
    const a = el("actions"), list = el("list"), c = el("context");
    el("nodes").hidden = p.mode !== "pick";
    this.viewer.activeNode = p.mode === "pick" ? this.via.at(-1) ?? this.id : null;
    a.replaceChildren();
    list.replaceChildren();
    c.replaceChildren();
    if (p.mode !== "pick") return;
    const closed = last > 0 && ids[0] === ids[last];
    button(a,"查看",()=>this.start("view")).setAttribute("aria-pressed",this.action==="view");
    if (closed) {
      let cut = last;
      while (cut > 1 && p.filled[cut-1]) cut--;
      button(a,"取消闭合",()=>this.change(cut,ids.length-cut,[],"view"));
      button(a,"继续编辑",()=>this.change(cut,ids.length-cut,[],"append")).title =
        "撤去回程，接着从 " + ids[cut-1] + " 追加";
    } else {
      button(a,"追加选点",()=>this.start("append",last)).setAttribute("aria-pressed",this.action==="append");
      if (last > 0) {
        const closeBtn = button(a,"一键闭合",()=>this.change(ids.length,0,[ids[0]],"append"));
        closeBtn.classList.add("btn-primary");
        closeBtn.title = "连回起点 " + ids[0] + " 形成闭环";
      }
      if (last >= 0) {
        button(a,"退回一点",()=>this.change(last,1,[],"append")).title = "删除末尾节点 " + ids[last];
      }
    }
    ids.forEach((id,k)=>{
      if (k) list.append(" › ");
      const b = button(list,id,()=>this.select(k,true));
      b.classList.toggle("filled",!!p.filled[k]);
      b.title = p.filled[k] ? "自动补齐" : "指定节点";
      b.setAttribute("aria-pressed",k===i || k===this.end);
    });
    if (p.filled.some(Boolean)) a.append("虚线 · 补路 "+p.filled.filter(Boolean).length+" 点");
    const active = list.querySelector('[aria-pressed="true"]');
    if (active) list.scrollTop = active.offsetTop - list.clientHeight/2;
    const cancel = ()=>button(c,"取消",()=>this.start("view",i));
    if (this.action === "range" || this.action === "insert") {
      c.append(this.action === "range" ? ids[i]+" → 选择后方终点" : "在 "+ids[i]+" 后插入路网节点");
      cancel();
    } else if (this.action === "replace") {
      c.append("替换区间 "+[ids[i],...this.via,ids[this.end]].join(" → "));
      if (this.via.length) button(c,"退一点",()=>{ this.via.pop(); this.ticket = {}; el("notice").replaceChildren(); p.draw(); });
      button(c,this.via.length ? "替换区间" : "重连两端",()=>this.change(i+1,this.end-i-1,this.via));
      cancel();
    } else if (this.action === "view" && this.id != null) {
      c.append(this.id+" 出口 "+this.viewer.exits(this.id));
      if (i < 0) return;
      button(c,"删除节点",()=>this.change(i,1,[],!closed && i===last ? "append" : "view"));
      if (!closed || i<last) button(c,"插入节点",()=>this.start("insert"));
      if (i < last) {
        button(c,"从这里重新规划",()=>this.change(i+1,last-i,[],"append"));
        button(c,"替换区间",()=>this.start("range"));
      }
    }
  }

  explain(ids,k) {
    const u = ids[k-1], v = ids[k];
    const prev = ids.slice(0,k-1).reverse().find(n=>this.viewer.edges.has(link(n,v)));
    return u+" 无法直接前往 "+v+"。直接出口为 "+this.viewer.exits(u)+"。"+
      (prev == null ? "" : "可考虑从 "+prev+" 直接前往 "+v+"。");
  }

  async change(at,count,added,after="view") {
    const p = this.p, notice = el("notice"), fill = el("auto").checked;
    const ticket = this.ticket = {}, revision = p.revision;
    const current = ()=>ticket===this.ticket && revision===p.revision;
    const anchors = [...p.points];
    anchors.splice(at,count,...added);
    const flags = [...p.filled];
    flags.splice(at,count,...added.map(()=>false));
    // After trimming, the new endpoints must survive a close / reopen cycle.
    if (flags.length) flags[0] = flags[flags.length-1] = false;
    const gap = anchors.findIndex((v,k)=>k && !this.viewer.edges.has(link(anchors[k-1],v)));
    const hint = gap < 0 ? "" : this.explain(anchors,gap);
    const offerShortcut = ()=>{
      if (gap !== anchors.length-1 || at!==p.points.length || at<2 ||
          !this.viewer.edges.has(link(anchors[at-2],anchors[at]))) return;
      button(notice,"删除 "+anchors[at-1]+" 并接到 "+anchors[at],
        ()=>this.change(at-1,1,added,"append"));
    };
    if (gap >= 0 && !fill) { notice.textContent = hint; offerShortcut(); return; }
    notice.textContent = "正在校验…";
    const preview = async (nodes,fill,edits)=>{
      const {status,body} = await p.post("/api/routes/preview",{nodes,fill,edits,network_id:p.network});
      if (status !== 200) throw new Error(body.reason || "无法连接");
      return body;
    };
    try {
      // Direct edges stay fixed. Include the prefix so the planner sees the incoming heading.
      let plan = gap >= 0 ? await preview(anchors,true,{}) : null;
      if (!current()) return;
      const ids = plan?.nodes || anchors;
      const filled = [], reasons = [];
      let j = 0, focus = -1;
      for (let k=0;k<anchors.length;k++) {
        const from = j-1;
        while (j < ids.length && ids[j] !== anchors[k]) filled[j++] = true;
        if (j === ids.length) throw new Error("补路结果缺少指定节点");
        if (j-from > 1) {
          const u = this.viewer.nodes.get(ids[from]), v = this.viewer.nodes.get(ids[j]);
          const d = Math.hypot(u.x_m-v.x_m,u.y_m-v.y_m);
          let length = 0;
          for (let t=from;t<j;t++) length += this.viewer.edges.get(link(ids[t],ids[t+1])).length_m;
          if (length > 3*d && length-d > 1 && !(k===anchors.length-1 && plan.closed && length <= 5*d))
            reasons.push(u.id+" → "+v.id+" 绕行 "+length.toFixed(2)+" m，直距 "+d.toFixed(2)+" m");
        }
        if (k === at+added.length-1) focus = j;
        filled[j++] = flags[k] || false;
      }
      if (ids.length===p.points.length && ids.every((id,k)=>id===p.points[k]) &&
          !(added.length && filled.some((flag,k)=>flag!==p.filled[k]))) {
        notice.textContent = "路线未变化。自动补路仍经过原节点，可扩大替换区间或另选途经节点。";
        return;
      }
      const {kept,lost} = retain(p.edits,ids);
      if (ids.length >= 2 && (!plan || Object.keys(kept).length)) plan = await preview(ids,false,kept);
      if (!current()) return;
      if (lost.length) reasons.push("将移除以下微调或经过点 "+lost.join("、"));
      reasons.push(...(plan?.blocked || []));
      const commit = ()=>{
        if (!current()) return;
        p.remember();
        p.revision++;
        p.points = ids;
        p.filled = filled;
        p.edits = kept;
        p.preset = el("preset").value = p.section = p.selected = "";
        this.reset(plan?.closed ? "view" : after,after==="append" ? ids.length-1 : Math.max(-1,focus));
        p.show(plan);
      };
      if (!reasons.length) return commit();
      const blockedWarn = plan?.blocked.length ? "警告：候选路线含不可装载段，采用后仅可继续选点或微调，不可直接装载" : "";
      notice.textContent = [hint,blockedWarn,...reasons,"草稿未变 · 候选 "+(plan ? plan.length_m.toFixed(3)+" m" : ""),ids.join(" → ")].filter(Boolean).join("\n")+"\n";
      offerShortcut();
      if (plan) button(notice,"采用候选",commit);
      button(notice,"放弃候选",()=>this.start(after==="append" ? "append" : "view",after==="append" ? p.points.length-1 : Math.min(at-1,p.points.length-1)));
    } catch (err) {
      if (current()) notice.textContent = hint+" "+err.message+"，已保留草稿";
    }
  }
}
