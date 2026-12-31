// Migration appends only; quick import also previews the validated copy. Neither sends car commands.
const el=id=>document.getElementById("transfer-"+id);
const route=id=>document.getElementById("route-"+id);
const scopes={shared:"共用","wheeltec-01":"1 号","wheeltec-02":"2 号"};
const revision=name=>Number(name.match(/ v(\d+)$/)?.[1])||1;
function checkName(name,scope) {
  if (!Object.hasOwn(scopes,scope) || typeof name!=="string" || !name.trim() ||
      name.length>(scope==="shared"?32:27) || name!==name.trim() ||
      /[\p{C}\p{Zl}\p{Zp}]/u.test(name) || /^【[12] 号】/.test(name))
    throw Error("请核对名称和车辆范围，专用路线最多 27 字");
}

export class SurveyTransfer {
  constructor(planner,marks,meta) {
    this.planner=planner; this.marks=marks; this.meta=meta;
    const exportFile=kind=>{
      try {
        const packet=this.packet(kind);
        const url=URL.createObjectURL(new Blob([JSON.stringify(packet,null,2)],{type:"application/json"}));
        const link=document.createElement("a");
        link.download="WHEELTEC-"+meta.network_id.slice(0,8)+"-"+(packet.route?.name||"道路标注").replace(/[\\/:*?"<>|]/g,"_")+".json";
        link.href=url;
        link.click();
        setTimeout(()=>URL.revokeObjectURL(url),30000);
        el("hint").textContent="已生成 "+link.download;
      } catch(e) { el("hint").textContent=e.message; }
    };
    el("export").onclick=()=>exportFile(el("kind").value);
    route("quick-export").onclick=()=>{
      exportFile("draft");
      route("feedback").textContent=el("hint").textContent;
    };
    // Separate file inputs: canceling one chooser cannot affect the other.
    for (const quick of [false,true]) {
      const input=quick ? route("quick-file") : el("file");
      const button=quick ? route("quick-import") : el("import");
      const feedback=quick ? route("feedback") : el("hint");
      button.onclick=()=>input.click();
      input.onchange=async()=>{
        const file=input.files[0];
        input.value="";
        if (!file) return;
        const revision=planner.revision, name=route("name").value, scope=route("scope").value;
        el("import").disabled=route("quick-import").disabled=true;
        try {
          const packet=JSON.parse(await file.text());
          if (quick && packet?.kind!=="route") throw Error("请选择路线文件；标注请用标定工具的迁移功能");
          const result=await this.add(packet);
          if (typeof result==="string") { feedback.textContent=result; return; }
          const unchanged=planner.revision===revision && route("name").value===name && route("scope").value===scope;
          if (quick && unchanged) {
            await planner.preview(result.item,result.plan);
            if (planner.plan===result.plan) feedback.textContent=result.message+" · 已预览，可撤销";
          } else feedback.textContent=result.message+" · 草稿未变";
        } catch(e) {
          feedback.textContent="导入失败 · "+e.message;
        } finally {
          el("import").disabled=route("quick-import").disabled=false;
        }
      };
    }
  }
  packet(kind) {
    if (kind==="marks") return this.marks.packet();
    const {planner:p}=this;
    let item=p.all[route("saved").value];
    if (kind==="draft") {
      if (!p.plan) throw Error("请先生成有效路线");
      const name=route("name").value.trim() || p.plan.name || "未命名草稿";
      const cs=Number(document.getElementById("cruise-speed")?.value);
      const ts=Number(document.getElementById("turn-speed-select")?.value);
      item={...p.plan,name,scope:route("scope").value,filled:p.filled,auto:route("auto").checked,
        ...(Number.isFinite(cs)&&cs>0?{cruise_speed:cs}:{}),
        ...(Number.isFinite(ts)&&ts>0?{turn_speed:ts}:{})};
    }
    if (!item) throw Error("请先在“我的路线”下拉框选择路线");
    const {name,scope,nodes,edits={},fill=false,filled,auto,cruise_speed,turn_speed}=item;
    checkName(name,scope);
    return {...this.meta,kind:"route",route:{name,scope,nodes,edits,fill,filled,auto,
      ...(Number.isFinite(cruise_speed)?{cruise_speed}:{}),
      ...(Number.isFinite(turn_speed)?{turn_speed}:{}),
      version:item.version||revision(name)}};
  }
  async add(packet) {
    if (!Object.keys(this.meta).every(k=>packet?.[k]===this.meta[k]))
      throw Error("地图、路网或文件版本不一致");
    if (packet.kind==="marks") {
      const items=this.marks.validate(packet);
      const combined=[...this.marks.items];
      const seen=new Set(combined.map(m=>JSON.stringify(m)));
      for (const m of items) {
        const key=JSON.stringify(m);
        if (!seen.has(key)) { combined.push(m); seen.add(key); }
      }
      const count=combined.length-this.marks.items.length;
      if (!count) return "没有新标注";
      if (!this.marks.commit(combined,-1)) throw Error("无法合并标注");
      document.getElementById("mark-visible").checked=true;
      this.marks.refresh();
      return "已合并 "+count+" 条，请到标注页核对并保存，可撤销";
    }
    if (packet.kind!=="route" || !packet.route) throw Error("请选择路线或标注 JSON");
    const {scope,nodes,edits,fill,version,filled,auto,cruise_speed,turn_speed}=packet.route;
    let {name}=packet.route;
    checkName(name,scope);
    if (!Number.isSafeInteger(version)||version<1||typeof fill!=="boolean"||!edits||typeof edits!=="object")
      throw Error("路线版本或编辑内容不完整");
    const p=this.planner;
    const {status,body}=await p.post("/api/routes/preview",{network_id:p.network,nodes,edits,fill});
    if (status!==200 || body.network_id!==p.network) throw Error(body.reason||"路线校验失败");
    // Re-read after awaiting validation so a second tab's just-saved route is retained.
    const stored=JSON.parse(localStorage.getItem(p.storage)??"[]");
    if (!Array.isArray(stored)) throw Error("本机路线库存档异常，未写入");
    const occupied=title=>[...stored,...p.all].some(r=>r?.name===title&&(r.scope||"shared")===scope);
    const conflict=occupied(name);
    if (conflict) {
      const base=name.replace(/ v\d+$/,"");
      let i=version<999999999?version+1:2;
      do {
        const suffix=" v"+i++;
        name=base.slice(0,(scope==="shared"?32:27)-suffix.length)+suffix;
      } while (occupied(name));
    }
    const item={name,scope,nodes:body.nodes,edits:body.edits,fill:false,
      ...(Number.isFinite(cruise_speed)&&cruise_speed>0?{cruise_speed}:{}),
      ...(Number.isFinite(turn_speed)&&turn_speed>0?{turn_speed}:{}),
      version:conflict?revision(name):version,map_version:this.meta.map_version};
    if (!fill && Array.isArray(filled) && filled.length===body.nodes.length &&
        filled.every(v=>typeof v==="boolean")) item.filled=filled;
    if (typeof auto==="boolean") item.auto=auto;
    localStorage.setItem(p.storage,JSON.stringify([item,...stored]));
    p.refreshSaved("本机 · "+scopes[scope]+" · "+name);
    return {item,plan:body,message:(conflict?"同名已另存为 ":"已导入本机 ")+name};
  }
}
