import { deg, footprint, world } from "./ackermann.js";
import { vehicle } from "./vehicle_overlay.js";
import { between, cm, coords, distance, dot, gap, heading, shift, xy } from "./survey_geometry.js";
import { markName, sides } from "./road_marks.js";

const el=id=>document.getElementById("park-"+id);
const offsets=[27,20,15,12,10,8,5,2,0];
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
const degrees=a=>deg(wrap(a)).toFixed(1)+"°";

// Advance by wheel travel, not by distance to the nearest map node.
function coast(frames,start,metres,model) {
  const rear=p=>world(p,-model.rear_axle_to_base_link);
  let p=frames[start];
  for (let i=start+1;i<frames.length && metres>0;i++) {
    const q=frames[i], ds=distance(rear(p),rear(q));
    if (ds>metres) {
      const t=metres/ds;
      const [x,y]=between(xy(p),xy(q),t);
      return {...p,x,y,yaw:p.yaw+wrap(q.yaw-p.yaw)*t};
    }
    metres-=ds; p=q;
  }
  return metres>1e-6?null:p;
}

export function crossingGap(car,mark,yaw) {
  const [a,b]=sides(mark).sort(([a],[b])=>dot(a,b,yaw))[0];
  const normal=heading(a,b)+Math.PI/2;
  const align=Math.cos(yaw-normal);
  if (Math.abs(align)<.1) return {text:"请核对斑马线方向"};
  const [right,left]=car.body.slice(1,3);
  const pair=gap(right,left,a,b);
  const signed=p=>dot(a,p,normal)*Math.sign(align);
  const min=Math.min(signed(left),signed(right));
  const state=pair.d===0?"前沿与近边相交":min<0?"已过近边延长线，线段间距":"近边间距";
  return {pair,a,b,text:state+" "+cm(pair.d), min};
}

// Reproduce the index window and fixed public approach axis in TrafficLights.gate.
// All alternative thresholds are hypothetical, assuming persistent red/yellow.
export function parkingRows(data,viewer,id,roll,mark) {
  const {points,sections,predicted,model}=data;
  const source=id===250?271:278;
  const section=sections.find(s=>s.key===source+":"+id);
  if (!section) throw Error("当前路线缺少 "+source+" → "+id);
  const n=viewer.nodes.get(id), u=viewer.nodes.get(source);
  const node=[n.x_m,n.y_m], yaw=heading([u.x_m,u.y_m],node);
  const end=section.end;
  let start=end;
  while (start>0 && points[end].s-points[start].s<.27) start--;
  const remaining=p=>dot(node,xy(p),yaw);
  const first=predicted.findIndex(p=>p.index>=start);
  if (first<0 || predicted[first].index>end) throw Error("控制预测未到该灯区，检查路线限制");
  const rows=offsets.map(offset=>{
    const i=predicted.findIndex((p,j)=>j>=first && (offset===27 || p.index>=end || remaining(p)<=offset/100));
    if (i<0) return {offset};
    const trigger=predicted[i], final=coast(predicted,i,roll,model);
    if (!final) return {offset};
    const car=footprint(final,model);
    return {offset,trigger,final,car,error:wrap(final.yaw-yaw),left:remaining(final),
      actual:remaining(trigger),forced:offset!==27 && trigger.index>=end && remaining(trigger)>offset/100,
      clearance:mark?crossingGap(car,mark,yaw):null};
  });
  return {node,yaw,start,entry:predicted[first],rows};
}

// For an open route the simulated tracker actually stops. Extend only the
// last commanded curvature as a separate, explicitly hypothetical roll-out.
export function endpoint(data,roll,mark) {
  const {plan,model,points}=data;
  const {goal_trigger:trigger,goal_approach:entry}=plan.trajectory;
  if (!trigger) throw Error("未获得终点发零帧，请检查路线限制或预览服务版本");
  const node=xy(points.at(-1)), yaw=plan.end_yaw;
  const half=trigger.k*roll/2;
  const arc=roll*(half?Math.sin(half)/half:1);
  const rear=shift(world(trigger,-model.rear_axle_to_base_link),trigger.yaw+half,arc);
  const [x,y]=shift(rear,trigger.yaw+2*half,model.rear_axle_to_base_link);
  const final={x,y,yaw:trigger.yaw+2*half,k:trigger.k};
  const car=footprint(final,model);
  const row={trigger,final,car,error:wrap(final.yaw-yaw),left:dot(node,[x,y],yaw),
    actual:dot(node,xy(trigger),yaw),clearance:mark?crossingGap(car,mark,yaw):null};
  return {node,yaw,entry,rows:[row],end:true};
}

export class ParkingPreview {
  constructor(viewer,marks) {
    this.viewer=viewer; this.marks=marks;
    el("site").onchange=()=>this.refresh(true);
    el("cross").onchange=()=>this.refresh();
    el("roll").oninput=()=>this.refresh();
    el("focus").onclick=()=>this.focus();
    this.offset=27;
  }
  focus() {
    const n=this.viewer.nodes.get(+el("site").value);
    const p=this.data && !this.data.plan.closed?xy(this.data.points.at(-1)):n&&[n.x_m,n.y_m];
    if (p) this.viewer.focusPoints([p.map(v=>v-.32),p.map(v=>v+.32)]);
  }
  refresh(focus=false) {
    if (focus) this.focus();
    this.result=null;
    el("rows").replaceChildren();
    el("detail").textContent="";
    this.viewer.render();
    if (!this.data) { el("cross").replaceChildren(); el("model").textContent=""; return; }
    const open=!this.data.plan.closed;
    const id=open?this.data.plan.nodes.at(-1):+el("site").value;
    el("site").hidden=open;
    el("focus").textContent=open?"定位终点":"定位路口";
    el("table").hidden=open;
    el("model").textContent=open?"开放终点 · 照最后指令曲率外推滑行，灯控开启时不能装载开放路线。":
      "原速预测，沿预测轨迹估滑行。仅原小圈节点顺序有灯控映射。";
    el("model").textContent+="未叠加补偿，忽略转向迟滞，仅离线，不下发。";
    const marks=this.marks.items.map((m,i)=>({m,i})).filter(({m})=>m.type==="cross"&&m.site===String(id));
    const select=el("cross"), last=select.value;
    select.replaceChildren(new Option(marks.length?"请选择斑马线":"尚无该路口斑马线",""),
      ...marks.map(({m,i})=>new Option((i+1)+" · "+markName(m),i)));
    if (marks.some(o=>String(o.i)===last)) select.value=last;
    else if (marks.length===1) select.selectedIndex=1;
    const mark=this.marks.items[select.value];
    try {
      const roll=el("roll").valueAsNumber;
      if (!(roll>=0 && roll<=50)) throw Error("请输入 0 至 50 cm 滑行假设");
      this.result=open?endpoint(this.data,roll/100,mark):parkingRows(this.data,this.viewer,id,roll/100,mark);
      const {node,entry,rows}=this.result;
      el("entry").textContent=open?"终点 "+id+" · "+coords(node)+
        "\n"+(entry?"进入 20 cm 接近区 "+coords(xy(entry)):"未记录接近帧")+
        "\n终点容差判停，发零时距终点 "+cm(distance(node,xy(rows[0].trigger))):
        id+" 节点 ("+coords(node)+")\n观察区首帧 "+coords(xy(entry))+
        "\n假设持续红黄灯 · 27 cm 档入区即发零，其余档仅比较触发位置，未模拟减速。0 cm 仅供离线对照，不可下发。";
      if (!open) for (const row of rows) {
        const b=document.createElement("button");
        b.className="btn";
        b.disabled=!row.final;
        b.setAttribute("aria-pressed",row.offset===this.offset);
        const values=[row.offset===27?"27 默认":String(row.offset),row.final?degrees(row.error):"—",
          row.final?(row.left*100).toFixed(1):"—",row.clearance?.pair?
            (row.clearance.pair.d===0?"相交 ":row.clearance.min<0?"已过 ":"")+(row.clearance.pair.d*100).toFixed(1):"—"];
        for (const text of values) {
          const span=document.createElement("span"); span.textContent=text; b.append(span);
        }
        b.onclick=()=>{this.offset=row.offset; this.refresh();};
        el("rows").append(b);
      }
      const row=this.row;
      if (!row?.final) throw Error("预测未覆盖该档或滑行末端");
      const {car,trigger,final,error,clearance}=row;
      el("detail").textContent="发零 "+coords(xy(trigger))+"\n发零投影余距 "+cm(row.actual)+(row.forced?"（已到节点索引）":"")+
        " · 航向 "+degrees(trigger.yaw)+" → "+degrees(final.yaw)+
        "\n"+(Math.abs(deg(error))<=5?"基本转正":"仍有夹角")+"（以车道方向 ±5° 示意）"+
        "\n"+(clearance?markName(mark)+" · "+clearance.text:"斑马线待标定，无法推算车头间距")+
        "\n白点定位 "+coords(car.base)+"\n粉点后轴 "+coords(car.rear)+"\n黄点车头 "+coords(car.nose)+
        "\n左前角 "+coords(car.body[2])+"\n右前角 "+coords(car.body[1]);
      this.viewer.render();
    } catch(e) { el("entry").textContent=e.message; }
  }
  get row() { return this.result?.end?this.result.rows[0]:this.result?.rows.find(r=>r.offset===this.offset); }
  draw(g) {
    if (!this.row?.final) return;
    const {node,entry}=this.result;
    const {trigger,car,final,clearance}=this.row;
    const model=this.data.model;
    const ghost=footprint(trigger,model).body;
    vehicle(this.viewer.ctx,g.unit,car,final,model,g.stroke);
    g.stroke([...ghost,ghost[0]],"#ff9a67",2,[5,4]);
    g.stroke([car.body[1],car.body[2]],"#ffe276",2.5);
    for (const p of [car.body[1],car.nose,car.body[2]]) g.point(p,"#ffe276",3.5);
    g.point(node,"#a6ffba"); g.label(node,this.result.end?"终点":el("site").value,"#a6ffba",9,19);
    if (entry) { g.point(xy(entry),"#93dbff"); g.label(xy(entry),"入区","#93dbff",-35,-12); }
    g.point(xy(trigger),"#ff9a67",3); g.label(xy(trigger),"发零","#ff9a67",-34,19);
    g.point(car.base,"white"); g.label(car.base,"估停");
    if (clearance?.pair && document.getElementById("mark-visible").checked) {
      const {a,b,pair}=clearance;
      g.stroke([a,b],"#ffe276",3);
      g.stroke([pair.p,pair.q],"#fff",2,[3,3]);
      g.label(b,"近边 "+cm(pair.d),"#ffe276");
    }
  }
}
