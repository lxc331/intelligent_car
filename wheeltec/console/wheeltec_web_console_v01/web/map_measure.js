import { between, cm, coords, distance, project, xy } from "./survey_geometry.js";

const el=id=>document.getElementById("ruler-"+id);
const instructions={
  chord:"点 A、B，量直线距离",
  normal:"先点待测点 P，再点 A、B 定义直线",
  route:"按行驶方向点起终点，自动投影到草稿。闭环可跨起点",
  nodes:"依次点击两个公共节点，显示直距与草稿沿程"
};
function station(points,p) {
  let best={d:Infinity};
  for (let i=1;i<points.length;i++) {
    const a=points[i-1],b=points[i], r=project(p,xy(a),xy(b));
    if (r.d<best.d) best={...r,s:a.s+r.t*(b.s-a.s)};
  }
  return best;
}

export class MapMeasure {
  constructor(viewer) {
    this.viewer=viewer;
    el("kind").onchange=el("reset").onclick=()=>this.reset();
    this.reset();
  }
  get kind() { return el("kind").value; }
  reset() {
    this.picks=[]; this.lines=[]; this.result="";
    el("hint").textContent=instructions[this.kind];
    el("values").textContent="";
    this.viewer.render();
  }
  click(p) {
    const kind=this.kind;
    if (this.picks.length===(kind==="normal"?3:2)) this.reset();
    let id;
    if (kind==="nodes") {
      const candidates=[...this.viewer.nodes.values()].map(n=>({id:n.id,p:[n.x_m,n.y_m]}));
      const best=candidates.sort((a,b)=>distance(p,a.p)-distance(p,b.p))[0];
      if (distance(best.p,p)>15*this.viewer.bundle.map_meta.resolution_m/this.viewer.scale) {
        el("hint").textContent="请靠近公共节点点击";
        return;
      }
      id=best.id; p=best.p;
    }
    if (kind==="route"&&!this.data) {
      el("hint").textContent="等待有效路线";
      return;
    }
    const pick={p,id};
    if (kind==="route") {
      pick.at=station(this.data.points,p);
      pick.p=pick.at.foot;
    }
    this.picks.push(pick);
    const [a,b,c]=this.picks.map(o=>o.p);
    if (kind==="normal" && c) {
      if (distance(b,c)<1e-6) {this.picks.pop();el("hint").textContent="请重新选择 B，不能与 A 重合";return;}
      const {d,foot,t}=project(a,b,c,false);
      this.lines=[[b,c],[a,foot]];
      if (t<0 || t>1) this.lines.push([t<0?b:c,foot]);
      this.result="垂距 "+cm(d)+(t<0||t>1?"（延长线）":"");
    } else if (kind!=="normal" && b) {
      this.lines=[[a,b]];
      this.result="直距 "+cm(distance(a,b));
      if (kind==="route" || kind==="nodes") this.along();
    }
    el("values").textContent=[this.result,...this.picks.map(({id,p},i)=>
      (id??(kind==="normal"?"PAB":"AB")[i])+"　"+coords(p))].filter(Boolean).join("\n");
    this.viewer.render();
  }
  along() {
    if (!this.data) return;
    const {points,plan,sections}=this.data;
    let [from,to]=this.picks.map(p=>p.at?.s);
    if (this.kind==="nodes") {
      const ids=plan.nodes;
      const pos=[0,...sections.map(s=>points[s.end].s)];
      const i=ids.indexOf(this.picks[0].id);
      let j=ids.indexOf(this.picks[1].id,i+1);
      if (j<0 && plan.closed) j=ids.indexOf(this.picks[1].id);
      if (i<0||j<0||i===j||ids.length!==pos.length) {
        this.result+=" · 无对应有向路段";return;
      }
      from=pos[i];to=pos[j];
    }
    if (to<from && !plan.closed) { this.result+=" · 开放路线方向相反";return; }
    const length=points.at(-1).s;
    const first=points.find(p=>p.s>=from),last=points.find(p=>p.s>=to);
    const at=(s,b)=>b.s===s?xy(b):between(xy(points[b.index-1]),xy(b),
      (s-points[b.index-1].s)/(b.s-points[b.index-1].s));
    const range=(a,b)=>points.filter(p=>p.s>a&&p.s<b).map(xy);
    const middle=to<from?[...range(from,Infinity),...range(0,to)]:range(from,to);
    this.lines.push([at(from,first),...middle,at(to,last)]);
    this.result+=" · 沿草稿 "+cm(to-from+(to<from?length:0));
  }
  draw(g) {
    this.lines.forEach((path,i)=>g.stroke(path,i?"#ffe073":"#f0ffff",i?3:2,i?[]:[5,4]));
    this.picks.forEach(({p,id},i)=>{
      g.point(p,"#ffe073",5);
      g.label(p,String(id??(this.kind==="normal"?"PAB":"AB")[i]));
    });
    if (this.result) g.label(this.picks.at(-1).p,this.result,"#ffe073",7,20);
  }
}
