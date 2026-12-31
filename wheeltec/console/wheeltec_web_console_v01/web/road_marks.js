import { between, distance, dot, heading, project, shift } from "./survey_geometry.js";
import { deg } from "./ackermann.js";
import { rounded } from "./route_geometry.js";

const el=id=>document.getElementById("mark-"+id);
const types={cross:"斑马线",stop:"停止线",edge:"道路边界",pin:"参考点"};
export const sources={manual:"人工标注",estimate:"估算",measured:"现场实测"};
const colors={manual:"#bca4ff",estimate:"#ffbe72",measured:"#69edff"};
// A–B is the centre segment across a stripe. Its width extends equally either side.
export function sides({a,b,width}) {
  const normal=heading(a,b)+Math.PI/2;
  return [-1,1].map(sign=>[a,b].map(p=>shift(p,normal,sign*width/2)));
}
export function markName(m) {
  return [m.site,m.pinId,m.name || types[m.type],sources[m.source]].filter(Boolean).join(" · ");
}
function handles(m,unit) {
  if (!m.b) return {move:m.a};
  const move=between(m.a,m.b);
  // Keep the width handle clear of the centre grip, even for a thin stripe.
  const width=shift(move,heading(m.a,m.b)+Math.PI/2,m.width/2+14*unit);
  return {move,a:m.a,b:m.b,width};
}

export class RoadMarks {
  constructor(viewer,meta) {
    this.viewer=viewer;
    this.meta=meta;
    this.key="wheeltec.marks."+meta.map_version+"."+meta.network_id;
    this.items=[];
    this.history=[];
    this.index=-1;
    this.original=null;
    try {
      this.original=localStorage.getItem(this.key);
      if (this.original) this.items=this.validate(JSON.parse(this.original));
    } catch { this.bad=true; }
    el("visible").onchange=()=>{ this.cancel(); this.refresh(); };
    el("new").onclick=()=>{
      if (this.creating) this.cancel();
      else {
        el("visible").checked=true;
        this.creating=el("type").value;
        this.index=-1;
      }
      this.refresh();
    };
    el("list").onchange=()=>{
      this.cancel(); this.index=Number(el("list").value);
      if (this.current) el("visible").checked=true;
      this.refresh();
      if (this.current) this.viewer.focusPoints([this.current.a,this.current.b].filter(Boolean));
    };
    el("binding").onchange=()=>this.update({site:el("binding").value});
    el("pin").onchange=()=>this.update({pinId:el("pin").value.trim()});
    el("site").onchange=()=>{ el("locate").disabled=!el("site").value; };
    el("locate").onclick=()=>{
      const n=viewer.nodes.get(Number(el("site").value));
      if (n) viewer.focusPoints([[n.x_m,n.y_m]]);
    };
    el("delete").onclick=()=>this.commit(this.items.filter((_,i)=>i!==this.index),-1);
    el("undo").onclick=()=>{
      this.cancel();
      if (this.history.length) Object.assign(this,this.history.pop());
      this.refresh();
    };
    el("save").onclick=()=>{
      try {
        if (this.bad || localStorage.getItem(this.key)!==this.original)
          throw Error("存档异常或其他页面已修改，请先导出当前标注");
        const data=JSON.stringify(this.packet());
        localStorage.setItem(this.key,data);
        this.original=data;
        this.refresh("已保存到当前浏览器");
      } catch(e) { this.refresh(e.message); }
    };
    for (const key of ["name","source","ax","ay","bx","by","length","width","angle"]) {
      el(key).onchange=()=>this.input(key);
      el(key).onkeydown=e=>{if (e.key==="Enter") el(key).blur();};
    }
    this.refresh();
  }

  get current() { return this.items[this.index]; }
  packet() { return {...this.meta,kind:"marks",items:this.items}; }
  validate(data) {
    const [x0,y0,x1,y1]=this.viewer.bundle.map_meta.extent_xy_m;
    const inside=p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)&&
      p[0]>=x0&&p[0]<x1&&p[1]>=y0&&p[1]<y1;
    if (!Object.keys(this.meta).every(k=>data?.[k]===this.meta[k]) ||
        data.kind!=="marks" || !Array.isArray(data.items)) throw Error("地图或标注版本不兼容");
    const pins=new Set();
    for (const m of data.items) {
      if (m?.pinId!==undefined) {
        if (m.type!=="pin" || typeof m.pinId!=="string" || m.pinId.length>32 || pins.has(m.pinId))
          throw Error("物理参照编号须唯一，最长 32 字符");
        if (m.pinId) pins.add(m.pinId);
      }
      if (!m || typeof m.type!=="string" || typeof m.source!=="string" || !Object.hasOwn(types,m.type) || !Object.hasOwn(sources,m.source) ||
          !["","250","296"].includes(m.site) || typeof m.name!=="string" || m.name.length>40 ||
          !inside(m.a) || (m.type==="pin" ? m.b!=null || m.width!==0 :
            !inside(m.b) || distance(m.a,m.b)<.001 || !Number.isFinite(m.width) ||
            m.width<.001 || !sides(m).flat().every(inside)))
        throw Error("请检查标注类型、坐标与尺寸，范围须在地图内");
    }
    return data.items;
  }
  cancel() { this.first=this.creating=this.ghost=null; }
  commit(items,index) {
    try { this.validate({...this.packet(),items}); }
    catch(e) { this.refresh(e.message); return false; }
    this.history.push({items:this.items,index:this.index});
    if (this.history.length>60) this.history.shift();
    this.items=items; this.index=index; this.cancel(); this.refresh();
    return true;
  }
  update(patch) {
    const m={...this.current,...patch};
    if (this.current.source==="measured" && !("source" in patch) && !("name" in patch) && !("pinId" in patch))
      m.source="manual";
    this.commit(this.items.map((item,i)=>i===this.index?m:item),this.index);
  }
  input(key) {
    const m=this.current;
    if (!m) return;
    if (key==="source" || key==="name") return this.update({[key]:el(key).value});
    const v=el(key).valueAsNumber;
    if (!Number.isFinite(v) || (["width","length"].includes(key)&&v<.1)) return this.refresh("请输入有效尺寸");
    if (key==="width") return this.update({width:v/100});
    if (key==="length" || key==="angle") {
      const yaw=key==="angle"?v*Math.PI/180:heading(m.a,m.b);
      return this.update({b:rounded(shift(m.a,yaw,key==="length"?v/100:distance(m.a,m.b)))});
    }
    const p=[...m[key[0]]]; p[key[1]==="x"?0:1]=v;
    this.update({[key[0]]:p});
  }
  refresh(message) {
    const m=this.current, visible=el("visible").checked;
    el("locate").disabled=!el("site").value;
    el("count").textContent=this.items.length;
    el("list").replaceChildren(new Option("选择标注",-1),...this.items.map((item,i)=>new Option((i+1)+" · "+markName(item),i)));
    el("list").value=this.index;
    el("new").textContent=this.creating?"取消":"新建";
    el("type").disabled=!!this.creating;
    el("undo").disabled=!this.history.length;
    el("fields").hidden=!m;
    if (m) {
      el("binding").value=m.site;
      el("line").hidden=!m.b;
      el("pin-row").hidden=m.type!=="pin";
      el("pin").value=m.pinId || "";
      el("name").value=m.name; el("source").value=m.source;
      el("ax").value=m.a[0]; el("ay").value=m.a[1];
      if (m.b) {
        el("bx").value=m.b[0]; el("by").value=m.b[1];
        el("length").value=(distance(m.a,m.b)*100).toFixed(2);
        el("width").value=+(m.width*100).toFixed(3);
        el("angle").value=deg(heading(m.a,m.b)).toFixed(2);
      }
    }
    el("hint").textContent=message || (this.bad?"本机标注读取失败，已保护原存档":this.creating?
      (this.creating==="pin"?"单击地图放置参考点":this.first?"再点 B 端点":"先点中心线 A 端点，再点 B") :
      !visible?"标注已隐藏":m?.b?"拖白点平移、彩点调端点、黄点调宽。尺寸以 A 为起点。":"选择类型后点新建，空白处拖动平移地图");
    el("dirty").textContent=JSON.stringify(this.packet())!==(this.original||JSON.stringify({...this.packet(),items:[]}))?"未保存":"";
    this.viewer.render();
  }
  hit(p) {
    if (this.creating || !el("visible").checked) return;
    const tolerance=10*this.viewer.bundle.map_meta.resolution_m/this.viewer.scale;
    if (this.current) {
      const nearest=Object.entries(handles(this.current,tolerance/10)).sort((a,b)=>distance(a[1],p)-distance(b[1],p))[0];
      if (distance(nearest[1],p)<tolerance) return {index:this.index,key:nearest[0],p};
    }
    const index=this.items.findLastIndex(m=>m.b?project(p,m.a,m.b).d<=m.width/2+tolerance:distance(m.a,p)<tolerance);
    if (index>=0) return {index,key:"move",p};
  }
  move({index,key,p},q) {
    const m=this.items[index];
    const translate=a=>rounded(a.map((v,i)=>v+q[i]-p[i]));
    const width=m.b && m.width+2*dot(q,p,heading(m.a,m.b)+Math.PI/2);
    const patch=key==="move"?{a:translate(m.a),b:m.b&&translate(m.b)}:key==="width"?
      {width:Math.max(.001,width)}:{[key]:rounded(q)};
    this.ghost={index,patch};
  }
  click(hit,q) {
    if (hit) {
      this.index=hit.index;
      if (this.ghost) {
        const {patch}=this.ghost; this.ghost=null;
        return this.update(patch);
      }
    } else if (this.creating) {
      const type=this.creating, p=rounded(q);
      if (type!=="pin" && !this.first) { this.first=p; return this.refresh(); }
      const item={type,site:el("site").value,name:"",source:"manual",a:this.first||p,
        b:this.first?p:null,width:type==="pin"?0:type==="cross" ? .1 : .01};
      if (type==="pin") {
        let i=1;
        while (this.items.some(m=>m.pinId==="P"+i)) i++;
        item.pinId="P"+i;
      }
      if (!this.commit([...this.items,item],this.items.length)) { this.first=null; this.viewer.render(); }
      return;
    } else this.index=-1;
    this.refresh();
  }
  draw(g,editing) {
    if (!el("visible").checked) return;
    this.items.forEach((item,i)=>{
      const m=this.ghost?.index===i?{...item,...this.ghost.patch}:item;
      const color=colors[m.source], active=editing&&this.index===i;
      if (m.b) {
        const [[a,b],[c,d]]=sides(m);
        g.fill([a,b,d,c],color+"38");
        if (m.type==="cross") {
          const n=Math.min(60,Math.max(3,Math.round(distance(a,b)/.05)));
          for (let j=0;j<n;j++) g.fill([between(a,b,j/n),between(a,b,(j+.55)/n),
            between(c,d,(j+.55)/n),between(c,d,j/n)],color+"88");
        }
        g.stroke([a,b,d,c,a],color,1.5,m.source==="estimate"?[4,4]:[]);
        if (active) {
          const h=handles(m,g.unit);
          g.stroke([h.move,h.width],"#ffda72",1);
          g.point(h.width,"#ffda72",5);
          g.point(m.a,color,5); g.point(m.b,color,5);
          g.label(m.a,"A",color,5,16); g.label(m.b,"B",color,5,16);
        }
      } else g.point(m.a,color,6);
      if (active) g.point(handles(m,g.unit).move,"#fff",5);
      g.label(m.a,(i+1)+" "+markName(m),color);
    });
    if (editing && this.first) g.point(this.first,"#fff",6);
  }
}
