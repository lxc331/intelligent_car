import {MapView,at,mix,rounded,wrap} from './canvas.js';
import {line} from './vehicle_overlay.js';
import {insertPoint,revertPoint} from './route_geometry.js';
import {fitRuns} from './fit.js';
import {simulated} from './demo.js';
import {initParking} from './parking.js';
import {onMap,teachingBytes,validateTeaching} from './teaching_format.js';

const $=id=>document.getElementById(id);
const clone=structuredClone, deg=180/Math.PI;
const show=(id,yes)=>$(id).hidden=!yes;
const note=(id,s)=>$(id).textContent=s;
const key=x=>typeof x==='string'&&x.startsWith('U')?x:Number(x);
const options=(id,items,value)=>{
  $(id).replaceChildren(...items.map(([id,name])=>new Option(name,id)));
  if(items.some(([id])=>String(id)===String(value)))$(id).value=value;
};
let toastTimer;
function toast(s){
  clearTimeout(toastTimer);note('toast',s);show('toast',true);
  toastTimer=setTimeout(()=>show('toast',false),3800);
}
async function api(url,body){
  const r=await fetch('/'+url,body?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}:{});
  if(!r.headers.get('Content-Type')?.includes('application/json'))throw Error('离线服务不可用');
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'读取失败');
  return data;
}
const [bundle,demo,history]=await Promise.all(['map','demo.json','small_loop_history.json'].map(s=>api(s)));
const {map_version,network_id,network_sha256,frame_id,extent_xy_m}=bundle.map_meta;
const meta={format:1,frame:frame_id,map_version,network_id,network_sha256};
const prefix='wheeltec.lab.1.'+network_id+'.';
const blank=()=>({...meta,kind:'extension',name:'未命名扩展',nodes:[],edges:[],start:null,end:1,toward:123});
let layer=clone(demo),sel=null,tab='plan',generation=0,compareGen=0,mode='select';
let before,fitData,candidate,activeRun,showingCandidate=false;
let previewKind='route';
const undo=[],redo=[],versions=[],runs=[];
const view=new MapView(bundle,{click,begin,move,done});
const types={parking:'车位',normal:'节点',merge:'汇入',gate:'道闸',anchor:'虚拟'};
const node=id=>layer.nodes.find(n=>n.id===id);
const label=id=>node(id)?.name??String(id);
const edgeName=e=>label(e.u)+' → '+label(e.v);
const pos=p=>p.map(x=>Number((100*x).toFixed(2)));
const valid=([x,y])=>onMap(x,y,extent_xy_m);
const snapshot=()=>({layer:clone(layer),sel:clone(sel)});
function remember(saved=snapshot()){
  undo.push(saved);if(undo.length>60)undo.shift();
  redo.length=0;
}
function mutate(fn,preview=true){
  const old=snapshot();
  try{fn()}catch(e){layer=old.layer;sel=old.sel;refresh();toast(e.message);return}
  remember(old);refresh(preview);
}
function restore(from,to){
  if(!from.length)return;
  to.push(snapshot());({layer,sel}=from.pop());tool('select');refresh();
}
function newId(data){
  return 'U'+(1+Math.max(0,...data.nodes.map(n=>+n.id.slice(1))));
}
function addNode(data,xy,type,yaw,name){
  const id=newId(data);
  data.nodes.push({id,xy,type,yaw,name:name||types[type]+' '+id});
  return id;
}
function appendEdge(e){
  if(e.u===e.v)throw Error('起终点不能相同');
  if(layer.edges.some(q=>q.u===e.u&&q.v===e.v)||view.edges.some(q=>q.u===e.u&&q.v===e.v))
    throw Error('已有同向道路，不能覆盖');
  layer.edges.push(e);sel={edge:layer.edges.length-1,j:0,kind:'ctrl'};
}
function switchTab(k){
  tab=k;
  for(const b of document.querySelectorAll('[data-tab]')){
    b.classList.toggle('on',b.dataset.tab===k);show(b.dataset.tab,b.dataset.tab===k);
  }
  $('scroll').scrollTop=0;
  if(k!=='edit')tool('select');
  if(k==='teach'&&!activeRun)selectRun();
  else if(k==='teach'&&activeRun){
    $('raw').checked=true;
    if(candidate&&!$('fitted').hidden)fitPreview();
    else view.draw();
  }
  if(k!=='teach'&&showingCandidate)clearPreview();
  if(k==='plan'&&previewKind!=='route')preview();
  if(k==='edit')editor();
}
function tool(k){
  mode=view.mode=k;view.source=null;
  view.canvas.classList.toggle('draw',k!=='select');
  for(const b of document.querySelectorAll('[data-mode]'))b.classList.toggle('on',b.dataset.mode===k);
  if(k!=='select'){
    switchTab('edit');$('extension').checked=true;
    if(k!=='node')$('public').checked=true;
  }
  note('hint',({node:'点击地图建点 · 可连续添加',link:'依次点起点和终点',anchor:'点击公共道路中段插入虚拟点'})[k]||'');
  view.draw();
}
function select(s){
  sel=view.sel=s;editor();view.draw();
}
function click(hit,p){
  if(mode==='via')return editVia(p);
  try{
    if(mode==='node'){
      if(!valid(p))throw Error('请在地图范围内建点');
      mutate(()=>{
        const id=addNode(layer,p,'normal',0);
        sel={node:id};if(!layer.start)layer.start=id;
      },false);
    }else if(mode==='anchor'){
      if(!hit?.seg)throw Error('请点击公共有向路段中间');
      const {seg:s,t}=hit,xy=at(s,t),a=at(s,t-.001),b=at(s,t+.001);
      if([...layer.nodes.map(n=>n.xy),s.a,s.b].some(q=>Math.hypot(q[0]-xy[0],q[1]-xy[1])<.02))
        throw Error('与已有点太近，请直接连接该点');
      mutate(()=>{
        const id=addNode(layer,xy,'anchor',Math.atan2(b[1]-a[1],b[0]-a[0]));
        node(id).anchor=[s.u,s.v,t];sel={node:id};
      });
      tool('select');
    }else if(mode==='link'){
      const id=hit?.sel?.node;
      if(!id)throw Error('请选择一个节点');
      if(!view.source){view.source=id;note('hint',label(id)+' → 请选择终点');view.draw();return}
      const u=view.source;
      mutate(()=>appendEdge({u,v:id,width:.4,parts:[{ctrl:null}]}),false);
      tool('select');
      if(sel?.edge!=null)edgePreview();
    }else{
      if(hit)switchTab('edit');
      select(hit?.sel||null);
    }
  }catch(e){toast(e.message)}
}
function begin(s){
  before=snapshot();switchTab('edit');select(s);clearPreview();
}
function move(p){
  if(!valid(p))return;
  if(sel.node)node(sel.node).xy=p;else layer.edges[sel.edge].parts[sel.j][sel.kind]=p;
  [$('x').value,$('y').value]=pos(p);
}
function done(){remember(before);refresh()}
function editor(){
  const n=node(sel?.node),e=layer.edges[sel?.edge],pub=typeof sel?.node==='number';
  const obj=[['','请选择地图对象'],...layer.nodes.map(n=>[n.id,n.id+' · '+n.name]),
    ...layer.edges.map((e,i)=>['e'+i,edgeName(e)])];
  if(pub)obj.push([sel.node,'公共节点 '+sel.node]);
  options('objects',obj,sel?.node??(e?'e'+sel.edge:''));
  note('counts',layer.nodes.length+' 点 / '+layer.edges.length+' 路');
  show('nodeForm',!!n);show('edgeForm',!!e);show('pos',!!e||!!n);show('actions',!!sel);
  show('delete',!!n||!!e);show('previewEdge',!!e);
  $('delete').textContent=e?'删除道路':'删除节点';
  $('locate').disabled=!sel;
  note('guide',pub?'公共节点只读，可作为有向道路的起点或终点。':n?.type==='anchor'?'虚拟点锁定在公共道路上，删除后恢复原连接。':
    e?'方块为控制点，圆点为经过点。选中后拖动或输入厘米值。':n?'拖动节点或直接输入坐标。删除节点会同步删除关联扩展道路。':'在上方选择工具，或点击地图中的节点和道路。');
  if(n){
    $('type').value=n.type;$('nodeName').value=n.name;$('yaw').value=(n.yaw*deg).toFixed(1);
    $('yaw').disabled=$('type').disabled=n.type==='anchor';
  }
  if(e){
    $('width').value=+(100*e.width).toFixed(2);
    options('part',e.parts.flatMap((p,i)=>[['ctrl'+i,(p.ctrl?'控制点 ':'直线中点 ')+(i+1)],...(p.via?[['via'+i,'经过点 '+(i+1)]]:[])]),sel.kind+sel.j);
    note('curve',e.parts[sel.j].ctrl?'改为直线':'转为曲线');
    $('removeVia').disabled=sel.kind!=='via';
  }
  if(n||e){
    [$('x').value,$('y').value]=pos(view.handle(sel));
    $('x').disabled=$('y').disabled=n?.type==='anchor';
  }
}
function directions(){
  const outs=bundle.edges.filter(e=>e.u===layer.end);
  options('toward', [['','不指定后续方向'],...outs.map(e=>[e.v,e.u+' → '+e.v])],layer.toward??'');
  layer.toward=+$('toward').value||null;
}
function refresh(auto=true){
  view.layer=layer;view.sel=sel;
  $('name').value=layer.name;$('undo').disabled=!undo.length;$('redo').disabled=!redo.length;
  const user=layer.nodes.map(n=>[n.id,n.name+' · '+n.id]);
  const list=[...user,...bundle.nodes.map(n=>[n.id,'公共节点 '+n.id])];
  options('start',[['','选择出发点'],...list],layer.start??'');
  options('end',list,layer.end);directions();
  options('exit',user,$('exit').value||layer.nodes.at(-1)?.id);
  $('choices').replaceChildren();
  editor();clearPreview();
  if(auto&&layer.start){
    if(tab==='edit'&&sel?.edge!=null)edgePreview();
    else preview();
  }
}
function clearPreview(){
  generation++;showingCandidate=false;
  view.ids=[];view.forecast(null);show('result',false);
  note('tag',layer.simulated?'模拟数据 · 非现场测量':'');
}
function query(data){
  return {layer:data,start:data.start,end:data.end,toward:data.toward,vehicle:$('vehicle').value};
}
async function preview(data=layer,direct=false,focus=false){
  clearPreview();previewKind=data===candidate?'candidate':direct?'edge':'route';
  if(!data.start)return toast('请先选择出发节点');
  const rev=generation;
  try{
    const r=await api('preview',{...query(data),direct});
    if(rev!==generation)return;
    const t=r.trajectory;
    view.ids=r.ids;view.forecast(t);show('result',true);
    showingCandidate=data===candidate;
    if(showingCandidate)note('tag',activeRun.simulated?'模拟示教 · 未加入扩展层':'拟合候选 · 未加入扩展层');
    const outcome=t.status==='complete'?'完成一圈':t.status==='GOAL_REACHED'?
      (t.prediction.length?'到达发零点':'起点即发零'):'中止 '+t.status;
    note('resultTitle',(showingCandidate?'拟合候选':direct?'单路预测':'路线预测')+' · '+outcome);
    const stats=[['长度',r.length.toFixed(2)+' m'],['最小半径',r.radius===null?'直线':(100*r.radius).toFixed(1)+' cm'],['最大接缝',r.jump.toFixed(1)+'°']];
    $('stats').replaceChildren(...stats.map(([k,v])=>{
      const box=document.createElement('div'),strong=document.createElement('strong');
      strong.textContent=v;box.append(k,strong);return box;
    }));
    note('sequence',r.ids.map(id=>data.nodes.find(n=>n.id===id)?.name||id).join(' → '));
    note('geometry','最窄标宽 '+Math.round(100*r.width)+' cm · 首末航向差 '+r.delta.map(a=>a.toFixed(1)+'°').join(' / '));
    note('warnings',r.warnings.join('；'));show('warnings',r.warnings.length);
    if(focus)view.fit(t.samples);
  }catch(e){
    if(rev!==generation)return;
    show('result',true);note('resultTitle','未完成预测');note('stats','');note('sequence','');note('geometry','');
    note('warnings',e.message);show('warnings',true);
  }
}
function edgePreview(focus=false){
  const e=layer.edges[sel?.edge];
  if(e)return preview({...layer,start:e.u,end:e.v,toward:null},true,focus);
}
function focus(){
  const pts=view.samples||layer.nodes.map(n=>n.xy);
  if(pts.length)view.fit(pts);else view.all();
}
function field(id,fn){
  $(id).onchange=()=>{
    const input=$(id);
    if(input.value.trim()===''||input.type==='number'&&!Number.isFinite(input.valueAsNumber)){
      toast('请输入有效值');refresh();return;
    }
    mutate(()=>fn(input.value.trim()));
  };
}
$('name').onchange=()=>{
  const value=$('name').value.trim();
  if(value)layer.name=value;
  $('name').value=layer.name;
};
field('nodeName',s=>node(sel.node).name=s);
field('type',s=>node(sel.node).type=s);
field('yaw',s=>node(sel.node).yaw=wrap(+s/deg));
field('width',s=>{if(+s<10||+s>300)throw Error('宽度范围 10–300 cm');layer.edges[sel.edge].width=+s/100});
for(const [i,id] of ['x','y'].entries())field(id,s=>{
  const p=view.handle(sel).slice();p[i]=+s/100;
  if(!valid(p))throw Error('坐标超出地图');move(p);
});
$('objects').onchange=({target:{value:v}})=>select(!v?null:v.startsWith('e')?{edge:+v.slice(1),j:0,kind:'ctrl'}:{node:key(v)});
$('part').onchange=({target:{value:v}})=>select({...sel,j:+v.match(/\d+/)[0],kind:v.startsWith('via')?'via':'ctrl'});
$('locate').onclick=()=>view.fit(sel.node?[view.xy(sel.node)]:view.segments(layer.edges[sel.edge]).flatMap(s=>[s.a,s.b,s.ctrl||s.a]));
$('curve').onclick=()=>mutate(()=>{
  const e=layer.edges[sel.edge],{a,b,ctrl}=view.segments(e)[sel.j];
  const c=mix(a,b);
  e.parts[sel.j].ctrl=ctrl?null:rounded([c[0]-(b[1]-a[1])*.12,c[1]+(b[0]-a[0])*.12]);
  sel.kind='ctrl';
});
$('insert').onclick=()=>{tool('select');view.mode=mode='via';view.canvas.classList.add('draw');note('hint','点选道路插入经过点 · Esc 取消')};
function editVia(p){
  mutate(()=>{
    const e=layer.edges[sel.edge],segs=view.segments(e),k=segs[0].key,edits={edges:{[k]:e.parts}};
    if(p){
      const r=insertPoint(null,edits,segs,p,true);e.parts=r.edits.edges[k];
      sel.j=+r.selected.split('/v')[1];sel.kind='via';
    }else{
      const r=revertPoint(edits,{type:'via',key:k,j:sel.j},segs);
      e.parts=r.edges?.[k]||[{ctrl:null}];sel.kind='ctrl';
    }
  });tool('select');
}
$('removeVia').onclick=()=>editVia();
$('delete').onclick=()=>mutate(()=>{
  if(sel.node){
    layer.nodes=layer.nodes.filter(n=>n.id!==sel.node);
    layer.edges=layer.edges.filter(e=>e.u!==sel.node&&e.v!==sel.node);
    if(layer.start===sel.node)layer.start=null;
    if(layer.end===sel.node){layer.end=1;layer.toward=123}
  }else layer.edges.splice(sel.edge,1);
  sel=null;
});
for(const [id,k,side] of [['from','start','u'],['to','end','v']])$(id).onclick=()=>{
  mutate(()=>{layer[k]=sel.node??layer.edges[sel.edge][side];if(k==='end')defaultToward()},false);
  switchTab('plan');if(layer.start)preview();
};
function defaultToward(){layer.toward=bundle.starts.find(n=>n.node===layer.end)?.toward??null}
$('previewEdge').onclick=()=>edgePreview(true);
$('start').onchange=()=>mutate(()=>layer.start=$('start').value?key($('start').value):null);
$('end').onchange=()=>mutate(()=>{layer.end=key($('end').value);defaultToward()});
$('toward').onchange=()=>mutate(()=>layer.toward=+$('toward').value||null);
$('route').onclick=()=>preview(layer,false,true);
$('focus').onclick=focus;
$('undo').onclick=()=>restore(undo,redo);$('redo').onclick=()=>restore(redo,undo);
document.onkeydown=e=>{
  if(view.parking)return;
  if(e.key==='Escape')tool('select');
  if(e.target.matches('input,select')||!e.ctrlKey)return;
  if(e.key.toLowerCase()==='z'){e.preventDefault();$(e.shiftKey?'redo':'undo').click()}
};
for(const b of document.querySelectorAll('[data-tab]'))b.onclick=()=>switchTab(b.dataset.tab);
for(const b of document.querySelectorAll('[data-mode]'))b.onclick=()=>tool(b.dataset.mode);

$('exit').onchange=()=>$('choices').replaceChildren();
$('suggest').onclick=async()=>{
  const start=$('exit').value,rev=generation;
  $('choices').replaceChildren();
  try{
    const results=await api('suggest',{...query(layer),start});
    if(rev!==generation||start!==$('exit').value)return;
    for(const r of results){
      const b=document.createElement('button');
      b.textContent=(r.anchor?'吸附至 '+r.anchor[0]+' → '+r.anchor[1]+' 中段，再到 ':
        r.parts.length?'＋ 接入 ':'吸附终点至 ')+r.tail.join(' → ')+' · '+r.length.toFixed(2)+' m';
      b.onclick=()=>{
        mutate(()=>{
          if(r.anchor){
            const n=node(start);
            if(n.type==='anchor'||layer.edges.some(e=>e.u===start))throw Error('请选择未接路的独立终点');
            Object.assign(n,{type:'anchor',xy:r.xy,anchor:r.anchor,yaw:r.yaw});
          }else if(r.parts.length)appendEdge({u:start,v:r.v,width:.4,parts:r.parts});
          else{
            const incoming=layer.edges.filter(e=>e.v===start);
            if(incoming.length!==1||layer.edges.some(e=>e.u===start)||node(start).type==='anchor')
              throw Error('仅可吸附单条道路的独立终点');
            if(view.edges.concat(layer.edges).some(e=>e.u===incoming[0].u&&e.v===r.v)||incoming[0].u===r.v)
              throw Error('吸附会产生重复或自连道路');
            incoming[0].v=r.v;layer.nodes=layer.nodes.filter(n=>n.id!==start);
            if(layer.start===start)layer.start=incoming[0].u;
          }
          sel=null;
        });
      };
      $('choices').append(b);
    }
  }catch(e){note('choices',e.message)}
};

function download(data,name){
  const a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob([JSON.stringify(data,null,data.kind==='teaching'?0:2)],{type:'application/json'}));
  a.download=name+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
}
function load(data){
  remember();sel=null;layer=clone(data);
  tool('select');
  $('extension').checked=true;$('raw').checked=false;
  $('compare').value='';compare();
  switchTab('plan');refresh(false);
  if(layer.start)preview(layer,false,true);else focus();
}
$('example').onclick=()=>load(demo);
$('new').onclick=()=>{load(blank());tool('node')};
function pending(){
  if(tab==='teach'&&candidate&&!$('fitted').hidden){
    toast('请先将候选添加到扩展层，再保存或导出');return true;
  }
  return false;
}
$('export').onclick=()=>{if(!pending())download(layer,layer.name+'-扩展路网')};
async function check(data){
  if(typeof data.name!=='string'||!data.name.trim()||data.name.length>48)throw Error('请输入路网名称');
  await api('check',{layer:data});
  const ids=new Set([...view.nodes.keys(),...data.nodes.map(n=>n.id)]);
  if((data.start!=null&&!ids.has(data.start))||!ids.has(data.end)||
    (data.toward!=null&&!view.edges.some(e=>e.u===data.end&&e.v===data.toward)))
    throw Error('保存的起终点或方向不存在');
}
function listVersions(){
  versions.length=0;
  try{
    for(const k of Object.keys(localStorage).filter(k=>k.startsWith(prefix)).sort().reverse()){
      try{
        const v=JSON.parse(localStorage.getItem(k));
        if(v.layer?.network_sha256===network_sha256 && Array.isArray(v.layer.nodes) && Array.isArray(v.layer.edges))
          versions.push(v);
      }catch{/* Never replace unreadable entries. */}
    }
  }catch{toast('本机存储不可用，请导出 JSON')}
  options('compare',[['','无对照'],['A','A · 公共小圈'],['B','B · 几何优化'],['C','C · 跟踪优化'],
    ...versions.map(v=>[v.id,v.layer.name+' · '+v.time])],$('compare').value);
}
$('save').onclick=async()=>{
  if(pending())return;
  try{
    const data=clone(layer);await check(data);
    const id=Date.now()+'-'+crypto.randomUUID(),time=new Date().toLocaleString();
    localStorage.setItem(prefix+id,JSON.stringify({id,time,layer:data}));
    listVersions();toast('已保存独立副本 · '+data.name);
  }catch(e){toast('保存失败：'+e.message+'，可导出 JSON')}
};
$('library').onclick=()=>{
  listVersions();note('entries',versions.length?'':'暂无版本，请先保存副本。');
  for(const v of versions){
    const b=document.createElement('button');
    b.textContent=v.layer.name+' · '+v.time+' · '+v.layer.nodes.length+' 点 / '+v.layer.edges.length+' 路';
    b.onclick=async()=>{
      try{await check(v.layer);$('versions').close();load(v.layer)}
      catch(e){$('versions').close();toast(e.message)}
    };
    $('entries').append(b);
  }
  $('versions').showModal();
};
$('close').onclick=()=>$('versions').close();
$('import').onclick=$('openRun').onclick=()=>$('file').click();
$('file').onchange=async()=>{
  const f=$('file').files[0];$('file').value='';if(!f)return;
  try{
    if(f.size>teachingBytes)throw Error('文件超过 20 MB');
    const data=JSON.parse(await f.text());
    if(data.kind==='teaching'){
      validateTeaching(data,meta,extent_xy_m);
      runs.push({name:(data.simulated?'模拟 · ':'导入 · ')+f.name,data});
      runOptions(runs.length-1);switchTab('teach');selectRun();
    }else{
      await check(data);load(data);toast('已导入独立扩展 · 可撤销');
    }
  }catch(e){toast('导入失败 · '+e.message)}
};
async function compare(){
  const k=$('compare').value,rev=++compareGen,vehicle=$('vehicle').value;
  view.compare=null;view.draw();note('comparison','');
  if(!k)return;
  try{
    let t;
    if(['A','B','C'].includes(k))t=await api('reference',{key:k,vehicle});
    else t=(await api('preview',query(versions.find(v=>v.id===k).layer))).trajectory;
    if(rev!==compareGen)return;
    view.compare=line(t.samples.map(p=>p.slice(0,2)));view.draw();
    const length=t.samples.slice(1).reduce((s,[x,y],i)=>s+Math.hypot(x-t.samples[i][0],y-t.samples[i][1]),0);
    note('comparison','紫色虚线 · '+length.toFixed(2)+' m · '+(['complete','GOAL_REACHED'].includes(t.status)?'对照预测完成':'对照预测中止'));
    view.fit([...(view.samples||[]),...t.samples]);
  }catch(e){note('comparison',e.message)}
}
$('compare').onchange=compare;
$('vehicle').onchange=()=>{
  if(showingCandidate)fitPreview();else if(previewKind==='edge')edgePreview();else preview();
  compare();
};

for(const [v,name] of [['noise','模拟 · 停顿与噪声'],['clean','模拟 · 平稳出库'],['jump','模拟 · 定位跳变'],['reverse','模拟 · 含倒车']])
  runs.push({name,data:simulated(demo,meta,v,view.xy(246))});
if(history.compatible.includes(network_id))for(const run of history.runs){
  runs.push({name:'历史 AMCL · 车贴 '+run.vehicle_id.slice(-1)+' v'+run.revision,
    data:{kind:'historical',network_id:history.network_id,vehicle_id:run.vehicle_id,
      frames:run.samples.map(([index,x,y,yaw])=>({index,x,y,yaw,valid:true}))}});
}
function runOptions(index){
  options('runs',runs.map((r,i)=>[i,r.name]),index);
}
function selectRun(){
  clearPreview();previewKind='raw';
  const r=runs[$('runs').selectedIndex];
  activeRun=r.data;fitData=candidate=null;show('fitted',false);
  show('downloadRun',activeRun.kind!=='historical');
  if(activeRun.simulated)note('tag','模拟示教 · 非现场测量');
  $('vehicle').value=activeRun.vehicle_id;
  $('raw').checked=true;view.raw=[];view.rawPoints=[];view.marks=[];
  for(const mark of Array.isArray(activeRun.marks)?activeRun.marks:[]){
    const p=activeRun.frames[mark?.index];
    if(p?.valid&&typeof mark.note==='string')view.marks.push({xy:[p.x,p.y],text:mark.note.slice(0,18)});
  }
  let prev,stroke;
  for(const f of activeRun.frames){
    if(!f.valid){prev=null;continue}
    const p=[f.x,f.y];view.rawPoints.push(p);
    if(!prev||f.time_ms-prev.time_ms>1000||Math.hypot(f.x-prev.x,f.y-prev.y)>.22){
      stroke=new Path2D();stroke.moveTo(...p);view.raw.push(stroke);
    }else stroke.lineTo(...p);
    prev=f;
  }
  note('runInfo',view.rawPoints.length+' / '+activeRun.frames.length+' 有效帧 · '+
    (activeRun.simulated?'模拟数据，非现场测量':activeRun.kind==='historical'?'历史实跑，缺逐帧速度和时间；按位移判向':'导入记录 · 未改动源文件'));
  view.fit(view.rawPoints);view.draw();
}
$('runs').onchange=selectRun;
$('viewRun').onclick=()=>{$('raw').checked=true;view.fit(view.rawPoints)};
$('downloadRun').onclick=()=>download(activeRun,runs[$('runs').selectedIndex].name);
function fitPreview(){
  const pass=fitData?.passes[$('passes').selectedIndex];if(!pass)return;
  candidate=blank();candidate.simulated=!!activeRun.simulated;
  candidate.start=addNode(candidate,pass.start,'parking',pass.startYaw,'示教起点');
  candidate.end=addNode(candidate,pass.end,'merge',pass.endYaw,'示教终点');
  candidate.toward=null;
  candidate.edges.push({u:candidate.start,v:candidate.end,width:.4,parts:pass.parts});
  note('fitNotes',[...fitData.notes,'第 '+(pass.first+1)+'–'+(pass.last+1)+' 帧 · '+pass.parts.length+' 段 · 最大拟合偏差 '+(pass.error*100).toFixed(1)+' cm'].join('\n'));
  preview(candidate,true,true);
}
$('fit').onclick=()=>{
  clearPreview();fitData=fitRuns(activeRun.frames);
  show('fitted',true);show('accept',!!fitData.passes.length);
  show('passes',!!fitData.passes.length);
  options('passes',fitData.passes.map((p,i)=>[i,'前进段 '+(i+1)+' · '+p.length.toFixed(2)+' m']),0);
  if(!fitData.passes.length){note('fitNotes',fitData.notes.join('\n'));return}
  fitPreview();
};
$('passes').onchange=fitPreview;
$('accept').onclick=()=>{
  if(!candidate)return;
  const pass=fitData.passes[$('passes').selectedIndex];
  const title=runs[$('runs').selectedIndex].name;
  mutate(()=>{
    if(!layer.nodes.length&&!layer.edges.length&&layer.name==='未命名扩展')
      layer.name=title.slice(0,40)+' · 候选';
    const a=addNode(layer,pass.start.slice(),'parking',wrap(pass.startYaw),'出发 '+newId(layer));
    const b=addNode(layer,pass.end.slice(),'merge',wrap(pass.endYaw),'汇入 '+newId(layer));
    appendEdge({u:a,v:b,width:.4,parts:clone(pass.parts),source:{title,vehicle:activeRun.vehicle_id,
      first:pass.first,last:pass.last,simulated:!!activeRun.simulated}});
    if(activeRun.simulated)layer.simulated=true;
    layer.start=a;layer.end=b;layer.toward=null;
    $('exit').value='';$('extension').checked=true;
  },false);
  switchTab('edit');edgePreview(true);show('fitted',false);
  toast('已加入独立道路 · 可拖动方块微调，或到路线规划选择公共目标');
};
note('meta','map  /  '+network_id.slice(0,8)+'  ·  '+bundle.nodes.length+' 个公共点');
runOptions(0);listVersions();refresh(false);view.all();preview(layer,false,true);
initParking({view,meta,bundle,api,history,toast,download,options,enter(){
  tool('select');clearPreview();compareGen++;view.compare=null;
  const saved={raw:view.raw,marks:view.marks,cb:view.cb,focus:$('focus').onclick};
  view.raw=[];view.marks=[];
  return data=>{
    view.raw=saved.raw;view.marks=saved.marks;view.cb=saved.cb;
    $('focus').onclick=saved.focus;
    if(data){
      load(data);switchTab('edit');select({edge:0,j:0,kind:'ctrl'});
    }else{
      switchTab(tab);if(tab!=='teach')preview(layer,false,true);
      if($('compare').value)compare();
    }
  };
}});
