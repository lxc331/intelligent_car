// Offline-only teaching review. The imported frame objects are never edited or persisted.
import {fitRuns} from './fit.js';
import {teachingBytes,validateTeaching} from './teaching_format.js';

const finite = Number.isFinite, deg = 180/Math.PI;
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
const distance = (a,b) => Math.hypot(a.x-b.x,a.y-b.y);
const fmt = (x,d=1) => finite(x) ? x.toFixed(d) : '—';
const cm = m => finite(m) ? fmt(100*m)+' cm' : '—';
const speed = f => f.odom_fresh===false || !finite(f.vx) ? null : f.vx;
const colors = ['#ff79ab','#68e4f5','#ffd470','#93f4bc','#bfa8ff','#ff944f','#fe9df2','#aff579'];
const tag = r => '#'+r.id+' '+r.name;
const origin = r => r.chunks[0]?.[0];

// Estimate wheel curvature from fresh odometry; absent steering telemetry is
// approximated by yaw change over a 12 cm window, not frame-to-frame noise.
function wheelPath(chunk) {
  let a=0,b=0;
  return chunk.map((f,i)=>{
    while (a<i && f.s-chunk[a+1].s>=.06) a++;
    while (b+1<chunk.length && chunk[b].s-f.s<.06) b++;
    const p=chunk[a],q=chunk[b],ds=q.s-p.s;
    const direction=Math.sign((q.x-p.x)*Math.cos(f.yaw)+(q.y-p.y)*Math.sin(f.yaw));
    const estimate=ds>.025 ? direction*wrap(q.yaw-p.yaw)/ds : 0;
    const ratio=finite(f.wz)&&Math.abs(speed(f))>=.02 ? f.wz/f.vx : estimate;
    return {x:f.x,y:f.y,yaw:f.yaw,k:Math.max(-1/.30,Math.min(1/.30,ratio))};
  });
}

function summarize(frames) {
  let prev,chunk,anchor,dist=0,turn=0,maxK=null,headingRef;
  let jumps=0,gaps=0,valid=0,reverse=0,reversing=false,stops=0,wait=0,idle=0,revCmd=0;
  let moving=0,travel=0,odom=0,pad=0,command=0,base,drift=null;
  const chunks=[];
  const stop=()=>{if(idle>=.3){stops++;wait+=idle}idle=0};
  function cut(){stop();prev=chunk=anchor=headingRef=base=null;reversing=false}
  for (const f of frames) {
    if (f.valid===false || f.age_ms>=750) {if(prev)gaps++;cut();continue}
    valid++;
    if (f.pad!=null || f.input==='gamepad') pad++;
    if (finite(f.cmd_vx)||finite(f.cmd_wz)) command++;
    if (f.cmd_vx<-.002) revCmd++;
    if (finite(speed(f))) odom++;
    if (prev) {
      const dt=(f.time_ms-prev.time_ms)/1000;
      if (dt>1) {gaps++;cut()}
      else if (distance(f,prev)>(finite(dt)?Math.min(.22,.045+.32*dt):.22) ||
               Math.cos(f.yaw-prev.yaw)<.77) {jumps++;cut()}
      else if (dt>0) {
        const v=speed(prev);
        if (v!==null && Math.abs(v)<=.005) idle+=dt;
        else {
          stop();
          if (v!==null) {moving+=dt;travel+=Math.abs(v)*dt}
        }
      }
    }
    if (!chunk) {chunk=[];chunks.push(chunk)}
    if(f.odom_fresh!==false&&[f.odom_x,f.odom_y,f.odom_yaw].every(finite)){
      if(!base)base=f;
      else{
        const a=base.yaw-base.odom_yaw,c=Math.cos(a),s=Math.sin(a);
        const dx=f.odom_x-base.odom_x,dy=f.odom_y-base.odom_y;
        drift=Math.max(drift??0,Math.hypot(f.x-base.x-c*dx+s*dy,f.y-base.y-s*dx-c*dy));
      }
    }else base=null;
    if (speed(f)<-.002 && !reversing) reverse++;
    reversing=speed(f)<-.002;
    // Keep every valid body pose for clearance, but deadband the distance estimate.
    if (!anchor) anchor=f;
    const step=distance(anchor,f);
    const parked=speed(f)!==null && Math.abs(speed(f))<=.005;
    if (step>=.005 && !parked) {dist+=step;anchor=f}
    if (parked) anchor=f;
    const p={...f,s:dist};
    if (!headingRef) headingRef=p;
    if (dist-headingRef.s>=.10) {
      const angle=Math.abs(wrap(f.yaw-headingRef.yaw));
      turn+=angle;maxK=Math.max(maxK,angle/(dist-headingRef.s));headingRef=p;
    }
    chunk.push(p);prev=f;
  }
  stop();
  return {chunks:chunks.map(wheelPath),valid,dist,turn:turn*deg,maxK,jumps,gaps,
    reverse:odom?reverse:null,revCmd,stops:odom?stops:null,wait,mean:moving?travel/moving:null,
    odom,pad,command,drift};
}

// Use common distance fractions, never frame numbers or wall time. Only the
// comparison plot is rigidly transformed; all safety calculations stay in map.
function stations(path,n=64) {
  const s=[0];
  for(let i=1;i<path.length;i++)s.push(s[i-1]+distance(path[i-1],path[i]));
  let j=1;
  return Array.from({length:n+1},(_,i)=>{
    const at=i*s.at(-1)/n;
    while(j<s.length-1 && s[j]<at)j++;
    const u=path[j-1],v=path[j]||u,t=(at-s[j-1])/(s[j]-s[j-1]||1);
    return {x:u.x+(v.x-u.x)*t,y:u.y+(v.y-u.y)*t,yaw:u.yaw+t*wrap(v.yaw-u.yaw)};
  });
}

function representative(group) {
  if (group.length<3) throw Error('至少勾选 3 次同车、同车位、同向的独立出库记录');
  const base=group[0];
  if (!base.bay || group.some(r=>r.bay!==base.bay || r.vehicle!==base.vehicle || r.kind!==base.kind))
    throw Error('仅比较同车、同车位、同来源的出库；请先核对车位分组');
  if (group.some(r=>r.fit.passes.length!==1 || r.chunks.length!==1 || r.jumps || r.gaps ||
    r.revCmd || r.reverse || r.fit.notes.some(s=>s.includes('反向'))))
    throw Error('请排除有倒车、定位中断或非单一前进段的记录');
  const paths=group.map(r=>stations(r.chunks[0])),scores=group.map(()=>0);
  let worst=0;
  for(let i=0;i<group.length;i++)for(let j=0;j<i;j++){
    const a=paths[i],b=paths[j],l=group[i].dist,m=group[j].dist;
    if (distance(a[0],b[0])>.06 || Math.abs(wrap(a[0].yaw-b[0].yaw))*deg>12 ||
        distance(a.at(-1),b.at(-1))>.10 || Math.max(l,m)>1.15*Math.min(l,m))
      throw Error('起终点、起始朝向或长度差异较大，请分组比较');
    let sum=0;
    for(let k=0;k<a.length;k++){
      const d=distance(a[k],b[k]);
      if(d>.10 || Math.abs(wrap(a[k].yaw-b[k].yaw))*deg>25)
        throw Error('途中走法或航向差异过大，不合并驾驶策略');
      sum+=d*d;
    }
    const rms=Math.sqrt(sum/a.length);
    if (rms<1e-7) throw Error('存在重复轨迹，请仅保留独立录制');
    if (rms>.05) throw Error('两次轨迹均方根差异超过 5 cm，建议分组');
    worst=Math.max(worst,rms);
    scores[i]+=rms;scores[j]+=rms;
  }
  return {pick:group[scores.indexOf(Math.min(...scores))],worst};
}

function exportFile(data,name) {
  const a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob([JSON.stringify(data,null,data.kind==='teaching'?0:2)],{type:'application/json'}));
  a.download=name+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}

function extension(r,pass,meta) {
  return {...meta,kind:'extension',name:('示教候选 · '+tag(r)).slice(0,48),simulated:r.kind==='模拟',
    nodes:[{id:'U1',xy:pass.start,type:'parking',yaw:wrap(pass.startYaw),name:'示教起点 '+r.bay},
      {id:'U2',xy:pass.end,type:'merge',yaw:wrap(pass.endYaw),name:'示教终点'}],
    edges:[{u:'U1',v:'U2',width:.4,parts:pass.parts,source:{vehicle:r.vehicle,bay:r.bay,
      kind:r.kind,started_ms:r.data.started_ms,first:pass.first,last:pass.last}}],
    start:'U1',end:'U2',toward:null};
}

export function initRecords(container,ctx) {
  container.classList.add('rec-review');
  container.innerHTML=`
    <h3>多次示教对照</h3>
    <div class="rec-row"><label>导入车位<select id="rec-bay"><option value="1">1 号</option><option value="2">2 号</option></select></label>
      <button id="rec-open" class="rec-accent">批量导入 JSON</button>
      <input id="rec-files" type="file" multiple accept=".json,application/json" hidden></div>
    <div class="rec-row"><button id="rec-demo">模拟三次</button><button id="rec-history">历史五圈</button></div>
    <p>车位按导入批次暂分，可逐条更正。只读原件，本页刷新后需重新导入。</p>
    <output id="rec-msg" aria-live="polite"></output>
    <div id="rec-review-data" hidden>
      <div class="rec-head"><b id="rec-count"></b><button id="rec-all">全选</button><button id="rec-none">全不选</button></div>
      <div id="rec-list"></div>
      <div class="rec-row"><button id="rec-map">原坐标叠加</button><button id="rec-align">起点对齐</button></div>
      <div class="rec-row"><button id="rec-sweep">计算扫掠余量</button><button id="rec-medoid">选代表趟</button></div>
      <p id="rec-status"></p>
      <div id="rec-detail">
        <h3 id="rec-title"></h3><div id="rec-details"></div>
        <label>连续前进段<select id="rec-pass"></select></label>
        <p id="rec-fit-info"></p>
        <div class="rec-row"><button id="rec-fit" class="rec-accent">生成候选</button><button id="rec-export">导出扩展</button></div>
        <div class="rec-row"><button id="rec-raw">查看原扫掠</button><button id="rec-source">导出原记录</button></div>
        <button class="wide" id="rec-edit">转到路网微调</button>
      </div>
    </div>
    <details><summary>计算口径和局限</summary>
      <p>时间为网页接收时间，age_ms 为定位年龄。去除 ≥750 ms 旧定位、断点与跳变。长度采用 5 mm 去抖位移；转角累积与峰值曲率按约 10 cm 航向差估算，不等于转角极限。</p>
      <p>有效速度取非失效里程计 |vx| &gt; 0.5 cm/s 的时间加权均值；停顿 ≥0.3 s。倒车次数为里程计记录，反向指令与反向位移另外提示。历史小圈并非出库且无逐帧时间与速度。</p>
      <p>扫掠使用原 map 位姿、当前停车场模型，按连续区间分开计算。轮胎转向由里程计或航向变化近似，缺失处按直轮；未标定、盲区和未记录段不能判安全。</p>
      <p>代表趟不平均坐标。先筛同车同位同来源、单段前进，起点差 ≤6 cm、航向差 ≤12°、终点差 ≤10 cm、长度差 ≤15%；再按 65 个等里程比例点核对走法，选与组内其他趟均方根距离之和最小的原记录。</p>
    </details>`;
  const el=id=>container.querySelector('#rec-'+id);
  const note=(id,text)=>el(id).textContent=text;
  const runs=[];
  let selected=null,generation=0,batch=0;
  const checked=()=>runs.filter(r=>r.checked);
  const say=text=>{note('msg',text);if(text)ctx.notify(text.slice(0,100))};
  const display=payload=>Promise.resolve(ctx.show(payload)).catch(e=>say(e.message));
  el('bay').value=String(ctx.bay());
  function add(data,name,bay,kind) {
    const id=runs.length+1;
    const item={id,name,data,bay,kind,vehicle:data.vehicle_id,checked:true,color:colors[(id-1)%colors.length],
      ...summarize(data.frames),fit:fitRuns(data.frames)};
    runs.push(item);
    return item;
  }
  function detail(r){
    selected=r;
    const f=r.fit, info=r.data;
    note('title',tag(r));
    const start=origin(r);
    const lines=[
      start?'起点 '+[start.x,start.y].map(x=>fmt(x,3)).join(', ')+' m · '+fmt(start.yaw*deg)+'°':'无有效位置',
      '有效 '+r.valid+'/'+info.frames.length+' 帧 · 定位跳变 '+r.jumps+' · 中断 '+r.gaps,
      '里程计 '+r.odom+' 帧 · 反向指令 '+r.revCmd+' 帧 · 手柄 '+r.pad+' 帧',
      '指令 '+r.command+' 帧 · 记录格式 '+(r.kind==='历史'?'AMCL 摘录':'rev '+(info.schema_rev??1))
    ];
    if (r.margin?.name)lines.push('最近对象：'+r.margin.name+' · '+(r.margin.part||'整车'));
    note('details',lines.join('\n'));
    el('pass').replaceChildren(...f.passes.map((p,i)=>new Option(
      (i+1)+' · '+fmt(p.length,2)+' m · 帧 '+(p.first+1)+'–'+(p.last+1),i)));
    el('edit').disabled=el('pass').disabled=el('fit').disabled=el('export').disabled=!f.passes.length;
    el('source').disabled=r.kind==='历史';el('raw').disabled=!r.chunks.length;
    fitInfo();
  }
  function fitInfo(){
    const p=selected.fit.passes[el('pass').selectedIndex];
    const lines=[...selected.fit.notes];
    if(p){
      const frames=selected.data.frames;
      let raw=0;
      for(let i=p.first+1;i<=p.last;i++)raw+=distance(frames[i-1],frames[i]);
      lines.unshift('原段折线 '+fmt(raw,2)+' → 拟合 '+fmt(p.length,2)+' m · 最小半径 '+
        (p.minRadius===null?'直线':cm(p.minRadius))+'\n重采样最大拟合偏差 '+cm(p.error)+' · 非定位误差');
    }
    note('fit-info',lines.join('\n'));
  }
  function render(){
    el('review-data').hidden=!runs.length;
    note('count','已选 '+checked().length+' / '+runs.length);
    el('list').replaceChildren();
    for(const r of runs){
      const row=document.createElement('div');
      row.className='rec-entry'+(selected===r?' rec-active':'');
      row.innerHTML=`<div class="rec-head"><input type="checkbox"><span class="rec-dot"></span><button></button><select aria-label="更正车位"></select></div>
        <small></small><div class="rec-numbers"></div><div class="rec-risk"></div>`;
      const [check,dot,btn,bay]=row.firstElementChild.children;
      dot.style.backgroundColor=r.color;
      check.checked=r.checked;check.setAttribute('aria-label','叠加 '+tag(r));
      check.onchange=()=>{r.checked=check.checked;note('count','已选 '+checked().length+' / '+runs.length);overlay(false)};
      btn.textContent=tag(r);btn.title=tag(r);btn.onclick=()=>{detail(r);render()};
      bay.replaceChildren(new Option('1 号位','1'),new Option('2 号位','2'),new Option('无车位',''));
      bay.value=r.bay;bay.disabled=r.kind==='历史';
      bay.onchange=()=>{r.bay=bay.value;r.margin=null;refresh()};
      const when=r.kind!=='模拟'&&r.data.started_ms?new Date(r.data.started_ms).toLocaleString():'无实测时间';
      row.querySelector('small').textContent=r.kind+' · 车贴 '+r.vehicle.slice(-1)+' · '+when;
      row.querySelector('.rec-numbers').textContent=fmt(r.dist,2)+' m · 峰值 κ '+fmt(r.maxK,2)+' /m · 转向 '+fmt(r.turn,0)+'°\n'+
        (r.odom?fmt(r.mean==null?null:r.mean*100)+' cm/s · 停 '+r.stops+' 次 '+fmt(r.wait)+' s · 倒 '+r.reverse+' 次':'速度、停顿、倒车未知')+' · 跳变 '+r.jumps;
      row.querySelector('.rec-numbers').textContent+='\nAMCL 与里程计最大相对位移差 '+cm(r.drift);
      const risk=row.querySelector('.rec-risk'),m=r.margin;
      if(m){
        risk.textContent='几何余量 '+cm(m.min)+(m.min!=null&&m.min<=0?' · 轮廓相交':'')+
          (m.mask?' · 栅格冲突或未知':'')+(r.gaps||r.jumps?' · 断段不计':'');
        if(m.mask||m.min!=null&&m.min<=0)risk.classList.add('rec-warn');
      }
      el('list').append(row);
    }
  }
  function tracks(group,align){
    if(!group.length)return [];
    const ref=origin(group[0]);
    return group.flatMap(r=>{
      const p=origin(r),a=align?ref.yaw-p.yaw:0,c=Math.cos(a),s=Math.sin(a);
      return r.chunks.map(chunk=>({name:tag(r),color:r.color,points:chunk.map(({x,y})=>align?
        [ref.x+(x-p.x)*c-(y-p.y)*s,ref.y+(x-p.x)*s+(y-p.y)*c]:[x,y])}));
    });
  }
  function overlay(align){
    const group=checked().filter(origin);
    note('status',group.length?(align?'仅对齐显示至 #'+group[0].id+'，不用于余量或导出':'原始 map 坐标 · '+group.length+' 条，点记录名切换下方片段'):'请勾选有有效坐标的记录');
    display({tracks:tracks(group,align),focus:!!group.length});
  }
  function activate(items){
    if(!items.length)return;
    for(const r of runs)r.checked=items.includes(r);
    detail(items[0]);render();overlay(false);
  }
  el('open').onclick=()=>el('files').click();
  el('files').onchange=async()=>{
    const files=[...el('files').files],bay=el('bay').value,items=[],errors=[];
    el('files').value='';
    for(const file of files){
      try{
        if(file.size>teachingBytes)throw Error('文件超过 20 MB');
        const data=JSON.parse(await file.text());validateTeaching(data,ctx.meta,ctx.extent);
        const id=String(data.bay??data.bay_id??'');
        items.push(add(data,file.name.replace(/\.json$/i,''),['1','2'].includes(id)?id:bay,
          data.simulated?'模拟':'导入'));
      }catch(e){errors.push(file.name+'：'+e.message)}
    }
    activate(items);say(['已导入 '+items.length+' / '+files.length+' 份',...errors].join('\n'));
  };
  el('demo').onclick=async()=>{
    const bay=el('bay').value,items=[];
    el('demo').disabled=true;
    try{
      const data=await ctx.simulated(bay);
      for(const run of data)validateTeaching(run,ctx.meta,ctx.extent);
      batch++;
      data.forEach((r,i)=>items.push(add(r,'模拟 '+batch+' · 第 '+(i+1)+' 趟',bay,'模拟')));
      activate(items);say('');
    }catch(e){say(e.message)}
    finally{el('demo').disabled=false}
  };
  el('history').onclick=()=>{
    if(!ctx.history.compatible.includes(ctx.meta.network_id))return say('当前路网不兼容历史小圈');
    let list=runs.filter(r=>r.kind==='历史');
    if(!list.length)list=ctx.history.runs.map(r=>add({vehicle_id:r.vehicle_id,
      frames:r.samples.map(([index,x,y,yaw])=>({index,x,y,yaw,valid:true}))},'小圈 v'+r.revision,'','历史'));
    activate(list);say('');
  };
  for(const id of ['all','none'])el(id).onclick=()=>{
    for(const r of runs)r.checked=id==='all';
    render();overlay(false);
  };
  el('map').onclick=()=>overlay(false);el('align').onclick=()=>overlay(true);
  el('pass').onchange=fitInfo;
  el('medoid').onclick=()=>{
    try{
      const {pick,worst}=representative(checked());
      detail(pick);render();overlay(false);
      note('status','代表趟 #'+pick.id+' · 组内最远 RMS '+cm(worst)+'。保留原趟，非安全推荐。');
      say('');
    }catch(e){say(e.message)}
  };
  el('sweep').onclick=async()=>{
    const group=checked().filter(origin),token=++generation;
    if(!group.length)return say('请先勾选要计算的记录');
    el('sweep').disabled=true;
    try{
      for(const [i,r] of group.entries()){
        note('status','计算原坐标扫掠 '+(i+1)+' / '+group.length);
        let best=null,mask=false;
        for(const chunk of r.chunks){
          const m=await ctx.measure(chunk,r.bay||null);
          if(token!==generation)return;
          mask ||= !m.flags?.length || m.flags.some(Boolean);
          for(const hit of m.hits||[])if(finite(hit.distance)&&(!best||hit.distance<best.distance))best=hit;
        }
        r.margin={min:best?.distance??null,name:best?.name,part:best?.part,mask};
        render();
      }
      if(selected)detail(selected);
      note('status','已按原始坐标计算 · 仅对当前几何模型有效，不证明实车可通行。');
    }catch(e){if(token===generation)say(e.message)}
    finally{if(token===generation)el('sweep').disabled=false}
  };
  el('raw').onclick=()=>{
    const r=selected,p=r.fit.passes[el('pass').selectedIndex];
    const first=p&&r.data.frames[p.first];
    const chunk=r.chunks.find(c=>c.some(q=>q.x===first?.x&&q.y===first?.y))||r.chunks[0];
    note('status','原坐标 · #'+r.id+' 连续区间 '+(r.chunks.indexOf(chunk)+1)+' / '+r.chunks.length+'，未跨断点。');
    display({tracks:tracks([r],false),focus:true,frames:chunk,vehicle:r.vehicle,bay:r.bay||null});
  };
  el('fit').onclick=()=>{
    const r=selected,candidate=r.fit.passes[el('pass').selectedIndex];
    note('status','原坐标 · #'+r.id+' 第 '+(el('pass').selectedIndex+1)+' 个连续前进段');
    display({tracks:tracks([r],false),focus:true,candidate:extension(r,candidate,ctx.meta),vehicle:r.vehicle,bay:r.bay||null});
  };
  el('edit').onclick=()=>ctx.edit(extension(selected,selected.fit.passes[el('pass').selectedIndex],ctx.meta));
  el('source').onclick=()=>exportFile(selected.data,tag(selected)+'-原记录');
  el('export').onclick=async()=>{
    const r=selected,p=r.fit.passes[el('pass').selectedIndex];
    const layer=extension(r,p,ctx.meta);
    try{
      const res=await fetch('/check',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({layer})});
      if(!res.ok)throw Error((await res.json()).error||'无法导出');
      exportFile(layer,layer.name);
      say('已导出扩展，标宽 40 cm 为假设，请回路网实验室编辑。');
    }catch(e){say(e.message)}
  };
  function refresh(){
    generation++;el('sweep').disabled=false;
    for(const r of runs)r.margin=null;
    if(selected){detail(selected);render();note('status','几何或分组已变动，请重新计算扫掠。')}
  }
  return {refresh,redraw(){if(runs.length)overlay(false)}};
}
