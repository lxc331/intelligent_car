import {geometry,defaults,validate,dimensions,sources,rad} from './lot.js';
import {analyze} from './clearance.js';
import {line} from './vehicle_overlay.js';
import {initRecords} from './records.js';

const $=id=>document.getElementById(id);
const note=(id,t)=>$(id).textContent=t;
const fmt=(x,n=1)=>Number.isFinite(x)?x.toFixed(n):'未知';
const cm=x=>x==null?'未知':fmt(x*100)+' cm';
const angle=x=>x==null?'未知':fmt(x)+'°';
const xy=p=>p.slice(0,2).map(x=>fmt(x,2)).join(', ');
const reasons={1:'原图占用',2:'原图未知 / 地图外',4:'公共可行区外',8:'禁行栅格'};
const polygon=points=>line([...points,points[0]]);
const button=(text,fn)=>{const b=document.createElement('button');b.textContent=text;b.onclick=fn;return b};
const pose=([x,y,yaw,k])=>({x,y,yaw,k});
const predicted=t=>[...t.prediction.map(p=>pose(p.slice(1))),...t.goal_trigger?[t.goal_trigger]:[]];
const color=(m,i)=>m.margins[i]<=0||m.flags[i]&1?'#ff5966':m.margins[i]<.02?'#ffad40':
  m.flags[i]&12?'#e880ff':m.flags[i]&2?'#99a7b4':'#4cddb5';

export function initParking({view,meta,bundle,api,history,toast,download,options,enter}){
  let grid,lot=defaults(meta),scene,back,review,pane='exitPlan',field='opening',drag;
  let generation=0,items=[],index=0,mode='控制预测',active,marker,tracks=[],loop;
  const prefix='wheeltec.parking.1.'+meta.network_id+'.';
  const bay=()=>$('bay').value;
  const vehicle=()=>$('parkCar').value;
  const modelFor=id=>geometry(lot,id,grid.model);
  const measure=(frames,id)=>analyze(frames,grid.model,modelFor(id).obstacles,grid);
  const exits=id=>api('exits',{bay:id,vehicle:vehicle(),start:scene.cars[id],gate:scene.gate,
    radius:+$('radius').value/100,merge:$('merge').value.split('-').map(Number),
    station:$('station').value===''?null:+$('station').value/100,varyStart:$('vary').checked,
    end:+$('target').value,toward:bundle.starts.find(s=>s.node===+$('target').value).toward});
  options('merge',view.edges.map(e=>[e.u+'-'+e.v,e.u+' → '+e.v]),'246-96');
  options('target',bundle.starts.map(s=>[s.node,s.node+' → '+s.toward]),1);
  $('stage').insertAdjacentHTML('beforeend',`
    <div class="float" id="parkTools" hidden><button id="lotFocus">车场</button><button id="trip">全程</button>
      <button id="ideal">理想</button><button id="control">预测</button></div>
    <div class="float" id="riskLegend" hidden><span>几何正常</span><span>不足 2 cm</span><span>相交</span><span>道路冲突</span><span>未知</span></div>`);
  [...$('riskLegend').children].forEach((s,i)=>s.style.color=['#4cddb5','#ffad40','#ff5966','#e880ff','#99a7b4'][i]);
  function lotFocus(){view.fit(scene.bounds)}
  function trip(){view.fit([...(view.samples||[]),...tracks.flatMap(t=>t.points),...(loop||[]),...(pane==='records'?[]:scene.bounds)])}
  $('lotFocus').onclick=lotFocus;$('trip').onclick=trip;
  function versions(){
    const keys=Object.keys(localStorage).filter(k=>k.startsWith(prefix)).sort().reverse();
    options('parkVersions',[['','本机停车场副本 · '+keys.length],...keys.map(k=>[k,new Date(+k.slice(prefix.length).split('-')[0]).toLocaleString()])],'');
  }
  function restore(data){
    if(data?.values&&typeof data.values==='object'){
      data.values.len2??=data.values.len;
      data.values.width2??=data.values.width;
    }
    lot=validate(data,meta);$('occupied').checked=lot.occupied;field='opening';
    fields();update(true);toast('已载入停车场配置');
  }
  $('parkSave').onclick=()=>{
    try{localStorage.setItem(prefix+Date.now()+'-'+crypto.randomUUID(),JSON.stringify(lot));versions();toast('已另存停车场副本')}
    catch{toast('本机存储不可用，请导出 JSON')}
  };

  const drawing={
    hit(near){
      if(pane==='cal'){
        const sel=scene.handles.find(h=>near(h.p));
        if(sel)return {sel,drag:true};
      }
    },
    background({ink,fill,label,arrow}){
      for(const b of scene.bays){
        const path=polygon(b.poly);
        fill(path,'#669aa126');ink(path,'#a4d7d6',1.6);
        if(pane==='cal'||(!active&&b.i===bay())){
          fill(polygon(b.car.body),'#65dfcd40');
          ink(polygon(b.car.body),'#65dfcd',1.5);
          arrow(b.car.nose,scene.cars[b.i][2],'#65dfcd');
        }
        label(b.label,b.i+' 号位','#a3ffeb',-16,5);
      }
      for(const o of scene.obstacles){
        const path=polygon(o.poly);
        const col=({car:'#b6c7dc',fence:'#70b77d',road:'#efaf70',fixed:'#ff826e'})[o.kind]||'#ffcb8a';
        fill(path,col+'75');ink(path,col,1.5);
        if(o.kind==='fixed'||o.kind==='road')label(o.poly[1],o.name,col);
      }
      for(const g of scene.gates){
        ink(line(g.ends),'#ffcc87',2,[6,4]);label(g.ends[1],g.title,'#ffcc87',-34,-10);
      }
      if($('raw').checked)for(const t of tracks)ink(t.path,t.color,2.6);
    },
    risk({ink}){
      if(!active)return;
      const {frames,m}=active;
      for(let i=0;i<frames.length;i++){
        const p=frames[i],q=frames[i+1]||p;
        ink(line([[p.x,p.y],[q.x,q.y]]),color(m,i),11);
      }
    },
    foreground({dot,ink,label}){
      const r=items[index];
      if(r&&pane==='exitPlan'){
        dot(r.merge,'#6ef0d1',6,true);label(r.merge,'汇入','#7effdf',10,18);
        const gate=r.trajectory.samples[r.gateIndex].slice(0,2);
        dot(gate,'#ffd696',4);
      }
      if(marker){
        if(marker.obstacleXY)ink(line([marker.xy,marker.obstacleXY]),'#fff',2);
        dot(marker.xy,'#ff6262',6);label(marker.xy,marker.name||reasons[marker.bit],'#fff');
      }
      if(pane!=='cal')return;
      for(const h of scene.handles){
        dot(h.p,'#86f5d8',6,true);
        if(['x','angle'].includes(h.key))label(h.p,h.name,'#abffed');
      }
      const pair=scene.measures[field];
      if(pair){
        ink(line(pair),'#fff',2);
        pair.forEach((p,i)=>{dot(p,'#fff',4);label(p,i?'B':'A','#fff',5,15)});
        const title=dimensions(lot).find(d=>d[0]===field)[1];
        label(pair[1],title+' '+lot.values[field]+(title.includes('°')?'°':' cm'),'#fff',10,-20);
      }
    }
  };
  function clear(){
    generation++;active=marker=loop=null;items=[];tracks=[];
    document.querySelector('#playback strong').textContent='轨迹';
    view.ids=[];view.compare=null;view.forecast(null);
    $('selectedExit').hidden=$('safety').hidden=true;note('alts','');note('notes','');note('hint','');
  }
  function locate(hit){
    view.stop();marker=hit;
    $('progress').value=1000*hit.index/Math.max(1,active.frames.length-1);
    view.fit([hit.xy]);
  }
  function safety(frames,m,title){
    const box=$('safety');
    active=marker=null;note('hint','');
    box.hidden=false;box.replaceChildren();
    if(!frames.length){box.textContent='缺少预测帧，余量未知';return}
    active={frames,m};marker=null;
    const h=document.createElement('h3');h.textContent=title+' · 扫掠余量';box.append(h);
    const add=text=>{const p=document.createElement('p');p.textContent=text;box.append(p);return p};
    const min=key=>Math.min(...m.hits.map(h=>h[key]));
    add('车身 '+cm(min('body'))+' · 轮胎 '+cm(min('tyre'))+' · 负值为相交深度');
    add('车头外摆 +'+cm(m.swingExtra.nose)+' · 后轮内切 +'+cm(m.swingExtra.rear)+' · 尾角 +'+cm(m.swingExtra.tail));
    function link(hit,text,warn){
      const b=button(text,()=>locate(hit));b.classList.toggle('warn',warn);box.append(b);
    }
    for(const hit of m.hits.filter((h,i)=>i<3||h.distance<.02))
      link(hit,hit.name+' · '+hit.part+'  '+cm(hit.distance),hit.distance<.02);
    for(const hit of m.gridHits)
      link(hit,reasons[hit.bit]+' · '+hit.part+'  ('+xy(hit.xy)+') m',true);
    add(m.samples+' 次离散检查，角点步长 ≤5 mm。插值间可能漏掉约 2.5 mm 擦碰。5 cm 栅格只报相交，未计定位误差、滑行和未测障碍。');
    if(m.min<=0||m.gridHits.length||m.min<.02)
      note('hint',[m.min<=0?'轮廓相交 · '+m.hits[0].name:m.min<.02?'余量不足 2 cm':'',
        ...m.gridHits.map(g=>reasons[g.bit])].filter(Boolean).join(' · '));
    else note('hint','已建模范围内未见相交 · 现场待核');
  }
  function inspect(r,id){
    const t=r.trajectory;
    const frames=predicted(t),ideal=t.ideal.map(pose);
    r.control={frames,m:measure(frames,id)};
    r.ideal={frames:ideal,m:measure(ideal,id)};
    const control=r.control.m;
    if(control.min!=null&&control.min<=0)r.warnings.unshift('预测碰撞 '+control.hits[0].name);
    if(r.ideal.m.min<=0)r.warnings.push('理想轮廓相交 '+r.ideal.m.hits[0].name);
    else if(r.ideal.m.min<.02)r.warnings.push('理想余量不足 2 cm');
    r.mask=control.gridHits.length||r.ideal.m.gridHits.length;
    if(r.mask)r.warnings.push('栅格冲突或未知，需复核');
    if(Math.abs(r.gateOffset)>lot.values.opening/200)r.warnings.unshift('参考线从闸外绕过');
    if(lot.values.opening<grid.model.front_outer_width*100)r.warnings.unshift('前闸窄于直行前轮外宽');
  }
  function choose(i){
    index=i;
    const r=items[i];if(!r)return;
    const ideal=mode==='理想几何',t=r.trajectory,a=ideal?r.ideal:r.control;
    $('ideal').classList.toggle('active',ideal);$('control').classList.toggle('active',!ideal);
    view.ids=r.ids;
    document.querySelector('#playback strong').textContent=mode;
    view.forecast(ideal?{...t,prediction:t.ideal.map((p,j)=>[j,...p]),goal_trigger:null}:t);
    safety(a.frames,a.m,mode);
    [...$('alts').children].forEach((b,j)=>b.classList.toggle('active',j===i));
    $('selectedExit').hidden=false;
    const [u,v,s]=r.layer.nodes[1].anchor;
    note('sections',bay()+' 号位 → 前闸 → '+u+'→'+v+' 的 '+fmt(s*100)+'% → '+r.ids.join(' → ')+
      '\n巡航朝 '+r.layer.toward+' · '+($('refLoop').value?'紫色为独立巡航对照':'未拼接巡航'));
    const k=r.radius?1/r.radius:0;
    note('diagnosis','全程 '+fmt(r.length,2)+' m · 最小半径 '+cm(r.radius)+' · κ '+fmt(k,2)+'/m · 接缝 '+angle(r.jump)+
      '\n汇入 ('+xy(r.merge)+') m / '+angle(r.merge[2]/rad)+' · 偏差 '+cm(r.mergeError)+' / '+angle(r.headingError)+
      '\n最大横偏 '+cm(r.maxLateral)+' · 发零朝向差 '+angle(r.targetError)+' · '+(t.status==='GOAL_REACHED'?'预测到发零点':'预测中止'));
    note('notes',[...r.warnings,...items.notes].join(' · '));
    view.draw();
  }
  $('parkVersions').onchange=e=>{
    if(e.target.value)try{restore(JSON.parse(localStorage.getItem(e.target.value)))}catch(err){toast(err.message)}
  };
  $('parkExport').onclick=()=>download(lot,'停车场标定-'+Date.now());
  $('parkImport').onclick=()=>$('parkFile').click();
  $('parkFile').onchange=async e=>{
    const f=e.target.files[0];e.target.value='';
    if(f)try{restore(JSON.parse(await f.text()))}catch(err){toast(err.message)}
  };
  function fields(){
    $('fields').replaceChildren();
    for(const [k,label] of dimensions(lot)){
      const row=document.createElement('div'),input=document.createElement('input'),
        title=document.createElement('label'),source=document.createElement('select');
      title.htmlFor=input.id='dim-'+k;title.textContent=label;input.type='number';input.step='0.1';
      input.value=lot.values[k];
      source.setAttribute('aria-label',label+'来源');
      sources.forEach((s,i)=>source.add(new Option(s,i)));
      source.dataset.source=source.value=String(lot.source[k]??0);
      input.onfocus=source.onfocus=()=>{field=k;view.draw()};
      source.onchange=()=>{lot.source[k]=+source.value;source.dataset.source=source.value;report();view.draw()};
      input.onchange=()=>{
        const prev=lot.values[k];lot.values[k]=input.valueAsNumber;
        try{validate(lot,meta)}catch(e){input.value=lot.values[k]=prev;toast(e.message);return}
        if(lot.source[k]===2){source.value='0';source.onchange()}
        update(false);
      };
      row.append(title,input,source);$('fields').append(row);
    }
    $('objPop').disabled=!lot.objects.length;
  }
  $('objAdd').onclick=()=>{
    if(lot.objects.length>=32)return toast('最多 32 个障碍物');
    lot.objects.push($('objName').value.trim()||'固定物 '+(lot.objects.length+1));
    for(const [k,,v] of dimensions(lot))lot.values[k]??=v;
    field='o'+(lot.objects.length-1)+'F';fields();update(false);$('dim-'+field).focus();
  };
  $('objPop').onclick=()=>{
    lot.objects.pop();field='opening';
    for(const key of Object.keys(lot.values))if(key.startsWith('o'+lot.objects.length)&&!dimensions(lot).some(([k])=>k===key)){
      delete lot.values[key];delete lot.source[key];
    }
    fields();update(false);
  };
  function report(){
    const dims=dimensions(lot),missing=dims.filter(([k])=>lot.source[k]!==2);
    const count=(dims.length-missing.length)+' / '+dims.length+' 项实测';
    note('missing',count+(missing.length?' · 优先量 '+missing.slice(0,5).map(d=>d[1]).join('、'):' · 仍需现场复核地图配准'));
    note('parkMeta',count+' · 5 cm 栅格');
    note('tag',(missing.length?'未标定 · 含'+(missing.some(([k])=>lot.source[k]!==1)?'模拟':'估算')+'值':'已填实测 · 未验证')+' · 假定开闸');
  }
  const callbacks={
    begin(h){drag=h;field=h.key;clear()},
    move(p){
      const changes=drag.values(p),next={...lot.values};
      for(const [k,v] of Object.entries(changes))next[k]=+v.toFixed(1);
      try{validate({...lot,values:next},meta)}catch{return}
      lot.values=next;
      for(const k in changes){lot.source[k]=0;$('dim-'+k).value=next[k]}
      scene=modelFor(bay());
    },
    done(){drag=null;fields();update(false)},
    click(hit){if(hit?.sel)$('dim-'+hit.sel.key).focus()}

  };
  async function reference(focus){
    const key=$('refLoop').value,rev=generation;
    loop=view.compare=null;view.draw();
    if(key)try{
      const t=await api('reference',{key,vehicle:vehicle()});
      if(rev!==generation||key!==$('refLoop').value)return;
      loop=t.samples.map(p=>p.slice(0,2));view.compare=line(loop);view.draw();
    }catch(e){toast(e.message)}
    if(focus)trip();
  }
  async function update(focus){
    clear();scene=modelFor(bay());report();view.draw();
    if(focus)lotFocus();
    if(pane==='records')return;
    const rev=generation;
    note('status','计算中…');
    try{
      const data=await exits(bay());
      if(rev!==generation)return;
      items=data.items;items.notes=data.notes;
      for(const [i,r] of items.entries()){
        inspect(r,bay());
        const b=button(r.name+' · 直行 '+cm(r.turn),()=>choose(i));
        const s=document.createElement('span'),info=document.createElement('small');
        s.textContent='R '+cm(r.exitRadius);
        info.textContent='理想 '+cm(r.ideal.m.min)+'  /  预测 '+cm(r.control.m.min)+
          (r.startOffset?' · 起点 '+cm(r.startOffset):'')+(r.mask?' · 栅格风险':'');
        if(r.mask||r.control.m.min<=0||r.ideal.m.min<=0)info.className='danger';
        b.append(s,info);$('alts').append(b);
      }
      note('status',items.length+' 条 · R 为定位点半径');
      if(!items.length){note('notes',data.notes.join('\n'));note('hint',data.notes[0]);return}
      choose(Math.min(index,items.length-1));
      if(pane==='exitPlan')reference(false);
    }catch(e){if(rev===generation){note('status','未生成');note('notes',e.message);note('hint',e.message)}}
  }
  for(const k of ['bay','parkCar','radius','merge','station','target','occupied','vary'])
    $(k).onchange=()=>{
      lot.occupied=$('occupied').checked;
      if(k==='bay')$('rec-bay').value=bay();
      if(k==='occupied')review.refresh();
      update(false);
    };
  $('refLoop').onchange=()=>{choose(index);reference(true)};
  for(const [id,value] of [['ideal','理想几何'],['control','控制预测']])
    $(id).onclick=()=>{mode=value;choose(index)};
  $('editExit').onclick=()=>leave(items[index].layer);
  function leave(layer){
    clear();view.parking=null;document.body.classList.remove('parking');
    $('parking').hidden=$('parkTools').hidden=$('riskLegend').hidden=true;$('editor').hidden=false;
    note('parkingToggle','停车场与出库');document.querySelector('#playback strong').textContent='控制预测';
    if(layer)$('vehicle').value=layer.edges[0].source?.vehicle||vehicle();
    back(layer);window.history.replaceState(null,'',location.pathname);
    if(layer)toast('已转入扩展编辑 · 编辑器按 30 cm 重新预测，原草稿可撤销恢复');
  }
  function switchPane(k){
    if(pane==='cal')review.refresh();
    pane=k;
    for(const b of document.querySelectorAll('[data-pane]')){
      $(b.dataset.pane).hidden=b.dataset.pane!==k;b.classList.toggle('on',b.dataset.pane===k);
    }
    $('ideal').hidden=$('control').hidden=k==='records';
    $('parkScroll').scrollTop=0;
    update(true);
    if(k==='records')review.redraw();
  }
  for(const b of document.querySelectorAll('[data-pane]'))b.onclick=()=>switchPane(b.dataset.pane);
  async function open(){
    if(view.parking)return leave();
    try{
      grid??=await api('grid');
      if(view.parking)return;
      back=enter();scene=modelFor(bay());view.parking=drawing;view.cb=callbacks;
      $('focus').onclick=lotFocus;
      document.body.classList.add('parking');$('editor').hidden=true;
      $('parking').hidden=$('parkTools').hidden=$('riskLegend').hidden=false;
      note('parkingToggle','返回路网编辑');
      fields();try{versions()}catch{toast('本机存储不可用')}
      review??=initRecords($('records'),{meta,extent:bundle.map_meta.extent_xy_m,bay,history,
        notify:toast,measure,show:showRecord,simulated,edit:leave});
      switchPane(pane);
      window.history.replaceState(null,'','#parking');
    }catch(e){toast(e.message)}
  }
  $('parkingToggle').onclick=open;
  if(location.hash==='#parking')open();
  // Teaching data always remain in map coordinates for clearance.
  async function showRecord({tracks:raw,frames,candidate,vehicle,bay:id,focus}){
    if(!view.parking||pane!=='records')return;
    clear();report();scene=modelFor(id);
    tracks=raw.map(t=>({...t,path:line(t.points)}));$('raw').checked=true;
    const rev=generation;
    if(candidate){
      const layer=candidate;
      const r=await api('preview',{layer,vehicle,start:layer.start,end:layer.end,direct:true});
      if(rev!==generation)return;
      view.forecast(r.trajectory);
      frames=predicted(r.trajectory);
    }else if(frames){
      view.forecast({model:grid.model,samples:[],prediction:frames.map(({x,y,yaw,k},i)=>[i,x,y,yaw,k])});
    }
    if(frames){
      const title=candidate?'拟合预测':'原始扫掠';
      document.querySelector('#playback strong').textContent=title;
      safety(frames,measure(frames,id),title);
    }
    if(focus)trip();else view.draw();
  }
  async function simulated(id){
    const rev=generation,car=vehicle();
    const result=await exits(id),r=result.items[1]||result.items[0];
    if(rev!==generation || !view.parking || pane!=='records')throw Error('场景已切换，请重新生成');
    if(!r)throw Error('当前模型没有出库段，请调整汇入方向');
    return [0,1,2].map(i=>syntheticPass(r,car,id,i));
  }
  function syntheticPass(r,car,id,i){
    const t=r.trajectory,started_ms=Date.now()+60000*i;
    const frames=t.ideal.slice(0,r.mergeIndex+6).map(([x,y,yaw,k],j)=>{
      const offset=(i-1)*.007;
      return {time_ms:started_ms+j*200,x:x-offset*Math.sin(yaw),y:y+offset*Math.cos(yaw),yaw,age_ms:20,
        vx:.1,wz:k*.1,cmd_vx:.1,cmd_wz:k*.1,valid:true,odom_fresh:true,input:'gamepad',pad:{simulated:true}};
    });
    return {...meta,kind:'teaching',schema_rev:2,simulated:true,vehicle_id:car,bay:id,
      display_number:car==='wheeltec-01'?3:4,started_ms,frames,marks:[]};
  }
  };
