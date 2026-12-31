import {pathsFor,vehicle,line} from './vehicle_overlay.js';
import {footprint} from './ackermann.js';

const $=id=>document.getElementById(id);
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
export const mix=(a,b,t=.5)=>a.map((x,i)=>x+(b[i]-x)*t);
export const at=({a,b,ctrl:c},t)=>c?mix(mix(a,c,t),mix(c,b,t),t):mix(a,b,t);
export const rounded=p=>p.map(x=>Math.round(x*10000)/10000);
export const wrap=y=>Math.atan2(Math.sin(y),Math.cos(y));
const path=s=>{
  const p=new Path2D();
  p.moveTo(...s.a);
  if(s.ctrl)p.quadraticCurveTo(...s.ctrl,...s.b);else p.lineTo(...s.b);
  return p;
};

export class MapView {
  constructor(bundle,callbacks){
    this.cb=callbacks;
    this.canvas=$('map');
    this.ctx=this.canvas.getContext('2d');
    this.meta=bundle.map_meta;
    this.nodes=new Map(bundle.nodes.map(n=>[n.id,[n.x_m,n.y_m]]));
    this.edges=bundle.edges.map(e=>({...e,a:this.nodes.get(e.u),b:this.nodes.get(e.v),ctrl:e.ctrl_m}));
    this.bg=new Image(); this.mask=new Image();
    this.bg.onload=this.mask.onload=()=>this.draw();
    this.bg.src='/map.png';this.mask.src='/keepout.png';
    this.center=[1,0];this.z=140;
    this.raw=[];this.mode='select';
    this.bind();
    new ResizeObserver(()=>this.resize()).observe(this.canvas);
    this.resize();
  }
  resize(){
    const c=this.canvas;
    this.w=c.clientWidth;this.h=c.clientHeight;
    c.width=this.w*devicePixelRatio;c.height=this.h*devicePixelRatio;
    if(this.auto)this.fit(this.auto);
    this.draw();
  }
  xy(id){return this.nodes.get(id)??this.layer.nodes.find(n=>n.id===id)?.xy}
  segments(e){
    let a=this.xy(e.u);
    return e.parts.map(({via,ctrl},j)=>{
      const b=via||this.xy(e.v),s={a,b,ctrl,j,key:e.u+':'+e.v,edge:e};
      a=b;return s;
    });
  }
  handle(sel){
    if(sel?.node)return this.layer.nodes.find(n=>n.id===sel.node)?.xy;
    const e=this.layer.edges[sel?.edge];
    if(!e)return;
    const s=this.segments(e)[sel.j];
    return sel.kind==='via'?s.b:s.ctrl||mix(s.a,s.b);
  }
  screen([x,y]){return [this.w/2+(x-this.center[0])*this.z,this.h/2-(y-this.center[1])*this.z]}
  world([x,y]){return [this.center[0]+(x-this.w/2)/this.z,this.center[1]-(y-this.h/2)/this.z]}
  fit(points){
    if(!points?.length)return;
    this.auto=points;
    let x=Infinity,y=Infinity,r=-Infinity,t=-Infinity;
    for(const [a,b] of points){x=Math.min(x,a);y=Math.min(y,b);r=Math.max(r,a);t=Math.max(t,b)}
    this.z=Math.max(15,Math.min(700,(this.w-105)/(r-x+.65),(this.h-206)/(t-y+.6)));
    this.center=[(x+r)/2,(y+t)/2+30/this.z];
    this.draw();
  }
  all(){this.fit([...this.nodes.values(),...this.layer.nodes.map(n=>n.xy)])}
  zoom(f,q=[this.w/2,this.h/2]){
    this.auto=null;
    const p=this.world(q);this.z=Math.min(1800,Math.max(15,this.z*f));
    const to=this.world(q);this.center=this.center.map((v,i)=>v+p[i]-to[i]);this.draw();
  }
  forecast(t){
    this.stop();
    this.frames=t?.prediction.map(([index,x,y,yaw,k])=>({index,x,y,yaw,k}))||[];
    if(t?.goal_trigger)this.frames.push(t.goal_trigger);
    this.model=t?.model;
    this.sweep=this.frames.length?pathsFor(this.frames,t.model):null;
    this.route=t?line(t.samples.map(p=>p.slice(0,2))):null;
    this.samples=t?.samples;
    $('play').disabled=$('progress').disabled=!this.sweep;
    $('progress').value=0;this.draw();
  }
  stop(){clearInterval(this.timer);this.timer=null;$('play').textContent='▶'}
  bind(){
    const c=this.canvas;
    const pos=e=>[e.offsetX,e.offsetY];
    c.onwheel=e=>{e.preventDefault();this.zoom(e.deltaY<0?1.18:1/1.18,pos(e))};
    c.onpointerdown=e=>{
      if(e.button!==0)return;
      c.setPointerCapture(e.pointerId);
      const q=pos(e),hit=this.hit(q);
      this.drag={q,hit,center:this.center,move:this.mode==='select'&&hit?.drag};
    };
    c.onpointermove=e=>{
      const q=pos(e),p=this.world(q),d=this.drag;
      $('coords').textContent=p.map(x=>x.toFixed(2)).join(' , ')+' m';
      if(!d){c.style.cursor=this.hit(q)?'pointer':'';return}
      if(!d.moved&&dist(q,d.q)<4)return;
      if(!d.moved&&d.move)this.cb.begin(d.hit.sel);
      this.auto=null;d.moved=true;
      if(d.move)this.cb.move(rounded(p));
      else this.center=[d.center[0]-(q[0]-d.q[0])/this.z,d.center[1]+(q[1]-d.q[1])/this.z];
      this.draw();
    };
    c.onpointerup=e=>{
      const d=this.drag;this.drag=null;
      if(!d)return;
      if(!d.moved)this.cb.click(d.hit,rounded(this.world(d.q)));
      else if(d.move)this.cb.done();
    };
    c.onpointercancel=()=>{if(this.drag?.moved&&this.drag.move)this.cb.done();this.drag=null};
    $('plus').onclick=()=>this.zoom(1.3);$('minus').onclick=()=>this.zoom(1/1.3);
    $('all').onclick=()=>this.all();
    $('layers').onclick=()=>{$('layerbox').hidden=!$('layerbox').hidden};
    $('layerbox').onchange=()=>this.draw();
    $('progress').oninput=()=>{this.stop();this.draw()};
    $('play').onclick=()=>{
      if(this.timer)return this.stop();
      if(+$('progress').value===1000)$('progress').value=0;
      $('play').textContent='Ⅱ';
      this.timer=setInterval(()=>{
        $('progress').value=+$('progress').value+4;this.draw();
        if(+$('progress').value>=1000)this.stop();
      },36);
    };
  }
  hit(q){
    const near=p=>dist(q,this.screen(p))<12;
    if(this.parking)return this.parking.hit(near,q);
    if($('extension').checked){
      const e=this.layer.edges[this.sel?.edge];
      if(e&&this.mode==='select'){
        for(const {a,b,j,ctrl} of this.segments(e)){
          for(const kind of ['via','ctrl']){
            if(kind==='via'&&!e.parts[j].via)continue;
            if(near(kind==='via'?b:ctrl||mix(a,b)))return {sel:{edge:this.sel.edge,j,kind},drag:true};
          }
        }
      }
      const selected=this.layer.nodes.find(n=>n.id===this.sel?.node);
      if(selected&&near(selected.xy))return {sel:this.sel,drag:selected.type!=='anchor'};
      for(const n of this.layer.nodes.slice().reverse())if(near(n.xy))return {sel:{node:n.id},drag:n.type!=='anchor'};
    }
    if($('public').checked)for(const [id,p] of this.nodes)if(near(p))return {sel:{node:id}};
    if(this.mode==='anchor')return this.project(q,this.edges);
    if($('extension').checked&&this.mode==='select'){
      const found=this.project(q,this.layer.edges.flatMap((e,edge)=>this.segments(e).map(s=>({...s,edge}))));
      if(found)return {sel:{edge:found.seg.edge,j:found.seg.j,kind:'ctrl'}};
    }
  }
  project(q,list){
    const p=this.world(q);let best=10/this.z,hit;
    for(const s of list){
      const n=s.ctrl?48:1;
      let a=s.a;
      for(let i=1;i<=n;i++){
        const b=at(s,i/n),dx=b[0]-a[0],dy=b[1]-a[1];
        const t=Math.min(1,Math.max(0,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)));
        const d=dist(p,mix(a,b,t));
        if(d<best){best=d;hit={seg:s,t:(i-1+t)/n}}
        a=b;
      }
    }
    return hit;
  }
  draw(){
    if(!this.layer)return;
    const c=this.ctx,z=this.z,px=1/z,m=this.meta,[ox,oy]=this.screen([0,0]),[x,y,r,t]=m.extent_xy_m;
    const ink=(p,color,w,dash=[])=>{
      c.strokeStyle=color;c.lineWidth=w*px;c.setLineDash(dash.map(d=>d*px));c.stroke(p);c.setLineDash([]);
    };
    const fill=(p,color)=>{c.fillStyle=color;c.fill(p)};
    const dot=(p,color,size,square=false)=>{
      const q=new Path2D(),v=size*px;
      if(square)q.rect(p[0]-v,p[1]-v,v*2,v*2);else q.arc(...p,v,0,2*Math.PI);
      fill(q,color);ink(q,'#0b1a2a',1.6);
    };
    const label=(p,text,color,dx=9,dy=-8)=>{
      const [a,b]=this.screen(p);
      c.save();c.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);
      c.font='600 12px system-ui,sans-serif';c.strokeStyle='#0c1a2d';c.lineWidth=4;
      c.strokeText(text,a+dx,b+dy);c.fillStyle=color;c.fillText(text,a+dx,b+dy);c.restore();
    };
    const arrow=(p,yaw,color)=>{
      c.save();c.translate(...p);c.rotate(yaw);c.scale(px,px);
      fill(new Path2D('M7 0 L-5 4 L-2 0 L-5 -4Z'),color);c.restore();
    };
    c.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);
    c.fillStyle='#0e1b2a';c.fillRect(0,0,this.w,this.h);
    c.translate(ox,oy);c.scale(z,-z);c.lineCap='round';c.lineJoin='round';
    if($('basemap').checked){
      c.save();c.scale(1,-1);c.imageSmoothingEnabled=false;
      c.globalAlpha=.56;
      if(this.bg.naturalWidth)c.drawImage(this.bg,x,-t,r-x,t-y);
      if($('mask').checked&&this.mask.naturalWidth)c.drawImage(this.mask,x,-t,r-x,t-y);
      c.restore();
    }
    const step=z>400?.1:z>100?.5:1;
    const grid=new Path2D();
    for(let i=-8;i<=9;i+=step){grid.moveTo(i,y);grid.lineTo(i,t);grid.moveTo(x,i);grid.lineTo(r,i)}
    ink(grid,'#9abddd14',1);
    $('scale').style.width=Math.round(step*z)+'px';$('scale').textContent=step*100+' cm';
    if($('public').checked)for(const s of this.edges){
      const p=path(s);
      ink(p,'#5a779327',Math.max(4,s.width_m*z));
      ink(p,s.blocked?'#bf7374':'#7391ac',1.5,[5,5]);
      const a=at(s,.49),b=at(s,.51);arrow(at(s,.5),Math.atan2(b[1]-a[1],b[0]-a[0]),'#91a9bc');
    }
    const draw={c,ink,fill,label,dot,arrow,px};
    this.parking?.background(draw);
    if(!this.parking&&$('extension').checked)for(const [i,e] of this.layer.edges.entries()){
      for(const s of this.segments(e)){
        const p=path(s),a=at(s,.49),b=at(s,.51);
        if($('widths').checked)ink(p,'#29c7a822',z*e.width);
        ink(p,this.sel?.edge===i?'#b3ffee':'#48dcbb',this.sel?.edge===i?5:3);
        arrow(at(s,.5),Math.atan2(b[1]-a[1],b[0]-a[0]),'#48dcbb');
      }
    }
    if(this.compare)ink(this.compare,'#bd9cff',3.5,[8,5]);
    if(this.sweep){
      if($('body').checked)fill(this.sweep.body,'#89ddff23');
      if($('tyres').checked){
        fill(this.sweep.tyres,'#7cd4ff44');
        for(const p of this.sweep.wheels)ink(p,'#7eceedaa',1);
      }
    }
    this.parking?.risk(draw);
    if(this.route&&$('planned').checked)ink(this.route,'#ffbd53',4);
    if($('predict').checked&&this.sweep)ink(this.sweep.centres,'#70d8ff',2.5,[5,4]);
    if($('raw').checked)for(const p of this.raw)ink(p,'#ff76ac',2,[3,3]);
    if($('public').checked)for(const [id,p] of this.nodes){
      const key=this.ids?.includes(id),active=this.sel?.node===id||this.source===id;
      dot(p,active?'#fff':key?'#ffbd53':'#98aec2',active?7:key?5:4);
      if(z>94||key||active||this.mode==='link')label(p,id,key?'#ffcf75':'#b5cbde');
    }
    if(!this.parking&&$('extension').checked){
      for(const n of this.layer.nodes){
        const active=this.sel?.node===n.id||this.source===n.id;
        if(n.type==='parking'||n.type==='gate'){
          c.save();c.translate(...n.xy);c.rotate(n.yaw);
          if(n.type==='parking'){
            const box=new Path2D('M.21 -.15H-.21V.15H.21');
            ink(box,'#72dfd4',2);
          }else ink(line([[0,-.2],[0,.2]]),'#ffca71',4,[6,3]);
          c.restore();
        }
        dot(n.xy,active?'white':'#48dcbb',active?8:6,n.type==='anchor');
        arrow(n.xy.map((a,i)=>a+18*px*[Math.cos(n.yaw),Math.sin(n.yaw)][i]),n.yaw,'#54e6cd');
        label(n.xy,n.name,'#86f5d8',10,-11);
      }
      const e=this.layer.edges[this.sel?.edge];
      if(e)for(const s of this.segments(e)){
        const h=s.ctrl||mix(s.a,s.b);
        ink(line([s.a,h,s.b]),'#edeaff99',1.5,[4,4]);
        dot(h,this.sel.j===s.j&&this.sel.kind==='ctrl'?'#fff':'#c6a8ff',5,true);
        if(e.parts[s.j].via)dot(s.b,this.sel.j===s.j&&this.sel.kind==='via'?'#fff':'#ffc85d',6);
      }
    }
    if($('raw').checked)for(const {xy,text} of this.marks||[]){
      dot(xy,'#ff76ac',5);label(xy,text,'#ffadd0',9,16);
    }
    const fraction=+$('progress').value/1000;
    $('percent').textContent=Math.round(fraction*100)+'%';
    if(this.sweep&&$('predict').checked){
      const p=this.frames[Math.round(fraction*(this.frames.length-1))];
      vehicle(c,px,footprint(p,this.model),p,this.model,ink);
    }
    this.parking?.foreground(draw);
  }
}
