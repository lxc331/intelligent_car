import {footprint,world} from './ackermann.js';

export const rad=Math.PI/180;
export const sources=['模拟未测','照片估算','现场实测'];
// Display and store dimensions in cm. Local axes point forward and left.
export const fields=[
 ['front','中心至前闸',27],['opening','前闸净宽',94],['shift','前闸左移',0,true],
 ['space','闸至道路外沿',53],['post','柱宽',5],['depth','柱深',6],
 ['back','中心至后闸',29],['rearWidth','后闸净宽',94],['rearShift','后闸左移',0,true],
 ['left','左围栏净距',48],['right','右围栏净距',48],
 ['len','1 位长度',42],['width','1 位宽度',28],['len2','2 位长度',42],['width2','2 位宽度',28],['gap','两位净间隔',6,true],
 ...[1,2].flatMap(i=>[['f'+i,i+' 位前移',-2,true],['l'+i,i+' 位左移',0,true],['a'+i,i+' 位偏航 °',0,true]]),
 ['x','中心 map X',157,true],['y','中心 map Y',60,true],['angle','出口角 °',135,true]
];
const extra=[['F','前移',32,true],['L','左移',32,true],['D','纵长',10],['W','横宽',8],['A','角度 °',0,true]];
export function dimensions(lot){
  return fields.concat(lot.objects.flatMap((name,i)=>extra.map(([k,label,...tail])=>['o'+i+k,name+' '+label,...tail])));
}
export const defaults=meta=>({...meta,kind:'parking',unit:'cm',objects:[],source:{},occupied:true,
  values:Object.fromEntries(fields.map(([k,,v])=>[k,v]))});
export function validate(data,meta){
  if(data?.kind!=='parking'||data.unit!=='cm'||Object.entries(meta).some(([k,v])=>data[k]!==v)||
     !Array.isArray(data.objects)||data.objects.length>32||data.objects.some(n=>typeof n!=='string'||!n.trim()||n.length>20)||
     !data.values||!data.source||typeof data.source!=='object'||Array.isArray(data.source)||typeof data.occupied!=='boolean')
    throw Error('停车场格式、障碍物或地图版本不符');
  for(const [k,label,,signed] of dimensions(data)){
    const n=data.values[k];
    if(!Number.isFinite(n)||Math.abs(n)>1500||(!signed&&n<=0)||(k==='gap'&&n<0)||
      ![0,1,2].includes(data.source[k]??0))throw Error(label+' 数值或来源无效');
  }
  return data;
}
export function geometry(data,bay,model){
  const v=data.values,theta=v.angle*rad,origin=[v.x/100,v.y/100];
  const at=(f,l)=>world({x:origin[0],y:origin[1],yaw:theta},f/100,l/100);
  const local=([x,y])=>[theta,theta+Math.PI/2].map(a=>
    100*((x-origin[0])*Math.cos(a)+(y-origin[1])*Math.sin(a)));
  const measures={},handles=[],obstacles=[],bays=[],cars={},gates=[];
  function mark(key,a,b){measures[key]=[at(...a),at(...b)]}
  function box(f,l,d,w,angle=0){
    const [x,y]=at(f,l),p={x,y,yaw:theta+angle*rad};
    return [[1,1],[-1,1],[-1,-1],[1,-1]].map(([a,b])=>world(p,a*d/200,b*w/200));
  }
  function add(name,poly,kind='post'){obstacles.push({name,poly,kind,id:obstacles.length})}
  function handle(p,key,name,values){handles.push({p,key,name,values})}
  handle(origin,'x','中心',p=>({x:p[0]*100,y:p[1]*100}));
  handle(at(v.front+12,0),'angle','旋转',([x,y])=>({angle:Math.atan2(y-origin[1],x-origin[0])/rad}));
  measures.x=[[0,origin[1]],origin];measures.y=[[origin[0],0],origin];
  mark('angle',[0,0],[v.front+12,0]);
  for(const [front,f,l,w,title] of [[true,v.front,v.shift,v.opening,'前闸'],[false,-v.back,v.rearShift,v.rearWidth,'后闸']]){
    const pos=front?'front':'back',shift=front?'shift':'rearShift',width=front?'opening':'rearWidth';
    for(const side of [-1,1])add(title+(side>0?'左柱':'右柱'),box(f,l+side*(w+v.post)/2,v.depth,v.post));
    mark(width,[f,l-w/2],[f,l+w/2]);mark(pos,[0,l],[f,l]);mark(shift,[f,0],[f,l]);
    gates.push({ends:measures[width],title});
    handle(at(f,l),pos,title,p=>{const [x,y]=local(p);return {[pos]:front?x:-x,[shift]:y}});
  }
  const edge=v.shift+v.opening/2;
  mark('post',[v.front,edge],[v.front,edge+v.post]);
  mark('depth',[v.front-v.depth/2,edge],[v.front+v.depth/2,edge]);
  for(const [key,side] of [['left',1],['right',-1]]){
    mark(key,[0,0],[0,side*v[key]]);
    add((side>0?'左':'右')+'围栏 / 绿化',box((v.front-v.back)/2,side*(v[key]+2),v.front+v.back,4),'fence');
  }
  mark('space',[v.front,v.shift],[v.front+v.space,v.shift]);
  add('前方道路外沿',box(v.front+v.space+1,v.shift,2,260),'road');
  const half=(v.width+v.width2+2*v.gap)/4;
  for(const i of ['1','2']){
    const offset=(i==='1'?-1:1)*half;
    const len=i==='1'?'len':'len2',width=i==='1'?'width':'width2';
    const f=v['f'+i],l=offset+v['l'+i],yaw=theta+v['a'+i]*rad;
    const [x,y]=at(f,l),car=footprint({x,y,yaw,k:0},model);
    cars[i]=[x,y,yaw];
    bays.push({i,poly:box(0,offset,v[len],v[width]),label:at(-v[len]/2+4,offset),car});
    if(data.occupied&&bay&&bay!==i){
      add('邻车 '+i+' 车身',car.body,'car');
      car.wheels.forEach((w,j)=>add('邻车 '+i+' '+['左前轮','右前轮','左后轮','右后轮'][j],w.outline,'car'));
    }
    handle([x,y],'f'+i,'车 '+i,p=>{const [a,b]=local(p);return {['f'+i]:a,['l'+i]:b-offset}});
    mark('f'+i,[0,offset],[f,offset]);mark('l'+i,[f,offset],[f,l]);
    measures['a'+i]=[[x,y],car.nose];
    mark(len,[-v[len]/2,offset],[v[len]/2,offset]);
    mark(width,[0,offset-v[width]/2],[0,offset+v[width]/2]);
  }
  mark('gap',[0,-half+v.width/2],[0,half-v.width2/2]);
  data.objects.forEach((name,i)=>{
    const k='o'+i,f=v[k+'F'],l=v[k+'L'],poly=box(f,l,v[k+'D'],v[k+'W'],v[k+'A']);
    add(name,poly,'fixed');
    handle(at(f,l),k+'F',name,p=>{const [a,b]=local(p);return {[k+'F']:a,[k+'L']:b}});
    mark(k+'F',[0,0],[f,0]);mark(k+'L',[f,0],[f,l]);
    measures[k+'D']=poly.slice(0,2);measures[k+'W']=poly.slice(1,3);
    measures[k+'A']=[at(f,l),poly[0].map((u,j)=>(u+poly[3][j])/2)];
  });
  return {obstacles,handles,measures,bays,cars,gates,gate:[...at(v.front,v.shift),theta],origin,
    bounds:[...bays.flatMap(b=>b.poly),...obstacles.filter(o=>o.kind!=='road').flatMap(o=>o.poly),...measures.space]};
}
