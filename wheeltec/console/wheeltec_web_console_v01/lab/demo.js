// Synthetic records only. Time and odometry here are illustrative, not measurements.
import {at,wrap} from './canvas.js';

export function simulated(layer,meta,variant,goal){
  const frames=[];
  const edge=layer.edges[0], exit=layer.nodes[2].xy;
  let a=layer.nodes[0].xy;
  for(const part of [...edge.parts,...layer.edges[2].parts]){
    const b=part.via||(part===edge.parts.at(-1)?exit:goal),s={a,b,ctrl:part.ctrl};
    const count=Math.ceil(Math.hypot(b[0]-a[0],b[1]-a[1])/.014);
    for(let i=frames.length?1:0;i<=count;i++){
      const t=i/count, [x,y]=at(s,t),p=at(s,t-.001),q=at(s,t+.001);
      const n=frames.length;
      const noise=variant==='clean'||i===0||i===count?0:.0025;
      const f={valid:true,x:x+noise*Math.sin(n*1.8),y:y+noise*Math.cos(n*2.8),
        yaw:wrap(Math.atan2(q[1]-p[1],q[0]-p[0])),vx:.07,cmd_vx:.07,age_ms:55};
      if(variant==='jump'&&n===40)f.x+=.75;
      if(variant==='reverse'&&n===40){
        // Reverse along the previous track, then drive it forward again.
        const back=frames.slice(-13,-1).reverse();
        frames.push(...back.map(v=>({...v,vx:-.04,cmd_vx:-.04})),...back.slice().reverse().map(v=>({...v})));
      }
      if(variant!=='clean'&&i===count&&b===exit)
        for(let k=0;k<20;k++)frames.push({...f,vx:0,cmd_vx:0});
      frames.push(f);
    }
    a=b;
  }
  frames.forEach((f,i)=>f.time_ms=i*200);
  return {...meta,kind:'teaching',simulated:true,scenario:variant,vehicle_id:'wheeltec-01',
    display_number:3,started_ms:0,marks:[],frames};
}
