/* Standalone simulation engine. Browser and Node; no hardware or network access. */
(function(root){
'use strict';
const D=Math.PI/180,G=9.80665,clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a),unit=a=>mul(a,1/norm(a));
const qm=(a,b)=>[a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
const qc=q=>[q[0],-q[1],-q[2],-q[3]],rot=(q,v)=>qm(qm(q,[0,...v]),qc(q)).slice(1);
const axisQ=(a,t)=>[Math.cos(t/2),...mul(a,Math.sin(t/2))];
const defaults={method:'physics',mass:1.448,cgz:.204,cgx:0,cgy:0,hinge:.034,radius:.0215,Ix:.0247,Iy:.0247,Iz:.0014,
 kpX:.2223,kdX:.1482,kpY:.2223,kdY:.1482,kdZ:.005,wn:3,zeta:1,
 rho:1.225,area:.00105,slope:2.46,eta:.9,vref:47.5,tref:14.2,tmin:8,tmax:20.4,linear:15,
 limit:15,servoTau:.06,servoRate:120,servoHz:50,motorTau:.12,thrustMax:20.4,
 vertical:true,kpHeight:2,kdHeight:2.8,baseThrust:14.2,axialLoss:.08,
 initialX:5,initialY:-3,initialSpin:20,initialHeight:1,targetHeight:1,
 initialVx:0,initialVy:0,initialVz:0,windX:0,windY:0,dragArea:.03,dragCd:1,
 delay:20,noiseAngle:0,noiseRate:0,rateCutoff:15,controlHz:100,
 duration:8,dt:.002,truthScale:1,curvature:0,stall:22,disturbanceX:0,disturbanceY:0,disturbanceZ:0,
 effectiveness:[1,1,1,1]};
function demoTable(){return {angle_deg:[-15,-10,-5,0,5,10,15],thrust_N:[8,14.2,20.4],force_N:[[-.40,-.30,-.16,0,.16,.30,.40],[-.71,-.53,-.28,0,.28,.53,.71],[-1.02,-.76,-.40,0,.40,.76,1.02]]};}
function demoLinks(){return Array.from({length:4},()=>({vane_deg:[-15,0,15],pulse_us:[1100,1500,1900]}));}
function segment(a,x){let j=0;while(j<a.length-2&&x>a[j+1])j++;return j;}
function interp(a,b,x){const j=segment(a,x),u=(x-a[j])/(a[j+1]-a[j]);return b[j]+u*(b[j+1]-b[j]);}
function validateTable(t){
 if(!t||!Array.isArray(t.angle_deg)||!Array.isArray(t.thrust_N)||!Array.isArray(t.force_N))throw Error('Lookup needs angle_deg, thrust_N and force_N arrays.');
 const a=t.angle_deg,b=t.thrust_N,z=a.indexOf(0);
 if(a.length<3||a.length>65||b.length<2||b.length>32||a[0]>=0||a.at(-1)<=0||z<0)throw Error('Lookup needs 3+ angles including zero/both signs, and 2+ thrust levels.');
 if(a.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>=90||(i&&v<=a[i-1]))||b.some((v,i)=>!Number.isFinite(v)||v<=0||(i&&v<=b[i-1])))throw Error('Lookup axes must be finite and strictly increasing.');
 if(t.force_N.length!==b.length||t.force_N.some(r=>!Array.isArray(r)||r.length!==a.length||Math.abs(r[z])>1e-5||r.some((v,i)=>!Number.isFinite(v)||(i&&v<=r[i-1]))))throw Error('Lookup force rows must be complete, zero at neutral and strictly increasing (pre-stall).');
}
function normalizeTables(t){const a=Array.isArray(t)?t:[t,t,t,t];if(a.length!==4)throw Error('Supply one lookup grid or four grids.');a.forEach(validateTable);return a;}
function validateLinks(ls){
 if(!Array.isArray(ls)||ls.length!==4)throw Error('Supply four linkage calibrations.');
 ls.forEach(l=>{const a=l.vane_deg,p=l.pulse_us;if(!Array.isArray(a)||!Array.isArray(p)||a.length<3||a.length!==p.length||a[0]>=0||a.at(-1)<=0)throw Error('Each linkage needs 3+ ordered vane angles covering zero.');
 const sign=Math.sign(p[1]-p[0]);if(!sign||a.some((v,i)=>!Number.isFinite(v)||(i&&v<=a[i-1]))||p.some((v,i)=>!Number.isFinite(v)||v<500||v>2500||(i&&Math.sign(v-p[i-1])!==sign)))throw Error('Linkage angles and pulse must be monotonic; pulse range 500–2500 us.');});
}
function tableAt(t,T){if(T<t.thrust_N[0]-1e-6||T>t.thrust_N.at(-1)+1e-6)throw Error('Fan thrust outside lookup calibration range.');const i=segment(t.thrust_N,T),u=(T-t.thrust_N[i])/(t.thrust_N[i+1]-t.thrust_N[i]);return t.force_N[i].map((f,j)=>f+u*(t.force_N[i+1][j]-f));}
function stiffness(c,T,i=0){return .5*c.rho*c.vref*c.vref*(T/c.tref)*c.area*c.slope*c.eta*c.effectiveness[i];}
function mix(t,L,a){const x=t[0]/(2*L),y=t[1]/(2*L),z=t[2]/(4*a);return[x+z,y+z,-x+z,-y+z];}
function allocate(c,torque,T,tables,links){
 const raw=mix(torque,c.cgz-c.hinge,c.radius);let scale=1;
 const rows=tables.map(t=>c.method==='lookup'?tableAt(t,T):null);
 const limits=links.map((l,i)=>{
  const lo=Math.max(-c.limit,l.vane_deg[0],c.method==='lookup'?tables[i].angle_deg[0]:-c.linear)*D;
  const hi=Math.min(c.limit,l.vane_deg.at(-1),c.method==='lookup'?tables[i].angle_deg.at(-1):c.linear)*D;
  if(lo>=0||hi<=0)throw Error('Vane/model/linkage ranges must overlap around zero.');return[lo,hi];});
 const fwd=(i,a)=>c.method==='lookup'?interp(tables[i].angle_deg,rows[i],a/D):stiffness(c,T,i)*a;
 for(let i=0;i<4;i++){const lo=fwd(i,limits[i][0]),hi=fwd(i,limits[i][1]);if(raw[i]>hi)scale=Math.min(scale,hi/raw[i]);if(raw[i]<lo)scale=Math.min(scale,lo/raw[i]);}
 const forces=raw.map(f=>f*scale),angles=forces.map((f,i)=>c.method==='lookup'?interp(rows[i],tables[i].angle_deg,f)*D:f/stiffness(c,T,i));
 return {forces,angles,scale,pulses:angles.map((a,i)=>interp(links[i].vane_deg,links[i].pulse_us,a/D))};
}
function validateConfig(c){
 for(const[k,v]of Object.entries(c))if(typeof v==='number'&&!Number.isFinite(v))throw Error(k+' must be finite.');
 for(const k of ['mass','Ix','Iy','Iz','radius','rho','area','slope','eta','vref','tref','tmin','tmax','limit','servoRate','servoHz','thrustMax','duration','dt','controlHz','linear','stall'])if(!(c[k]>0))throw Error(k+' must be positive.');
 for(const k of ['kpX','kdX','kpY','kdY','kdZ','kpHeight','kdHeight','servoTau','motorTau','rateCutoff','delay','noiseAngle','noiseRate','curvature','axialLoss','dragArea','dragCd'])if(c[k]<0)throw Error(k+' cannot be negative.');
 if(c.eta>1||c.axialLoss>.5||c.curvature>.6||c.cgz<=c.hinge||c.tmax<=c.tmin||c.limit>=45||c.linear>=45||c.duration>30||c.dt<.0005||c.dt>.005||c.controlHz>250||c.servoHz>400||c.delay>250)throw Error('Configuration exceeds simulator limits.');
 if(!['physics','lookup'].includes(c.method)||!Array.isArray(c.effectiveness)||c.effectiveness.length!==4||c.effectiveness.some(x=>!Number.isFinite(x)||x<=0))throw Error('Invalid method or per-vane effectiveness.');
 if(c.truthScale<=0||c.initialHeight<=0||c.targetHeight<=0)throw Error('Truth scale and heights must be positive.');
}
function run(settings,tableInput=demoTable(),links=demoLinks()){
 const c={...defaults,...settings};validateConfig(c);const tables=normalizeTables(tableInput);validateLinks(links);
 let q=unit(qm(axisQ([1,0,0],c.initialX*D),axisQ([0,1,0],c.initialY*D))),w=[0,0,c.initialSpin*D],pos=[0,0,c.initialHeight],vel=[c.initialVx,c.initialVy,c.initialVz];
 let T=c.mass*G,commandT=T,allocation={angles:[0,0,0,0],forces:[0,0,0,0],scale:1,pulses:links.map(l=>interp(l.vane_deg,l.pulse_us,0))};
 let pulses=[...allocation.pulses],targets=[...pulses],nextCtrl=0,nextServo=0,filtered=[...w];
 const history=[],records=[];let seed=42,issue='',limitedSamples=0,totalSamples=0,maxTilt=0,maxAngle=0;
 function noise(){seed=(Math.imul(1664525,seed)+1013904223)>>>0;return(seed/4294967296-.5)*Math.sqrt(12);}
 for(let step=0;step<=Math.round(c.duration/c.dt);step++){
  const time=step*c.dt,up=rot(qc(q),[0,0,1]);history.push({up:[...up],w:[...w]});
  if(time+1e-9>=nextCtrl){
   nextCtrl+=1/c.controlHz;
   const delayed=history[Math.max(0,history.length-1-Math.round(c.delay/1000/c.dt))];
   const sensed=unit(add(delayed.up,[noise()*c.noiseAngle*D,noise()*c.noiseAngle*D,0]));
   const alpha=c.rateCutoff===0?1:1-Math.exp(-2*Math.PI*c.rateCutoff/c.controlHz);
   filtered=filtered.map((v,i)=>v+alpha*(delayed.w[i]+noise()*c.noiseRate*D-v));
   const s=Math.hypot(sensed[0],sensed[1]),angle=Math.atan2(s,sensed[2]);
   const ex=s<1e-9?0:angle*sensed[1]/s,ey=s<1e-9?0:-angle*sensed[0]/s;
   const torque=[-c.kpX*ex-c.kdX*filtered[0],-c.kpY*ey-c.kdY*filtered[1],-c.kdZ*filtered[2]];
   const Rzz=rot(q,[0,0,1])[2];
   commandT=c.vertical?c.mass*(G+c.kpHeight*(c.targetHeight-pos[2])-c.kdHeight*vel[2])/Math.max(.3,Rzz):c.baseThrust;
   commandT=clamp(commandT,0,c.thrustMax);
   try{
    if(T<c.tmin||T>c.tmax)throw Error('Fan thrust outside configured model range.');
    allocation=allocate(c,torque,T,tables,links);
   }catch(e){issue=e.message;break;}
   limitedSamples+=allocation.scale<.999?1:0;totalSamples++;
  }
  if(time+1e-9>=nextServo){nextServo+=1/c.servoHz;targets=[...allocation.pulses];}
  for(let i=0;i<4;i++){
   const l=links[i],gain=Math.abs((l.pulse_us.at(-1)-l.pulse_us[0])/((l.vane_deg.at(-1)-l.vane_deg[0])*D));
   const change=(targets[i]-pulses[i])*(c.servoTau===0?1:1-Math.exp(-c.dt/c.servoTau));
   pulses[i]+=clamp(change,-gain*c.servoRate*D*c.dt,gain*c.servoRate*D*c.dt);
  }
  const actualAngles=pulses.map((p,i)=>{let a=links[i].pulse_us,b=links[i].vane_deg;if(a[0]>a.at(-1)){a=[...a].reverse();b=[...b].reverse();}return interp(a,b,p)*D;});
  T+=(commandT-T)*(c.motorTau===0?1:1-Math.exp(-c.dt/c.motorTau));
  // Plant uses independent force effectiveness/curvature; neither controller
  // receives the true nonlinearity. This exposes model mismatch, not real CFD.
  const fs=actualAngles.map((d,i)=>{
   const a=clamp(d,-c.stall*D,c.stall*D),shape=a*(1-c.curvature*Math.pow(Math.abs(a)/(c.stall*D),2));
   return stiffness(c,T,i)*c.truthScale*shape*(Math.abs(d)>c.stall*D?(c.stall*D)/Math.abs(d):1);
  });
  const loss=clamp(c.axialLoss/4*actualAngles.reduce((v,a)=>v+Math.pow(a/(c.limit*D),2),0),0,.5);
  let bodyForce=[0,0,T*(1-loss)];let torque=cross([-c.cgx,-c.cgy,-c.cgz],bodyForce);
  for(let i=0;i<4;i++){
   const a=i*Math.PI/2,r=[c.radius*Math.cos(a)-c.cgx,c.radius*Math.sin(a)-c.cgy,c.hinge-c.cgz];
   const f=[-fs[i]*Math.sin(a),fs[i]*Math.cos(a),0];bodyForce=add(bodyForce,f);torque=add(torque,cross(r,f));
  }
  torque=add(torque,[c.disturbanceX,c.disturbanceY,c.disturbanceZ]);
  const I=[c.Ix,c.Iy,c.Iz],gyroscopic=cross(w,w.map((v,i)=>v*I[i])),wdot=torque.map((v,i)=>(v-gyroscopic[i])/I[i]);
  const wm=add(w,mul(wdot,c.dt/2));q=unit(add(q,mul(qm(q,[0,...wm]),c.dt/2)));w=add(w,mul(wdot,c.dt));
  const relative=[c.windX-vel[0],c.windY-vel[1],-vel[2]];
  const drag=mul(relative,.5*c.rho*c.dragCd*c.dragArea*norm(relative));
  const acc=add(mul(add(rot(q,bodyForce),drag),1/c.mass),[0,0,-G]);
  pos=add(pos,add(mul(vel,c.dt),mul(acc,.5*c.dt*c.dt)));vel=add(vel,mul(acc,c.dt));
  const u=rot(qc(q),[0,0,1]),tilt=Math.acos(clamp(u[2],-1,1))/D;
  maxTilt=Math.max(maxTilt,tilt);maxAngle=Math.max(maxAngle,...actualAngles.map(a=>Math.abs(a)/D));
  if(step%5===0)records.push({t:time,xTilt:Math.atan2(u[1],u[2])/D,yTilt:Math.atan2(-u[0],u[2])/D,spin:w[2]/D,
   height:pos[2],vx:vel[0],vy:vel[1],x:pos[0],y:pos[1],thrust:T,commandT,scale:allocation.scale,
   angle:actualAngles.map(a=>a/D),pulse:[...pulses],force:[...fs],q:[...q]});
  if(![...q,...w,...pos,...vel].every(Number.isFinite)){issue='Numerical divergence';break;}
  if(pos[2]<=0){issue='Floor contact: no landing/contact dynamics modeled';break;}
  if(tilt>60){issue='Tilt exceeded 60°: outside near-hover controller scope';break;}
 }
 const last=records.at(-1);let settle=null;
 if(records.length&&Math.hypot(last.xTilt,last.yTilt)<1){let j=records.length-1;while(j>=0&&Math.hypot(records[j].xTilt,records[j].yTilt)<1)j--;settle=records[j+1]?.t??0;}
 return{records,issue,summary:{maxTilt,maxAngle,settle,limitedPercent:100*limitedSamples/Math.max(1,totalSamples),finalTilt:last?Math.hypot(last.xTilt,last.yTilt):NaN,
  finalSpin:last?.spin,finalHeight:last?.height,drift:last?Math.hypot(last.x,last.y):NaN},config:c};
}
const api={D,G,defaults,demoTable,demoLinks,validateTable,normalizeTables,validateLinks,validateConfig,stiffness,mix,allocate,run,rot};
root.BoosterSim=api;if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);
