(function(){
'use strict';
const S=BoosterSim,$=id=>document.getElementById(id),clamp=(x,a,b)=>Math.max(a,Math.min(b,x)),C={orange:'#ffb075',blue:'#8cbbff',purple:'#c8a8ff',green:'#80cbb6',muted:'#a9bacb',line:'#344452',ink:'#e8eef5'};
let cfg=JSON.parse(JSON.stringify(S.defaults)),table=S.demoTable(),links=S.demoLinks(),run=null,index=0,playing=false,lastFrame=0,accum=0;
const fields={
 gains:[['kpX','x proportional','N·m/rad',0,1,.001],['kdX','x damping','N·m·s/rad',0,.5,.001],['kpY','y proportional','N·m/rad',0,1,.001],['kdY','y damping','N·m·s/rad',0,.5,.001],['kdZ','z spin damping','N·m·s/rad',0,.05,.0001]],
 response:[['wn','Natural frequency','rad/s',.3,10,.1],['zeta','Damping ratio','',.1,2.5,.05]],
 vehicle:[['mass','Mass','kg',.5,3,.001],['cgz','Axial CG from nozzle','m',.08,.4,.001],['cgx','Radial CG x','m',-.025,.025,.001],['cgy','Radial CG y','m',-.025,.025,.001],['hinge','Vane force height','m',0,.08,.001],['radius','Radial force lever a','m',.005,.05,.0005],['Ix','x inertia','kg·m²',.002,.06,.0001],['Iy','y inertia','kg·m²',.002,.06,.0001],['Iz','z inertia (estimate)','kg·m²',.0002,.008,.0001]],
 aero:[['rho','Air density','kg/m³',.8,1.5,.005],['area','Area per vane','m²',.0002,.002,.00001],['slope','Lift slope','1/rad',.5,5,.01],['eta','Flow effectiveness','',.1,1,.01],['vref','Reference air speed','m/s',15,80,.5],['tref','Reference fan thrust','N',5,24,.1],['tmin','Minimum calibrated thrust','N',.5,15,.1],['tmax','Maximum calibrated thrust','N',15,40,.1],['linear','Linear-model angle limit','°',2,25,.5]],
 actuators:[['limit','Vane command limit','°',2,22,.5],['servoTau','Servo time constant','s',0,.3,.005],['servoRate','Servo vane-equivalent rate','°/s',20,400,5],['servoHz','Servo update rate','Hz',25,333,1],['motorTau','Fan time constant','s',0,.5,.005],['thrustMax','Available maximum thrust','N',10,40,.1],['axialLoss','Axial loss at full deflection','fraction',0,.3,.005]],
 vertical:[['kpHeight','Height proportional','1/s²',0,10,.1],['kdHeight','Vertical damping','1/s',0,8,.1],['targetHeight','Target height','m',.2,3,.05],['baseThrust','Fixed thrust if loop off','N',1,25,.1]],
 sensors:[['controlHz','Control update rate','Hz',25,250,5],['delay','Attitude/rate delay','ms',0,150,1],['rateCutoff','Rate filter cutoff (0 = off)','Hz',0,50,.5],['noiseAngle','Attitude noise RMS','°',0,3,.05],['noiseRate','Rate noise RMS','°/s',0,5,.1]],
 scenario:[['initialX','Initial x tilt','°',-25,25,.5],['initialY','Initial y tilt','°',-25,25,.5],['initialSpin','Initial spin','°/s',-100,100,1],['initialHeight','Initial height','m',.2,3,.05],['initialVx','Initial x velocity','m/s',-2,2,.05],['initialVy','Initial y velocity','m/s',-2,2,.05],['initialVz','Initial vertical velocity','m/s',-2,2,.05],['windX','Wind x','m/s',-5,5,.1],['windY','Wind y','m/s',-5,5,.1],['duration','Duration','s',2,20,.5],['dt','Integration step','s',.0005,.005,.0005]],
 truth:[['truthScale','True force / model force','',.3,1.8,.01],['curvature','True force curvature','',0,.6,.01],['stall','Plant stall angle','°',10,35,.5],['dragArea','Drag reference area','m²',.001,.1,.001],['dragCd','Body drag coefficient','',0,2,.05],['disturbanceX','Constant x disturbance','N·m',-.05,.05,.001],['disturbanceY','Constant y disturbance','N·m',-.05,.05,.001],['disturbanceZ','Constant z disturbance','N·m',-.01,.01,.0001]]
};
function field(def,host){const[k,name,units,min,max,step]=def;const div=document.createElement('div');div.className='field';div.innerHTML=`<label class="label" for="n-${k}"><strong>${name}</strong><span>${units}</span></label><div class="pair"><input type="range" id="r-${k}" min="${min}" max="${max}" step="${step}" aria-label="${name}"><input type="number" id="n-${k}" min="${min}" max="${max}" step="${step}" aria-label="${name} value"></div>`;host.appendChild(div);
 const r=$('r-'+k),n=$('n-'+k);r.value=n.value=cfg[k];
 r.oninput=()=>{n.value=r.value;cfg[k]=+r.value;};r.onchange=requestRun;
 n.onchange=()=>{if(n.value===''){status('Enter a number for '+name,true);return;}cfg[k]=+n.value;r.value=n.value;requestRun();};}
for(const [group,defs]of Object.entries(fields))defs.forEach(d=>field(d,$(group)));
for(let i=0;i<4;i++){
 const d=document.createElement('div');d.className='field';d.innerHTML=`<label class="label" for="eff${i}">V${i+1} force multiplier</label><input type="number" id="eff${i}" value="1" min="0.1" max="2" step="0.05">`;$('truth').appendChild(d);
 $('eff'+i).onchange=()=>{cfg.effectiveness[i]=+$('eff'+i).value;requestRun();};
}
function sync(){for(const defs of Object.values(fields))for(const[k]of defs)$('r-'+k).value=$('n-'+k).value=cfg[k];$('method').value=cfg.method;$('verticalEnabled').checked=cfg.vertical;for(let i=0;i<4;i++)$('eff'+i).value=cfg.effectiveness[i];$('tableEditor').value=JSON.stringify(table,null,2);$('linkEditor').value=JSON.stringify(links,null,2);}
function status(t,error=false){$('status').textContent=t;$('status').className='notice'+(error?' error':'');}
let timer;function requestRun(){clearTimeout(timer);timer=setTimeout(simulate,100);}
function simulate(){playing=false;$('play').textContent='▶ Play';try{const result=S.run(cfg,table,links);if(!result.records.length)throw Error(result.issue||'No valid simulation samples.');run=result;index=0;$('time').max=Math.max(0,run.records.length-1);$('time').value=0;
 const s=run.summary;const cards=[['Tilt settling (<1°)',s.settle===null?'Not settled':s.settle.toFixed(2)+' s'],['Final tilt',s.finalTilt.toFixed(3)+'°'],['Limited control samples',s.limitedPercent.toFixed(1)+'%'],['Maximum vane angle',s.maxAngle.toFixed(2)+'°'],['Horizontal drift',s.drift.toFixed(2)+' m']];
 $('metrics').innerHTML=cards.map(([k,v])=>`<div class="metric"><span>${k}</span><b>${v}</b></div>`).join('');
 status(run.issue?run.issue:'Simulation complete. Height/attitude stabilization does not hold horizontal position.',!!run.issue);draw();
 }catch(e){status(e.message+(run?' Previous valid run remains displayed.':''),true);}}
function context(id){const canvas=$(id),rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;canvas.width=Math.max(1,Math.round(rect.width*dpr));canvas.height=Math.max(1,Math.round(rect.height*dpr));const ctx=canvas.getContext('2d');ctx.scale(dpr,dpr);return{ctx,w:rect.width,h:rect.height};}
function line(ctx,p,q,color,width=2){ctx.beginPath();ctx.moveTo(...p);ctx.lineTo(...q);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();}
function arrow(ctx,p,q,color){line(ctx,p,q,color,2);const a=Math.atan2(q[1]-p[1],q[0]-p[0]);line(ctx,q,[q[0]-8*Math.cos(a-.45),q[1]-8*Math.sin(a-.45)],color,2);line(ctx,q,[q[0]-8*Math.cos(a+.45),q[1]-8*Math.sin(a+.45)],color,2);}
function body(rec){const{ctx,w,h}=context('body');const project=v=>[w*.48+v[0]*160+v[1]*65,h*.57-v[2]*150+v[1]*25];
 for(let i=0;i<3;i++){const v=[0,0,0];v[i]=1;arrow(ctx,project([0,0,0]),project(v),[C.orange,C.blue,C.green][i]);ctx.fillStyle=C.muted;ctx.font='12px system-ui';ctx.fillText(['world x','world y','world z'][i],...project(v));}
 const length=1.12,r=.105,points=[];for(const z of [-length/2,length/2])for(let i=0;i<16;i++){const a=i*Math.PI/8;points.push(project(S.rot(rec.q,[r*Math.cos(a),r*Math.sin(a),z])));}
 for(let i=0;i<16;i++){line(ctx,points[i],points[(i+1)%16],C.muted,1);line(ctx,points[i+16],points[16+(i+1)%16],C.green,1);if(i%4===0)line(ctx,points[i],points[i+16],C.ink,2);}
 const tail=project(S.rot(rec.q,[0,0,-length/2])),tip=project(S.rot(rec.q,[0,0,length/2]));arrow(ctx,tail,tip,C.green);ctx.fillStyle=C.muted;ctx.fillText('nose',tip[0]+8,tip[1]);
 $('pose').textContent=`t=${rec.t.toFixed(2)} s · height ${rec.height.toFixed(3)} m · x ${rec.x.toFixed(3)} m · y ${rec.y.toFixed(3)} m`;
}
function vanes(rec){const{ctx,w,h}=context('vanes'),cx=w/2,cy=h/2,R=Math.min(w*.34,h*.35);ctx.beginPath();ctx.arc(cx,cy,R,0,Math.PI*2);ctx.fillStyle='#233441';ctx.fill();ctx.strokeStyle=C.muted;ctx.stroke();
 const colors=[C.orange,C.blue,C.purple,C.green];for(let i=0;i<4;i++){const a=i*Math.PI/2,er=[Math.cos(a),-Math.sin(a)],et=[-Math.sin(a),-Math.cos(a)],p=[cx+er[0]*R*.62,cy+er[1]*R*.62];
 line(ctx,[cx+er[0]*R*.15,cy+er[1]*R*.15],[cx+er[0]*R*.94,cy+er[1]*R*.94],colors[i],4+Math.abs(rec.angle[i])*.35);
 line(ctx,[cx+er[0]*R*.94,cy+er[1]*R*.94],[cx+er[0]*R*1.16,cy+er[1]*R*1.16],C.muted);
 ctx.fillStyle='#405366';ctx.fillRect(cx+er[0]*R*1.23-11,cy+er[1]*R*1.23-10,22,20);ctx.fillStyle=C.ink;ctx.font='11px system-ui';ctx.textAlign='center';ctx.fillText('S',cx+er[0]*R*1.23,cy+er[1]*R*1.23+4);
 const len=clamp(rec.force[i]*85,-R*.8,R*.8);if(Math.abs(len)>1)arrow(ctx,p,[p[0]+et[0]*len,p[1]+et[1]*len],colors[i]);ctx.fillStyle=colors[i];ctx.fillText('V'+(i+1),cx+er[0]*R*.65-et[0]*15,cy+er[1]*R*.65-et[1]*15);}
 ctx.textAlign='left';}
function chart(id,series,units,extra=[]){const{ctx,w,h}=context(id),rs=run.records;if(!rs.length)return;const p={l:43,r:10,t:10,b:26},W=w-p.l-p.r,H=h-p.t-p.b;
 const vals=series.flatMap(s=>rs.map(s.get)).concat(extra);let lo=Math.min(...vals),hi=Math.max(...vals);const pad=Math.max((hi-lo)*.12,units==='m'?.05:1);lo-=pad;hi+=pad;
 const tmax=rs.at(-1).t||1,X=t=>p.l+t/tmax*W,Y=v=>p.t+(hi-v)/(hi-lo)*H;ctx.font='10px system-ui';ctx.fillStyle=C.muted;
 for(let i=0;i<4;i++){const y=lo+(hi-lo)*i/3;line(ctx,[p.l,Y(y)],[w-p.r,Y(y)],C.line,1);ctx.fillText(y.toFixed(Math.abs(y)<2?2:1),1,Y(y)+3);}
 for(let i=0;i<5;i++){const t=tmax*i/4;ctx.fillText(t.toFixed(1)+'s',X(t)-7,h-5);}
 for(const v of extra){ctx.setLineDash([4,4]);line(ctx,[p.l,Y(v)],[w-p.r,Y(v)],C.muted,1);ctx.setLineDash([]);}
 for(const s of series){ctx.beginPath();rs.forEach((r,i)=>{if(i)ctx.lineTo(X(r.t),Y(s.get(r)));else ctx.moveTo(X(r.t),Y(s.get(r)));});ctx.strokeStyle=s.color;ctx.lineWidth=1.8;ctx.stroke();}
 ctx.setLineDash([2,4]);line(ctx,[X(rs[index].t),p.t],[X(rs[index].t),h-p.b],C.ink,1);ctx.setLineDash([]);}
function draw(){if(!run||!run.records.length)return;index=clamp(index,0,run.records.length-1);const r=run.records[index];body(r);vanes(r);$('time').value=index;$('clock').textContent=r.t.toFixed(2)+' s';
 chart('tiltPlot',[{get:r=>r.xTilt,color:C.orange},{get:r=>r.yTilt,color:C.blue}],'°',[0]);chart('spinPlot',[{get:r=>r.spin,color:C.purple}],'°/s',[0]);
 chart('heightPlot',[{get:r=>r.height,color:C.green}],'m',[cfg.targetHeight]);chart('anglePlot',[C.orange,C.blue,C.purple,C.green].map((color,i)=>({color,get:r=>r.angle[i]})),'°',[0]);
 chart('thrustPlot',[{get:r=>r.thrust,color:C.green},{get:r=>r.commandT,color:C.orange}],'N');chart('driftPlot',[{get:r=>r.x,color:C.orange},{get:r=>r.y,color:C.blue}],'m',[0]);
 $('actuatorRows').innerHTML=r.angle.map((a,i)=>`<tr><td>V${i+1}</td><td>${r.force[i].toFixed(4)}</td><td>${a.toFixed(3)}</td><td>${r.pulse[i].toFixed(1)}</td></tr>`).join('');$('allocation').textContent=`Torque allocation scale: ${r.scale.toFixed(3)}. A value below 1 means the requested torque exceeded vane authority.`;}
function download(name,text,type='text/plain'){const url=URL.createObjectURL(new Blob([text],{type})),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
function exportHeader(){try{
 S.validateConfig(cfg);const tables=S.normalizeTables(table);S.validateLinks(links);
 const n=x=>Number(x).toExponential(9)+'f',arr=(name,v)=>`static const float ${name}[] = {${v.map(n).join(',')}};`;
 let a=['#pragma once','#include <BoosterControl.h>','// Generated simulator settings. Calibration and hardware integration remain required.','namespace tuned_booster {',
  `static const booster::Gains gains(${[cfg.kpX,cfg.kdX,cfg.kpY,cfg.kdY,cfg.kdZ].map(n).join(',')});`,
  `static const booster::Geometry geometry(${n(cfg.cgz-cfg.hinge)},${n(cfg.radius)});`,arr('maxAngle_rad',Array(4).fill(cfg.limit*S.D))];
 tables.forEach((t,i)=>a.push(arr('tableAngle'+i,t.angle_deg.map(v=>v*S.D)),arr('tableThrust'+i,t.thrust_N),arr('tableForce'+i,t.force_N.flat())));
 links.forEach((l,i)=>a.push(arr('linkAngle'+i,l.vane_deg.map(v=>v*S.D)),arr('linkPulse'+i,l.pulse_us)));
 a.push('inline booster::Model makeModel() {',' booster::Model m;',` m.method=booster::Method::${cfg.method==='physics'?'Physics':'Lookup'};`);
 for(let i=0;i<4;i++){
  const p={rho_kg_m3:cfg.rho,area_m2:cfg.area,liftSlope_per_rad:cfg.slope,eta:cfg.eta*cfg.effectiveness[i],referenceSpeed_m_s:cfg.vref,referenceThrust_N:cfg.tref,minThrust_N:cfg.tmin,maxThrust_N:cfg.tmax,maxLinearAngle_rad:cfg.linear*S.D};
  // Keep eta <=1 in C++ by folding individual effectiveness into the lift slope.
  p.eta=cfg.eta;p.liftSlope_per_rad=cfg.slope*cfg.effectiveness[i];
  for(const[k,v]of Object.entries(p))a.push(` m.physics[${i}].${k}=${n(v)};`);
  a.push(` m.table[${i}].angle_rad=tableAngle${i}; m.table[${i}].thrust_N=tableThrust${i}; m.table[${i}].force_N=tableForce${i};`,
   ` m.table[${i}].angleCount=${tables[i].angle_deg.length}; m.table[${i}].thrustCount=${tables[i].thrust_N.length};`);
 }
 a.push(' return m;','}','inline void configureLinkages(booster::Linkage out[4]) {');
 for(let i=0;i<4;i++)a.push(` out[${i}].vane_rad=linkAngle${i}; out[${i}].pulse_us=linkPulse${i}; out[${i}].count=${links[i].vane_deg.length};`);
 a.push('}','}');download('TunedBooster.h',a.join('\n')+'\n');
 }catch(e){status(e.message,true);}}
$('method').onchange=()=>{cfg.method=$('method').value;requestRun();};$('verticalEnabled').onchange=()=>{cfg.vertical=$('verticalEnabled').checked;requestRun();};$('run').onclick=simulate;
$('reset').onclick=()=>{cfg=JSON.parse(JSON.stringify(S.defaults));table=S.demoTable();links=S.demoLinks();sync();simulate();};
$('calculate').onclick=()=>{cfg.kpX=cfg.Ix*cfg.wn**2;cfg.kdX=2*cfg.Ix*cfg.zeta*cfg.wn;cfg.kpY=cfg.Iy*cfg.wn**2;cfg.kdY=2*cfg.Iy*cfg.zeta*cfg.wn;sync();simulate();};
$('applyTable').onclick=()=>{try{const t=JSON.parse($('tableEditor').value);S.normalizeTables(t);table=t;$('tableStatus').textContent='User-supplied table (measurement status not inferred)';simulate();}catch(e){status(e.message,true);}};
$('seedTable').onclick=()=>{table=S.demoTable();$('tableEditor').value=JSON.stringify(table,null,2);$('tableStatus').textContent='Synthetic example';simulate();};
$('applyLinks').onclick=()=>{try{const l=JSON.parse($('linkEditor').value);S.validateLinks(l);links=l;simulate();}catch(e){status(e.message,true);}};
$('export').onclick=()=>download('booster-settings.json',JSON.stringify({settings:cfg,table,linkages:links},null,2),'application/json');$('headerExport').onclick=exportHeader;
$('import').onclick=()=>$('file').click();$('file').onchange=async()=>{try{const file=$('file').files[0];if(!file)return;const d=JSON.parse(await file.text());if(!d.settings||!d.table||!d.linkages)throw Error('Settings file needs settings, table and linkages.');const c={...S.defaults,...d.settings};S.validateConfig(c);S.normalizeTables(d.table);S.validateLinks(d.linkages);cfg=c;table=d.table;links=d.linkages;sync();simulate();}catch(e){status(e.message,true);}finally{$('file').value='';}};
$('csvExport').onclick=()=>{if(!run)return;const header='time_s,tilt_x_deg,tilt_y_deg,spin_deg_s,height_m,x_m,y_m,thrust_N,allocation_scale,v1_deg,v2_deg,v3_deg,v4_deg,v1_us,v2_us,v3_us,v4_us';const lines=run.records.map(r=>[r.t,r.xTilt,r.yTilt,r.spin,r.height,r.x,r.y,r.thrust,r.scale,...r.angle,...r.pulse].map(v=>v.toPrecision(8)).join(','));download('booster-run.csv',[header,...lines].join('\n'),'text/csv');};
$('time').oninput=()=>{playing=false;$('play').textContent='▶ Play';index=+$('time').value;draw();};
$('play').onclick=()=>{playing=!playing;if(index===run.records.length-1)index=0;$('play').textContent=playing?'Ⅱ Pause':'▶ Play';lastFrame=0;accum=0;};
function animate(t){if(playing&&run?.records.length){if(lastFrame){accum+=(t-lastFrame)/1000;while(index<run.records.length-1&&run.records[index+1].t-run.records[index].t<=accum){accum-=run.records[index+1].t-run.records[index].t;index++;}draw();if(index>=run.records.length-1){playing=false;$('play').textContent='▶ Play';}}lastFrame=t;}requestAnimationFrame(animate);}requestAnimationFrame(animate);
let resizeTimer;window.addEventListener('resize',()=>{clearTimeout(resizeTimer);resizeTimer=setTimeout(draw,100);});
sync();simulate();
})();
