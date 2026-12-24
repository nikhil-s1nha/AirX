// TORQUE-SCRIPT-BEGIN
const tcDefs=[
 ['tkpx','Kp x · N·m/rad',.2223,0,2,.001],['tkdx','Kd x · N·m·s/rad',.1482,0,1,.001],
 ['tkpy','Kp y',.2223,0,2,.001],['tkdy','Kd y',.1482,0,1,.001],['tkdz','Kd z · spin only',.005,0,.1,.0001],
 ['tlever','CG→vane L · m',.170,.02,.5,.001],['trad','Radial lever a · m',.0215,.003,.06,.0005],
 ['trho','Density · kg/m³',1.225,.5,2,.005],['tarea','Vane area · m²',.00105,.0001,.01,.00001],
 ['tslope','Lift slope · /rad',2.46,.1,8,.01],['teta','Flow factor',.9,.05,1,.01],
 ['tvref','Reference speed · m/s',47.5,5,150,.5],['ttref','Reference thrust · N',14.2,1,60,.1],
 ['ttmin','Model min thrust · N',.5,.1,20,.1],['ttmax','Model max thrust · N',60,1,100,.1],
 ['tlimit','Output limit · °',10,1,20,.5],['tlinear','Linear-model range · °',15,1,22,.5],
 ['ttau','Fan lag · s',.12,.01,1,.01],['tpreview','Preview thrust · N',14.2,1,60,.1],
 ['tforce','Mechanical/force sign',-1,-1,1,2]];
let tcEpoch=0,tcBusy=false,tcWaiters=[],tcLast=null;
function cancelTorqueSequence(){tcEpoch++;for(const w of tcWaiters){clearTimeout(w.timer);w.reject(Error('Cancelled'));}tcWaiters=[];}
function tcShow(){if(!tcLast)return;
  tcNote(`Controller: ${['legacy','physics','lookup'][tcLast.mode]} · ${tcLast.on?'ON':'OFF'} · ${tcLast.preview?'PREVIEW':'LIVE selected'} · gyro ${tcLast.bias?'zeroed':'not zeroed'} · lookup ${tcLast.ready?'loaded':'example only'}${tcLast.zero?' · zeroing…':''}`);
  if(!tcLast.on){$('tc_values').textContent='Controller OFF. No active torque/vane correction commands.';$('tc_vanes').innerHTML='';}}
function tcNote(s){$('tc_state').textContent=s;}
function torqueEvent(line){
 if(line.startsWith('# ERR'))for(const w of [...tcWaiters]){clearTimeout(w.timer);w.reject(Error(line));tcWaiters=tcWaiters.filter(x=>x!==w);}
 for(const w of [...tcWaiters])if(w.match(line)){clearTimeout(w.timer);w.resolve(line);tcWaiters=tcWaiters.filter(x=>x!==w);}
 if(line.startsWith('# TPAR ')){const p=line.split(' '),el=$('tc_'+p[2]);if(el)el.value=(+p[3]/1e6).toString();}
 if(line.startsWith('# TCFG ')){const p=line.split(' ');tcLast={mode:+p[2],preview:+p[3],ready:+p[4],bias:+p[5],zero:+p[6],on:+p[7]};tcShow();}
 if(tcLast&&/^# STAB (ON|off)/.test(line)){tcLast.on=line.startsWith('# STAB ON')?1:0;tcShow();}   // `stab on|off` sends no TCFG line
 if(line.startsWith('B,')){const p=line.split(',');if(p.length<17)return;
  $('tc_values').textContent=`${+p[3]?'PREVIEW / no vane correction output':'LIVE'} · modeled thrust ${(p[4]/1000).toFixed(2)} N · requested torque [${p.slice(5,8).map(v=>(v/1e6).toFixed(4)).join(', ')}] N·m · allocation ${(p[16]/1000).toFixed(3)}`;
  $('tc_vanes').innerHTML=[0,1,2,3].map(i=>`<tr><td>V${i+1}</td><td>${(p[8+i]/1000).toFixed(3)}</td><td>${(p[12+i]/1000).toFixed(2)}</td><td>${vstate.us?.[i]??'—'}</td></tr>`).join('');
 }
}
async function tcSend(command,match,timeout=2500){
 let waiter;const ack=new Promise((resolve,reject)=>{waiter={resolve,reject,match,timer:setTimeout(()=>{tcWaiters=tcWaiters.filter(w=>w!==waiter);reject(Error('MKR did not acknowledge: '+command));},timeout)};tcWaiters.push(waiter);});
 ack.catch(()=>{});
 try{const response=await fetch('/api/cmd?c='+encodeURIComponent(command),{cache:'no-store'});if(!response.ok)throw Error('Command HTTP '+response.status);return await ack;}
 catch(e){clearTimeout(waiter.timer);tcWaiters=tcWaiters.filter(w=>w!==waiter);ack.catch(()=>{});throw e;}
}
async function tcJob(job){if(tcBusy){tcNote('Wait for the current operation or press STOP.');return;}tcBusy=true;const epoch=tcEpoch;let changed=false;   // only a job that changed something may switch the stabilizer off when it fails
 const step=async(c,m,t)=>{if(epoch!==tcEpoch)throw Error('Cancelled');if(c!=='torque status')changed=true;const v=await tcSend(c,m,t);if(epoch!==tcEpoch)throw Error('Cancelled');return v;};
 try{await job(step);}catch(e){tcNote(e.message);if(changed&&epoch===tcEpoch)send('stab off');}finally{tcBusy=false;}}
const tcCfg=()=>Object.fromEntries(tcDefs.map(([k])=>[k,+$('tc_'+k).value]));
function tcValidate(values){for(const[k,,def,lo,hi]of tcDefs){const v=values[k];if(!Number.isFinite(v)||v<lo||v>hi)throw Error(k+' out of range');}
 if(![-1,1].includes(values.tforce)||values.tlimit>values.tlinear||values.ttmin>=values.ttmax||values.tpreview<values.ttmin||values.tpreview>values.ttmax)throw Error('Inconsistent force sign, angles or thrust interval');}
function tcStopped(){if(running)throw Error('Stop the motor first.');if(mkrAge<0||mkrAge>1800)throw Error('MKR telemetry is stale.');}
const tcOff=async step=>step('stab off',l=>/^# STAB (off:|already off)/.test(l));
async function tcApply(step,values){tcStopped();tcValidate(values);await tcOff(step);
 for(const[k]of tcDefs)await step('cfg '+k+' '+values[k],l=>{const p=l.split(' ');return p[1]==='TPAR'&&p[2]===k&&Math.abs(+p[3]/1e6-values[k])<.000003;});
 await step('torque status',l=>l==='# TCFG-END');}
function tcDownload(name,data){const a=document.createElement('a'),url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
function tcGrids(data){const grids=Array.isArray(data)?data:[data,data,data,data];if(grids.length!==4)throw Error('Need one or four grids.');
 grids.forEach(g=>{if(!g||g.angle_deg?.length!==7||g.thrust_N?.length!==3||g.force_N?.length!==3)throw Error('Each grid needs 7 angles × 3 thrust levels.');
 const a=g.angle_deg,t=g.thrust_N,z=a.indexOf(0);if(z<0||a[0]>=0||a[6]<=0)throw Error('Include zero angle and both signs.');
 if(a.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>22||(i&&v<=a[i-1]))||t.some((v,i)=>!Number.isFinite(v)||v<=0||v>100||(i&&v<=t[i-1])))throw Error('Invalid angle/thrust axes.');
 if(g.force_N.some(r=>r.length!==7||Math.abs(r[z])>1e-5||r.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>20||(i&&v<=r[i-1]))))throw Error('Force rows must increase monotonically and be zero at neutral.');});
 for(const g of grids)if(JSON.stringify(g.angle_deg)!==JSON.stringify(grids[0].angle_deg)||JSON.stringify(g.thrust_N)!==JSON.stringify(grids[0].thrust_N))throw Error('All four grids must share angle and thrust axes.');return grids;}
{
 $('tc_fields').innerHTML=tcDefs.map(([k,label,v,lo,hi,step])=>`<label>${label}<input id="tc_${k}" type="number" value="${v}" min="${lo}" max="${hi}" step="${step}"></label>`).join('');
 $('tc_read').onclick=()=>tcJob(async step=>{await step('torque status',l=>l==='# TCFG-END');});
 $('tc_apply').onclick=()=>{const values=tcCfg();tcJob(step=>tcApply(step,values));};
 $('tc_zero').onclick=()=>tcJob(async step=>{tcStopped();await tcOff(step);await step('torque zero',l=>l.startsWith('# TZERO '),4500);});
 $('tc_preview').onclick=()=>{const method=$('tc_method').value;tcJob(async step=>{tcStopped();await tcOff(step);await step('torque '+method,l=>l.startsWith('# TCFG '));await step('torque preview',l=>l.startsWith('# TCFG '));await step('stab on',l=>l.startsWith('# STAB ON'));});};
 $('tc_live').onclick=()=>{const method=$('tc_method').value;tcJob(async step=>{tcStopped();await tcOff(step);await step('torque '+method,l=>l.startsWith('# TCFG '));await step('torque live',l=>l.startsWith('# TCFG ')&&l.split(' ')[3]==='0');await step('stab on',l=>l.startsWith('# STAB ON'));});};
 $('tc_off').onclick=()=>{cancelTorqueSequence();send('stab off');};
 $('tc_legacy').onclick=()=>tcJob(async step=>{tcStopped();await tcOff(step);await step('torque legacy',l=>l.startsWith('# TCFG '));});
 $('tc_calc').onclick=()=>{const w=+$('tc_wn').value,z=+$('tc_zeta').value,ix=+$('tc_ix').value,iy=+$('tc_iy').value;
  if(![w,z,ix,iy].every(v=>Number.isFinite(v)&&v>0)){tcNote('Frequency, damping and inertia must be positive.');return;}
  $('tc_tkpx').value=(ix*w*w).toFixed(6);$('tc_tkdx').value=(2*ix*z*w).toFixed(6);$('tc_tkpy').value=(iy*w*w).toFixed(6);$('tc_tkdy').value=(2*iy*z*w).toFixed(6);tcNote('Starting gains calculated. Apply values while stopped.');};
 $('tc_save').onclick=()=>{try{const values=tcCfg();tcValidate(values);tcDownload('airx-torque.json',{parameters:values,method:$('tc_method').value});}catch(e){tcNote(e.message);}};
 $('tc_file').onchange=async()=>{try{const f=$('tc_file').files[0];if(!f)return;const d=JSON.parse(await f.text());tcValidate(d.parameters);if(!['physics','lookup'].includes(d.method))throw Error('Invalid method');for(const[k]of tcDefs)$('tc_'+k).value=d.parameters[k];$('tc_method').value=d.method;tcNote('Imported locally. Apply values to send to MKR.');}catch(e){tcNote(e.message);}};
 $('tc_upload').onclick=()=>{let grids;try{tcStopped();grids=tcGrids(JSON.parse($('tc_table').value));}catch(e){tcNote(e.message);return;}
  tcJob(async step=>{await tcOff(step);await step('tlut start',l=>l==='# TLUT START');
   for(let j=0;j<7;j++)await step('tlut a '+j+' '+grids[0].angle_deg[j],l=>l==='# TLUT POINT');
   for(let j=0;j<3;j++)await step('tlut t '+j+' '+grids[0].thrust_N[j],l=>l==='# TLUT POINT');
   for(let i=0;i<4;i++)for(let j=0;j<3;j++)for(let k=0;k<7;k++)await step(`tlut f ${i+1} ${j} ${k} ${grids[i].force_N[j][k]}`,l=>l==='# TLUT POINT');
   await step('tlut commit',l=>l==='# TLUT COMMIT');tcNote('Complete force table committed in RAM. Re-upload after reset.');});};
 setTimeout(()=>$('tc_read').click(),2200);
}
// TORQUE-SCRIPT-END
