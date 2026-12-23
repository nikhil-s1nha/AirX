'use strict';
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const elements=new Map(),sent=[];let mode=0,shadow=1,bias=0,on=0;
function el(id){if(!elements.has(id))elements.set(id,{value:'',textContent:'',files:[],click(){this.onclick?.();}});return elements.get(id);}
for(const m of fs.readFileSync('host/torque_controls.html','utf8').matchAll(/id="([^"]+)"/g))el(m[1]);
Object.defineProperty(el('tc_fields'),'innerHTML',{set(s){for(const m of s.matchAll(/id="([^"]+)"[^>]*value="([^"]+)"/g))el(m[1]).value=m[2];}});
el('tc_method').value='physics';el('tc_wn').value='3';el('tc_zeta').value='1';el('tc_ix').value=el('tc_iy').value='.0247';
const context={console,Blob,URL,JSON,Math,Number,Array,Object,Error,
 $:id=>{assert.ok(elements.has(id),'missing '+id);return el(id);},running:false,mkrAge:0,vstate:{us:[1629,1339,1479,1469]},
 setTimeout:(fn,ms)=>ms===2200?0:setTimeout(fn,ms),clearTimeout,
 document:{createElement:()=>({click(){}})},send:c=>sent.push(c),
 fetch:async url=>{
  const c=decodeURIComponent(url.split('c=')[1]);sent.push(c);
  setImmediate(()=>{
   const emit=l=>context.torqueEvent(l),cfg=()=>emit(`# TCFG ${mode} ${shadow} 0 ${bias} 0 ${on}`);
   if(c==='stab off'){on=0;emit('# STAB already off');}
   else if(c==='stab on'){on=1;emit('# STAB ON');}
   else if(c==='torque physics'){mode=1;shadow=1;cfg();}
   else if(c==='torque lookup'){mode=2;shadow=1;cfg();}
   else if(c==='torque preview'){shadow=1;cfg();}
   else if(c==='torque live'){if(!bias)emit('# ERR run torque zero first');else{shadow=0;cfg();}}
   else if(c.startsWith('cfg ')){const p=c.split(' ');emit('# TPAR '+p[1]+' '+Math.round(+p[2]*1e6));}
   else if(c==='torque status'){cfg();emit('# TCFG-END');}
  });return{ok:true};
 }};
vm.createContext(context);vm.runInContext(fs.readFileSync('host/torque_controls.js','utf8'),context);
async function main(){
 await vm.runInContext('tcJob(step=>tcApply(step,tcCfg()))',context);
 assert.ok(sent.some(s=>s.startsWith('cfg tkpx ')));assert.ok(sent.includes('torque status'));
 const before=sent.length;
 await vm.runInContext("tcJob(async step=>{await step('torque physics',l=>l.startsWith('# TCFG '));await step('torque live',l=>l.startsWith('# TCFG '));await step('stab on',l=>l.startsWith('# STAB ON'));})",context);
 assert.match(el('tc_state').textContent,/ERR/);assert.ok(!sent.slice(before).includes('stab on'),'rejected live command must not arm controller');
 bias=1;
 await vm.runInContext("tcJob(async step=>{await step('torque live',l=>l.startsWith('# TCFG '));await step('stab on',l=>l.startsWith('# STAB ON'));})",context);
 assert.equal(on,1);
 context.torqueEvent('B,1000,1,0,14200,-20000,0,-1000,-50,-50,50,50,1000,-1000,-1000,1000,900');
 assert.match(el('tc_values').textContent,/14.20 N/);assert.match(el('tc_vanes').innerHTML,/1629/);
 const good={angle_deg:[-15,-10,-5,0,5,10,15],thrust_N:[8,14,20],force_N:[[-.3,-.2,-.1,0,.1,.2,.3],[-.6,-.4,-.2,0,.2,.4,.6],[-.9,-.6,-.3,0,.3,.6,.9]]};
 assert.equal(context.tcGrids(good).length,4);good.force_N[0][6]=good.force_N[0][5];assert.throws(()=>context.tcGrids(good),/increase/);
 context.running=true;assert.throws(()=>vm.runInContext('tcStopped()',context),/Stop the motor/);context.running=false;
 const pending=context.tcSend('unanswered',()=>false,5000);context.cancelTorqueSequence();await assert.rejects(pending,/Cancelled/);
 console.log('PASS: live tuning parameter acknowledgements, refused-arm sequencing, live enable, SI telemetry, table validation, stop gating and cancellation.');
}
main().catch(e=>{console.error(e);process.exit(1);});
