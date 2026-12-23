// DOM-adapter unit test, not a visual browser test. Runs the real UI script
// against small in-memory controls and validates exports with no hardware.
'use strict';
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict'),path=require('node:path');
const S=require('../tools/tuner_engine.js'),root=path.join(__dirname,'..');
const html=fs.readFileSync(path.join(root,'tools/tuner_shell.html'),'utf8');
const nodes=new Map(),downloads=[],urls=new Map();let paints=0;
const canvas=new Proxy({}, {get:(o,k)=>o[k]||(o[k]=()=>{paints++;}),set:(o,k,v)=>(o[k]=v,true)});
function element(id=''){
 const e={id,value:'',checked:false,textContent:'',className:'',files:[],children:[],style:{},
  appendChild(c){this.children.push(c);},getBoundingClientRect(){return{width:450,height:240};},getContext(){return canvas;},
  click(){if(this.download)downloads.push({name:this.download,blob:urls.get(this.href)});else if(this.onclick)this.onclick();}};
 Object.defineProperty(e,'innerHTML',{get(){return this._html||'';},set(v){this._html=v;for(const m of v.matchAll(/id="([^"]+)"/g)){if(nodes.has(m[1]))throw Error('Duplicate ID '+m[1]);nodes.set(m[1],element(m[1]));}}});return e;
}
for(const m of html.matchAll(/id="([^"]+)"/g)){assert.ok(!nodes.has(m[1]));nodes.set(m[1],element(m[1]));}
const $=id=>{assert.ok(nodes.has(id),'Missing DOM element '+id);return nodes.get(id);};
const context={BoosterSim:S,console,Blob,Math,JSON,Number,Array,Object,Error,
 document:{getElementById:$,createElement:()=>element()},
 window:{devicePixelRatio:1,addEventListener(){}},requestAnimationFrame(){},
 setTimeout(fn){fn();return 1;},clearTimeout(){},
 URL:{createObjectURL(b){const id='blob:'+urls.size;urls.set(id,b);return id;},revokeObjectURL(){}},};
vm.createContext(context);vm.runInContext(fs.readFileSync(path.join(root,'tools/tuner_ui.js'),'utf8'),context);
async function main(){
 assert.match($('status').textContent,/Simulation complete/);assert.ok(paints>100);assert.match($('metrics').innerHTML,/Horizontal drift/);
 $('method').value='lookup';$('method').onchange();assert.match($('status').textContent,/complete/);
 $('n-kpX').value='.5';$('n-kpX').onchange();assert.match($('status').textContent,/complete/);
 $('tableEditor').value='not json';$('applyTable').onclick();assert.match($('status').className,/error/);
 $('reset').onclick();assert.match($('status').textContent,/complete/);
 $('export').onclick();const settings=JSON.parse(await downloads.at(-1).blob.text());assert.equal(settings.settings.method,'physics');assert.equal(settings.settings.kpX,.2223);
 $('headerExport').onclick();assert.equal(downloads.at(-1).name,'TunedBooster.h');
 const header=await downloads.at(-1).blob.text();assert.match(header,/Method::Physics/);assert.match(header,/configureLinkages/);
 if(process.argv[2])fs.writeFileSync(process.argv[2],header);
 $('method').value='lookup';$('method').onchange();$('headerExport').onclick();const lookupHeader=await downloads.at(-1).blob.text();assert.match(lookupHeader,/Method::Lookup/);if(process.argv[3])fs.writeFileSync(process.argv[3],lookupHeader);
 $('csvExport').onclick();assert.equal(downloads.at(-1).name,'booster-run.csv');assert.ok((await downloads.at(-1).blob.text()).split('\n').length>700);
 $('time').value='400';$('time').oninput();assert.match($('clock').textContent,/4.00/);
 const imported={...settings,settings:{...settings.settings,mass:1.6}};
 $('file').files=[{text:async()=>JSON.stringify(imported)}];await $('file').onchange();assert.equal(+$('n-mass').value,1.6);
 console.log('PASS: UI initialization, controls, lookup selection, errors, scrubbing, JSON import/export, C++ export, CSV export (in-memory DOM).');
}
main().catch(e=>{console.error(e);process.exit(1);});
