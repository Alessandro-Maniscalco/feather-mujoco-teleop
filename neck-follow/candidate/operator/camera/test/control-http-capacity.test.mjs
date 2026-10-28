import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {ControlHttp} from '../control-http.mjs';
import {readJson,encodeIntent} from '../control-wire.mjs';
const fixtures=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const packet=name=>Uint8Array.from(Buffer.from(fixtures.find(r=>r.name===name).bytes_b64,'base64'));
const response=x=>({ok:true,json:async()=>x});
const flush=async()=>{for(let n=0;n<60;n++)await Promise.resolve();};
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
async function until(check){for(let n=0;n<200;n++){if(check())return;await sleep(2);}assert.fail('bounded observation');}

for(const lanes of [1,3])test('six HTTP slots: frame+clock+feedback contention, ordinary lanes='+lanes,async()=>{
 let used=3; // Exactly two frame requests and one clock GET/confirm request.
 const wait=[],entered=[],pending=[];
 const enter=async()=>{if(used>=6)await new Promise(resolve=>wait.push(resolve));used++;};
 const leave=()=>{used--;wait.shift()?.();};
 const http=new ControlHttp({ordinaryLanes:lanes,intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  await enter();entered.push(path+(options.method?' POST':' GET'));
  const packets=options.method?JSON.parse(options.body):null;
  await new Promise(resolve=>pending.push({resolve,path}));leave();
  return response(packets?packets.map(()=>true):{acks:[],feedback:null,failure:null});
 }});
 try{
  // Start feedback first; then keep ordinary requests outstanding.
  http.start();await flush();for(let n=0;n<32;n++)http.sendAction(packet('grip'));await flush();
  http.sendAction(packet('stop'),true);await flush();
  assert.equal(entered.includes('/priority POST'),lanes===1);
  assert.ok(used<=6);assert.equal(http.snapshot().failures,0);
 }finally{
  http.close();used-=3;
  for(let n=0;n<20;n++){for(const x of pending.splice(0))x.resolve();for(const r of wait.splice(0))r();await flush();}
 }
 assert.equal(used,0);assert.equal(wait.length,0);
});

test('single lane preserves every FIFO action and exact serialized body/packet bounds',async()=>{
 const requests=[];const raw=new Uint8Array(1200).fill(255);const http=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const p=JSON.parse(options.body);requests.push({path,body:options.body,packets:p});return response(p.map(()=>true));
 }});
 try{
  for(let n=0;n<32;n++)assert.equal(http.sendAction(raw),true);
  const a=readJson(packet('intent'));
  for(const side of ['left','right'])for(let n=0;n<3;n++)http.sendIntent(encodeIntent({...a,channel:side,sequence:a.sequence+BigInt(n),source_time_ns:a.source_time_ns+BigInt(n)}));
  http.start();await until(()=>http.snapshot().delivered===34);
  assert.ok(requests.every(r=>r.packets.length<=20&&Buffer.byteLength(r.body)<32768));
  assert.equal(requests.flatMap(r=>r.packets).filter(p=>p.kind==='action').length,32);
  assert.ok(requests.flatMap(r=>r.packets).filter(p=>p.kind==='action').every(p=>p.bytes===Buffer.from(raw).toString('base64')));
  assert.equal(requests.flatMap(r=>r.packets).filter(p=>p.kind==='intent').length,2);
  assert.ok(requests.flatMap(r=>r.packets).filter(p=>p.kind==='intent').every(p=>p.history.length===3&&p.history.at(-1)===p.bytes));
  assert.equal(http.snapshot().pendingActions,0);assert.equal(http.snapshot().offerLoss,0);
 }finally{http.close();await sleep(5);}
});

test('single-lane maximum sample payload cannot overrun32KiB and preserves exact original poses',async()=>{
 const pending=[];let release;const http=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return new Promise(()=>{});
  const p=JSON.parse(options.body);pending.push({body:options.body,p});await new Promise(r=>release=r);return response(p.map(()=>true));
 }});
 try{
  const a=readJson(packet('intent'));for(const side of ['left','right'])for(let n=0;n<3;n++)http.sendIntent(encodeIntent({...a,channel:side,sequence:a.sequence+BigInt(n),source_time_ns:a.source_time_ns+BigInt(n)}));
  for(let n=0;n<32;n++)http.sendAction(new Uint8Array(1200));http.start();await until(()=>pending.length===1);
  assert.ok(Buffer.byteLength(pending[0].body)<32768);assert.ok(pending[0].p.length<=20);
  assert.equal(pending[0].p.filter(p=>p.kind==='intent').length,2);
  http.close();release();await flush();assert.equal(http.retirement.unsent_actions.length,32-pending[0].p.filter(p=>p.kind==='action').length);
 }finally{http.close();release?.();await sleep(5);}
});

test('single-lane overload refuses explicitly and unknown timeout never becomes delivery',async()=>{
 let notifications=0;const http=new ControlHttp({ordinaryLanes:1,onFailure:()=>notifications++,fetcher:async(path,options={})=>{
  if(!options.method)return new Promise(()=>{});
  throw new DOMException('original150ms timeout','TimeoutError');
 }});
 for(let n=0;n<32;n++)assert.equal(http.sendAction(packet('grip')),true);
 assert.equal(http.sendAction(packet('grip')),false);http.start();await until(()=>http.snapshot().failures>0);http.close();await flush();
 assert.ok(notifications>0);assert.equal(http.snapshot().delivered,0);assert.equal(http.snapshot().rejected,1);
 assert.ok(http.history.some(r=>r.kind==='delivery-failure'&&r.disposition==='failed_request'));
});

test('single lane retains independent Stop during a hung ordinary request',async()=>{
 const seen=[];let release;const http=new ControlHttp({ordinaryLanes:1,fetcher:async(path,options={})=>{
  if(!options.method)return new Promise(()=>{});seen.push(path);
  if(path==='/control')await new Promise(r=>release=r);return response(JSON.parse(options.body).map(()=>true));
 }});
 try{http.sendAction(packet('grip'));http.start();await until(()=>release);http.sendAction(packet('stop'),true);await until(()=>seen.includes('/priority'));assert.equal(http.snapshot().delivered,1);}
 finally{http.close();release?.();await sleep(5);}
});

test('explicit lane selection rejects arbitrary concurrency',()=>{for(const v of[0,2,4,true,'1',null,NaN])assert.throws(()=>new ControlHttp({ordinaryLanes:v}),/lanes/);});

for(const [label,type,fatal]of [['body','body',false],['head','head',false],['Enable','y',true],['grip','grip',true],['Stop','stop',true],['presentation','presentation',true],['unknown','other',true]])
test('unknown150ms timeout scope keeps only cumulative commands nonfatal: '+label,async()=>{
 let notified=0;const action=readJson(packet('grip'));action.action_type=type;action.channel='global';
 const raw=new TextEncoder().encode(JSON.stringify(action,(_k,v)=>typeof v==='bigint'?Number(v):v));
 const http=new ControlHttp({ordinaryLanes:1,onFailure:()=>notified++,fetcher:async(_path,options={})=>{
  if(!options.method)return new Promise(()=>{});throw new DOMException('original deadline','TimeoutError');
 }});
 try{http.sendAction(raw);http.start();await until(()=>http.snapshot().failures===1);
  assert.equal(notified,fatal?1:0);assert.equal(http.snapshot().delivered,0);
  const failure=http.history.find(x=>x.kind==='delivery-failure');assert.equal(failure.packets[0].bytes,Buffer.from(raw).toString('base64'));
  assert.equal(failure.disposition,fatal?'failed_request':'unconfirmed_latest_command_timeout');
 }finally{http.close();await sleep(5);}
});

test('a mixed head/body and permission-edge timeout remains fatal',async()=>{
 let notified=0;const head=readJson(packet('grip'));head.action_type='head';head.channel='global';
 const raw=new TextEncoder().encode(JSON.stringify(head,(_k,v)=>typeof v==='bigint'?Number(v):v));
 const h=new ControlHttp({ordinaryLanes:1,onFailure:()=>notified++,fetcher:async(_path,o={})=>{if(!o.method)return new Promise(()=>{});throw new DOMException('timeout','TimeoutError');}});
 try{h.sendAction(raw);h.sendAction(packet('grip'));h.start();await until(()=>h.snapshot().failures===1);assert.equal(notified,1);assert.equal(h.history.find(x=>x.kind==='delivery-failure').disposition,'failed_request');}
 finally{h.close();await sleep(5);}
});

test('exact1200-byte original windows and1200-byte action burst fit the one-lane body budget',async()=>{
 const requests=[];const h=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(_path,o={})=>{
  if(!o.method)return new Promise(()=>{});const p=JSON.parse(o.body);requests.push({body:o.body,p});return response(p.map(()=>true));
 }});
 try{
  for(const side of['left','right']){
   const a={...readJson(packet('intent')),channel:side,sequence:100n,source_time_ns:1000000000n};
   for(const key of['clock_epoch','session_epoch','participant_id','config_hash','model_hash','robot_id']){
    while(encodeIntent(a).length<1200&&a[key].length<128)a[key]+='x';
   }
   assert.equal(encodeIntent(a).length,1200);
   for(let n=0;n<3;n++)assert.equal(h.sendIntent(encodeIntent({...a,sequence:100n+BigInt(n),source_time_ns:1000000000n+BigInt(n)})),true);
  }
  for(let n=0;n<32;n++)h.sendAction(new Uint8Array(1200));h.start();await until(()=>h.snapshot().delivered===34);
  assert.ok(requests.every(r=>Buffer.byteLength(r.body)<32768&&r.p.length<=20));
  const first=requests[0];assert.equal(first.p.filter(x=>x.kind==='intent').length,2);assert.equal(first.p.filter(x=>x.kind==='action').length,12);
  assert.ok(first.p.filter(x=>x.kind==='intent').every(x=>x.history.length===3&&x.history.every(b=>Buffer.from(b,'base64').length===1200)));
 }finally{h.close();await sleep(5);}
});
