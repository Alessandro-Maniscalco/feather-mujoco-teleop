import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {ControlHttp} from '../control-http.mjs';
const fixture=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const packet=name=>Uint8Array.from(Buffer.from(fixture.find(r=>r.name===name).bytes_b64,'base64'));
const baseline=fs.readFileSync(new URL('./fixtures/control-http-idle-baseline.txt',import.meta.url),'utf8');
assert.equal(createHash('sha256').update(baseline).digest('hex'),'da926efe4f95263010e69182017e2cc02cf0e004daca2944bcff10755f071cc2');
const oldSource=baseline.replaceAll("from './","from '"+new URL('../',import.meta.url).href);
const {ControlHttp:Before}=await import('data:text/javascript;base64,'+Buffer.from(oldSource).toString('base64'));
const response=x=>({ok:true,json:async()=>x});
const flush=async()=>{for(let n=0;n<30;n++)await Promise.resolve();};
function frozenSenderTimers(){
 const original=globalThis.setTimeout,scheduled=[];
 globalThis.setTimeout=(fn,ms,...args)=>{
  if(ms===2){scheduled.push({fn,args});return scheduled.length;}
  return original(fn,ms,...args);
 };
 return {scheduled,restore:()=>{globalThis.setTimeout=original;}};
}

for(const [label,Owner]of[['old',Before],['new',ControlHttp]])
test(label+' sender idle/wakeup comparison preserves originals without advancing any2ms timer',async()=>{
 const clock=frozenSenderTimers(),posts=[];
 const http=new Owner({sessionEpoch:'exact-session',fetcher:async(path,options={})=>{
  if(!options.method)return await new Promise(()=>{}); // ACK poll stays in flight.
  const packets=JSON.parse(options.body);posts.push({path,packets,headers:options.headers});
  return response(packets.map(()=>true));
 }});
 try{
  http.start();await flush();
  assert.equal(clock.scheduled.length,label==='old'?4:0);
  assert.equal(http.sendAction(packet('grip')),true);assert.equal(http.sendIntent(packet('intent')),true);
  assert.equal(http.sendAction(packet('stop'),true),true);await flush();
  if(label==='old'){
   assert.equal(posts.length,0);assert.equal(http.snapshot().pendingActions,1);assert.equal(http.snapshot().pendingPoses,1);
  }else{
   assert.equal(clock.scheduled.length,0);assert.equal(http.snapshot().delivered,3);
   const all=posts.flatMap(p=>p.packets);assert.equal(all.length,3);
   for(const name of['grip','intent','stop'])assert.equal(all.filter(p=>p.bytes===Buffer.from(packet(name)).toString('base64')).length,1);
   assert.equal(posts.find(p=>p.path==='/priority').packets.length,1);
   assert.ok(posts.every(p=>p.headers['X-Teleop-Session-Epoch']==='exact-session'));
   assert.equal(http.history.filter(r=>r.kind==='offer-receipt').length,3);
   assert.ok(http.history.filter(r=>r.kind==='request-timing').every(r=>r.valid_receipt&&BigInt(r.started_ns)<=BigInt(r.finished_ns)));
  }
 }finally{http.close();await flush();clock.restore();}
});

test('offer during receipt completion cannot lose an event wake or require idle polling',async()=>{
 const clock=frozenSenderTimers(),posts=[];let http,reentered=false;
 http=new ControlHttp({fetcher:async(path,options={})=>{
  if(!options.method)return await new Promise(()=>{});
  const packets=JSON.parse(options.body);posts.push(packets);
  return{ok:true,json:async()=>{if(!reentered){reentered=true;assert.equal(http.sendAction(packet('b')),true);}return packets.map(()=>true);}};
 }});
 try{
  http.start();await flush();http.sendAction(packet('grip'));await flush();
  assert.equal(http.snapshot().delivered,2);assert.equal(posts.length,2);assert.equal(clock.scheduled.length,0);
  assert.deepEqual(posts.flatMap(x=>x.map(p=>p.bytes)),['grip','b'].map(n=>Buffer.from(packet(n)).toString('base64')));
  assert.equal(http.snapshot().pendingActions,0);
 }finally{http.close();await flush();clock.restore();}
});

test('event wakes retain3ordinary+1priority cap,retirement and late exact receipt evidence',async()=>{
 const clock=frozenSenderTimers(),pending=[];let active=0,max=0,priority=0;
 const http=new ControlHttp({intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return await new Promise(()=>{});
  const packets=JSON.parse(options.body);
  if(path==='/priority')priority++;else{active++;max=Math.max(max,active);}
  await new Promise(resolve=>pending.push({resolve,path,packets}));
  if(path!=='/priority')active--;return response(packets.map(()=>true));
 }});
 try{
  http.start();await flush();for(let n=0;n<32;n++)http.sendAction(packet('grip'));await flush();
  assert.equal(pending.length,3);assert.equal(max,3);assert.equal(http.snapshot().pendingActions,2);
  http.sendAction(packet('stop'),true);await flush();assert.equal(priority,1);assert.equal(pending.length,4);
  http.sendIntent(packet('intent'));http.close();const retired=http.retirement;
  assert.equal(retired.unsent_actions.length,2);assert.equal(retired.unsent_poses.length,1);
  for(const row of pending.slice().reverse())row.resolve();await flush();
  assert.equal(http.snapshot().delivered,31);assert.equal(http.snapshot().failures,0);assert.equal(pending.length,4);
  assert.deepEqual(http.retirement,retired);assert.equal(clock.scheduled.length,0);
  assert.equal(http.history.filter(r=>r.kind==='offer-receipt').length,31);
 }finally{http.close();for(const row of pending)row.resolve();await flush();clock.restore();}
});

const captured=JSON.parse(fs.readFileSync(new URL('./fixtures/control-http-original523.json',import.meta.url)));
for(const [label,Owner]of[['old',Before],['new',ControlHttp]])
test(label+' captured523 pending72/free-capacity/later73 ordering retains originals with bounded3lane transport',async()=>{
 const clock=frozenSenderTimers(),pending=[],raw=n=>Uint8Array.from(Buffer.from(captured['pose'+n+'_b64'],'base64'));
 const times=captured.original_browser_times_ns;
 assert.ok(times.pose72<times.ordinary_receipt_complete&&times.ordinary_receipt_complete<times.pose73&&times.pose73<times.next_ordinary_post);
 const http=new Owner({intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return await new Promise(()=>{});
  const packets=JSON.parse(options.body);await new Promise(resolve=>pending.push({packets,resolve}));return response(packets.map(()=>true));
 }});
 try{
  // Retain the captured event order. The three fake active requests make no
  // assertion about what a different packet mix/server would have cost.
  for(let n=0;n<32;n++)http.sendAction(packet('grip'));http.start();await flush();assert.equal(pending.length,3);
  http.sendIntent(raw(72));pending[0].resolve();await flush();
  const beforeLaterPose=pending.flatMap(r=>r.packets).filter(r=>r.kind==='intent');
  assert.equal(beforeLaterPose.length,label==='old'?0:1);
  if(label==='new')assert.equal(beforeLaterPose[0].bytes,captured.pose72_b64);
  http.sendIntent(raw(73));await flush();
  if(label==='old'){
   const timers=clock.scheduled.splice(0);for(const t of timers)t.fn(...t.args);await flush();
   const offered=pending.flatMap(r=>r.packets).filter(r=>r.kind==='intent');
   assert.equal(offered.length,1);assert.equal(offered[0].bytes,captured.pose73_b64);
   assert.equal(http.snapshot().poseReplacements,1);
  }else assert.equal(http.snapshot().poseReplacements,0);
  assert.ok(pending.length<=4);assert.equal(http.snapshot().offerLoss,0);
 }finally{http.close();for(const r of pending)r.resolve();await flush();clock.restore();}
});
