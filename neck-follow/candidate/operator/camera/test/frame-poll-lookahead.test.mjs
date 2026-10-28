// Production loop with deferred transport; no browser, network, GPU or owner.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {createHash} from 'node:crypto';
import {readFile} from 'node:fs/promises';
const source=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const loop=source.slice(source.indexOf('async function pixels() {'),source.indexOf('\nvoid clock();void pixels();void sessions();'));
const policy='distinct_frame_long_poll40_lookahead1_v1',A='a'.repeat(64),B='b'.repeat(64),C='c'.repeat(64);
async function run(rows,{initial={},onSleep=()=>{},onRecover=()=>{}}={}){
 let cursor=0,active=0,maxActive=0,time=1000000000n,disarms=0,disconnects=0,cancels=0;
 const offers=[],requests=[],records=[],events=[],sleeps=[];
 const state={closed:false,retireFrameTransport:()=>{},session:{bootstrap:{frame_poll_policy:policy}},controlGeneration:0,sessionTransition:false,etag:A,
  Uint8Array,AbortSignal,AbortController,nsNow:()=>String(time+=1000000n),...initial,
  recordFrameRequest:r=>records.push({...r}),view:{disconnect(){disconnects++;}},disarm(){disarms++;},
  recoverMedia:async()=>onRecover(state),
  setTimeout(resolve,ms){sleeps.push(ms);time+=BigInt(ms)*1000000n;onSleep(state);if(cursor===rows.length)state.closed=true;queueMicrotask(resolve);}};
 state.decoder={closed:!!initial.decoderClosed,offer(bytes){offers.push(Array.from(bytes));events.push('offer:'+bytes[0]);if(rows.find(r=>r.bytes?.[0]===bytes[0])?.offerError)throw Error('offer refusal');}};
 state.fetch=async(url,options)=>{
  assert.equal(url,'/frame');assert.equal(options.cache,'no-store');assert.ok(options.signal instanceof AbortSignal);
  assert.ok(cursor<rows.length,'unplanned request');const row=rows[cursor++];const number=cursor;
  requests.push({...options.headers});maxActive=Math.max(maxActive,++active);events.push('fetch:'+number);
  if(row.fetchError){active--;throw Error('fetch refusal');}
  let owned=true;const release=()=>{if(owned){active--;owned=false;}};
  row.afterFetch?.(state);
  if(row.status!==200)release();
  return {status:row.status,headers:{get:()=>row.tag??null},
   body:{async cancel(){cancels++;release();events.push('cancel:'+number);}},
   async arrayBuffer(){events.push('body:'+number);row.onBody?.({state,requests,events});await Promise.resolve();release();
    row.afterBody?.(state);if(row.bodyError)throw Error('body refusal');return new Uint8Array(row.bytes??[number]).buffer;}};
 };
 const context=vm.createContext(state);new vm.Script(loop).runInContext(context);await context.pixels();
 assert.equal(cursor,rows.length);assert.equal(active,0);assert.ok(maxActive<=2);assert.equal(new Set(records.map(r=>r.request_id)).size,rows.length);
 assert.deepEqual(records.map(r=>r.request_id),rows.map((_,i)=>i+1));
 return {offers,requests,records,events,sleeps,maxActive,disarms,disconnects,cancels,state};
}
test('next request starts before current body resolves; reserved body starts at headers; ordered offers and two-ticket bound',async()=>{
 const r=await run([{status:200,tag:B,bytes:[11],onBody:({requests})=>assert.equal(requests.length,2)},
  {status:200,tag:C,bytes:[22],onBody:({requests})=>assert.equal(requests.length,2)},{status:304,tag:C}]);
 assert.deepEqual(r.offers,[[11],[22]]);assert.equal(r.maxActive,2);assert.equal(r.disarms,0);
 assert.deepEqual(r.requests.map(r=>r['If-None-Match']),[A,B,C]);
 assert.ok(BigInt(r.records[1].started_ns)<BigInt(r.records[0].body_ns));
 assert.ok(BigInt(r.records[2].started_ns)<BigInt(r.records[1].body_ns));
});
for(const tag of [null,'','bad','A'.repeat(64),'W/"'+B+'"',B+'\n',A])test('non-distinct/noncanonical header cannot reserve lookahead '+JSON.stringify(tag),async()=>{
 const r=await run([{status:200,tag,onBody:({requests})=>assert.equal(requests.length,1)}]);
 assert.equal(r.maxActive,1);assert.deepEqual(r.sleeps,[16]);assert.equal(r.offers.length,1);
});
for(const kind of ['body','offer'])test(kind+' failure aborts and cancels reserved response before retry',async()=>{
 const r=await run([{status:200,tag:B,bytes:[11],bodyError:kind==='body',offerError:kind==='offer'},{status:200,tag:C}]);
 assert.equal(r.disarms,1);assert.equal(r.disconnects,1);assert.equal(r.cancels,1);
 assert.equal(r.records[0].failed,true);assert.equal(r.records[1].discarded,true);assert.equal(r.records[1].aborted,true);assert.deepEqual(r.sleeps,[16]);
});
for(const fence of ['generation','transition','decoder','shutdown','media_recovery'])test('body crossing '+fence+' fence cannot offer and aborts lookahead',async()=>{
 const mutate=s=>{if(fence==='generation')s.controlGeneration++;if(fence==='transition')s.sessionTransition=true;if(fence==='decoder')s.decoder.closed=true;if(fence==='shutdown')s.closed=true;if(fence==='media_recovery')s.retireFrameTransport();};
 const r=await run([{status:200,tag:B,afterBody:mutate},{status:200,tag:C}]);
 assert.deepEqual(r.offers,[]);assert.equal(r.state.etag,A);assert.equal(r.cancels,1);assert.equal(r.disarms,0);assert.equal(r.records[1].discarded,true);
});
test('retired failed body does not disarm new generation',async()=>{
 const r=await run([{status:200,tag:B,bodyError:true,afterBody:s=>s.controlGeneration++},{status:200,tag:C}]);
 assert.equal(r.disarms,0);assert.equal(r.records[0].generation_current,false);assert.equal(r.records[1].generation_current,false);
});
for(const row of [{fetchError:true},{status:503}])test('lookahead transport failure is consumed without unhandled rejection and disarms',async()=>{
 const r=await run([{status:200,tag:B},row]);assert.equal(r.disarms,1);assert.equal(r.records[1].failed,true);assert.equal(r.offers.length,1);assert.deepEqual(r.sleeps,[16]);
});
test('aborting failed fetch lookahead leaves a complete diagnostic row',async()=>{
 const r=await run([{status:200,tag:B,bodyError:true},{fetchError:true}]);assert.equal(r.records[1].failed,true);assert.equal(r.records[1].discarded,true);
});
for(const row of [{status:204},{status:304,tag:'bad'},{status:304,tag:B},{status:503},{fetchError:true}])test('idle/failure keeps bounded16ms retry '+JSON.stringify(row),async()=>{
 const r=await run([row]);assert.deepEqual(r.sleeps,[16]);assert.deepEqual(r.offers,[]);assert.equal(r.maxActive,1);
});
test('canonical matching304 credits original elapsed and never offers frame bytes',async()=>{
 const r=await run([{status:304,tag:A}]);assert.equal(r.offers.length,0);assert.deepEqual(r.sleeps,[14]);
});
test('decoder recovery occurs before first transport request',async()=>{
 const r=await run([{status:204}],{initial:{decoderClosed:true},onRecover:s=>s.decoder.closed=false});assert.deepEqual(r.sleeps,[16,16]);
});
test('loop shutdown starts no transport and does not need globals',async()=>{
 const context=vm.createContext({closed:true});new vm.Script(loop).runInContext(context);await context.pixels();
});
const install=source.slice(source.indexOf('function installControl('),source.indexOf('\ninstallControl();'));
for(const value of [policy,policy+'x'])test('explicit bootstrap policy '+value,()=>{
 let creates=0;const context=vm.createContext({session:{bootstrap:{frame_poll_policy:value}},controlGeneration:0,view:{setPlacementPolicy(value){assert.equal(value,'capture-calibrated-v1');}},
  createControlOwner(){creates++;throw Error('owner boundary');}});new vm.Script(install).runInContext(context);
 assert.throws(()=>context.installControl(),value===policy?/owner boundary/:/Explicit frame poll policy/);assert.equal(creates,value===policy?1:0);
});

// Reuse exact original body waits in an explicitly synthetic25Hz latest-slot
// model. This establishes scheduling behavior; it predicts no actual host FPS.
const bodyBytes=await readFile(new URL('./fixtures/frame-poll-original-media-body-v1.json',import.meta.url));
assert.equal(createHash('sha256').update(bodyBytes).digest('hex'),'446664a39174c93c156c98fa10a36b531a9ef93aaabe385065d85f01db62b69c');
const bodyFixture=JSON.parse(bodyBytes);
const bodyWaits=bodyFixture.requests.map(r=>(Number(r.body_ns)-Number(r.response_ns))/1e6);
async function replay(selected,headerMs){
 let now=0,serial=0,owned=0,maxOwned=0,done=false;const queue=[],offers=[],records=[];
 const later=(delay,fn)=>queue.push({at:now+Math.max(0,delay),fn});
 const state={closed:false,retireFrameTransport:()=>{},controlGeneration:0,sessionTransition:false,etag:null,
  session:{bootstrap:{frame_poll_policy:selected}},Uint8Array,AbortSignal,AbortController,
  nsNow:()=>String(Math.floor(now*1e6)),recordFrameRequest:r=>records.push(r),
  decoder:{closed:false,offer:bytes=>offers.push({frame:bytes[0],at:now})},
  view:{disconnect(){throw Error('unexpected modeled failure');}},disarm(){throw Error('unexpected modeled failure');},
  setTimeout(fn,ms){later(ms,fn);}};
 state.fetch=(url,options)=>new Promise((resolve,reject)=>{
  const id=serial++;maxOwned=Math.max(maxOwned,++owned);let released=false;
  const release=()=>{if(!released){owned--;released=true;}};
  options.signal.addEventListener('abort',()=>{release();reject(Error('retired'));},{once:true});
  let frame=Math.floor(now/40),wait=0;
  const tag=f=>f.toString(16).padStart(64,'0');
  if(options.headers['If-None-Match']===tag(frame)){wait=(frame+1)*40-now;frame++;}
  later(wait+headerMs,()=>{
   const ready=now+bodyWaits[id%bodyWaits.length];
   resolve({status:200,headers:{get:()=>tag(frame)},body:{async cancel(){release();}},arrayBuffer:()=>new Promise(res=>later(ready-now,()=>{release();res(new Uint8Array([frame%256]).buffer);} ))});
  });
 });
 const context=vm.createContext(state);new vm.Script(loop).runInContext(context);const execution=context.pixels().then(()=>done=true);
 for(let turns=0;!done&&turns<10000;turns++){
  for(let i=0;i<30;i++)await Promise.resolve();if(done)break;
  assert.ok(queue.length,'model deadlock');queue.sort((a,b)=>a.at-b.at);const next=queue.shift();now=next.at;
  if(now>=4000)state.closed=true;next.fn();
 }
 await execution;assert.equal(owned,0);assert.ok(maxOwned<=(selected===policy?2:1));
 return {count:offers.filter(r=>r.at<4000).length,identities:offers.map(r=>r.frame),maxOwned,records};
}
for(const headerMs of [1,8,16])test('production-loop original body-duration replay at synthetic header delay '+headerMs+'ms',async()=>{
 const before=await replay('distinct_frame_long_poll40_idle_cycle16_v1',headerMs),after=await replay(policy,headerMs);
 assert.ok(after.count>=before.count);if(headerMs>=8)assert.ok(after.count>before.count);
 assert.equal(after.count,100);assert.equal(new Set(after.identities).size,after.identities.length);
 assert.ok(after.records.some((r,i)=>i&&BigInt(r.started_ns)<BigInt(after.records[i-1].body_ns)));
 console.log(JSON.stringify({scope:'synthetic25Hz latest-slot model with exact original body durations; not measured/counterfactual host FPS',header_ms:headerMs,before_distinct:before.count,lookahead_distinct:after.count,duration_ms:4000}));
});

test('retirement immediately aborts current body and unresolved future headers, including same-generation reopen',async()=>{
 let requests=0,aborts=0,disarms=0;const records=[];
 const state={closed:false,retireFrameTransport:()=>{},controlGeneration:0,sessionTransition:false,etag:A,
  session:{bootstrap:{frame_poll_policy:policy}},Uint8Array,AbortSignal,AbortController,nsNow:()=>String(1000000000+records.length),
  recordFrameRequest:r=>records.push({...r}),decoder:{closed:false,offer(){throw Error('retired offer');}},
  view:{disconnect(){throw Error('retired disconnect');}},disarm(){disarms++;},
  setTimeout(fn){state.closed=true;queueMicrotask(fn);},
  fetch(url,{signal}){
   requests++;if(requests===1)return Promise.resolve({status:200,headers:{get:()=>B},arrayBuffer:()=>new Promise((resolve,reject)=>{
    signal.addEventListener('abort',()=>{aborts++;reject(Error('body aborted'));},{once:true});queueMicrotask(()=>state.retireFrameTransport());
   })});
   assert.equal(requests,2);return new Promise((resolve,reject)=>signal.addEventListener('abort',()=>{aborts++;reject(Error('future fetch aborted'));},{once:true}));
  }};
 const context=vm.createContext(state);new vm.Script(loop).runInContext(context);await context.pixels();
 assert.equal(requests,2);assert.equal(aborts,2);assert.equal(disarms,0);assert.equal(records.length,2);
 assert.ok(records.every(r=>r.generation_current===false&&r.failed));assert.equal(records[1].discarded,true);
});
