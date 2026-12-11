import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlHttp,clientHeaders,confirmClock} from '../control-http.mjs';
import {readJson,encodeIntent} from '../control-wire.mjs';
const rows=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const packet=name=>Uint8Array.from(Buffer.from(rows.find(r=>r.name===name).bytes_b64,'base64'));
const response=x=>({ok:true,json:async()=>x});
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));

for(const name of ['TimeoutError','AbortError','Error'])
test('failed ACK/feedback polling retains original timing and notifies without changing policy: '+name,async()=>{
 const error=name==='Error'?Error('controlled poll refusal'):new DOMException('controlled poll timeout',name);
 const notified=[];let requests=0;
 const http=new ControlHttp({onFailure:value=>notified.push(value),fetcher:async()=>{
  if(++requests===1)throw error;
  return response({acks:[],feedback:null,failure:null});
 }});
 const before=BigInt(Math.floor(performance.now()*1e6));
 try{
  http.start();await until(()=>notified.length===1);
  const rows=http.history.filter(r=>r.kind==='poll-failure');assert.equal(rows.length,1);
  const row=rows[0],after=BigInt(Math.floor(performance.now()*1e6));
  assert.equal(row.poll_id,1);assert.equal(row.path,'/control');assert.equal(row.error_name,name);
  assert.equal(row.error,String(error));assert.equal(row.disposition,'notify_control_failure');
  assert.ok(before<=BigInt(row.started_ns)&&BigInt(row.started_ns)<=BigInt(row.failed_ns)&&BigInt(row.failed_ns)<=after);
  assert.equal(notified[0],error);assert.equal(http.snapshot().failures,1);
 }finally{http.close();await sleep(5);}
});

test('control and clock requests carry the selected module and immutable session identity',async()=>{
 const calls=[];const fetcher=async(path,options={})=>{
  calls.push(path);for(const [key,value]of Object.entries(clientHeaders))assert.equal(options.headers[key],value);
  assert.equal(options.headers['X-Teleop-Session-Epoch'],'test-session');
  return response(options.method&&path!=='/clock-confirm'?JSON.parse(options.body).map(()=>true):{acks:[],feedback:null,failure:null});
 };
 const http=new ControlHttp({fetcher,sessionEpoch:'test-session'});
 try{
  http.sendAction(packet('stop'),true);http.sendAction(packet('grip'));http.start();await until(()=>http.snapshot().delivered===2);
  await confirmClock({nonce:'clock-nonce'},'1','epoch',()=> '2',{fetcher,sessionEpoch:'test-session'});
  assert.ok(calls.includes('/priority')&&calls.includes('/control')&&calls.includes('/clock-confirm'));
 }finally{http.close();await sleep(5);}
});

test('concurrent HTTP owners retain separate original session headers through retirement',async()=>{
 const seen=[];const make=epoch=>new ControlHttp({sessionEpoch:epoch,fetcher:async(path,options={})=>{
  seen.push({epoch,path,actual:options.headers['X-Teleop-Session-Epoch']});
  return response(options.method?JSON.parse(options.body).map(()=>true):{acks:[],feedback:null,failure:null});
 }});
 const old=make('old-session'),current=make('new-session');
 try{
  old.sendAction(packet('grip'));current.sendAction(packet('grip'));old.start();current.start();
  await until(()=>old.snapshot().delivered===1&&current.snapshot().delivered===1);
  old.close();assert.equal(old.retirement.session_epoch,'old-session');
  current.sendAction(packet('stop'),true);await until(()=>current.snapshot().delivered===2);
  assert.ok(seen.length>=5);assert.ok(seen.every(x=>x.epoch===x.actual));
 }finally{old.close();current.close();await sleep(5);}
 assert.throws(()=>new ControlHttp({sessionEpoch:'bad\nepoch'}),/identity/);
});

test('retirement accounts exact unsent bytes separately from a late in-flight completion',async()=>{
 let release;const http=new ControlHttp({fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);await new Promise(r=>release=r);return response(packets.map(()=>true));
 }});
 http.sendAction(packet('grip'));http.start();await until(()=>release!==undefined);
 http.sendAction(packet('b'),true);http.sendIntent(packet('intent'));http.close();
 const retired=http.retirement;assert.equal(retired.unsent_priority.length,1);assert.equal(retired.unsent_poses.length,1);
 assert.equal(retired.unsent_priority[0].bytes,Buffer.from(packet('b')).toString('base64'));
 assert.equal(retired.unsent_poses[0].bytes,Buffer.from(packet('intent')).toString('base64'));
 release();await until(()=>http.snapshot().delivered===1);
 assert.deepEqual(http.retirement,retired);assert.equal(http.snapshot().pendingActions,0);assert.equal(http.snapshot().pendingPoses,0);
 assert.equal(http.history.filter(x=>x.kind==='offer-receipt').length,1);
});
async function until(predicate){for(let n=0;n<100;n++){if(predicate())return;await sleep(2);}assert.fail('bounded adapter observation timeout');}

for(const mode of ['intent-timeout','intent-abort','mixed-timeout','priority-timeout','intent-integrity'])
test('an isolated latest-pose timeout preserves control, while permission/integrity failures notify: '+mode,async()=>{
 let fatal=0,once=true;
 const http=new ControlHttp({onFailure:()=>fatal++,fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);
  if(once){once=false;
   if(mode==='intent-integrity')return response([null]);
   throw new DOMException('controlled original request timeout',mode==='intent-abort'?'AbortError':'TimeoutError');
  }
  return response(packets.map(()=>true));
 }});
 try{
  if(mode==='priority-timeout')http.sendAction(packet('stop'),true);
  else{if(mode==='mixed-timeout')http.sendAction(packet('grip'));http.sendIntent(packet('intent'));}
  http.start();await until(()=>http.snapshot().failures===1);
  const pure=mode==='intent-timeout'||mode==='intent-abort';assert.equal(fatal,pure?0:1);
  const failure=http.history.find(r=>r.kind==='delivery-failure');assert.ok(failure);
  assert.equal(http.snapshot().delivered,0);
  assert.equal(failure.disposition,pure?'unconfirmed_latest_intent_timeout':'failed_request');
  assert.equal(failure.packets[0].bytes,Buffer.from(packet(mode==='priority-timeout'?'stop':mode==='mixed-timeout'?'grip':'intent')).toString('base64'));
  const original=readJson(packet('intent'));
  http.sendIntent(encodeIntent({...original,sequence:original.sequence+1n,source_time_ns:original.source_time_ns+1n}));
  await until(()=>http.snapshot().delivered===1);
  assert.equal(http.snapshot().failures,1);assert.equal(http.snapshot().offerLoss,0);assert.equal(http.snapshot().historyDropped,0);
 }finally{http.close();await sleep(5);}
});

test('priority sender remains independent of a blocked ordinary publish',async()=>{
 const sent=[];let release;
 const http=new ControlHttp({fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);sent.push({path,packets});
  if(path==='/control')await new Promise(resolve=>release=resolve);
  return response(packets.map(()=>true));
 }});
 http.sendAction(packet('grip'));http.start();await until(()=>release!==undefined);
 http.sendAction(packet('stop'),true);await until(()=>sent.some(r=>r.path==='/priority'));
 http.close();release();await sleep(5);
 assert.equal(http.snapshot().failures,0);assert.equal(http.snapshot().delivered,2);
});

test('bounded ordinary pipeline keeps Stop independent and accounts reversed HTTP receipts',async()=>{
 const pending=[];let ordinaryActive=0,maxOrdinary=0,priorities=0;
 const http=new ControlHttp({intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);
  if(path==='/control'){
   ordinaryActive++;maxOrdinary=Math.max(maxOrdinary,ordinaryActive);
   await new Promise(resolve=>pending.push({resolve,packets}));ordinaryActive--;
  }else priorities++;
  return response(packets.map(()=>true));
 }});
 try{
  for(let n=0;n<32;n++)assert.equal(http.sendAction(packet('grip')),true);
  http.start();await until(()=>pending.length===3);
  assert.equal(http.snapshot().pendingActions,2);assert.equal(maxOrdinary,3);
  assert.equal(http.sendAction(packet('stop'),true),true);await until(()=>priorities===1&&http.snapshot().delivered===1);
  for(const request of pending.slice().reverse())request.resolve();
  await until(()=>pending.length===4);pending.at(-1).resolve();await until(()=>http.snapshot().delivered===33);
  assert.equal(maxOrdinary,3);assert.equal(http.snapshot().rejected,0);assert.equal(http.snapshot().offerLoss,0);
  const receipts=http.history.filter(r=>r.kind==='offer-receipt');assert.equal(receipts.length,33);
  assert.equal(receipts.filter(r=>r.packet.bytes===Buffer.from(packet('grip')).toString('base64')).length,32);
  const timing=http.history.filter(r=>r.kind==='request-timing');assert.equal(timing.length,5);
  assert.ok(timing.every(r=>r.valid_receipt&&BigInt(r.finished_ns)>=BigInt(r.started_ns)));
  assert.ok(receipts.every(r=>timing.some(t=>t.request_id===r.request_id)));
 }finally{http.close();for(const request of pending)request.resolve();await sleep(5);}
});
test('bounded ordinary offers reject explicitly and two distinct priority offers both retain original bytes',async()=>{
 const sent=[];const http=new ControlHttp({fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);sent.push(...packets);return response(packets.map(()=>true));
 }});
 for(let n=0;n<32;n++)assert.equal(http.sendAction(packet('grip')),true);
 assert.equal(http.sendAction(packet('grip')),false);
 const a=packet('stop'),b=packet('b');assert.notDeepEqual(a,b);
 assert.equal(http.sendAction(a,true),true);assert.equal(http.sendAction(b,true),true);
 http.start();await sleep(30);http.close();await sleep(5);
 const priority=sent.filter(p=>p.bytes===Buffer.from(a).toString('base64')||p.bytes===Buffer.from(b).toString('base64'));
 assert.equal(priority.length,2);assert.equal(http.snapshot().rejected,1);
});
test('ordinary and priority capacity refusals retain exact original bytes/time/reason without queue admission',()=>{
 const http=new ControlHttp({sessionEpoch:'outage'}),a=packet('grip'),b=packet('b');
 try{
  for(let n=0;n<32;n++)assert.equal(http.sendAction(a),true);
  const before=BigInt(Math.floor(performance.now()*1e6));assert.equal(http.sendAction(b),false);
  for(let n=0;n<8;n++)assert.equal(http.sendAction(a,true),true);
  assert.equal(http.sendAction(b,true),false);const after=BigInt(Math.floor(performance.now()*1e6));
  const rejected=http.history.filter(r=>r.kind==='local-action-rejection');assert.equal(rejected.length,2);
  assert.deepEqual(rejected.map(r=>[r.priority,r.reason]),[[false,'action_capacity'],[true,'priority_capacity']]);
  assert.ok(rejected.every(r=>r.packet.kind==='action'&&r.packet.bytes===Buffer.from(b).toString('base64')&&before<=BigInt(r.observed_ns)&&BigInt(r.observed_ns)<=after));
  http.close();assert.equal(http.retirement.unsent_actions.length,32);assert.equal(http.retirement.unsent_priority.length,8);
  assert.ok([...http.retirement.unsent_actions,...http.retirement.unsent_priority].every(r=>r.bytes===Buffer.from(a).toString('base64')));
 }finally{http.close();}
});
test('concurrent failed HTTP publications retain their own exact request IDs and original packet groups',async()=>{
 const waiting=[],http=new ControlHttp({fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  return await new Promise((resolve,reject)=>waiting.push({path,packets:JSON.parse(options.body),reject}));
 }});
 try{
  for(let n=0;n<32;n++)http.sendAction(packet(n===31?'b':'grip'));
  http.start();await until(()=>waiting.length===3);
  for(const index of [2,0,1])waiting[index].reject(Error('controlled outage '+index));
  await until(()=>http.history.filter(r=>r.kind==='delivery-failure').length>=3);
  http.close();for(const request of waiting)request.reject(Error('owned close'));
  await sleep(5);
  const failures=http.history.filter(r=>r.kind==='delivery-failure'),timings=http.history.filter(r=>r.kind==='request-timing');
  assert.equal(failures.length,timings.length);assert.equal(new Set(failures.map(r=>r.request_id)).size,failures.length);
  for(const failure of failures){
   const timing=timings.find(r=>r.request_id===failure.request_id);assert.ok(timing&&!timing.valid_receipt);
   assert.equal(failure.path,timing.path);assert.equal(failure.packets.length,timing.packet_count);
   assert.ok(BigInt(timing.started_ns)<=BigInt(failure.failed_ns)&&BigInt(failure.failed_ns)<=BigInt(timing.finished_ns));
   assert.deepEqual(failure.packets,waiting[failure.request_id-1].packets);
  }
 }finally{http.close();for(const request of waiting)request.reject(Error('owned close'));await sleep(5);}
});
test('default browser fetch is invoked with its Window receiver',async()=>{
 const original=globalThis.fetch;
 globalThis.fetch=async function(_path,options={}){
  assert.equal(this,globalThis,'DOM fetch receiver');
  return response(options.method?JSON.parse(options.body).map(()=>true):{acks:[],feedback:null,failure:null});
 };
 const http=new ControlHttp();
 try{http.sendAction(packet('grip'));http.start();await sleep(15);assert.equal(http.snapshot().delivered,1);assert.equal(http.snapshot().failures,0);}
 finally{http.close();await sleep(5);globalThis.fetch=original;}
});

test('selected latest offer carries three exact original samples after replacements',async()=>{
 const sent=[];let release;
 const http=new ControlHttp({intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);sent.push(...packets);
  if(sent.length===1)await new Promise(resolve=>release=resolve);
  return response(packets.map(()=>true));
 }});
 const base=readJson(packet('intent')),originals=[];
 const make=n=>encodeIntent({...base,sequence:base.sequence+BigInt(n),source_time_ns:base.source_time_ns+BigInt(n)*16700000n});
 try{
  originals.push(make(0));http.sendIntent(originals[0]);http.start();await until(()=>release!==undefined);
  for(let n=1;n<=4;n++){originals.push(make(n));assert.equal(http.sendIntent(originals[n]),true);}
  assert.equal(http.snapshot().pendingPoses,1);release();await until(()=>sent.length===2);
  assert.equal(sent[1].bytes,Buffer.from(originals[4]).toString('base64'));
  assert.deepEqual(sent[1].history,originals.slice(2).map(x=>Buffer.from(x).toString('base64')));
  assert.equal(http.snapshot().poseReplacements,3);
 }finally{http.close();release?.();await sleep(5);}
});

test('original history resets at generation or source gap; defaults stay single packet',()=>{
 const base=readJson(packet('intent'));
 const http=new ControlHttp({intentWindowPolicy:'original_browser_intent_window_v1'});
 assert.equal(http.sendIntent(packet('intent')),true);
 assert.throws(()=>http.sendIntent(packet('intent')),/order/);
 assert.equal(http.sendIntent(encodeIntent({...base,sequence:base.sequence+1n,source_time_ns:base.source_time_ns+200000000n})),true);
 assert.equal(http.sendIntent(encodeIntent({...base,grab_generation:base.grab_generation+1n,sequence:0n,source_time_ns:base.source_time_ns+201000000n})),true);
 assert.equal(http.snapshot().offered,3);http.close();
 assert.throws(()=>new ControlHttp({intentWindowPolicy:'typo'}),/policy/);
});

test('history-only acquisitions cannot publish and join only a subsequent authorized newest packet',async()=>{
 const sent=[],base=readJson(packet('intent'));
 const make=n=>encodeIntent({...base,sequence:base.sequence+BigInt(n),source_time_ns:base.source_time_ns+BigInt(n)*17000000n});
 const http=new ControlHttp({intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  const packets=JSON.parse(options.body);sent.push(...packets);return response(packets.map(()=>true));
 }});
 try{
  http.start();for(let n=0;n<5;n++)assert.equal(http.recordNumericalSample(make(n)),true);
  await sleep(15);assert.equal(sent.length,0);assert.equal(http.snapshot().offered,0);assert.equal(http.snapshot().pendingPoses,0);
  assert.equal(http.history.filter(r=>r.kind==='history-only-sample').length,5);
  assert.equal(http.sendIntent(make(5)),true);await until(()=>sent.length===1);
  assert.equal(sent[0].bytes,Buffer.from(make(5)).toString('base64'));
  assert.deepEqual(sent[0].history,[3,4,5].map(n=>Buffer.from(make(n)).toString('base64')));
  assert.equal(http.snapshot().offered,1);assert.equal(http.snapshot().delivered,1);
 }finally{http.close();await sleep(5);}
 assert.equal(http.recordNumericalSample(make(6)),false);
 assert.equal(new ControlHttp().recordNumericalSample(make(0)),false);
});

test('maximum original windows and action burst fit the unchanged32KB request bound',async()=>{
 const pad=data=>{const result=new Uint8Array(1200).fill(32);result.set(data);return result;};
 const http=new ControlHttp({intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(path,options={})=>{
  if(!options.method)return response({acks:[],feedback:null,failure:null});
  assert.ok(Buffer.byteLength(options.body)<32768);const p=JSON.parse(options.body);
  assert.ok(p.length<=16);return response(p.map(()=>true));
 }});
 const base=readJson(packet('intent'));
 for(let n=0;n<32;n++)assert.equal(http.sendAction(pad(packet('grip'))),true);
 for(const side of ['left','right'])for(let n=0;n<3;n++)http.sendIntent(pad(encodeIntent({...base,channel:side,
  sequence:base.sequence+BigInt(n),source_time_ns:base.source_time_ns+BigInt(n)*16700000n})));
 try{http.start();await until(()=>http.snapshot().delivered===34);assert.equal(http.snapshot().failures,0);}
 finally{http.close();await sleep(5);}
});


test('preview ignores a missed feedback read, but an HTTP refusal still fails closed',async()=>{
 const failures=[];
 let reads=0;
 const http=new ControlHttp({recoverTransientPolls:true,onFailure:error=>failures.push(error.message),fetcher:async()=>{
  if(++reads===1)throw new TypeError('Network request failed');
  return {ok:false,status:409};
 }});
 try{
  http.start();
  await until(()=>failures.length>0);
  assert.equal(failures[0],'Control poll refusal');
  assert.deepEqual(http.history.filter(x=>x.kind==='poll-failure').slice(0,2).map(x=>x.disposition),
    ['transient_preview_read','notify_control_failure']);
 }finally{http.close();}
});
