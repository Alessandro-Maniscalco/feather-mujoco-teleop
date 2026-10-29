import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlHttp,confirmClock}from '../control-http.mjs';
const original=JSON.parse(fs.readFileSync(new URL('./fixtures/ordinary-receipt-startup-v1.json',import.meta.url)));
const originals=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const raw=p=>Uint8Array.from(Buffer.from(p.bytes,'base64')),presentation=raw(original.failure.packets[0]);
const stop=Uint8Array.from(Buffer.from(originals.find(x=>x.name==='stop').bytes_b64,'base64'));
const flush=async()=>{for(let n=0;n<60;n++)await Promise.resolve();};
function rig(){
 let now=0,serial=0,ws;const timers=new Map(),posts=[],failures=[],signals=[];
 const saved={setTimeout:globalThis.setTimeout,clearTimeout:globalThis.clearTimeout,performance:Object.getOwnPropertyDescriptor(globalThis,'performance'),timeout:AbortSignal.timeout};
 globalThis.setTimeout=(fn,ms)=>{const id=++serial;timers.set(id,{fn,ms,due:now+ms});return id;};
 globalThis.clearTimeout=id=>timers.delete(id);
 Object.defineProperty(globalThis,'performance',{configurable:true,value:{now:()=>now}});
 AbortSignal.timeout=ms=>({selectedTimeout:ms});
 const fetcher=async(path,options={})=>{signals.push({path,ms:options.signal?.selectedTimeout,method:options.method??'GET'});
  if(!options.method)return new Promise(()=>{});
  posts.push({path,...options});return{ok:true,json:async()=>JSON.parse(options.body).map(()=>true)};
 };
 const http=new ControlHttp({ordinaryLanes:1,sessionEpoch:'exact-current-session',onFailure:e=>failures.push(String(e)),streamFactory:()=>ws={bufferedAmount:0,sent:[],closed:false,send(body){this.sent.push(JSON.parse(body));},close(){this.closed=true;}},fetcher});
 return{http,posts,failures,signals,timers,get ws(){return ws;},async open(){http.start();assert.equal([...timers.values()].find(x=>x.ms===150).ms,150);ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();},
  async jump(to){now=to;for(let rounds=0;rounds<30;rounds++){const due=[...timers].filter(([,v])=>v.due<=now).sort((a,b)=>a[1].due-b[1].due||a[0]-b[0]);if(!due.length)break;for(const [id,t]of due)if(timers.delete(id))t.fn();await flush();}},
  receipt(id,offered=[true]){ws.onmessage({data:JSON.stringify({request_id:id,offered})});},
  fetcher,close(){http.close();globalThis.setTimeout=saved.setTimeout;globalThis.clearTimeout=saved.clearTimeout;Object.defineProperty(globalThis,'performance',saved.performance);AbortSignal.timeout=saved.timeout;}};
}
test('ordinary1000 budget does not reproduce original150 watchdog; action ACK is not an offer receipt',async()=>{
 const f=rig();try{await f.open();f.http.sendAction(presentation);await flush();
  assert.equal(original.watchdog_elapsed_ns,184700000);assert.equal(original.ack8_elapsed_ns,208200000);assert.equal(original.offer8_receipt_observed,false);
  assert.equal(original.client_native_join.length,8);assert.ok(original.client_native_join.every(x=>x.native.ack.accepted&&x.native.ack.reason==='presentation_applied'));
  assert.equal(original.client_native_join.filter(x=>!x.client_admitted).length,3);
  await f.jump(184.7);assert.equal(f.ws.closed,false);assert.equal(f.failures.length,0);assert.equal(f.http.snapshot().delivered,0);
  // No receipt8 timestamp was recorded. This later offer receipt is a controlled
  // scenario, never a claim that the original late action ACK confirms it.
  await f.jump(208.2);assert.equal(f.http.snapshot().delivered,0);f.receipt(1);assert.equal(f.http.snapshot().delivered,1);
 }finally{f.close();}
});
for(const arrival of [999,999.999])test('genuine ordered receipt before1000 remains exact: '+arrival,async()=>{
 const f=rig();try{await f.open();f.http.sendAction(presentation);await flush();await f.jump(arrival);assert.equal(f.ws.closed,false);
  assert.deepEqual(f.ws.sent[1].packets,original.failure.packets);f.receipt(1);assert.equal(f.http.snapshot().delivered,1);assert.equal(f.failures.length,0);
  await f.jump(1100);assert.equal(f.failures.length,0);
 }finally{f.close();}
});
test('at1000 unknown delivery fences once, rejects late receipt and never automatically rearms',async()=>{
 const f=rig();try{await f.open();f.http.sendAction(presentation);await flush();await f.jump(1000);
  assert.equal(f.ws.closed,true);assert.equal(f.failures.length,1);assert.equal(f.http.snapshot().delivered,0);
  f.receipt(1);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.sendAction(presentation),false);
  assert.equal(f.http.history.filter(x=>x.kind==='delivery-failure').length,1);
  await f.jump(1500);assert.equal(f.failures.length,1);assert.equal(f.ws.sent.length,2);
  assert.equal(f.http.sendAction(stop,true),true);await flush();assert.equal(f.posts[0].path,'/priority');
  assert.equal(f.posts[0].signal.selectedTimeout,150);assert.equal(f.http.snapshot().ordinaryTransport.failed,true);
 }finally{f.close();}
});
test('ordinary1000 receipt wait never gates newest input or changes its original bytes at200ms',async()=>{
 const f=rig();try{await f.open();f.http.sendAction(presentation);await flush();await f.jump(200);
  assert.equal(f.http.snapshot().delivered,0);assert.equal(f.http.sendAction(presentation),true);await flush();
  assert.equal(f.ws.sent.length,3);assert.deepEqual(f.ws.sent[2].packets,original.failure.packets);
  f.receipt(1);f.receipt(2);assert.equal(f.http.snapshot().delivered,2);
 }finally{f.close();}
});
test('ordinary1000 preserves8-offer/byte/FIFO bounds and independent150 Stop',async()=>{
 const f=rig();try{await f.open();for(let n=0;n<9;n++){assert.equal(f.http.sendAction(presentation),true);await flush();}
  assert.equal(f.http.snapshot().stream.pendingOffers,8);assert.equal(f.http.snapshot().pendingActions,1);assert.ok(f.http.snapshot().stream.pendingBytes<=65536);
  await f.jump(200);assert.equal(f.ws.closed,false);f.http.sendAction(stop,true);await flush();
  assert.equal(f.posts[0].signal.selectedTimeout,150);assert.equal(f.http.snapshot().delivered,1);
  await f.jump(1000);assert.equal(f.failures.length,1);assert.equal(f.http.history.filter(x=>x.kind==='delivery-failure').length,8);
  assert.equal(f.http.snapshot().pendingActions,1);assert.equal(f.http.snapshot().stream.pendingOffers,0);
 }finally{f.close();}
});
test('ordinary credit wait selects1000 without removing the original unsent action',async()=>{
 const f=rig();try{await f.open();f.ws.bufferedAmount=65536;f.http.sendAction(presentation);await flush();
  assert.equal(f.ws.sent.length,1);assert.equal(f.http.snapshot().pendingActions,1);
  assert.ok([...f.timers.values()].some(x=>x.ms===1000));await f.jump(999);assert.equal(f.ws.closed,false);
  await f.jump(1000);assert.equal(f.ws.closed,true);assert.equal(f.http.snapshot().pendingActions,1);assert.equal(f.http.snapshot().delivered,0);
 }finally{f.close();}
});
test('HTTP ordinary POST/poll select1000 while priority and clock confirmation remain150',async()=>{
 const f=rig();let h;try{
  h=new ControlHttp({ordinaryLanes:1,sessionEpoch:'exact-current-session',fetcher:f.fetcher});h.start();await flush();
  h.sendAction(presentation);h.sendAction(stop,true);await flush();
  const selected=(path,method)=>f.signals.find(x=>x.path===path&&x.method===method)?.ms;
  assert.equal(selected('/control','GET'),1000);assert.equal(selected('/control','POST'),1000);assert.equal(selected('/priority','POST'),150);
  await confirmClock({nonce:'original-nonce'},1n,'original-clock',()=>2n,{fetcher:f.fetcher,sessionEpoch:'exact-current-session'});
  assert.equal(selected('/clock-confirm','POST'),150);
 }finally{h?.close();f.close();}
});

test('stream startup still fails at150 and cannot rearm ordinary delivery',async()=>{
 const f=rig();try{f.http.start();f.ws.onopen();await flush();await f.jump(149);
  assert.equal(f.ws.closed,false);await f.jump(150);assert.equal(f.ws.closed,true);assert.equal(f.failures.length,1);
  assert.match(f.failures[0],/startup timeout/);assert.equal(f.http.sendAction(presentation),false);
  assert.equal(f.http.sendAction(stop,true),true);await flush();assert.equal(f.posts[0].path,'/priority');assert.equal(f.posts[0].signal.selectedTimeout,150);
 }finally{f.close();}
});
