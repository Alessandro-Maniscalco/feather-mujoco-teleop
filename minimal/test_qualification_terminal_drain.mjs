import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import {ControlHttp} from '../neck-follow/candidate/operator/camera/control-http.mjs';

// Execute the exact helper in the staged course, without launching it.
const candidate=fs.readFileSync(new URL('./qualification_browser.mjs',import.meta.url),'utf8');
const start=candidate.indexOf('async function terminalDrain('),end=candidate.indexOf('\nconst {chromium}',start);
assert.ok(start>=0&&end>start&&candidate.indexOf('async function terminalDrain(',start+1)<0);
const terminalDrain=vm.runInThisContext('('+candidate.slice(start,end)+'\n)');
const raw=fs.readFileSync(new URL('../neck-follow/candidate/tests/synthetic_stream_ack.json',import.meta.url)).subarray(0,-1);
const ack={sender:'simulator',bytes:raw.toString('base64')};
const flush=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};

async function fixture(deliver){
 const ws={bufferedAmount:0,sent:[],send(x){this.sent.push(JSON.parse(x));},close(){}};
 let pending=1,received=null,waits=0,snapshotCount=0,accepted=0;
 const http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws,
  onAck:(sender,bytes,time)=>{received={sender,bytes:Buffer.from(bytes),time};pending--;accepted++;return true;},
  fetcher:()=>new Promise(()=>{})});
 http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();
 assert.equal(http.sendAction(Uint8Array.from([1])),true);await flush();
 ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null,acks:[]})});await flush();
 const timer=setTimeout(()=>assert.fail('synthetic timer was not cancelled'),10000);
 globalThis.qualification={stopped:false,timer};globalThis.teleopCamera={http};
 const page={evaluate:async fn=>fn()};
 const observe=async()=>{snapshotCount++;const history=http.drainHistory(2048);return {state:{pending,stopped:true,counts:{sent:1,accepted,rejected:0}},history,http:history,http_transport:http.snapshot()};};
 const wait=async ms=>{assert.ok(ms===75||ms===250);assert.equal(globalThis.qualification.stopped,true);waits++;
  if(deliver&&waits===1){const last=ws.sent.at(-1);assert.deepEqual(last.packets,[]);
   ws.onmessage({data:JSON.stringify({request_id:last.request_id,offered:[],feedback:null,acks:[ack]})});await flush();}};
 return {http,ws,page,observe,wait,get:()=>({pending,received,waits,snapshotCount})};
}

for(const deliver of [true,false])test(`terminal receipt collection ${deliver?'preserves an actual ACK':'leaves withheld receipt unknown'}`,async()=>{
 const f=await fixture(deliver);try{
  const before=BigInt(Math.floor(performance.now()*1e6));
  const r=await terminalDrain(f.page,f.observe,f.wait);const after=BigInt(Math.floor(performance.now()*1e6));
  assert.equal(r.initialPending,1);assert.equal(f.ws.sent.length,3);assert.ok(f.ws.sent[0].headers);assert.deepEqual(f.ws.sent[2].packets,[]);
  assert.equal(f.http.snapshot().offered,1,'no further input was offered');
  if(deliver){assert.equal(r.attempts,1);assert.equal(r.last.state.pending,0);
   assert.deepEqual(f.get().received.bytes,raw);assert.ok(f.get().received.time>=before&&f.get().received.time<=after);
   const receipt=r.last.history.rows.find(x=>x.kind==='ack-receipt');assert.ok(receipt);assert.equal(receipt.bytes,ack.bytes);assert.equal(receipt.received_ns,String(f.get().received.time));
  }else{assert.equal(r.attempts,5);assert.equal(r.last.state.pending,1);assert.equal(f.get().received,null);}
 }finally{f.http.close();delete globalThis.qualification;delete globalThis.teleopCamera;}
});

test('exception after request is recorded and subsequent original ACK is drained',async()=>{
 const f=await fixture(true);let evaluations=0;
 const page={evaluate:async fn=>{const result=await fn();if(++evaluations===2)throw Error('receipt request unavailable');return result;}};
 try{const r=await terminalDrain(page,f.observe,f.wait);
  assert.equal(r.error,'Error: receipt request unavailable');assert.equal(r.attempts,1);
  assert.equal(r.last.state.pending,0);assert.equal(f.get().snapshotCount,2);
  assert.deepEqual(f.ws.sent.at(-1).packets,[]);assert.equal(f.http.snapshot().offered,1);
  assert.equal(r.last.history.rows.find(x=>x.kind==='ack-receipt').bytes,ack.bytes);
 }finally{f.http.close();delete globalThis.qualification;delete globalThis.teleopCamera;}
});

test('page shutdown failure is reported with no fabricated snapshot',async()=>{
 const r=await terminalDrain({evaluate:async()=>{throw Error('page gone');}},async()=>assert.fail('unexpected observation'),async()=>assert.fail('unexpected wait'));
 assert.equal(r.error,'Error: page gone');assert.equal(r.last,null);assert.equal(r.initialPending,null);assert.equal(r.attempts,0);
});

test('later observation failure retains the last actual snapshot',async()=>{
 const f=await fixture(false);let observations=0;
 const observe=async()=>{if(++observations===2)throw Error('observation failed');return f.observe();};
 try{const r=await terminalDrain(f.page,observe,f.wait);
  assert.equal(r.error,'Error: observation failed');assert.equal(r.initialPending,1);assert.equal(r.last.state.pending,1);
 }finally{f.http.close();delete globalThis.qualification;delete globalThis.teleopCamera;}
});

test('real ControlHttp records delayed raw ACK after pending is retired, without renewing admission',async()=>{
 const ws={bufferedAmount:0,sent:[],send(x){this.sent.push(JSON.parse(x));},close(){}};
 let pending=1,accepted=0,rejected=0,now=0,delivered=false;const timer=setTimeout(()=>assert.fail('source still active'),10000);
 const http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws,
  onAck:()=>{rejected++;return false;},fetcher:()=>new Promise(()=>{})});
 http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();
 assert.equal(http.sendAction(Uint8Array.from([1])),true);await flush();ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null,acks:[]})});await flush();
 globalThis.qualification={stopped:false,timer};globalThis.teleopCamera={http};
 let all=[];const observe=async()=>{const history=http.drainHistory(2048);all.push(...history.rows);return {state:{pending,counts:{sent:1,accepted,rejected}},http:history,http_transport:http.snapshot()};};
 const wait=async ms=>{now+=ms;if(now>=75)pending=0;if(now>=150&&!delivered){const request=ws.sent.find(x=>Array.isArray(x.packets)&&x.packets.length===0);assert.ok(request);ws.onmessage({data:JSON.stringify({request_id:request.request_id,offered:[],feedback:null,acks:[ack]})});delivered=true;await flush();}};
 try{const r=await terminalDrain({evaluate:async f=>f()},observe,wait);assert.equal(r.settled,true);assert.equal(r.confirmedReceiptRequest,true);assert.equal(r.last.state.pending,0);assert.equal(rejected,1);assert.equal(accepted,0);const original=all.find(x=>x.kind==='ack-receipt');assert.ok(original);assert.equal(original.bytes,ack.bytes);assert.equal(original.clientAdmitted,false);assert.equal(http.snapshot().offered,1);}
 finally{http.close();delete globalThis.qualification;delete globalThis.teleopCamera;}
});
