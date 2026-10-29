import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlHttp}from '../control-http.mjs';
const raw=fs.readFileSync(new URL('../../../tests/synthetic_stream_ack.json',import.meta.url)).subarray(0,-1);
const ack={sender:'simulator',bytes:raw.toString('base64')};
const flush=async()=>{for(let n=0;n<40;n++)await Promise.resolve();};
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
const sameReceiptPath=new URL('./fixtures/g4-same-receipt-offer-ack.json',import.meta.url);
function optionalOriginal(path){try{return JSON.parse(fs.readFileSync(path));}catch(error){if(error.code==='ENOENT')return null;throw error;}}
const sameReceipt=optionalOriginal(sameReceiptPath);
const originalFeedback=optionalOriginal(new URL('./fixtures/availability-original-feedback.json',import.meta.url));
function fixture(options={}){
 const ws={bufferedAmount:0,sent:[],closed:false,send(x){this.sent.push(JSON.parse(x));},close(){this.closed=true;}};
 const received=[],failures=[],posts=[];
 let resolvePoll;const poll=new Promise(r=>resolvePoll=r);
 const http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws,onAck:(sender,bytes,time)=>{received.push([sender,Buffer.from(bytes),time]);return options.admit===true;},onFailure:e=>failures.push(String(e)),fetcher:(path,o={})=>{if(!o.method)return poll;posts.push(path);return Promise.resolve({ok:true,json:async()=>[true]});}});
 const open=async()=>{http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();};
 const offer=async()=>{http.sendAction(Uint8Array.from([1]));await flush();};
 const receipt=(acks=[ack],n=1)=>ws.onmessage({data:JSON.stringify({request_id:n,offered:[true],feedback:null,acks})});
 return {http,ws,received,failures,posts,open,offer,receipt,resolvePoll};
}

test('explicit receipt collection delivers final ACKs without publishing input',async()=>{
 const f=fixture();try{
  await f.open();
  assert.deepEqual(await Promise.all([f.http.requestReceipts(),f.http.requestReceipts()]),[true,false]);await flush();
  assert.deepEqual(f.ws.sent.at(-1),{request_id:1,packets:[]});
  assert.equal(await f.http.requestReceipts(),false);
  f.ws.onmessage({data:JSON.stringify({request_id:1,offered:[],feedback:null,acks:[ack]})});
  assert.deepEqual(f.received[0][1],raw);
  assert.equal(f.http.snapshot().offered,0);assert.equal(f.http.snapshot().delivered,0);
  assert.equal(f.http.snapshot().stream.pendingOffers,0);
  assert.equal(f.http.history.find(x=>x.kind==='request-timing').packet_count,0);
  f.http.close();assert.equal(await f.http.requestReceipts(),false);
 }finally{f.http.close();}
 const legacy=new ControlHttp({fetcher:()=>new Promise(()=>{})});
 try{assert.equal(await legacy.requestReceipts(),false);}finally{legacy.close();}
});

test('selected exact ACK is delivered once with actual receive time; negative admission stays negative',async()=>{
 const f=fixture();try{await f.open();await f.offer();const before=BigInt(Math.floor(performance.now()*1e6));f.receipt();
 assert.equal(f.received.length,1);assert.equal(f.received[0][0],'simulator');assert.deepEqual(f.received[0][1],raw);assert.ok(f.received[0][2]>=before);
 const row=f.http.history.find(r=>r.kind==='ack-receipt');assert.equal(row.path,'/control-stream');assert.equal(row.clientAdmitted,false);assert.equal(f.http.snapshot().delivered,1);
 f.receipt();assert.equal(f.received.length,1);assert.equal(f.ws.closed,true);
 }finally{f.http.close();}
});

test('same-message original offer receipt is recorded before its ACK callback or a history drain',{skip:sameReceipt===null?'original same-receipt fixture is private and absent':false},async()=>{
 const ws={bufferedAmount:0,sent:[],send(raw){this.sent.push(JSON.parse(raw));},close(){}};
 const drained=[],received=[];let http;
 http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws,
  onAck:(sender,bytes,time)=>{
   const history=http.drainHistory(2048);drained.push(history);
   assert.equal(history.counts.historyDropped,0);
   const offer=history.rows.find(row=>row.kind==='offer-receipt');
   assert.ok(offer,'validated same-message offer must precede the original ACK callback');
   assert.deepEqual(offer.packet,sameReceipt.packet);assert.equal(offer.accepted,true);
   received.push({sender,bytes:Buffer.from(bytes).toString('base64'),time});return true;
  },fetcher:()=>new Promise(()=>{})});
 try{
  http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();
  http.sendAction(Uint8Array.from(Buffer.from(sameReceipt.packet.bytes,'base64')));await flush();
  const before=BigInt(Math.floor(performance.now()*1e6));
  ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null,acks:[sameReceipt.ack]})});
  const after=BigInt(Math.floor(performance.now()*1e6));
  assert.equal(received.length,1);assert.equal(drained.length,1);
  assert.equal(received[0].sender,sameReceipt.ack.sender);assert.equal(received[0].bytes,sameReceipt.ack.bytes);
  assert.ok(received[0].time>=before&&received[0].time<=after,'actual ACK receive acquisition');
  const tail=http.drainHistory(2048);assert.equal(tail.start,drained[0].end);
  assert.equal(tail.rows[0].kind,'ack-receipt');assert.equal(tail.rows[0].clientAdmitted,true);
  assert.equal(tail.rows[0].received_ns,String(received[0].time));
  assert.equal(http.snapshot().stream.pendingOffers,0);assert.equal(http.snapshot().delivered,1);
 }finally{http.close();}
});

test('16 maximum originals fit bounded receipt and retain exact order',async()=>{
 const f=fixture({admit:true});try{await f.open();await f.offer();const acks=Array.from({length:16},(_,i)=>({sender:'"'.repeat(128),bytes:Buffer.alloc(1200,i).toString('base64')}));
 f.receipt(acks);assert.equal(f.ws.closed,false);assert.equal(f.received.length,16);assert.ok(f.received.every((r,i)=>r[1].length===1200&&r[1][0]===i));
 }finally{f.http.close();}
});

for(const mode of ['count','bytes','sender','shape','base64','order','size','missing'])test('refuse whole '+mode+' receipt before any ACK admission',async()=>{
 const f=fixture();try{await f.open();await f.offer();let acks=[ack,{...ack}];let n=1;
 if(mode==='count')acks=Array(17).fill(ack);
 if(mode==='bytes')acks[1].bytes=Buffer.alloc(1201).toString('base64');
 if(mode==='sender')acks[1].sender='bad\n';
 if(mode==='shape')acks[1].extra=true;
 if(mode==='base64')acks[1].bytes='!!!!';
 if(mode==='order')n=2;
 if(mode==='size')acks[1].bytes='a'.repeat(33000);
 if(mode==='missing')acks=undefined;
 if(mode==='missing')f.ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null})});else f.receipt(acks,n);assert.equal(f.ws.closed,true);assert.equal(f.received.length,0);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.failures.length,1);
 assert.equal(f.http.history.filter(row=>row.kind==='offer-receipt').length,0);
 }finally{f.http.close();}
});

test('HTTP poll cannot race selected ACK consumer and feedback poll remains independent',async()=>{
 const f=fixture();try{await f.open();f.resolvePoll({ok:true,json:async()=>({acks:[ack],feedback:null,failure:null})});await flush();
 assert.equal(f.received.length,0);assert.ok(f.failures.some(x=>x.includes('One selected stream ACK consumer')));
 await f.offer();f.receipt();assert.equal(f.received.length,1);
 }finally{f.http.close();}
});

test('timeout and retirement never admit late ACKs; independent priority Stop remains usable',async()=>{
 const f=fixture();try{await f.open();await f.offer();await sleep(1025);assert.equal(f.ws.closed,true);f.receipt();assert.equal(f.received.length,0);
 assert.equal(f.http.sendAction(Uint8Array.from([1]),true),true);await flush();assert.deepEqual(f.posts,['/priority']);assert.equal(f.http.snapshot().delivered,1);
 }finally{f.http.close();}
 const g=fixture();await g.open();await g.offer();g.http.close();g.receipt();assert.equal(g.received.length,0);
});

test('explicit selected route requires existing stream and rejects unknown policy',()=>{
 for(const options of [{ackReturnPolicy:'unknown',streamFactory:()=>({})},{ackReturnPolicy:'ordered-stream-receipts-v1'}])assert.throws(()=>new ControlHttp({ordinaryLanes:1,...options}),/Explicit stream ACK return policy/);
});


test('real control-owner wiring selects stream ACKs and fences route change and retirement',async()=>{
 const {createControlOwner,compatibleSession}=await import('../control-owner.mjs');
 const {CLIENT_BUNDLE,CLIENT_PROTOCOL}=await import('../client-build.mjs');
 const value={viewOnly:false,expected:{model:'model',mount:'mount',profile:'profile'},client_bundle:CLIENT_BUNDLE,client_protocol:CLIENT_PROTOCOL,
 bootstrap:{robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',robot_clock_epoch:'robot-clock',clock_epoch:'browser-clock',
 stamp:{session_epoch:'session',config_hash:'config',model_hash:'model',grab_generation:0,stop_generation:0,scene_revision:0,calibration_revision:0},grab_generations:[0,0],
 rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],ordinary_transport_policy:'ordered-websocket-v1',ack_return_policy:'ordered-stream-receipts-v1'}};
 const previous=structuredClone(value);delete previous.bootstrap.ack_return_policy;
 assert.throws(()=>compatibleSession(value,previous),/disarmed route/);assert.throws(()=>compatibleSession(previous,value),/disarmed route/);
 const next=structuredClone(value);next.bootstrap.stamp.session_epoch='next';assert.equal(compatibleSession(next,value),'next');
 const bad=structuredClone(value);bad.bootstrap.ack_return_policy='unknown';assert.throws(()=>createControlOwner(bad,{isCurrent:()=>true,proof:()=>null,onFailure:()=>{}}),/Explicit stream ACK/);
 let ws,proofReads=0;const original=globalThis.WebSocket;
 globalThis.WebSocket=class{bufferedAmount=0;sent=[];constructor(){ws=this;}send(raw){this.sent.push(JSON.parse(raw));}close(){}};
 const owner=createControlOwner(value,{isCurrent:()=>true,proof:()=>{proofReads++;return null;},onFailure:()=>{},fetcher:()=>new Promise(()=>{})});
 try{owner.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();owner.http.sendAction(Uint8Array.from([1]));await flush();
 ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null,acks:[ack]})});
 assert.equal(proofReads,1);assert.equal(owner.http.history.find(r=>r.kind==='ack-receipt').clientAdmitted,false);
 assert.deepEqual(owner.client.snapshot().granted,[]);owner.close();ws.onmessage({data:JSON.stringify({request_id:2,offered:[true],feedback:null,acks:[ack]})});assert.equal(proofReads,1);
 }finally{owner.close();globalThis.WebSocket=original;}
});


test('selected HTTP polling still returns exact independent native feedback while stream ACK is pending',{skip:originalFeedback===null?'original feedback fixture is private and absent':false},async()=>{
 const encoded=originalFeedback.feedback.at(-1).bytes,f=fixture();try{await f.open();await f.offer();
 f.resolvePoll({ok:true,json:async()=>({acks:[],feedback:encoded,failure:null})});await flush();
 const row=f.http.history.find(r=>r.kind==='feedback-receipt');assert.equal(row.path,'/control');assert.equal(row.bytes,encoded);assert.equal(f.received.length,0);assert.equal(f.http.snapshot().delivered,0);assert.equal(f.failures.length,0);
 f.receipt();assert.equal(f.received.length,1);
 }finally{f.http.close();}
});
