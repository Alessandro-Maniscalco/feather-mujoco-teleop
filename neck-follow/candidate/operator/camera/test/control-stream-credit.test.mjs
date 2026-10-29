import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';import {createHash}from 'node:crypto';
import {ControlHttp}from '../control-http.mjs';import {readJson,writeJson}from '../control-wire.mjs';
const captured=JSON.parse(fs.readFileSync(new URL('./fixtures/control-stream-original183-188.json',import.meta.url)));
const baseline=fs.readFileSync(new URL('./fixtures/control-http-credit-before.txt',import.meta.url),'utf8');
assert.equal(createHash('sha256').update(baseline).digest('hex'),'37090b393cf7da96b467b1ac3c81075de6662d51a06d4634c38ca2dee9ba1473');
const {ControlHttp:Before}=await import('data:text/javascript;base64,'+Buffer.from(baseline.replaceAll("from './","from '"+new URL('../',import.meta.url).href)).toString('base64'));
const raw=p=>Uint8Array.from(Buffer.from(p.bytes,'base64'));
const flush=async()=>{for(let n=0;n<60;n++)await Promise.resolve();};
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
function fixture(Owner=ControlHttp){
 let ws;const failures=[],posts=[],last=new Map();
 const http=new Owner({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',sessionEpoch:'fixture-session',onFailure:e=>failures.push(String(e)),streamFactory:()=>ws={bufferedAmount:0,sent:[],closed:false,send(body){this.sent.push(JSON.parse(body));},close(){this.closed=true;}},fetcher:async(path,options={})=>{
  if(!options.method)return new Promise(()=>{});posts.push({path,...options});return{ok:true,json:async()=>JSON.parse(options.body).map(()=>true)};
 }});
 const open=async()=>{http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();return ws;};
 const receipt=(id,offered)=>ws.onmessage({data:JSON.stringify({request_id:id,offered})});
 const offer=async row=>{
  for(const p of row.packets){
   if(p.kind==='action')assert.equal(http.sendAction(raw(p)),true);
   else{
    const current=readJson(raw(p));
    for(const encoded of p.history??[]){const data=Uint8Array.from(Buffer.from(encoded,'base64')),wire=readJson(data);
     if(wire.sequence<current.sequence&&wire.sequence>(last.get(wire.channel)??-1n)){assert.equal(http.recordNumericalSample(data),true);last.set(wire.channel,wire.sequence);}}
    assert.equal(http.sendIntent(raw(p)),true);last.set(current.channel,current.sequence);
   }
  }await flush();
 };
 return{http,failures,posts,open,receipt,offer};
}
for(const [label,Owner]of[['original',Before],['repaired',ControlHttp]])test(label+' exact original183–188 reproduces byte credit pressure before deadline',async()=>{
 const f=fixture(Owner);try{
  const ws=await f.open();for(const row of captured.requests)await f.offer(row);
  assert.equal(ws.sent.length,6); // auth plus five bounded offers, sixth has no credit.
  for(let n=0;n<5;n++)assert.deepEqual(ws.sent[n+1].packets,captured.requests[n].packets);
  if(label==='original'){
   assert.equal(ws.closed,true);assert.match(f.failures[0],/capacity/);assert.equal(f.http.snapshot().delivered,0);
   assert.equal(f.http.history.filter(r=>r.kind==='delivery-failure').length,6);
  }else{
   assert.equal(ws.closed,false);assert.equal(f.failures.length,0);assert.equal(f.http.snapshot().stream.waitingForCredit,true);
   assert.equal(f.http.snapshot().pendingActions,2);assert.equal(f.http.snapshot().pendingPoses,2);
   assert.ok(f.http.snapshot().stream.pendingBytes<=65536);
   f.receipt(1,[true,true]);await flush();assert.equal(ws.sent.length,7);
   assert.deepEqual(ws.sent[6].packets,captured.requests[5].packets);assert.equal(ws.sent[6].request_id,6);
   for(let n=2;n<=6;n++)f.receipt(n,ws.sent[n].packets.map(()=>true));
   assert.equal(f.http.snapshot().delivered,captured.requests.reduce((n,r)=>n+r.packets.length,0));
   assert.equal(f.http.snapshot().pendingActions,0);assert.equal(f.http.snapshot().pendingPoses,0);assert.equal(f.failures.length,0);
  }
 }finally{f.http.close();}
});

test('credit wait keeps original FIFO actions and replaces unsent arm poses with newest originals',async()=>{
 const f=fixture();try{
  const ws=await f.open();for(const row of captured.requests)await f.offer(row);
  const newest=[];
  for(const p of captured.requests[5].packets.filter(p=>p.kind==='intent')){
   const wire=readJson(raw(p));wire.sequence+=1n;wire.source_time_ns+=1n;const data=writeJson(wire);newest.push(Buffer.from(data).toString('base64'));assert.equal(f.http.sendIntent(data),true);
  }
  f.receipt(1,[true,true]);await flush();const sent=ws.sent[6].packets;
  assert.deepEqual(sent.filter(p=>p.kind==='action'),captured.requests[5].packets.filter(p=>p.kind==='action'));
  assert.deepEqual(sent.filter(p=>p.kind==='intent').map(p=>p.bytes),newest);
  assert.equal(f.http.snapshot().poseReplacements,2);assert.equal(f.http.history.filter(r=>r.kind==='pose-replacement').length,2);
  assert.equal(f.http.history.filter(r=>r.kind==='offer-receipt').length,2);
 }finally{f.http.close();}
});

test('priority Stop passes during exact byte-credit wait and cannot make ordinary delivery confirmed',async()=>{
 const f=fixture();try{
  const ws=await f.open();for(const row of captured.requests)await f.offer(row);
  const rows=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url))),stop=Uint8Array.from(Buffer.from(rows.find(r=>r.name==='stop').bytes_b64,'base64'));
  assert.equal(f.http.sendAction(stop,true),true);await flush();assert.equal(f.posts.length,1);assert.equal(f.posts[0].path,'/priority');
  assert.equal(f.http.snapshot().delivered,1);assert.equal(ws.sent.length,6);assert.equal(ws.closed,false);
  f.http.close();assert.equal(f.http.retirement.unsent_actions.length,2);assert.equal(f.http.retirement.unsent_poses.length,2);
  assert.equal(f.http.history.filter(r=>r.kind==='delivery-failure').length,5);assert.equal(f.http.snapshot().delivered,1);
 }finally{f.http.close();}
});

test('a genuine1000ms receipt stall still fences once, retains unsent originals and never reconnects',async()=>{
 const f=fixture();try{
  const ws=await f.open();for(const row of captured.requests)await f.offer(row);await sleep(1020);
  assert.equal(ws.closed,true);assert.equal(f.http.snapshot().ordinaryTransport.failed,true);assert.equal(f.failures.length,1);
  assert.match(f.failures[0],/Unconfirmed control stream receipt/);assert.equal(f.http.snapshot().delivered,0);
  assert.equal(f.http.history.filter(r=>r.kind==='delivery-failure').length,5);assert.equal(f.http.snapshot().pendingActions,2);
  assert.equal(f.http.snapshot().stream.pendingOffers,0);assert.equal(f.http.snapshot().stream.pendingBytes,0);assert.equal(f.http.snapshot().stream.waitingForCredit,false);
 }finally{f.http.close();}
});

test('socket drain wakes bounded credit wait without a robot ACK or changed source time',async()=>{
 const f=fixture();try{
  const ws=await f.open();ws.bufferedAmount=65536;const p=captured.requests[5].packets.find(p=>p.kind==='action');assert.equal(f.http.sendAction(raw(p)),true);await flush();
  assert.equal(ws.sent.length,1);assert.equal(f.http.snapshot().pendingActions,1);assert.equal(f.http.snapshot().delivered,0);
  ws.bufferedAmount=0;await sleep(6);assert.equal(ws.sent.length,2);assert.deepEqual(ws.sent[1].packets,[p]);assert.equal(f.failures.length,0);
 }finally{f.http.close();}
});
