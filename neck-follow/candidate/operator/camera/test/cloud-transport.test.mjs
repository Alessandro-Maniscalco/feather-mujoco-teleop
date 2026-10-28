import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
const fixture=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const original=fixture.find(x=>x.name==='grip').bytes_b64;
import {ControlHttp,consumeFrameStream} from '../control-http.mjs';
const pause=ms=>new Promise(r=>setTimeout(r,ms));
const flush=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};
function startup(timeout){
 const sockets=[],failures=[];
 const http=new ControlHttp({ordinaryLanes:1,streamStartupTimeoutMs:timeout,streamFactory:()=>{
  const ws={bufferedAmount:0,sent:[],closed:false,send(x){this.sent.push(x);},close(){this.closed=true;}};sockets.push(ws);return ws;
 },onFailure:e=>failures.push(e),fetcher:()=>new Promise(()=>{})});
 http.start();return {http,ws:sockets[0],failures};
}
test('120ms upgrade plus120ms ready requires explicit startup-only350;150 default fails closed',async()=>{
 for(const [timeout,success]of[[150,false],[350,true]]){
  const f=startup(timeout);try{
   await pause(120);f.ws.onopen();await pause(120);f.ws.onmessage({data:'{"ready":true}'});await flush();
   assert.equal(f.ws.closed,!success);assert.equal(f.http.snapshot().ordinaryTransport.failed,!success);
   assert.equal(f.ws.sent.length,1);assert.equal(f.http.snapshot().delivered,0);
   if(success){assert.equal(f.http.sendAction(Uint8Array.from(Buffer.from(original,'base64'))),true);await flush();
    const offer=JSON.parse(f.ws.sent[1]);assert.equal(offer.packets[0].bytes,original);assert.equal(f.http.snapshot().delivered,0);
    f.ws.onmessage({data:JSON.stringify({request_id:1,offered:[true]})});assert.equal(f.http.snapshot().delivered,1);}
  }finally{f.http.close();}
 }
});
test('350ms still bounds unknown startup and rejects arbitrary deadline policies',async()=>{
 const f=startup(350);try{await pause(375);assert.equal(f.ws.closed,true);assert.equal(f.http.snapshot().delivered,0);}finally{f.http.close();}
 assert.throws(()=>startup(500),/startup/);
});
function framed(...packets){return Uint8Array.from(packets.flatMap(p=>[p.length>>>24,p.length>>>16&255,p.length>>>8&255,p.length&255,...p]));}
function source(chunks){let cancel=0,releases=0;return {body:{getReader:()=>({read:async()=>chunks.length?{value:chunks.shift(),done:false}:{done:true},cancel:async()=>{cancel++;},releaseLock(){releases++;}})},counts:()=>[cancel,releases]};}
test('fragmented headers/coalesced originals preserve exact bytes; slow offers never overlap',async()=>{
 const raw=framed([1,2,3],[4,5]),f=source([raw.slice(0,1),raw.slice(1,6),raw.slice(6)]),out=[];let busy=0,peak=0;
 const result=await consumeFrameStream(f.body,async p=>{peak=Math.max(peak,++busy);await pause(2);out.push([...p]);busy--;});
 assert.deepEqual(out,[[1,2,3],[4,5]]);assert.equal(peak,1);assert.equal(result.offered,2);assert.deepEqual(f.counts(),[1,1]);
});
for(const [name,chunks]of[['zero',[new Uint8Array(4)]],['oversize',[Uint8Array.from([0,64,0,1])]],['partialheader',[Uint8Array.of(0)]],['partialpacket',[Uint8Array.of(0,0,0,3,1)]]])test(name+' framing rejects and releases reader',async()=>{
 const f=source(chunks);await assert.rejects(consumeFrameStream(f.body,()=>assert.fail('offer')),/Bounded|Truncated/);assert.deepEqual(f.counts(),[1,1]);
});
test('epoch retirement ignores late packets and cancels exactly once',async()=>{
 let current=true;const f=source([framed([1],[2])]),out=[];
 await consumeFrameStream(f.body,p=>{out.push([...p]);current=false;},{current:()=>current});
 assert.deepEqual(out,[[1]]);assert.deepEqual(f.counts(),[1,1]);
});
