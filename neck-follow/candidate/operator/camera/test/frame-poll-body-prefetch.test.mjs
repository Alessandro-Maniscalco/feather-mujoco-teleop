// Production lookahead transport only; synthetic bytes grant no decoded/display authority.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFile} from 'node:fs/promises';
import {createHash} from 'node:crypto';
const source=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const extract=s=>s.slice(s.indexOf('async function pixels() {'),s.indexOf('\nvoid clock();void pixels();void sessions();'));
const selected=extract(source),parentBytes=await readFile(new URL('./fixtures/frame-poll-body-parent-v1.txt',import.meta.url));
assert.equal(createHash('sha256').update(parentBytes).digest('hex'),'689a60805d447de7a282edf4cfc963ed128f5084c18971b250c5cc680f21f40f');
const parent=parentBytes.toString();
const policy='distinct_frame_long_poll40_lookahead1_v1',A='a'.repeat(64),B='b'.repeat(64),C='c'.repeat(64);
async function controlled(loop,{first=90,second=5,failure=null,fence=null,bytes=[57000,63000]}={}){
 let now=0,serial=0,done=false,owned=0,maxOwned=0,retainedBytes=0,maxBytes=0,disarms=0,disconnects=0;
 const queue=[],records=[],offers=[],reads=[],unhandled=[],allocated=new Set();
 const later=(delay,fn)=>queue.push({at:now+delay,fn});
 const state={closed:false,retireFrameTransport:()=>{},controlGeneration:0,sessionTransition:false,etag:A,
  session:{bootstrap:{frame_poll_policy:policy}},Uint8Array,AbortSignal,AbortController,
  nsNow:()=>String(Math.round(now*1e6)),recordFrameRequest:r=>{records.push({...r});release(r.request_id);owned--;},
  view:{disconnect(){disconnects++;}},disarm(){disarms++;},
  setTimeout(fn,ms){later(ms,()=>{if(serial>=3)state.closed=true;fn();});},recoverMedia:async()=>{state.decoder.closed=false;}};
 const release=n=>{if(allocated.delete(n))retainedBytes-=bytes[n-1];};
 state.decoder={closed:false,offer(body){const n=body[0];offers.push({id:n,at:now,bytes:body.length});release(n);if(failure==='offer')throw Error('offer refused');}};
 state.fetch=(url,{signal,headers})=>{
  assert.equal(url,'/frame');assert.equal(headers['X-Teleop-Frame-Wait-Ms'],'40');
  const n=++serial;assert.ok(n<=3,'bounded finite stimulus');maxOwned=Math.max(maxOwned,++owned);
  return new Promise((resolve,reject)=>{
   let read=false,aborted=false,bodyReject;
   signal.addEventListener('abort',()=>{aborted=true;release(n);bodyReject?.(Error('aborted body'));reject(Error('aborted headers'));},{once:true});
   later(1,()=>{
    if(aborted)return;
    if(n===3){resolve({status:304,headers:{get:()=>C},body:{async cancel(){}}});return;}
    resolve({status:200,headers:{get:()=>n===1?B:C},
     body:{async cancel(){release(n);}},
     arrayBuffer(){
      assert.equal(read,false,'one body read per ticket');read=true;reads.push({id:n,at:now});
      return new Promise((res,rej)=>{bodyReject=rej;later(n===1?first:second,()=>{
       if(aborted)return;
       if(failure===(n===1?'current':'future')){rej(Error('delayed body rejection'));return;}
       const body=new Uint8Array(bytes[n-1]);body.fill(n);
       allocated.add(n);retainedBytes+=body.length;maxBytes=Math.max(maxBytes,retainedBytes);res(body.buffer);
      });});
     }});
   });
  });
 };
 if(fence)later(20,()=>{
  if(fence==='generation')state.controlGeneration++;
  if(fence==='transition')state.sessionTransition=true;
  if(fence==='decoder')state.decoder.closed=true;
  if(fence==='shutdown')state.closed=true;
  if(fence==='transport')state.retireFrameTransport();
 });
 const onUnhandled=e=>unhandled.push(String(e));process.on('unhandledRejection',onUnhandled);
 try{
  const ctx=vm.createContext(state);new vm.Script(loop).runInContext(ctx);const execution=ctx.pixels().then(()=>done=true);
  for(let turn=0;!done&&turn<1000;turn++){
   for(let i=0;i<30;i++)await Promise.resolve();
   if(done)break;
   assert.ok(queue.length,'no model deadlock');queue.sort((a,b)=>a.at-b.at);const event=queue.shift();now=event.at;
   if(now>5000)throw Error('finite model timeout');
   event.fn();
   if(fence&&now>=20&&state.sessionTransition)state.closed=true;
  }
  await execution;await new Promise(r=>setImmediate(r));
 }finally{process.off('unhandledRejection',onUnhandled);}
 assert.equal(owned,0);assert.equal(retainedBytes,0);assert.ok(maxOwned<=2);assert.ok(maxBytes<=bytes[0]+bytes[1]);assert.deepEqual(unhandled,[]);
 assert.equal(new Set(reads.map(x=>x.id)).size,reads.length);
 assert.deepEqual(records.map(x=>x.request_id),records.map((_,i)=>i+1));
 return {reads,offers,records,maxOwned,maxBytes,disarms,disconnects,etag:state.etag};
}
test('frozen original postpones future read; selected overlaps exact57000/63000 byte ownership without out-of-order offer',async()=>{
 const old=await controlled(parent),next=await controlled(selected);
 assert.ok(old.reads[1].at>=90);assert.ok(next.reads[1].at<5);
 assert.deepEqual(next.offers.map(x=>x.id),[1,2]);
 assert.ok(next.offers.every(x=>x.at>=91));
 assert.equal(next.maxOwned,2);assert.equal(next.maxBytes,120000);
 assert.ok(BigInt(next.records[1].body_ns)<BigInt(next.records[0].body_ns));
 assert.equal(next.disarms,0);
 console.log(JSON.stringify({scope:'controlled production loop; not actual host FPS',old_read_ms:old.reads,new_read_ms:next.reads,max_transport_bytes:next.maxBytes}));
});
for(const sizes of [[1024,1400],[32768,32769],[57000,63000],[65536,65537]])test('bounded exact transport bodies '+sizes.join('/'),async()=>{
 const r=await controlled(selected,{bytes:sizes});assert.deepEqual(r.offers.map(x=>x.bytes),sizes);assert.equal(r.maxBytes,sizes[0]+sizes[1]);
});
for(const failure of ['current','future','offer'])test('early '+failure+' rejection is caught and reserved body drains without unhandled rejection',async()=>{
 const r=await controlled(selected,{failure});assert.equal(r.disarms,1);assert.equal(r.disconnects,1);assert.ok(r.records.some(x=>x.failed));
 if(failure==='current')assert.deepEqual(r.offers,[]);
 if(failure==='future')assert.deepEqual(r.offers.map(x=>x.id),[1]);
});
for(const fence of ['generation','transition','decoder','shutdown','transport'])test('prefetched body crossing '+fence+' cannot offer or update etag; retirement drains both tickets',async()=>{
 const r=await controlled(selected,{fence,second:100});assert.deepEqual(r.offers,[]);assert.equal(r.disarms,0);
 assert.ok(r.records.some(x=>x.discarded));assert.equal(r.etag,A);
 const generationRetired=['generation','transition','transport'].includes(fence);
 assert.ok(r.records.slice(0,2).every(x=>x.generation_current===!generationRetired));
});
