import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';import vm from 'node:vm';
const source=fs.readFileSync(new URL('./qualification_browser.mjs',import.meta.url),'utf8');
const a=source.indexOf('async function terminalDrain('),b=source.indexOf('\nconst {chromium}',a);assert.ok(a>=0&&b>a);
const drain=vm.runInThisContext('('+source.slice(a,b)+'\n)');
function fixture({deliver=true,retire=true,valid=true,throwRequest=false}={}){
 let now=0,pending=1,accepted=0,rejected=0,requests=0,inflight=null,rows=[],received=[],sentInputs=1;
 const timer=setTimeout(()=>assert.fail('input timer continued'),10000);globalThis.qualification={stopped:false,timer};
 const http={requestReceipts:async()=>{
  if(throwRequest)throw Error('request failed');
  if(inflight!==null)return false;
  requests++;inflight={id:requests,due:now+125};rows.push({kind:'stream-submission',request_id:requests,packet_count:0});return true;
 }};globalThis.teleopCamera={http};
 const page={evaluate:async fn=>fn()};
 const observe=async()=>({state:{pending,counts:{sent:sentInputs,accepted,rejected,expired:3}},http:{rows:rows.splice(0)},http_transport:{requests,pendingActions:0,pendingPoses:0,stream:{pendingOffers:inflight===null?0:1}}});
 const wait=async ms=>{
  assert.equal(qualification.stopped,true);now+=ms;
  if(retire&&now>=75)pending=0;
  if(inflight&&now>=inflight.due){const request_id=inflight.id;inflight=null;
   if(deliver){accepted=1;received.push('original-ack-id');rows.push({kind:'ack-receipt',bytes:'original'});}
   rows.push({kind:'request-timing',path:'/control-stream',packet_count:0,request_id,valid_receipt:valid});
  }
 };
 return {page,observe,wait,get:()=>({now,pending,accepted,rejected,requests,inflight,received,sentInputs})};
}
function clean(){delete globalThis.qualification;delete globalThis.teleopCamera;}
test('expired or retired pending0 does not stop before original delayed receipt',async()=>{const f=fixture();try{const r=await drain(f.page,f.observe,f.wait,{now:()=>f.get().now});assert.equal(r.initialPending,1);assert.equal(r.last.state.pending,0);assert.equal(r.settled,true);assert.equal(r.confirmedReceiptRequest,true);assert.deepEqual(f.get().received,['original-ack-id']);assert.equal(f.get().sentInputs,1);assert.ok(f.get().now>=125);}finally{clean();}});
test('pending0 and completed empty response with withheld ACK stays incomplete',async()=>{const f=fixture({deliver:false});try{const r=await drain(f.page,f.observe,f.wait,{now:()=>f.get().now});assert.equal(r.last.state.pending,0);assert.equal(r.confirmedReceiptRequest,true);assert.equal(r.settled,false);assert.equal(r.attempts,40);assert.deepEqual(f.get().received,[]);assert.equal(f.get().sentInputs,1);}finally{clean();}});
test('invalid receipt response cannot confirm completion',async()=>{const f=fixture({valid:false});try{const r=await drain(f.page,f.observe,f.wait,{now:()=>f.get().now});assert.equal(r.confirmedReceiptRequest,false);assert.equal(r.attempts,40);assert.equal(f.get().sentInputs,1);}finally{clean();}});
test('thrown request is reported and no ACK fabricated',async()=>{const f=fixture({throwRequest:true});try{const r=await drain(f.page,f.observe,f.wait,{now:()=>f.get().now});assert.match(r.error,/request failed/);assert.equal(r.settled,false);assert.deepEqual(f.get().received,[]);}finally{clean();}});
test('missing transport baseline cannot be called complete',async()=>{const timer=setTimeout(()=>{},10000);globalThis.qualification={timer};globalThis.teleopCamera={http:{}};try{const r=await drain({evaluate:async f=>f()},async()=>({state:{pending:0},http_transport:{}}),async()=>{});assert.match(r.error,/baseline unavailable/);assert.equal(r.confirmedReceiptRequest,false);assert.equal(r.settled,false);}finally{clean();}});

test('WAN passive drain waits for initial backlog, then proves a new empty receipt',async()=>{
 const f=fixture();let elapsed=0;
 const wait=async ms=>{elapsed+=ms;await f.wait(ms);};
 const original=globalThis.teleopCamera.http.requestReceipts;
 globalThis.teleopCamera.http.requestReceipts=async()=>elapsed<600?false:original();
 try{const r=await drain(f.page,f.observe,wait,{now:()=>f.get().now});assert.equal(r.settled,true);assert.equal(r.confirmedReceiptRequest,true);assert.ok(elapsed>=725);assert.equal(f.get().sentInputs,1);}
 finally{clean();}
});
