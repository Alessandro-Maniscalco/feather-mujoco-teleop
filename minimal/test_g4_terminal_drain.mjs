import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import {G4ActionEvidence,terminalEvidenceDrained} from './g4_ack_evidence.mjs';
import {ControlHttp} from '../neck-follow/candidate/operator/camera/control-http.mjs';

// Execute the exact terminal portion of the candidate browser without launching it.
const source=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');
const start=source.indexOf('  // Stop new source acquisitions before archiving the final ACK receipts.');
const end=source.indexOf("  await mark('end');",start);
assert.ok(start>=0&&end>start);const original=source.slice(start,end);
function setup({delay=2100,deliver=true,admitted=true,suffix=true,transportFailed=false}={}){
 let now=0,requests=0,inputOffers=1,receiptBytes=null,stoppedAt=null,cleared=false;
 const evidence=new G4ActionEvidence(), action={action_id:'edge-1',action_type:'tracking',channel:'left',sequence:1,source_time_ns:1n,payload:{pressed:true}};
 evidence.offer(action);
 const qualification={stopped:false,timer:7,closeRequestBases(){},closeRenderStages(){}};
 const http={requestReceipts:async(...args)=>{assert.equal(qualification.stopped,true,'source must stop before receipt collection');assert.deepEqual(args,[]);requests++;return true;}};
 const context={suffix,qualification,teleopCamera:{http},page:{evaluate:async fn=>fn()},clearTimeout:()=>{cleared=true},performance:{now:()=>now},sleep:async ms=>{assert.equal(qualification.stopped,true);now+=ms},terminalEvidenceDrained,actionEvidence:evidence};
 context.observe=async()=>{if(qualification.stopped&&stoppedAt===null)stoppedAt=now;if(deliver&&receiptBytes===null&&now>=delay){receiptBytes='original-ack-bytes';evidence.acknowledge({action_id:'edge-1',action_type:'tracking',channel:'left',sequence:1,accepted:true,ack_time_ns:2n},{client_admitted:admitted,received_ns:3});}return {http_transport:{pendingActions:0,pendingPoses:0,ordinaryTransport:{failed:transportFailed},stream:{pendingOffers:0,pendingBytes:0,bufferedBytes:0}}};};
 const run=vm.runInNewContext('(async()=>{'+original+'\n})',context);
 return {run,evidence,get:()=>({now,requests,inputOffers,receiptBytes,stoppedAt,cleared})};
}
test('suffix collects exact delayed original ACK after input stops',async()=>{const f=setup();await f.run();const x=f.get();assert.equal(x.receiptBytes,'original-ack-bytes');assert.ok(x.now>=2100&&x.now<3000);assert.equal(x.inputOffers,1);assert.equal(x.cleared,true);assert.ok(x.requests>0);assert.equal(f.evidence.counts.pending,0);});
test('withheld original ACK stays incomplete after 3000ms',async()=>{const f=setup({deliver:false});await assert.rejects(f.run(),/terminal_receipts_not_drained_within_3000ms/);assert.equal(f.get().now,3000);assert.equal(f.evidence.counts.pending,1);assert.equal(f.get().inputOffers,1);});
test('late non-admitted ACK is recorded but cannot create a fresh witness',async()=>{const f=setup({admitted:false});await f.run();assert.equal(f.get().receiptBytes,'original-ack-bytes');assert.equal(f.evidence.counts.pending,0);assert.deepEqual(f.evidence.stateAck('tracking','left',true),[]);});
test('transport failure remains incomplete even after original ACK',async()=>{const f=setup({transportFailed:true});await assert.rejects(f.run(),/terminal_receipts_not_drained_within_3000ms/);assert.equal(f.get().receiptBytes,'original-ack-bytes');});
test('ordinary full course collects delayed receipts within 3000ms',async()=>{const f=setup({suffix:false,delay:1500});await f.run();assert.ok(f.get().now>=1500);assert.equal(f.evidence.counts.pending,0);});

test('real c6 ControlHttp sends only empty receipts; delayed raw ACK cannot renew authority',async()=>{
 const ws={bufferedAmount:0,sent:[],send(x){this.sent.push(JSON.parse(x));},close(){}};
 const evidence=new G4ActionEvidence(),action={action_id:'raw-edge',action_type:'tracking',channel:'left',sequence:7,source_time_ns:1n,payload:{pressed:true}};evidence.offer(action);
 let seen=null,now=0,offered=0;const http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws,onAck:(sender,bytes,time)=>{seen=Buffer.from(bytes);const a=JSON.parse(seen.toString());evidence.acknowledge(a,{client_admitted:false,received_ns:time});return false;},fetcher:()=>new Promise(()=>{})});
 const flush=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();assert.equal(http.sendAction(Uint8Array.from([1])),true);offered++;await flush();ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null,acks:[]})});await flush();
 const raw=Buffer.from(JSON.stringify({action_id:'raw-edge',action_type:'tracking',channel:'left',sequence:7,accepted:true,ack_time_ns:2}));const qualification={stopped:false,timer:7,closeRequestBases(){},closeRenderStages(){}};
 const context={suffix:true,qualification,teleopCamera:{http},page:{evaluate:async fn=>fn()},clearTimeout:()=>{},performance:{now:()=>now},terminalEvidenceDrained,actionEvidence:evidence};
 context.observe=async()=>({http_transport:http.snapshot()});context.sleep=async ms=>{assert.equal(qualification.stopped,true);now+=ms;if(now>=2100&&!seen){const empty=ws.sent.find(x=>Array.isArray(x.packets)&&x.packets.length===0);assert.ok(empty);ws.onmessage({data:JSON.stringify({request_id:empty.request_id,offered:[],feedback:null,acks:[{sender:'simulator',bytes:raw.toString('base64')}]})});await flush();}};
 try{const run=vm.runInNewContext('(async()=>{'+original+'\n})',context);await run();assert.deepEqual(seen,raw);assert.equal(offered,1);assert.equal(http.snapshot().offered,1);assert.deepEqual(evidence.stateAck('tracking','left',true),[]);for(const m of ws.sent.filter(x=>Array.isArray(x.packets)).slice(1))assert.deepEqual(m.packets,[]);}finally{http.close();}
});
for (const delay of [280,900]) test(`full-course terminal ACK after ${delay} ms remains observable`,async()=>{
 const f=setup({suffix:false,delay});await f.run();assert.equal(f.evidence.counts.pending,0);assert.ok(f.get().now>=delay&&f.get().now<3000);assert.equal(f.get().inputOffers,1);
});
