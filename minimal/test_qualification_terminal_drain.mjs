import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import {ControlHttp} from '../neck-follow/candidate/operator/camera/control-http.mjs';
const raw=fs.readFileSync(new URL('../neck-follow/candidate/tests/synthetic_stream_ack.json',import.meta.url)).subarray(0,-1);
const source=fs.readFileSync(new URL('./qualification_browser.mjs',import.meta.url),'utf8');
const start=source.indexOf('async function terminalDrain('),end=source.indexOf('\nconst {chromium}',start);
assert.ok(start>=0&&end>start);const drain=vm.runInThisContext('('+source.slice(start,end)+'\n)');
const flush=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};
async function run(delay,admit=true){
 let clock=0,pending=1,accepted=0,rejected=0,delivered=false,actions=0,all=[];
 const ws={bufferedAmount:0,sent:[],send(x){this.sent.push(JSON.parse(x));},close(){}};
 const http=new ControlHttp({ordinaryLanes:1,ackReturnPolicy:'ordered-stream-receipts-v1',streamFactory:()=>ws,onAck:()=>{pending--;admit?accepted++:rejected++;return admit;},fetcher:()=>new Promise(()=>{})});
 http.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();assert.equal(http.sendAction(Uint8Array.from([1])),true);await flush();
 ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:null,acks:[]})});await flush();
 const timer=setTimeout(()=>assert.fail('timer not stopped'),5000);globalThis.qualification={stopped:false,timer};globalThis.teleopCamera={http,acceptSample(){actions++;throw Error('unexpected input');}};
 const page={evaluate:async f=>f()};const observe=async()=>{const history=http.drainHistory(2048);all.push(...history.rows);return {state:{pending,stopped:true,counts:{sent:1,accepted,rejected}},http:history,http_transport:http.snapshot()};};
 const wait=async ms=>{assert.equal(globalThis.qualification.stopped,true);assert.ok(ms>0&&ms<=75);clock+=ms;if(clock>=delay&&!delivered){const req=ws.sent.find(x=>Array.isArray(x.packets)&&x.packets.length===0);assert.ok(req);ws.onmessage({data:JSON.stringify({request_id:req.request_id,offered:[],feedback:null,acks:[{sender:'simulator',bytes:raw.toString('base64')}]})});delivered=true;await flush();}};
 try {const result=await drain(page,observe,wait,{budgetMs:3000,now:()=>clock});return {result,clock,delivered,actions,all,offered:http.snapshot().offered,sent:ws.sent};}
 finally{http.close();delete globalThis.qualification;delete globalThis.teleopCamera;}
}
for(const ms of [280,900])test(`original ACK at ${ms}ms is collected within budget`,async()=>{const r=await run(ms);assert.equal(r.result.settled,true);assert.equal(r.result.confirmedReceiptRequest,true);assert.equal(r.result.last.state.pending,0);assert.ok(r.all.find(x=>x.kind==='ack-receipt'&&x.bytes===raw.toString('base64')));assert.equal(r.actions,0);assert.equal(r.offered,1);assert.ok(r.sent.filter(x=>Array.isArray(x.packets)).slice(1).every(x=>x.packets.length===0));});
test('unreceived ACK at deadline remains unsettled and unknown',async()=>{const r=await run(3100);assert.equal(r.clock,3000);assert.equal(r.delivered,false);assert.equal(r.result.settled,false);assert.equal(r.result.last.state.pending,1);assert.ok(!r.all.some(x=>x.kind==='ack-receipt'));assert.equal(r.actions,0);});
test('late rejected ACK records original receipt without granting authority',async()=>{const r=await run(900,false);assert.equal(r.result.settled,true);assert.equal(r.result.last.state.counts.rejected,1);assert.equal(r.result.last.state.counts.accepted,0);assert.equal(r.all.find(x=>x.kind==='ack-receipt').clientAdmitted,false);assert.equal(r.actions,0);});
test('only exact budget accepted and the stop is independent',async()=>{assert.doesNotMatch(source.slice(start,end),/sendAction|acceptSample|\.stop\(|source_ns|clock_proof/);await assert.rejects(drain(null,null,null,{budgetMs:2999}),/exact bounded/);});
test('initial observation past deadline never reports settled or confirmed',async()=>{
 let clock=0;globalThis.qualification={stopped:false,timer:setTimeout(()=>{},5000)};
 try{const r=await drain({evaluate:async f=>f()},async()=>{clock=3001;return {state:{pending:0,counts:{sent:0,accepted:0,rejected:0}},http:{rows:[]},http_transport:{requests:0,pendingActions:0,pendingPoses:0,stream:{pendingOffers:0}}};},async()=>assert.fail('unexpected wait'),{now:()=>clock});assert.match(r.error,/deadline exceeded/);assert.equal(r.settled,false);assert.equal(r.confirmedReceiptRequest,false);}
 finally{clearTimeout(globalThis.qualification.timer);delete globalThis.qualification;}
});


test('page shutdown failure reports no fabricated snapshot',async()=>{
 const r=await drain({evaluate:async()=>{throw Error('page gone');}},async()=>assert.fail('unexpected observation'),async()=>assert.fail('unexpected wait'));
 assert.match(r.error,/page gone/);assert.equal(r.last,null);assert.equal(r.initialPending,null);assert.equal(r.settled,false);
});
test('observation failure retains last original and cannot report closure',async()=>{
 let observed=0;globalThis.qualification={stopped:false,timer:setTimeout(()=>{},5000)};globalThis.teleopCamera={http:{requestReceipts:async()=>{}}};
 try{const r=await drain({evaluate:async f=>f()},async()=>{if(++observed===2)throw Error('observation failed');return {state:{pending:1,counts:{sent:1,accepted:0,rejected:0}},http:{rows:[]},http_transport:{requests:0,pendingActions:0,pendingPoses:0,stream:{pendingOffers:0}}};},async()=>{}, {now:()=>0});
  assert.match(r.error,/observation failed/);assert.equal(r.last.state.pending,1);assert.equal(r.settled,false);assert.equal(r.confirmedReceiptRequest,false);
 }finally{clearTimeout(globalThis.qualification.timer);delete globalThis.qualification;delete globalThis.teleopCamera;}
});
test('receipt-request error is retained without claiming an unobserved ACK',async()=>{
 globalThis.qualification={stopped:false,timer:setTimeout(()=>{},5000)};globalThis.teleopCamera={http:{requestReceipts:async()=>{throw Error('receipt unavailable');}}};let observations=0;
 try{const r=await drain({evaluate:async f=>f()},async()=>{observations++;return {state:{pending:1,counts:{sent:1,accepted:0,rejected:0}},http:{rows:[]},http_transport:{requests:0,pendingActions:0,pendingPoses:0,stream:{pendingOffers:0}}};},async()=>assert.fail('unexpected wait'),{now:()=>0});
  assert.match(r.error,/receipt unavailable/);assert.equal(observations,1);assert.equal(r.last.state.pending,1);assert.equal(r.confirmedReceiptRequest,false);
 }finally{clearTimeout(globalThis.qualification.timer);delete globalThis.qualification;delete globalThis.teleopCamera;}
});
