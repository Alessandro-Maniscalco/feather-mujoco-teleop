import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import{ControlHttp,ORDINARY_CONTROL_TIMEOUT_MS}from '../control-http.mjs';
import{ControlClient}from '../control-client.mjs';import{readJson,encodeIntent}from '../control-wire.mjs';import{createControlOwner,compatibleSession}from '../control-owner.mjs';import{CLIENT_BUNDLE,CLIENT_PROTOCOL}from '../client-build.mjs';
const path=new URL('../control-http.mjs',import.meta.url),source=fs.readFileSync(path,'utf8');
const {OrderedControlStream}=await import('data:text/javascript;base64,'+Buffer.from(source.replaceAll("from './","from '"+new URL('../',import.meta.url).href)+'\nexport {OrderedControlStream};').toString('base64'));
const flush=async()=>{for(let n=0;n<60;n++)await Promise.resolve();};
const packets=size=>{const p=[{kind:'action',bytes:''}],base=JSON.stringify({request_id:1,packets:p}).length;p[0].bytes='A'.repeat(size-base);return p;};
async function stream(budget){let ws;const errors=[],receipts=[],failed=[];
 const s=new OrderedControlStream(()=>ws={bufferedAmount:0,sent:[],send(b){this.sent.push(b);},close(){this.closed=true;}},{},e=>errors.push(e),()=>{},150,()=>{},false,budget);
 ws.onopen();ws.onmessage({data:'{"ready":true}'});await s.ready();
 return{s,ws,errors,receipts,failed,offer:async size=>s.offer(packets(size),(v,id)=>receipts.push([v,id]),(e,id)=>failed.push(id)),receipt:id=>ws.onmessage({data:JSON.stringify({request_id:id,offered:[true]})})};}
for(const budget of[65536,131072])for(const delta of[-1,0,1])test(`exact${budget} pending-body boundary ${delta}`,async()=>{
 const r=await stream(budget);try{const sizes=budget===65536?[32767,32669+delta]:[32767,32767,32767,32671+delta];for(const size of sizes)await r.offer(size);
 assert.equal(r.s.canOffer(packets(100)),delta<=0);if(delta<=0){await r.offer(100);assert.equal(r.s.snapshot().pendingBytes,budget+delta);assert.equal(r.s.canOffer(packets(100)),false);}else{await assert.rejects(r.offer(100),/capacity/);assert.equal(r.ws.closed,true);assert.equal(r.s.snapshot().pendingBytes,0);}
 }finally{r.s.close();}});
test('message32767 boundary and socket65536 boundary remain exact under131072',async()=>{
 for(const size of[32766,32767,32768]){const r=await stream(131072);try{if(size<=32767){assert.equal(r.s.canOffer(packets(size)),true);await r.offer(size);}else{assert.throws(()=>r.s.canOffer(packets(size)),/message/);await assert.rejects(r.offer(size),/capacity/);}}finally{r.s.close();}}
 for(const delta of[-1,0,1]){const r=await stream(131072);try{r.ws.bufferedAmount=65536-100+delta;assert.equal(r.s.canOffer(packets(100)),delta<=0);if(delta<=0)await r.offer(100);else await assert.rejects(r.offer(100),/capacity/);}finally{r.s.close();}}
});
test('eight credits, FIFO receipts and retirement preserve exact accounting at131072',async()=>{
 const r=await stream(131072);try{for(let n=0;n<8;n++)await r.offer(100);assert.equal(r.s.snapshot().pendingOffers,8);assert.equal(r.s.canOffer(packets(100)),false);r.receipt(1);assert.equal(r.s.snapshot().pendingBytes,700);assert.equal(r.s.canOffer(packets(100)),true);await r.offer(100);r.s.close();r.receipt(2);assert.deepEqual(r.receipts,[[[true],1]]);assert.deepEqual(r.failed,[2,3,4,5,6,7,8,9]);assert.equal(r.s.snapshot().pendingBytes,0);}finally{r.s.close();}
 const bad=await stream(131072);try{await bad.offer(100);bad.receipt(2);assert.equal(bad.ws.closed,true);assert.equal(bad.receipts.length,0);}finally{bad.s.close();}
});
test('receipt1000ms remains and130KiB unknown originals are retired without confirmation',async()=>{
 assert.equal(ORDINARY_CONTROL_TIMEOUT_MS,1000);const r=await stream(131072);try{for(let n=0;n<4;n++)await r.offer(32767);await new Promise(resolve=>setTimeout(resolve,1025));assert.equal(r.ws.closed,true);assert.equal(r.receipts.length,0);assert.equal(r.failed.length,4);assert.match(String(r.errors[0]),/receipt/);}finally{r.s.close();}
});
const boot=()=>({robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:'robot',stamp:{session_epoch:'s',config_hash:'c',model_hash:'m',scene_revision:0,calibration_revision:0,stop_generation:0,grab_generation:0},grab_generations:[0,0],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],pending_body_bytes:131072,ordinary_transport_policy:'ordered-websocket-v1',frame_transport_policy:'latest-packet-push-v1'});
const session=()=>({viewOnly:false,expected:{model:'m',mount:'mount',profile:'profile'},client_bundle:CLIENT_BUNDLE,client_protocol:CLIENT_PROTOCOL,bootstrap:boot()});
test('only explicit cloud bootstrap accepts131072 and session replacement cannot alter it',()=>{
 const b=boot(),c=new ControlClient(b,()=>true,()=>true);assert.deepEqual(c.snapshot().granted,[]);c.close();
 for(const value of[true,null,'131072',65536,131071,131073,262136])assert.throws(()=>new ControlClient({...b,pending_body_bytes:value},()=>true,()=>true),/budget/);
 for(const field of['ordinary_transport_policy','frame_transport_policy']){const bad=boot();delete bad[field];assert.throws(()=>new ControlClient(bad,()=>true,()=>true),/budget/);}
 const a=session(),next=session();next.bootstrap.stamp.session_epoch='next';assert.equal(compatibleSession(next,a),'next');delete next.bootstrap.pending_body_bytes;assert.throws(()=>compatibleSession(next,a),/disarmed/);assert.throws(()=>compatibleSession(a,next),/disarmed/);
 for(const value of[null,true,'131072',65536,131073])assert.throws(()=>new ControlHttp({pendingBodyBytes:value}),/budget/);assert.throws(()=>new ControlHttp({pendingBodyBytes:131072}),/budget/);
});
test('real control owner forwards cloud budget; default65536 stays; priorityStop is independent',async()=>{
 const old=globalThis.WebSocket;const fixtures=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url))),stop=Uint8Array.from(Buffer.from(fixtures.find(x=>x.name==='stop').bytes_b64,'base64'));
 for(const selected of[false,true]){let ws;const posts=[];globalThis.WebSocket=class{constructor(){this.bufferedAmount=0;this.sent=[];ws=this;}send(x){this.sent.push(JSON.parse(x));}close(){this.closed=true;}};
 const s=session();if(!selected)delete s.bootstrap.pending_body_bytes;
 const owner=createControlOwner(s,{isCurrent:()=>true,proof:()=>null,onFailure:()=>{},fetcher:async(path,o={})=>{if(!o.method)return new Promise(()=>{});posts.push({path,body:o.body});return{ok:true,json:async()=>JSON.parse(o.body).map(()=>true)};}});
 try{owner.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();for(let n=0;n<4;n++){for(let k=0;k<18;k++)owner.http.sendAction(new Uint8Array(1200).fill(n));await flush();}
 const offers=ws.sent.slice(1);assert.equal(offers.length,selected?4:2);assert.ok(owner.http.snapshot().stream.pendingBytes>=(selected?100000:50000));owner.http.sendAction(stop,true);await flush();assert.equal(posts[0].path,'/priority');assert.equal(owner.http.snapshot().delivered,1);owner.close();const failures=owner.http.history.filter(x=>x.kind==='delivery-failure');assert.equal(failures.length,offers.length);for(let n=1;n<=offers.length;n++)ws.onmessage({data:JSON.stringify({request_id:n,offered:offers[n-1].packets.map(()=>true)})});assert.equal(owner.http.snapshot().delivered,1);
 }finally{owner.close();}}
 globalThis.WebSocket=old;
});

test('selected128KiB keeps complete mixed FIFO batches and every1–3original history',async()=>{
 const rows=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url))),base=readJson(Uint8Array.from(Buffer.from(rows.find(x=>x.name==='intent').bytes_b64,'base64')));
 for(const count of[1,2,3]){let ws;const expected=new Map(),h=new ControlHttp({ordinaryLanes:1,pendingBodyBytes:131072,intentWindowPolicy:'original_browser_intent_window_v1',intentWirePolicy:'compact_original_history_v1',streamFactory:()=>ws={bufferedAmount:0,sent:[],send(s){this.sent.push(JSON.parse(s));},close(){}},fetcher:()=>new Promise(()=>{})});
 try{for(const side of['left','right']){const history=[];for(let n=0;n<count;n++){const raw=encodeIntent({...base,channel:side,sequence:base.sequence+BigInt(n),source_time_ns:base.source_time_ns+BigInt(n)});history.push(Buffer.from(raw).toString('base64'));assert.equal(h.sendIntent(raw),true);}expected.set(side,history);}
 for(let n=0;n<32;n++)assert.equal(h.sendAction(new Uint8Array(1200).fill(n)),true);h.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();const offers=ws.sent.slice(1),packets=offers.flatMap(r=>r.packets);assert.ok(offers.every(r=>r.packets.length<=20&&JSON.stringify(r).length<=32767));assert.deepEqual(packets.filter(p=>p.kind==='action').map(p=>Buffer.from(p.bytes,'base64')[0]),Array.from({length:32},(_,i)=>i));const intents=packets.filter(p=>p.kind==='intent');assert.equal(intents.length,2);for(const p of intents){const side=readJson(Uint8Array.from(Buffer.from(p.history.at(-1),'base64'))).channel;assert.deepEqual(p.history,expected.get(side));assert.equal(p.encoding,'compact_original_history_v1');assert.equal(p.bytes,undefined);}
 for(const r of offers)ws.onmessage({data:JSON.stringify({request_id:r.request_id,offered:r.packets.map(()=>true)})});assert.equal(h.snapshot().delivered,34);assert.equal(h.snapshot().pendingActions,0);assert.equal(h.snapshot().pendingPoses,0);assert.equal(h.snapshot().stream.pendingBytes,0);
 }finally{h.close();}}
});
