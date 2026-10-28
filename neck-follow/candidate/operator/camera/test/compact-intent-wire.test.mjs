import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlHttp}from '../control-http.mjs';import{compatibleSession}from '../control-owner.mjs';import{CLIENT_BUNDLE,CLIENT_PROTOCOL}from '../client-build.mjs';import{ControlClient}from '../control-client.mjs';import{readJson,encodeIntent}from '../control-wire.mjs';
const fixtures=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const original=name=>Uint8Array.from(Buffer.from(fixtures.find(r=>r.name===name).bytes_b64,'base64'));
const flush=async()=>{for(let n=0;n<60;n++)await Promise.resolve();};
function rig(compact=true){let ws;const posts=[],failures=[];
 const h=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',...(compact?{intentWirePolicy:'compact_original_history_v1'}:{}),streamFactory:()=>ws={bufferedAmount:0,sent:[],send(body){this.sent.push(JSON.parse(body));},close(){this.closed=true;}},onFailure:e=>failures.push(e),fetcher:async(path,o={})=>{if(!o.method)return new Promise(()=>{});posts.push({path,packets:JSON.parse(o.body)});return{ok:true,json:async()=>JSON.parse(o.body).map(()=>true)};}});
 return{h,posts,failures,open:async()=>{h.start();ws.onopen();ws.onmessage({data:'{"ready":true}'});await flush();return ws;},receipt:n=>ws.onmessage({data:JSON.stringify({request_id:n,offered:ws.sent[n].packets.map(()=>true)})})};}
for(const n of[1,2,3])test('compact carries all '+n+' originals once and exactly matches legacy newest/history',async()=>{
 const results=[];for(const compact of[false,true]){const r=rig(compact),a=readJson(original('intent')),expected=[];
 try{for(let k=0;k<n;k++){const raw=encodeIntent({...a,sequence:a.sequence+BigInt(k),source_time_ns:a.source_time_ns+BigInt(k)});expected.push(Buffer.from(raw).toString('base64'));assert.equal(r.h.sendIntent(raw),true);}
 const ws=await r.open(),p=ws.sent[1].packets[0];assert.deepEqual(p.history,expected);assert.equal(p.bytes,compact?undefined:expected.at(-1));assert.equal(p.encoding,compact?'compact_original_history_v1':undefined);r.receipt(1);assert.equal(r.h.snapshot().delivered,1);results.push(p);
 }finally{r.h.close();}}
 assert.ok(JSON.stringify(results[1]).length<JSON.stringify(results[0]).length);
});
test('compact exact1200B windows preserve20packet32KiB caps,FIFO action originals and independent Stop',async()=>{
 const r=rig(),a=readJson(original('intent'));try{
 for(const side of['left','right']){const w={...a,channel:side,sequence:100n,source_time_ns:1000000000n};for(const key of['clock_epoch','session_epoch','participant_id','config_hash','model_hash','robot_id'])while(encodeIntent(w).length<1200&&w[key].length<128)w[key]+='x';assert.equal(encodeIntent(w).length,1200);for(let k=0;k<3;k++)r.h.sendIntent(encodeIntent({...w,sequence:100n+BigInt(k),source_time_ns:1000000000n+BigInt(k)}));}
 for(let n=0;n<32;n++)assert.equal(r.h.sendAction(new Uint8Array(1200).fill(n)),true);const ws=await r.open();
 const offers=ws.sent.slice(1);assert.ok(offers.every(x=>x.packets.length<=20&&JSON.stringify(x).length<=32767));const ps=offers.flatMap(x=>x.packets);assert.equal(ps.filter(x=>x.kind==='intent').length,2);assert.ok(ps.filter(x=>x.kind==='intent').every(x=>!('bytes'in x)&&x.history.length===3&&x.history.every(y=>Buffer.from(y,'base64').length===1200)));assert.deepEqual(ps.filter(x=>x.kind==='action').map(x=>Buffer.from(x.bytes,'base64')[0]),Array.from({length:32},(_,i)=>i));
 assert.ok(r.h.snapshot().stream.pendingOffers<=8&&r.h.snapshot().stream.pendingBytes<=65536);r.h.sendAction(original('stop'),true);await flush();assert.equal(r.posts[0].path,'/priority');assert.equal(r.posts[0].packets[0].bytes,Buffer.from(original('stop')).toString('base64'));
 r.h.close();const pending=r.h.history.filter(x=>x.kind==='delivery-failure').flatMap(x=>x.packets);assert.deepEqual(pending,ps);for(let n=1;n<=offers.length;n++)r.receipt(n);assert.equal(r.h.snapshot().delivered,1);
 }finally{r.h.close();}
});
test('compact credit pressure preserves pending originals and waits under existing8credit64KiB limits',async()=>{
 const r=rig();try{const ws=await r.open();for(let n=0;n<9;n++){r.h.sendAction(original('grip'));await flush();}assert.equal(ws.sent.length,9);assert.equal(r.h.snapshot().stream.pendingOffers,8);assert.equal(r.h.snapshot().pendingActions,1);r.receipt(1);await flush();assert.equal(ws.sent.length,10);assert.equal(r.h.snapshot().stream.pendingOffers,8);assert.ok(r.h.snapshot().stream.pendingBytes<=65536);assert.equal(r.h.snapshot().pendingActions,0);}finally{r.h.close();}
});
test('compact policy needs explicit original-window ordered-stream capabilities',()=>{
 for(const x of[{intentWirePolicy:'unknown'},{intentWirePolicy:'compact_original_history_v1'},{intentWirePolicy:'compact_original_history_v1',intentWindowPolicy:'original_browser_intent_window_v1'}])assert.throws(()=>new ControlHttp(x),/policy/);
});

const bootstrap=()=>({robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:'robot',stamp:{session_epoch:'s',config_hash:'c',model_hash:'m',scene_revision:0,calibration_revision:0,stop_generation:0,grab_generation:0},grab_generations:[0,0],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],intent_window_policy:'original_browser_intent_window_v1',intent_wire_policy:'compact_original_history_v1',ordinary_transport_policy:'ordered-websocket-v1',frame_transport_policy:'latest-packet-push-v1'});
test('real ControlClient requires explicit cloud/window bootstrap and stays ungrabbed',()=>{
 const b=bootstrap(),client=new ControlClient(b,()=>true,()=>true);assert.deepEqual(client.snapshot().granted,[]);client.close();
 for(const field of ['intent_window_policy','ordinary_transport_policy','frame_transport_policy']){const x=bootstrap();delete x[field];assert.throws(()=>new ControlClient(x,()=>true,()=>true),/compact/);}
 const bad=bootstrap();bad.intent_wire_policy='unknown';assert.throws(()=>new ControlClient(bad,()=>true,()=>true),/compact/);
});
test('compact encoding cannot silently change or disappear on session replacement',()=>{
 const session=()=>({viewOnly:false,expected:{model:'m',mount:'mount',profile:'profile'},client_bundle:CLIENT_BUNDLE,client_protocol:CLIENT_PROTOCOL,bootstrap:bootstrap()});
 const old=session(),next=session();next.bootstrap.stamp.session_epoch='next';assert.equal(compatibleSession(next,old),'next');
 delete next.bootstrap.intent_wire_policy;assert.throws(()=>compatibleSession(next,old),/disarmed/);assert.throws(()=>compatibleSession(old,next),/disarmed/);
});
