import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlHttp}from '../control-http.mjs';import {readJson}from '../control-wire.mjs';
const captured=JSON.parse(fs.readFileSync(new URL('./fixtures/control-http-cw-queue-v1.json',import.meta.url)));
const fixture=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const raw=p=>Uint8Array.from(Buffer.from(p.bytes,'base64')),packet=name=>Uint8Array.from(Buffer.from(fixture.find(r=>r.name===name).bytes_b64,'base64'));
const response=x=>({ok:true,json:async()=>x}),flush=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};
const actions=id=>captured[id].packets.filter(p=>p.kind==='action'),poses=id=>captured[id].packets.filter(p=>p.kind==='intent');
const target=actions(574).find(p=>readJson(raw(p)).action_type==='body');
test('captured572/573 FIFO chronology delivers blocked CW input with both arm poses',async()=>{
 const pending=[],h=new ControlHttp({ordinaryLanes:1,intentWindowPolicy:'original_browser_intent_window_v1',fetcher:async(_path,o={})=>{
  if(!o.method)return await new Promise(()=>{});const packets=JSON.parse(o.body);let release;const wait=new Promise(r=>release=r);pending.push({packets,body:o.body,release});await wait;return response(packets.map(()=>true));
 }});
 const initial=[...actions(572),...actions(573).slice(0,6)],next=[...actions(573).slice(6),...actions(574).slice(0,4)];
 assert.equal(initial.length,20);assert.equal(next.length,12);assert.equal(readJson(raw(target)).source_time_ns,19835299999n);
 try{
  for(const p of initial)assert.equal(h.sendAction(raw(p)),true);for(const p of poses(572))h.sendIntent(raw(p));h.start();await flush();assert.equal(pending.length,1);
  for(const p of next)assert.equal(h.sendAction(raw(p)),true);for(const p of poses(573))h.sendIntent(raw(p));pending[0].release();await flush();assert.equal(pending.length,2);
  assert.equal(pending[0].packets.filter(p=>p.kind==='intent').length,2);assert.equal(pending[1].packets.filter(p=>p.kind==='intent').length,2);
  const offered=pending[1].packets.some(p=>p.bytes===target.bytes);assert.equal(offered,true);
  assert.equal(pending[0].packets.filter(p=>p.kind==='action').length,18);
  const sent=pending.flatMap(p=>p.packets).filter(p=>p.kind==='action').map(p=>p.bytes);assert.deepEqual(sent,[...initial,...next].slice(0,sent.length).map(p=>p.bytes));
  assert.ok(pending.every(p=>p.packets.length<=20&&Buffer.byteLength(p.body)<32768));assert.equal(h.snapshot().rejected,0);assert.equal(h.snapshot().offerLoss,0);
 }finally{h.close();for(const p of pending)p.release();await flush();}
});

test('R3 press/release, neutral rearm and ordinary action FIFO bytes all survive ordinary packet scheduling',async()=>{
 const sent=[],h=new ControlHttp({ordinaryLanes:1,fetcher:async(_path,o={})=>{if(!o.method)return await new Promise(()=>{});const p=JSON.parse(o.body);sent.push(...p);return response(p.map(()=>true));}});
 const base=readJson(raw(target)),raws=[];for(let n=0;n<32;n++){
  const controls={left_stick:n%4===0?[0,0]:[.7,0],right_stick:[0,-.8],l3:false,r3:n%4===2};
  const value={...base,sequence:BigInt(n+1),source_time_ns:base.source_time_ns+BigInt(n),payload:{...base.payload,controls}};
  raws.push(new TextEncoder().encode(JSON.stringify(value,(_k,v)=>typeof v==='bigint'?Number(v):v)));
 }
 try{
  for(const data of raws)h.sendAction(data);for(const p of poses(573))h.sendIntent(raw(p));h.start();await flush();await flush();
  assert.deepEqual(sent.filter(p=>p.kind==='action').map(p=>p.bytes),raws.map(b=>Buffer.from(b).toString('base64')));
  assert.equal(h.snapshot().delivered,34);assert.equal(h.snapshot().offerLoss,0);assert.equal(h.snapshot().rejected,0);
 }finally{h.close();await flush();}
});

test('Stop retains its independent sender while the ordinary request is blocked',async()=>{
 const pending=[],h=new ControlHttp({ordinaryLanes:1,fetcher:async(path,o={})=>{if(!o.method)return await new Promise(()=>{});const packets=JSON.parse(o.body);if(path==='/control')await new Promise(r=>pending.push(r));return response(packets.map(()=>true));}});
 try{for(let n=0;n<32;n++)h.sendAction(packet('grip'));for(const p of poses(573))h.sendIntent(raw(p));h.start();await flush();assert.equal(pending.length,1);h.sendAction(packet('stop'),true);await flush();assert.equal(h.snapshot().delivered,1);assert.equal(h.snapshot().pendingPoses,0);}
 finally{h.close();for(const r of pending)r();await flush();}
});
