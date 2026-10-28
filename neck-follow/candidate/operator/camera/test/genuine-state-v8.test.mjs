import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlClient}from '../control-client.mjs';import {decodeAction}from '../control-wire.mjs';
const fixture=JSON.parse(fs.readFileSync(new URL('./fixtures/v8-genuine-state-samples.json',import.meta.url)));
const stateKinds=new Set(['tracking','grip','release','focus','neutral','b','y']);
function run(heartbeat){
 const emitted=[],intents=[],bootstrap={...fixture.bootstrap,state_heartbeat_ns:heartbeat};
 const c=new ControlClient(bootstrap,(raw,priority)=>{emitted.push({raw,priority,action:decodeAction(raw)});return true;},raw=>{intents.push(raw);return true;});
 for(const row of fixture.samples)c.sample({...structuredClone(row),source_ns:BigInt(row.source_ns)});
 return {client:c,emitted,intents};
}

test('selected existing zero interval publishes every exact genuine V8 acquisition without authority',()=>{
 const old=run('25000000'),current=run('0');try{
 const sources=fixture.samples.map(r=>BigInt(r.source_ns));assert.equal(new Set(sources.map(String)).size,sources.length);
 const rows=current.emitted.filter(r=>stateKinds.has(r.action.action_type));
 for(const source of sources){const at=rows.filter(r=>r.action.source_time_ns===source);assert.equal(at.length,8);assert.deepEqual(at.map(r=>r.action.action_type),['tracking','tracking','release','release','focus','neutral','b','y']);}
 assert.equal(rows.length,8*sources.length);assert.equal(current.intents.length,0);assert.equal(current.client.snapshot().enabled,false);assert.deepEqual(current.client.snapshot().granted,[]);
 assert.equal(old.emitted.some(r=>r.action.source_time_ns===1708800000n),false);
 assert.equal(current.emitted.filter(r=>r.action.source_time_ns===1708800000n).length,8);
 const last=sources.at(-1),snapshot=current.client.snapshot();assert.throws(()=>current.client.sample({...fixture.samples.at(-1),source_ns:last}));assert.deepEqual(current.client.snapshot(),snapshot);
 const metrics=x=>({samples:sources.length,messages:x.emitted.length,raw_bytes:x.emitted.reduce((n,r)=>n+r.raw.length,0),max_raw_bytes:Math.max(...x.emitted.map(r=>r.raw.length))});
 const before=metrics(old),after=metrics(current);assert.ok(after.messages>before.messages&&after.messages<=before.messages*2.5);assert.ok(after.max_raw_bytes<=1200);
 console.log('V8_TRAFFIC '+JSON.stringify({old25:before,everyGenuine:after,message_ratio:after.messages/before.messages,scope:'Exact production publication counts/bytes only; no unobserved delivery time, deadline pass or throughput claim'}));
 }finally{old.client.close();current.client.close();}
});

test('every-acquisition option preserves unchanged true-edge identity and immediate priority B',()=>{
 const current=run('0');try{
 for(const side of ['left','right']){
  const tracking=current.emitted.filter(r=>r.action.action_type==='tracking'&&r.action.channel===side);
  assert.equal(new Set(tracking.map(r=>String(r.action.payload.edge_generation))).size,1);assert.equal(new Set(tracking.map(r=>String(r.action.payload.edge_source_ns))).size,1);
  assert.ok(tracking.every((r,i)=>!i||r.action.sequence>tracking[i-1].action.sequence&&r.action.source_time_ns>tracking[i-1].action.source_time_ns));
 }
 const before=current.emitted.length,source=BigInt(fixture.samples.at(-1).source_ns)+17000000n;
 current.client.sample({...structuredClone(fixture.samples.at(-1)),source_ns:source,b:true});
 const stop=current.emitted.slice(before).find(r=>r.action.action_type==='b'&&r.action.payload.pressed===true);assert.ok(stop?.priority);assert.equal(stop.action.source_time_ns,source);assert.equal(stop.action.payload.edge_source_ns,source);assert.equal(current.client.snapshot().stopped,true);assert.deepEqual(current.client.snapshot().granted,[]);
 }finally{current.client.close();}
});
