import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {decodeAction,encodeAction,decodeAck,encodeIntent,readJson,writeJson} from '../control-wire.mjs';
const fixtures=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const bytes=row=>new Uint8Array(Buffer.from(row.bytes_b64,'base64'));
for(const row of fixtures)test('native protocol and exact64bit timestamps: '+row.name,()=>{
 if(row.type==='action'){
  const action=decodeAction(bytes(row));assert.equal(String(action.source_time_ns),row.source_ns);
  const reread=decodeAction(encodeAction(action));assert.equal(reread.source_time_ns,action.source_time_ns);
  assert.equal(reread.action_id,action.action_id);assert.equal(reread.sequence,action.sequence);
 }else if(row.type==='ack'){
  const ack=decodeAck(bytes(row));assert.equal(String(ack.ack_time_ns),row.ack_ns);
  if(ack.accepted&&ack.action_type==='begin_grab')assert.deepEqual(ack.anchor.position,[.5,-.25,.4]);
 }else{
  const x=readJson(encodeIntent(readJson(bytes(row))));assert.equal(String(x.source_time_ns),row.source_ns);
 }
});
const valid=decodeAction(bytes(fixtures.find(x=>x.name==='grip')));
for(const [name,mutate] of Object.entries({
 'boolean sequence':x=>x.sequence=true,
 'float protocol version':x=>{},
 'future edge':x=>x.payload.edge_source_ns=x.source_time_ns+1n,
 'negative original time':x=>x.source_time_ns=-1n,
 'overflow original time':x=>x.source_time_ns=1n<<63n,
 'Unicode identity':x=>x.participant_id='opérator',
 'identity whitespace':x=>x.robot_id='robot one',
 'unknown field':x=>x.grant=true,
 'float edge generation':x=>x.payload.edge_generation=1.5,
 'inexact Number source':x=>x.source_time_ns=Number(x.source_time_ns),
 'missing physical edge':x=>delete x.payload.edge_source_ns,
 'wrong channel':x=>x.channel='global',
}))test('reject malformed action: '+name,()=>{
 const x=structuredClone(valid);mutate(x);
 if(name==='float protocol version'){
  const text=new TextDecoder().decode(writeJson(x)).replace('"version":1,','"version":1.0,');
  assert.throws(()=>decodeAction(new TextEncoder().encode(text)));
 }else assert.throws(()=>encodeAction(x));
});
test('duplicate JSON fields cannot override an authenticated identity',()=>{
 const original=new TextDecoder().decode(bytes(fixtures[0]));
 assert.throws(()=>decodeAction(new TextEncoder().encode(original.replace('"participant_id":"operator"','"participant_id":"operator","participant_id":"attacker"'))));
});
test('malformed Unicode escapes, excessive nesting and trailing data reject',()=>{
 for(const text of ['{"x":"\\uZZZZ"}','['.repeat(15)+'0'+']'.repeat(15),'{}{}','{"x":NaN}','{"x":01}'])
  assert.throws(()=>readJson(new TextEncoder().encode(text)));
});
test('ACK cannot mint a measured anchor for a rejected acquisition or a reset for wrong action',()=>{
 const row=fixtures.find(x=>x.name==='grab_acknowledged');
 for(const mutate of [x=>x.accepted=false,x=>x.reference=null,x=>x.observation_sequence=null,x=>x.reset_serial=3n]){
  const x=readJson(bytes(row));mutate(x);assert.throws(()=>decodeAck(writeJson(x)));
 }
});

test('v2 pose binding retains original64-bit source and legacy stays v1',()=>{
 const row=fixtures.find(x=>x.type==='intent'),old=readJson(bytes(row));
 const before=readJson(encodeIntent(old));assert.equal(before.version,1n);assert.equal(before.state_binding,undefined);
 const bound=readJson(encodeIntent({...old,state_binding:[0,1,2]}));assert.equal(bound.version,2n);
 assert.deepEqual(bound.state_binding,[0n,1n,2n]);assert.equal(bound.source_time_ns,before.source_time_ns);
 assert.deepEqual(bound.goal,before.goal);assert.deepEqual(bound.presented_frame,before.presented_frame);
});
for(const binding of[null,[],[0,1],[0,1,2,3],[true,1,0],[-1,1,0],[0,1.5,0]])test('reject malformed physical-state pose binding '+JSON.stringify(binding),()=>{
 const old=readJson(bytes(fixtures.find(x=>x.type==='intent')));assert.throws(()=>encodeIntent({...old,state_binding:binding}));
});
