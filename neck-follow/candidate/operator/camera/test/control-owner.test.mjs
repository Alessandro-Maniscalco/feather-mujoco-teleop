import test from 'node:test';import assert from 'node:assert/strict';
import {sessionIdentity,compatibleSession,createControlOwner,controlTransportStatus} from '../control-owner.mjs';
import {ClockProof} from '../rgb-view.mjs';
import {CLIENT_BUNDLE,CLIENT_PROTOCOL} from '../client-build.mjs';
const session=()=>({viewOnly:false,expected:{model:'model',mount:'mount',profile:'profile'},client_bundle:CLIENT_BUNDLE,client_protocol:CLIENT_PROTOCOL,
 bootstrap:{robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',robot_clock_epoch:'robot-clock',clock_epoch:'browser-clock',
 stamp:{session_epoch:'session',config_hash:'config',model_hash:'model',grab_generation:0,stop_generation:0,scene_revision:0,calibration_revision:0},grab_generations:[0,0],
 rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],translation_gain:2}});

test('data reconnect permits only unchanged view, model, route, robot clock and selected client code',()=>{
 const previous=session(),next=session();next.bootstrap.stamp.session_epoch='new-session';next.bootstrap.clock_epoch='fresh-browser-clock';
 assert.equal(compatibleSession(next,previous),'new-session');
 for(const field of ['model','mount','profile']){const bad=structuredClone(next);bad.expected[field]='other';assert.throws(()=>compatibleSession(bad,previous));}
 for(const field of ['robot_id','participant_id','executor_participant_id','robot_clock_epoch']){const bad=structuredClone(next);bad.bootstrap[field]='other';assert.throws(()=>compatibleSession(bad,previous));}
 for(const field of ['config_hash','model_hash','scene_revision']){const bad=structuredClone(next);bad.bootstrap.stamp[field]='other';assert.throws(()=>compatibleSession(bad,previous));}
 for(const field of ['client_bundle','client_protocol']){const bad=structuredClone(next);bad[field]='old';assert.throws(()=>sessionIdentity(bad),/build\/schema/);}
 const preview=structuredClone(previous);preview.viewOnly=true;delete preview.bootstrap;
 assert.equal(sessionIdentity(preview),null);assert.throws(()=>compatibleSession(next,preview),/disarmed route/);
 assert.throws(()=>compatibleSession(preview,previous),/disarmed route/);
});

test('retired HTTP callbacks cannot admit an ACK or revoke the new owner',()=>{
 let current=true,proofReads=0,failures=0;
 const owner=createControlOwner(session(),{isCurrent:()=>current,proof:()=>{proofReads++;throw Error('must not read retired proof');},onFailure:()=>failures++});
 const before=owner.close();current=false;
 assert.equal(before.closed,false);assert.equal(owner.client.snapshot().closed,true);
 assert.equal(owner.http.onAck('simulator',new Uint8Array(),1n),false);
 assert.equal(owner.http.onFeedback('simulator',new Uint8Array(),1n),false);
 owner.http.onFailure(Error('old request failed'));assert.equal(proofReads,0);assert.equal(failures,0);
 assert.equal(owner.http.sendAction(new Uint8Array([1])),false);
});

test('local and robot Stop survive a fresh unused client without creating a wire event',()=>{
 for(const robotStop of [false,true]){
  const value=session();value.bootstrap.stop_latched=robotStop;
  const owner=createControlOwner(value,{isCurrent:()=>true,proof:()=>null,onFailure:()=>{},inheritStop:!robotStop});
  assert.equal(owner.client.snapshot().stopped,true);assert.equal(owner.http.snapshot().offered,0);
  assert.equal(owner.client.calibrated,false);assert.deepEqual(owner.client.snapshot().granted,[]);owner.close();
 }
 const bad=session();bad.bootstrap.stop_latched='true';assert.throws(()=>createControlOwner(bad,{isCurrent:()=>true,proof:()=>null,onFailure:()=>{}}),/Stop state/);
});

test('reconnect cannot silently change or remove the selected lifecycle feedback schema',()=>{
 const previous=session(),next=session();
 previous.bootstrap.feedback_schema=next.bootstrap.feedback_schema='operator-feedback-v2';
 next.bootstrap.stamp.session_epoch='new-v2-session';
 assert.equal(compatibleSession(next,previous),'new-v2-session');
 for(const schema of [undefined,'operator-feedback-v1','unknown']){
  const bad=structuredClone(next);
  if(schema===undefined)delete bad.bootstrap.feedback_schema;else bad.bootstrap.feedback_schema=schema;
  assert.throws(()=>compatibleSession(bad,previous),/disarmed route/);
 }
 const legacy=session(),explicit=session();explicit.bootstrap.feedback_schema='operator-feedback-v1';
 assert.equal(compatibleSession(explicit,legacy),'session');
});


test('ordinary transport is explicit and cannot change during session replacement',()=>{
 const old=session(),selected=session();selected.bootstrap.ordinary_transport_policy='ordered-websocket-v1';
 assert.throws(()=>compatibleSession(selected,old),/disarmed route/);
 assert.throws(()=>compatibleSession(old,selected),/disarmed route/);
 const next=structuredClone(selected);next.bootstrap.stamp.session_epoch='new';assert.equal(compatibleSession(next,selected),'new');
 const bad=session();bad.bootstrap.ordinary_transport_policy='unknown';
 assert.throws(()=>createControlOwner(bad,{isCurrent:()=>true,proof:()=>null,onFailure:()=>{}}),/transport policy/);
});


test('only the explicit bootstrap constructs the same-origin ordered stream',()=>{
 const original=globalThis.WebSocket,created=[];
 globalThis.WebSocket=class{
  constructor(url,protocol){created.push({url,protocol});this.bufferedAmount=0;}
  send(){throw Error('no input offered');}close(){}
 };
 try{
  for(const selected of [false,true]){
   const value=session();if(selected)value.bootstrap.ordinary_transport_policy='ordered-websocket-v1';
   const owner=createControlOwner(value,{isCurrent:()=>true,proof:()=>null,onFailure:e=>{throw e;},fetcher:()=>new Promise(()=>{})});
   owner.start();assert.equal(created.length,selected?1:0);assert.equal(owner.client.calibrated,false);assert.deepEqual(owner.client.snapshot().granted,[]);owner.close();
  }
  assert.equal(created[0].protocol,'teleop-control-v1');assert.match(created[0].url,/^ws:/);
 }finally{globalThis.WebSocket=original;}
});


test('terminal ordinary failure stays accurately scoped in HUD despite fresh Enabled feedback',()=>{
 for(const label of ['Ready','Active','Holding','Disabled']){
  assert.deepEqual(controlTransportStatus({},label,'normal'),{label,hint:'normal'});
  assert.deepEqual(controlTransportStatus({ordinaryTransport:{failed:true,reason:'peer closed'}},label,'normal'),
    {label:'Disconnected',hint:'Control link failed; restart operator session'});
 }
});


test('terminal control failure preserves authoritative Stop/braking/Fault labels and recovery hint',()=>{
 for(const label of ['Stopped','Stopping','Fault'])assert.deepEqual(controlTransportStatus({ordinaryTransport:{failed:true}},label,null),
  {label,hint:'Control link failed; restart operator session'});
});

test('startup and frame transport changes require fresh disarmed route installation',()=>{
 for(const [field,value]of[['stream_startup_timeout_ms',350],['frame_transport_policy','latest-packet-push-v1']]){
  const before=session(),after=session();after.bootstrap[field]=value;assert.throws(()=>compatibleSession(after,before));
  before.bootstrap[field]=value;assert.equal(compatibleSession(after,before),'session');
 }
});


test('collision recovery capability cannot change during a session replacement',()=>{
 const old=session(),next=session();next.bootstrap.collision_recovery_policy='held_y_simulation_v1';
 assert.throws(()=>compatibleSession(next,old),/disarmed route/);
 old.bootstrap.collision_recovery_policy='held_y_simulation_v1';assert.equal(compatibleSession(next,old),'session');
});

for(const polled of [false,true])test('WAN newer view proof cannot extend accepted feedback proof, polled='+polled,()=>{
 const value=session();value.bootstrap.latency_profile='wan-mujoco-v1';value.bootstrap.stream_startup_timeout_ms=2000;
 if(polled){
  value.bootstrap.browser_resume=true;
  value.bootstrap.preview_read_recovery='original_deadlines_v1';
 }else{
  value.bootstrap.ordinary_transport_policy='ordered-websocket-v1';
 }
 const p=new ClockProof({epoch:'robot-clock',localSent:'1900',sourceReceived:'1900',sourceSent:'1900',localReceived:'1900',lifetime:'1000000000',driftPpm:0});
 let failed=0,disarmed=0;
 const owner=createControlOwner(value,{isCurrent:()=>true,proof:()=>p,onFailure:()=>failed++});
 owner.client.snapshot=()=>({enabled:true,feedback:{original_ns:'1000',early_ns:'1000',late_ns:'1000',received_ns:'1100',proof_expires_ns:'2000'}});
 owner.client.status=()=> 'Active';owner.client.disconnect=()=>disarmed++;
 assert.equal(owner.checkAvailability(1999n),true);
 assert.equal(owner.checkAvailability(2001n),false);assert.equal(failed,1);assert.equal(disarmed,1);
 owner.close();
});
