import test from 'node:test';
import assert from 'node:assert/strict';
import {ControlClient} from '../control-client.mjs';
import {ClockProof} from '../rgb-view.mjs';
import {decodeAction,writeJson} from '../control-wire.mjs';
const t=1_000_000_000n;
const stamp={session_epoch:'s',grab_generation:0,stop_generation:2,config_hash:'c',model_hash:'m',scene_revision:0,calibration_revision:1};
const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:'robot',stamp,grab_generations:[2,3],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],requires_enable:true,feedback_schema:'operator-feedback-v3',stop_latched:true};
const proof=new ClockProof({epoch:'robot',localSent:String(t),sourceReceived:String(t),sourceSent:String(t),localReceived:String(t),lifetime:'1000000000',driftPpm:0});
const sample=(at,sequence,generation=2,observed=at)=>({schema:'operator-feedback-v3',robot_id:'sim',participant_id:'operator',stamp:{...stamp,stop_generation:generation},grab_generations:[2,3],clock_epoch:'robot',original_ns:at,label:'Stopped',observation_sequence:sequence,stationary:[true,true],lifecycle:{observed_ns:observed,support_enabled:true,operator_enabled:false,phase:'enabled',operation_generation:1,reason:'stop'},reset_blockers:[]});
const ack=(a,at,overrides={})=>writeJson({version:1,kind:'action_ack',action_type:a.action_type,action_id:a.action_id,sequence:a.sequence,robot_id:a.robot_id,participant_id:a.participant_id,channel:a.channel,accepted:true,reason:'stopped',ack_time_ns:at,grab_generations:[2,3],anchor:null,observation_sequence:null,reference:null,reset_serial:null,session_epoch:a.session_epoch,grab_generation:0,stop_generation:a.stop_generation+1,config_hash:a.config_hash,model_hash:a.model_hash,scene_revision:a.scene_revision,calibration_revision:a.calibration_revision,...overrides});
function rig(){const sent=[];const c=new ControlClient(bootstrap,b=>{sent.push(decodeAction(b));return true;},()=>true);return {c,sent};}
function feedback(c,at,seq,generation=2,observed=at){return c.receiveFeedback('simulator',writeJson(sample(at,seq,generation,observed)),at,proof);}
test('old generation report after local Stop remains unavailable until exact Stop ACK and later owner observation',()=>{
 const {c,sent}=rig();assert.equal(feedback(c,t,1),true);c.requestStop(t+1n);const stop=sent.at(-1);
 assert.equal(feedback(c,t+2n,2),true);assert.equal(c.resetBlockers(t+2n,proof),null);
 // Even a higher generation cannot establish this exact action was received.
 assert.equal(feedback(c,t+3n,3,3),true);assert.equal(c.resetBlockers(t+3n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(stop,t+4n),t+4n,proof),true);
 assert.equal(c.resetBlockers(t+4n,proof),null);
 assert.equal(feedback(c,t+5n,4,3,t+5n),true);assert.deepEqual(c.resetBlockers(t+5n,proof),[]);
});
test('a later local Stop cannot be cleared by the earlier ACK',()=>{
 const {c,sent}=rig();c.requestStop(t+1n);const first=sent.at(-1);c.requestStop(t+2n);const second=sent.at(-1);
 assert.equal(c.receiveAck('simulator',ack(first,t+3n),t+3n,proof),true);
 assert.equal(feedback(c,t+4n,1,3),true);assert.equal(c.resetBlockers(t+4n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(second,t+5n,{stop_generation:4}),t+5n,proof),true);
 assert.equal(feedback(c,t+6n,2,4),true);assert.deepEqual(c.resetBlockers(t+6n,proof),[]);
});
test('negative, mismatched and expired Stop ACKs do not confirm current report',()=>{
 for(const kind of ['negative','mismatched','expired']){const {c,sent}=rig();c.requestStop(t+1n);const a=sent.at(-1);
  const at=kind==='expired'?t+200_000_001n:t+2n;
  const overrides=kind==='negative'?{accepted:false,reason:'refused'}:kind==='mismatched'?{action_id:'other'}:{};
  assert.equal(c.receiveAck('simulator',ack(a,at,overrides),at,proof),false,kind);
  assert.equal(feedback(c,at+1n,1,3),true);assert.equal(c.resetBlockers(at+1n,proof),null,kind);
 }
});
test('newer envelope cannot substitute a pre-ACK owner observation',()=>{
 const {c,sent}=rig();c.requestStop(t+1n);const stop=sent.at(-1);
 assert.equal(c.receiveAck('simulator',ack(stop,t+4n),t+4n,proof),true);
 assert.equal(feedback(c,t+5n,1,3,t+3n),false);assert.equal(c.resetBlockers(t+5n,proof),null);
 assert.equal(feedback(c,t+4n,2,3,t+4n),true);assert.equal(c.resetBlockers(t+4n,proof),null);
 assert.equal(feedback(c,t+6n,3,3,t+6n),true);assert.deepEqual(c.resetBlockers(t+6n,proof),[]);
});
const input=(at,b)=>{const pose={position:[0,0,0],orientation:[0,0,0,1]};return {source_ns:at,focus:true,neutral:true,b,y:false,controllers:{left:{tracked:true,grip:false,pose},right:{tracked:true,grip:false,pose}}};};
test('B starting Stop requires its own positive newer-generation ACK',()=>{
 const sent=[];const c=new ControlClient({...bootstrap,stop_latched:false},b=>{sent.push(decodeAction(b));return true;},()=>true);
 c.sample(input(t,false));c.sample(input(t+1n,true));const b=sent.find(a=>a.action_type==='b'&&a.payload.pressed);
 assert.ok(b);assert.equal(feedback(c,t+2n,1,2),true);assert.equal(c.resetBlockers(t+2n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(b,t+3n),t+3n,proof),true);
 assert.equal(feedback(c,t+4n,2,3),true);assert.deepEqual(c.resetBlockers(t+4n,proof),[]);
});
test('B reset gesture while already stopped does not demand a new generation',()=>{
 const {c,sent}=rig();c.sample(input(t,false));c.sample(input(t+1n,true));const b=sent.find(a=>a.action_type==='b'&&a.payload.pressed);
 assert.equal(feedback(c,t+2n,1,2),true);assert.equal(c.resetBlockers(t+2n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(b,t+3n,{reason:'b_state_applied',stop_generation:2}),t+3n,proof),true);
 assert.equal(feedback(c,t+4n,2,2),true);assert.deepEqual(c.resetBlockers(t+4n,proof),[]);
});
