import test from 'node:test';import assert from 'node:assert/strict';
import {ControlClient} from '../control-client.mjs';import {ClockProof} from '../rgb-view.mjs';import {decodeAction,writeJson} from '../control-wire.mjs';
const t=1_000_000_000n,stamp={session_epoch:'s',grab_generation:0,stop_generation:2,config_hash:'c',model_hash:'m',scene_revision:0,calibration_revision:1};
const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:'robot',stamp,grab_generations:[2,3],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],requires_enable:true,feedback_schema:'operator-feedback-v3',stop_latched:true};
const proof=new ClockProof({epoch:'robot',localSent:String(t),sourceReceived:String(t),sourceSent:String(t),localReceived:String(t),lifetime:'1000000000',driftPpm:0});
const feedback=(c,at,seq)=>c.receiveFeedback('simulator',writeJson({schema:'operator-feedback-v3',robot_id:'sim',participant_id:'operator',stamp,grab_generations:[2,3],clock_epoch:'robot',original_ns:at,label:'Stopped',observation_sequence:seq,stationary:[true,true],lifecycle:{observed_ns:at,support_enabled:true,operator_enabled:false,phase:'enabled',operation_generation:1,reason:'stop'},reset_blockers:[]}),at,proof);
const input=(at,b)=>{const pose={position:[0,0,0],orientation:[0,0,0,1]};return {source_ns:at,focus:true,neutral:true,b,y:false,controllers:{left:{tracked:true,grip:false,pose},right:{tracked:true,grip:false,pose}}};};
const ack=(a,at,overrides={})=>writeJson({version:1,kind:'action_ack',action_type:a.action_type,action_id:a.action_id,sequence:a.sequence,robot_id:a.robot_id,participant_id:a.participant_id,channel:a.channel,accepted:true,reason:'b_state_applied',ack_time_ns:at,grab_generations:[2,3],anchor:null,observation_sequence:null,reference:null,reset_serial:null,session_epoch:a.session_epoch,grab_generation:0,stop_generation:a.stop_generation,config_hash:a.config_hash,model_hash:a.model_hash,scene_revision:a.scene_revision,calibration_revision:a.calibration_revision,...overrides});
function rig(){const sent=[];const c=new ControlClient(bootstrap,b=>{sent.push(decodeAction(b));return true;},()=>true);const sample=(at,b)=>{const n=sent.length;c.sample(input(at,b));return sent.slice(n).find(a=>a.action_type==='b'&&a.payload.pressed===b);};return {c,sent,sample};}
test('generation-neutral press requires exact action ACK and subsequent owner observation',()=>{
 const {c,sample}=rig();sample(t,false);const b=sample(t+1n,true);assert.ok(b);
 assert.equal(feedback(c,t+2n,1),true);assert.equal(c.resetBlockers(t+2n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(b,t+3n),t+3n,proof),true);
 assert.equal(feedback(c,t+3n,2),true);assert.equal(c.resetBlockers(t+3n,proof),null);
 assert.equal(feedback(c,t+4n,3),true);assert.deepEqual(c.resetBlockers(t+4n,proof),[]);
});
test('a rejected B edge still needs its matching owner ACK before later status',()=>{
 const {c,sample}=rig();sample(t,false);const b=sample(t+1n,true);
 assert.equal(feedback(c,t+2n,1),true);assert.equal(c.resetBlockers(t+2n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(b,t+3n,{accepted:false,reason:'b_edge_before_ready'}),t+3n,proof),false);
 assert.equal(feedback(c,t+4n,2),true);assert.deepEqual(c.resetBlockers(t+4n,proof),[]);assert.equal(c.snapshot().stopped,true);
});
test('B release supersedes the press; earlier ACK and repeated heartbeat cannot clear it',()=>{
 const {c,sample,sent}=rig();sample(t,false);const press=sample(t+1n,true);
 // Release may await the priority press receipt. Confirm press after release is acquired.
 c.sample(input(t+2n,false));assert.equal(c.receiveAck('simulator',ack(press,t+3n),t+3n,proof),true);
 assert.equal(feedback(c,t+4n,1),true);assert.equal(c.resetBlockers(t+4n,proof),null);
 const release=sample(t+5n,false);assert.ok(release);const repeated=sample(t+6n,false);assert.ok(repeated);
 assert.equal(c.receiveAck('simulator',ack(repeated,t+7n,{reason:'b_released'}),t+7n,proof),true);
 assert.equal(feedback(c,t+8n,2),true);assert.equal(c.resetBlockers(t+8n,proof),null);
 // A later-sequence heartbeat ACK supersedes the original action under existing ACK rules.
 assert.equal(c.receiveAck('simulator',ack(release,t+9n,{reason:'b_released'}),t+9n,proof),false);
 assert.equal(c.resetBlockers(t+9n,proof),null);assert.ok(sent.length);
});
test('accepted B release permits later report without a generation increment',()=>{
 const {c,sample}=rig();sample(t,false);const press=sample(t+1n,true);
 assert.equal(c.receiveAck('simulator',ack(press,t+2n),t+2n,proof),true);
 const release=sample(t+3n,false);assert.ok(release);
 assert.equal(feedback(c,t+4n,1),true);assert.equal(c.resetBlockers(t+4n,proof),null);
 assert.equal(c.receiveAck('simulator',ack(release,t+5n,{reason:'b_released'}),t+5n,proof),true);
 assert.equal(feedback(c,t+6n,2),true);assert.deepEqual(c.resetBlockers(t+6n,proof),[]);
});
test('mismatched, wrong session and expired B ACKs leave the report unavailable',()=>{
 for(const kind of ['mismatched','session','expired']){const {c,sample}=rig();sample(t,false);const b=sample(t+1n,true);
  const at=kind==='expired'?t+200_000_001n:t+2n;
  const overrides=kind==='mismatched'?{action_id:'other'}:kind==='session'?{session_epoch:'retired'}:{};
  assert.equal(c.receiveAck('simulator',ack(b,at,overrides),at,proof),false,kind);
  assert.equal(feedback(c,at+1n,1),true);assert.equal(c.resetBlockers(at+1n,proof),null,kind);
 }
});
