import test from 'node:test';import assert from 'node:assert/strict';
import {ControlClient} from '../control-client.mjs';
import {ClockProof} from '../rgb-view.mjs';
import {decodeAction,writeJson} from '../control-wire.mjs';
const zero={position:[0,0,0],orientation:[0,0,0,1]};
const V13_Y_SOURCE_NS=2_957_900_000n,V13_Y_RECEIPT_NS=3_190_100_000n,V13_OWNER_ACK_NS=2_330_295_408_438_643n;
function pureEnableRig(){
 const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser-clock',robot_clock_epoch:'robot-clock',
  stamp:{session_epoch:'session-1',grab_generation:0,stop_generation:0,config_hash:'config-1',model_hash:'model-1',scene_revision:0,calibration_revision:0},
  grab_generations:[4,4],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],requires_enable:true};
 const actions=[],intents=[],client=new ControlClient(bootstrap,(bytes,priority)=>{actions.push({bytes,priority});return true;},bytes=>{intents.push(bytes);return true;});
 const input={focus:true,neutral:true,b:false,y:false,controllers:{left:{tracked:true,grip:false,pose:structuredClone(zero)},right:{tracked:true,grip:false,pose:structuredClone(zero)}}};
 const sample=(source_ns,{y=input.y,b=input.b}={})=>{
  input.y=y;input.b=b;client.sample({...input,source_ns:BigInt(source_ns)});
  return actions.splice(0).map(row=>decodeAction(row.bytes));
 };
 const proofAt=(received_ns,owner_ns=V13_OWNER_ACK_NS)=>new ClockProof({epoch:'robot-clock',localSent:String(received_ns),
  sourceReceived:String(owner_ns),sourceSent:String(owner_ns),localReceived:String(received_ns),lifetime:'10000000000',driftPpm:0});
 const ack=(action,overrides={})=>writeJson({version:1,kind:'action_ack',action_type:action.action_type,action_id:action.action_id,sequence:action.sequence,
  robot_id:action.robot_id,participant_id:action.participant_id,channel:action.channel,accepted:true,reason:'enable_acknowledged',
  ack_time_ns:V13_OWNER_ACK_NS,grab_generations:[4,4],anchor:null,observation_sequence:null,reference:null,reset_serial:null,
  session_epoch:action.session_epoch,grab_generation:0,stop_generation:action.stop_generation,config_hash:action.config_hash,
  model_hash:action.model_hash,scene_revision:action.scene_revision,calibration_revision:action.calibration_revision,...overrides});
 const freshY=()=>{
  sample(V13_Y_SOURCE_NS-1_000_000n,{y:false});
  return sample(V13_Y_SOURCE_NS,{y:true}).find(action=>action.action_type==='y'&&action.payload.pressed===true);
 };
 return {client,intents,input,sample,proofAt,ack,freshY};
}
test('Y ACK grace admits the current v13-age Enable ACK without arming motion',()=>{
 const h=pureEnableRig(),action=h.freshY(),received=V13_Y_RECEIPT_NS;
 assert.ok(action);assert.equal(action.source_time_ns,V13_Y_SOURCE_NS);assert.equal(received-action.source_time_ns,232_200_000n);
 assert.equal(h.client.receiveAck('simulator',h.ack(action),received,h.proofAt(received)),true);
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);
 assert.deepEqual(h.client.snapshot().granted,[]);assert.equal(h.client.authority('left',received),null);assert.equal(h.intents.length,0);
});

test('same-edge Y heartbeat does not supersede the exact pending Enable action',()=>{
 const h=pureEnableRig(),original=h.freshY(),newer=h.sample(V13_Y_SOURCE_NS+17_000_000n,{y:true})
  .find(action=>action.action_type==='y'&&action.payload.pressed===true);
 assert.ok(original&&newer);assert.ok(newer.sequence>original.sequence);
 assert.equal(h.client.receiveAck('simulator',h.ack(original),V13_Y_RECEIPT_NS,h.proofAt(V13_Y_RECEIPT_NS)),true);
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);
 assert.deepEqual(h.client.snapshot().granted,[]);assert.equal(h.intents.length,0);
});

test('newer acknowledged Y sequence supersedes the delayed older Enable ACK',()=>{
 const h=pureEnableRig(),original=h.freshY(),newer=h.sample(V13_Y_SOURCE_NS+17_000_000n,{y:true})
  .find(action=>action.action_type==='y'&&action.payload.pressed===true);
 const newerAt=V13_Y_SOURCE_NS+34_000_000n;
 assert.ok(original&&newer);assert.ok(newer.sequence>original.sequence);
 assert.equal(h.client.receiveAck('simulator',h.ack(newer,{reason:'y_enabled',ack_time_ns:V13_OWNER_ACK_NS+1n}),newerAt,
  h.proofAt(newerAt,V13_OWNER_ACK_NS+1n)),true);
 assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.client.receiveAck('simulator',h.ack(original),V13_Y_RECEIPT_NS,h.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(h.client.snapshot().enabled,false);
});

test('Y ACK grace is positive-Enable-only and rejects its 500ms boundary',()=>{
 const status=pureEnableRig(),statusAction=status.freshY();
 assert.equal(status.client.receiveAck('simulator',status.ack(statusAction,{reason:'y_enabled'}),V13_Y_RECEIPT_NS,status.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(status.client.snapshot().enabled,false);
 const exact=pureEnableRig(),exactAction=exact.freshY();
 assert.equal(exact.client.receiveAck('simulator',exact.ack(exactAction,{action_id:'different-action'}),V13_Y_RECEIPT_NS,exact.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(exact.client.receiveAck('simulator',exact.ack(exactAction,{sequence:exactAction.sequence+1}),V13_Y_RECEIPT_NS,exact.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(exact.client.receiveAck('simulator',exact.ack(exactAction),V13_Y_RECEIPT_NS,exact.proofAt(V13_Y_RECEIPT_NS)),true);
 const before500=pureEnableRig(),before500Action=before500.freshY(),justBefore=before500Action.source_time_ns+499_999_999n;
 assert.equal(before500.client.receiveAck('simulator',before500.ack(before500Action),justBefore,before500.proofAt(justBefore)),true);
 assert.equal(before500.client.snapshot().enabled,true);
 const late=pureEnableRig(),lateAction=late.freshY(),after500=lateAction.source_time_ns+500_000_000n;
 assert.equal(late.client.receiveAck('simulator',late.ack(lateAction),after500,late.proofAt(after500)),false);
 assert.equal(late.client.snapshot().enabled,false);
});

test('latched Enable survives its release while Stop and newer reset still supersede the ACK',()=>{
 const released=pureEnableRig(),releasedAction=released.freshY();
 released.sample(V13_Y_SOURCE_NS+50_000_000n,{y:false});
 assert.equal(released.client.receiveAck('simulator',released.ack(releasedAction),V13_Y_RECEIPT_NS,released.proofAt(V13_Y_RECEIPT_NS)),true);
 assert.equal(released.client.snapshot().enabled,true);assert.deepEqual(released.client.snapshot().granted,[]);

 const stopped=pureEnableRig(),stoppedAction=stopped.freshY();
 assert.ok(stopped.client.requestStop(V13_Y_SOURCE_NS+50_000_000n));
 assert.equal(stopped.client.receiveAck('simulator',stopped.ack(stoppedAction),V13_Y_RECEIPT_NS,stopped.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(stopped.client.snapshot().enabled,false);assert.equal(stopped.client.snapshot().stopped,true);

 const reset=pureEnableRig(),resetAction=reset.freshY(),resetActions=reset.sample(V13_Y_SOURCE_NS+17_000_000n,{y:true,b:true});
 const b=resetActions.find(action=>action.action_type==='b'&&action.payload.pressed===true);assert.ok(b);
 const resetAt=V13_Y_SOURCE_NS+34_000_000n,resetAck=reset.ack(b,{action_type:'b',reason:'reset_acknowledged',reset_serial:1,
  stop_generation:1,calibration_revision:1,ack_time_ns:V13_OWNER_ACK_NS+1n});
 assert.equal(reset.client.receiveAck('simulator',resetAck,resetAt,reset.proofAt(resetAt,V13_OWNER_ACK_NS+1n)),true);
 assert.equal(reset.client.snapshot().stopped,false);assert.equal(reset.client.snapshot().enabled,false);
 assert.equal(reset.client.receiveAck('simulator',reset.ack(resetAction),V13_Y_RECEIPT_NS,reset.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(reset.client.snapshot().enabled,false);
});

test('delayed Y Enable ACK cannot cross a newer session, config, model, or scene identity',()=>{
 for(const [field,value] of [['session_epoch','session-2'],['config_hash','config-2'],['model_hash','model-2'],['scene_revision',1]]){
  const h=pureEnableRig(),action=h.freshY();
  assert.equal(h.client.receiveAck('simulator',h.ack(action,{[field]:value}),V13_Y_RECEIPT_NS,h.proofAt(V13_Y_RECEIPT_NS)),false,field);
  assert.equal(h.client.snapshot().enabled,false,field);
 }
});



test('delayed Enable cannot cross a new Y press or an intervening focus/tracking loss',()=>{
 for(const loss of ['y','focus','left','right']){
  const h=pureEnableRig(),action=h.freshY();
  if(loss==='y'){h.sample(V13_Y_SOURCE_NS+20_000_000n,{y:false});h.sample(V13_Y_SOURCE_NS+40_000_000n,{y:true});}
  else if(loss==='focus'){h.input.focus=false;h.sample(V13_Y_SOURCE_NS+20_000_000n);h.input.focus=true;h.sample(V13_Y_SOURCE_NS+40_000_000n);}
  else {h.input.controllers[loss].tracked=false;h.sample(V13_Y_SOURCE_NS+20_000_000n);h.input.controllers[loss].tracked=true;h.sample(V13_Y_SOURCE_NS+40_000_000n);}
  assert.equal(h.client.receiveAck('simulator',h.ack(action),V13_Y_RECEIPT_NS,h.proofAt(V13_Y_RECEIPT_NS)),false,loss);
  assert.equal(h.client.snapshot().enabled,false,loss);
 }
});


test('a newer release ACK fences the earlier Enable ACK despite the same physical tap',()=>{
 const h=pureEnableRig(),original=h.freshY();
 const release=h.sample(V13_Y_SOURCE_NS+50_000_000n,{y:false}).find(a=>a.action_type==='y'&&a.payload.pressed===false);
 assert.ok(release);assert.ok(release.sequence>original.sequence);
 const at=V13_Y_SOURCE_NS+70_000_000n,remote=V13_OWNER_ACK_NS+1n;
 assert.equal(h.client.receiveAck('simulator',h.ack(release,{reason:'y_enabled',ack_time_ns:remote}),at,h.proofAt(at,remote)),true);
 assert.equal(h.client.receiveAck('simulator',h.ack(original),V13_Y_RECEIPT_NS,h.proofAt(V13_Y_RECEIPT_NS)),false);
 assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
});
