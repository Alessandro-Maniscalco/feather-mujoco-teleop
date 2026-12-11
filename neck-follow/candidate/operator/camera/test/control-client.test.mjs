import test from 'node:test';import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';import {createInterface} from 'node:readline/promises';
import {fileURLToPath} from 'node:url';
import {ControlClient} from '../control-client.mjs';
import {acquireXR} from '../xr-input.mjs';
import {readFile} from 'node:fs/promises';
import vm from 'node:vm';
import {CapturedStereo,ClockProof} from '../rgb-view.mjs';
import {decodeAction,decodeAck,readJson,writeJson} from '../control-wire.mjs';
const root=fileURLToPath(new URL('../../../',import.meta.url));
const zero={position:[0,0,0],orientation:[0,0,0,1]};
const near=(a,b)=>a.forEach((x,i)=>assert.ok(Math.abs(x-b[i])<1e-12,`${a} != ${b}`));

class Harness {
  async start(t,heartbeat=null,numericalSamples=null,requiresEnable=false,bodyControls=false,streaming=false,stateWitness=false,immediatePresentation=false,lifecycleFeedback=false,neckFollowing=false,recoveryGrab=false,latencyProfile=null,gripperControl=false){
    this.child=spawn(process.env.TELEOP_PYTHON??root+'.venv/bin/python',['-B',fileURLToPath(new URL('./native-authority.py',import.meta.url)),...(requiresEnable?['--enable-workflow']:[]),...(bodyControls?['--body-controls']:[]),...(bodyControls==='direct'?['--direct-sticks']:[]),...(streaming?['--streaming']:[]),...(lifecycleFeedback?['--lifecycle-feedback']:[]),...(recoveryGrab?['--recovery-grab']:[])],{stdio:['pipe','pipe','inherit']});
    this.lines=createInterface({input:this.child.stdout})[Symbol.asyncIterator]();
    t.after(async()=>{this.client?.close();this.child.stdin.end();await new Promise(resolve=>this.child.once('exit',resolve));});
    this.row=await this.rpc({kind:'snapshot'});this.now=BigInt(this.row.now);this.actions=[];this.intents=[];
    this.proof=new ClockProof({epoch:this.row.bootstrap.robot_clock_epoch,localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'100000000000',driftPpm:0});
    if(heartbeat!==null)this.row.bootstrap.state_heartbeat_ns=heartbeat;
    if(latencyProfile!==null)this.row.bootstrap.latency_profile=latencyProfile;
    if(gripperControl)this.row.bootstrap.gripper_control='i2rt-linear-4310-trigger-v1';
    if(numericalSamples){this.row.bootstrap.numerical_history_policy='acquired_grab_pose_samples_v2';
      this.row.bootstrap.intent_window_policy='original_browser_intent_window_v1';}
    if(streaming)this.row.bootstrap.input_authority_policy='acquired_input_frame_witness_v1';
    if(stateWitness)this.row.bootstrap.state_witness_policy='pose_true_edge_generations_v2';
    if(immediatePresentation)this.row.bootstrap.presentation_publication_policy=typeof immediatePresentation==='string'?immediatePresentation:'changed_frame_immediate_v2';
    if(neckFollowing)this.row.bootstrap.neck_following=true;
    if(lifecycleFeedback)this.row.bootstrap.collision_recovery_policy='held_y_simulation_v1';
    if(lifecycleFeedback==='v3')this.row.bootstrap.feedback_schema='operator-feedback-v3';
    if(recoveryGrab){this.row.bootstrap.collision_recovery_policy='held_y_grab_simulation_v2';this.row.bootstrap.selection_policy='direct_proximity_v1';}
    this.client=new ControlClient(this.row.bootstrap,(bytes,priority)=>{this.actions.push({bytes,priority});return true;},bytes=>{this.intents.push(readJson(bytes));return true;},
      numericalSamples?bytes=>{numericalSamples.push(readJson(bytes));return true;}:null);
    this.input={focus:true,neutral:true,b:false,controllers:{left:{tracked:true,grip:false,pose:structuredClone(zero)},right:{tracked:true,grip:false,pose:structuredClone(zero)}}};
    if(requiresEnable)this.input.y=false;
    if(bodyControls)for(const side of ['left','right'])Object.assign(this.input.controllers[side],{stick:[0,0],stick_pressed:false});
    return this;
  }
  async rpc(x){this.child.stdin.write(JSON.stringify(x)+'\n');const line=await this.lines.next();assert.equal(line.done,false);const result=JSON.parse(line.value);assert.equal(result.error,undefined);return result;}
  presentation(){
    const frame=new CapturedStereo(this.row.metadata,this.row.decoded,{model:'model',mount:'measured-camera',profile:'stereo-profile'});
    this.shown={reference:frame.capture().reference,presented_ns:this.now,valid_until_ns:this.now+100_000_000n};
    this.client.setPresentation(this.shown,frame,this.now,this.proof);return frame;
  }
  async dispatch({ack=true}={}){
    const outgoing=this.actions.splice(0),received=[];
    for(const p of outgoing){const row=await this.rpc({kind:'dispatch',bytes:Buffer.from(p.bytes).toString('base64')});
      if(row.ack){const bytes=new Uint8Array(Buffer.from(row.ack,'base64'));received.push({bytes,action:decodeAction(p.bytes),...row});
        if(ack){const accepted=this.client.receiveAck('simulator',bytes,this.now,this.proof);const action=decodeAction(p.bytes);if(accepted&&action.action_type==='y'&&action.payload.pressed)this.lastYLease=action.source_time_ns;}}}
    return received;
  }
  async step({ack=true,present=true,ns=17_000_000,registered}={}){
    this.row=await this.rpc({kind:'advance',ns});this.now=BigInt(this.row.now);
    if(present)this.presentation();this.client.sample({...this.input,source_ns:this.now},registered);return this.dispatch({ack});
  }
  async prepare(){
    await this.step();assert.ok(this.client.requestCalibrate(this.now));await this.dispatch();
    assert.equal(this.client.calibrated,true);await this.step();
    this.input.controllers.left.grip=true;await this.step();
  }
  async grab({ack=true}={}){
    const id=this.client.requestGrab('left',this.shown,[0,0,0],[1,0,0],this.now);assert.ok(id);
    const rows=await this.dispatch({ack});const row=rows.find(x=>x.action.action_id===id);
    assert.equal(decodeAck(row.bytes).accepted,true);return row;
  }
}
const rig=async t=>new Harness().start(t);

// The existing Python peer emits authentic v2 lifecycle bytes. These tests add
// only the v3 schema and a synthetic blocker list; that list is not a robot measurement.
async function f5Feedback(h){
  const x=readJson(new Uint8Array(Buffer.from((await h.rpc({kind:'feedback'})).raw,'base64')));
  x.schema='operator-feedback-v3';x.reset_blockers=['focus'];return writeJson(x);
}
for(const kind of ['b','stop'])test(`F5 late ${kind} Stop uses later owner evidence for diagnostics`,async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3',false,false,'wan-mujoco-v1');await h.step();
 let original;
 if(kind==='b'){
  h.input.b=true;h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();h.client.sample({...h.input,source_ns:h.now});
  original=h.actions.splice(0).find(x=>{const a=decodeAction(x.bytes);return a.action_type==='b'&&a.payload.pressed&&x.priority});assert.ok(original);
  h.input.b=false;h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();h.client.sample({...h.input,source_ns:h.now});h.actions=[];
 }else{h.client.requestStop(h.now);original=h.actions.splice(0).find(x=>decodeAction(x.bytes).action_type==='stop');assert.ok(original);}
 const source=decodeAction(original.bytes).source_time_ns;h.row=await h.rpc({kind:'advance',ns:600_000_000});h.now=BigInt(h.row.now);
 const reply=await h.rpc({kind:'dispatch',bytes:Buffer.from(original.bytes).toString('base64')});assert.equal(reply.stopped,true);
 const bytes=new Uint8Array(Buffer.from(reply.ack,'base64'));assert.equal(decodeAck(bytes).reason,'stopped');
 const wait=Number(source+(kind==='b'?1_000_000_001n:400_000_001n)-h.now);if(wait>0){h.row=await h.rpc({kind:'advance',ns:wait});h.now=BigInt(h.row.now);}
 assert.equal(h.client.receiveAck('simulator',bytes,h.now,h.proof),false,'expired original ACK remains rejected');
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 await h.step();h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 assert.deepEqual(h.client.resetBlockers(h.now,h.proof),['focus']);
 assert.equal(h.client.snapshot().stopped,true);assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
 h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();h.input.b=false;
 const reset=await h.step();assert.ok(reset.some(r=>decodeAck(r.bytes).reason==='reset_acknowledged'));assert.equal(h.client.snapshot().stopped,false);
 assert.equal(h.client.receiveAck('simulator',bytes,h.now,h.proof),false,'old Stop ACK cannot cross reset');
 if(kind==='stop'){
  // Deliver a separate original Stop without invoking this client's requestStop.
  const action=decodeAction(original.bytes),stamp=h.client.snapshot().stamp;
  const external={...action,...stamp,action_id:'owner-initiated-stop-after-reset',sequence:action.sequence+1,source_time_ns:h.now};
  const later=await h.rpc({kind:'dispatch',bytes:Buffer.from(writeJson(external)).toString('base64')});
  assert.equal(later.stopped,true);assert.equal(h.client.snapshot().stopped,false);
  h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
  assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
  assert.equal(h.client.snapshot().stopped,true);assert.deepEqual(h.client.resetBlockers(h.now,h.proof),['focus']);
 }
});

test('F5 completed reset retires the old wait before a later owner-originated Stop',async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3');await h.step();
 h.client.requestStop(h.now);const first=(await h.dispatch({ack:false})).find(x=>x.action.action_type==='stop');assert.ok(first);
 h.row=await h.rpc({kind:'advance',ns:201_000_000});h.now=BigInt(h.row.now);assert.equal(h.client.receiveAck('simulator',first.bytes,h.now,h.proof),false);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 await h.step();h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();h.input.b=false;
 const reset=await h.step();assert.ok(reset.some(r=>decodeAck(r.bytes).reason==='reset_acknowledged'));assert.equal(h.client.snapshot().stopped,false);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 // Synthetic later owner lifecycle; it supplies no actual Stop-delivery claim.
 const later=readJson(await f5Feedback(h));later.label='Stopped';later.stamp.stop_generation+=1n;
 later.grab_generations=later.grab_generations.map(v=>v+1n);later.lifecycle.reason='owner_stop';
 assert.equal(h.client.receiveFeedback('simulator',writeJson(later),h.now,h.proof),true);
 assert.equal(h.client.snapshot().stopped,true);assert.deepEqual(h.client.resetBlockers(h.now,h.proof),['focus']);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);assert.deepEqual(h.client.snapshot().granted,[]);
});

test('F5 redundant Stop while already stopped does not hide fresh diagnostics',async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3');await h.step();
 h.client.requestStop(h.now);await h.dispatch();assert.equal(h.client.snapshot().stopped,true);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.client.requestStop(h.now);h.actions=[];
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 assert.deepEqual(h.client.resetBlockers(h.now,h.proof),['focus']);assert.equal(h.client.snapshot().stopped,true);
});

test('F5 redundant Stop preserves the still-unresolved first Stop marker',async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3');await h.step();
 h.client.requestStop(h.now);const first=(await h.dispatch({ack:false})).find(x=>x.action.action_type==='stop');assert.ok(first);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.client.requestStop(h.now);h.actions=[];
 assert.equal(h.client.receiveAck('simulator',first.bytes,h.now,h.proof),true,'original ACK stays matchable');
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 assert.deepEqual(h.client.resetBlockers(h.now,h.proof),['focus']);assert.equal(h.client.snapshot().stopped,true);
});

test('F5 fresh Stop feedback cannot replace the exact pending B-release ACK',async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3');await h.step();
 h.input.b=true;await h.step();h.input.b=false;
 const rows=await h.step({ack:false}),release=rows.find(x=>x.action.action_type==='b'&&!x.action.payload.pressed);assert.ok(release,rows.map(x=>[x.action.action_type,decodeAck(x.bytes).reason]));
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 assert.equal(h.client.resetBlockers(h.now,h.proof),null,'feedback must not invent the B release ACK');
 assert.equal(h.client.receiveAck('simulator',release.bytes,h.now,h.proof),true);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 assert.deepEqual(h.client.resetBlockers(h.now,h.proof),['focus']);assert.equal(h.client.snapshot().stopped,true);
});

test('F5 reset ACK does not erase a newer pending B edge',async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3');await h.step();
 h.client.requestStop(h.now);await h.dispatch();h.input.b=false;await h.step();
 h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();h.input.b=false;
 const resetRows=await h.step({ack:false}),reset=resetRows.find(x=>decodeAck(x.bytes).reason==='reset_acknowledged');assert.ok(reset);
 h.input.b=true;await h.step({ack:false});
 assert.equal(h.client.receiveAck('simulator',reset.bytes,h.now,h.proof),true);
 assert.equal(h.client.snapshot().stopped,true,'new B must dominate before any newer owner feedback');
 assert.equal(h.client.resuming,false);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await f5Feedback(h),h.now,h.proof),true);
 assert.equal(h.client.snapshot().stopped,true);assert.equal(h.client.resetBlockers(h.now,h.proof),null);
});

for(const newer of ['explicit Stop at the same source time','unchanged released-B heartbeat'])
test('F5 delayed reset ACK with '+newer,async t=>{
 const h=await new Harness().start(t,'50000000',null,true,false,false,false,false,'v3');await h.step();
 h.client.requestStop(h.now);await h.dispatch();await h.step();
 h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();
 h.input.b=false;
 const reset=(await h.step({ack:false})).find(x=>decodeAck(x.bytes).reason==='reset_acknowledged');
 assert.ok(reset);
 const stop=newer.startsWith('explicit');
 if(stop){
  assert.ok(h.client.requestStop(reset.action.source_time_ns));
 }else{
  const rows=await h.step({ack:false,ns:51_000_000});
  assert.ok(rows.some(r=>r.action.action_type==='b'&&!r.action.payload.pressed&&
    r.action.payload.edge_generation===reset.action.payload.edge_generation));
 }
 assert.equal(h.client.receiveAck('simulator',reset.bytes,h.now,h.proof),true);
 assert.equal(h.client.snapshot().stopped,stop);
 assert.equal(h.client.resuming,!stop);
});

function f5Synthetic(){
 const at=1_000_000_000n,stamp={session_epoch:'f5-session',grab_generation:0,stop_generation:0,config_hash:'config',model_hash:'model',scene_revision:0,calibration_revision:0};
 const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:'robot',stamp,grab_generations:[0,0],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],requires_enable:true,feedback_schema:'operator-feedback-v3'};
 const proof=new ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'10000000000',driftPpm:0});
 const client=new ControlClient(bootstrap,()=>true,()=>true);client.requestStop(at);
 const value={schema:'operator-feedback-v3',robot_id:'sim',participant_id:'operator',stamp:{...stamp,stop_generation:1},grab_generations:[1,1],clock_epoch:'robot',original_ns:at+1n,label:'Stopped',observation_sequence:1,stationary:[true,true],lifecycle:{observed_ns:at+1n,support_enabled:true,operator_enabled:false,phase:'supported_hold',operation_generation:1,reason:'stop'},reset_blockers:['focus']};
 return {at,client,proof,value};
}

for(const failure of ['same-generation','not-stopped','pre-request-original','same-source-time','foreign-sender','foreign-session','stale-proof'])
test(`F5 diagnostic reconciliation rejects ${failure}`,()=>{
 const {at,client,proof,value}=f5Synthetic();let sender='simulator',receipt=at+10n;
 if(failure==='same-generation')value.stamp.stop_generation=0;
 if(failure==='not-stopped')value.label='Stopping';
 if(failure==='pre-request-original'){value.original_ns=at-1n;value.lifecycle.observed_ns=at+1n;}
 if(failure==='same-source-time'){value.original_ns=at;value.lifecycle.observed_ns=at+1n;}
 if(failure==='foreign-sender')sender='foreign';
 if(failure==='foreign-session')value.stamp.session_epoch='other-session';
 if(failure==='stale-proof')receipt=at+1_000_000_001n;
 const received=client.receiveFeedback(sender,writeJson(value),receipt,proof);
 if(['foreign-sender','foreign-session','stale-proof'].includes(failure))assert.equal(received,false);
 else assert.equal(received,true);
 assert.equal(client.resetBlockers(receipt,proof),null);assert.equal(client.snapshot().stopped,true);
 assert.equal(client.snapshot().enabled,false);assert.equal(client.calibrated,false);assert.deepEqual(client.snapshot().granted,[]);client.close();
});

test('F5 later Stopped feedback is diagnostic only even if owner enabled flag remains true',()=>{
 const {at,client,proof,value}=f5Synthetic();value.lifecycle.operator_enabled=true;value.lifecycle.phase='enabled';
 const before=client.snapshot();
 assert.equal(client.receiveFeedback('simulator',writeJson(value),at+10n,proof),true);
 assert.deepEqual(client.resetBlockers(at+10n,proof),['focus']);
 const after=client.snapshot();assert.deepEqual(after.counts,before.counts);assert.equal(after.pending,before.pending,'feedback does not invent or consume an ACK');
 assert.equal(after.stopped,true);assert.equal(after.enabled,false);assert.equal(client.calibrated,false);client.close();
});

test('F5 uncertainty spanning original Stop cannot establish later feedback',()=>{
 const {at,client,value}=f5Synthetic();value.original_ns=at+5n;value.lifecycle.observed_ns=at+20n;
 const proof=new ClockProof({epoch:'robot',localSent:String(at-10n),sourceReceived:String(at),sourceSent:String(at),localReceived:String(at+10n),lifetime:'1000000000',driftPpm:0});
 assert.equal(client.receiveFeedback('simulator',writeJson(value),at+40n,proof),true);
 assert.equal(client.resetBlockers(at+40n,proof),null,'observation uncertainty overlaps original Stop');
 assert.equal(client.snapshot().stopped,true);client.close();
});

for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])for(const kind of ['calibrate','ordinary-grab'])
test(`F5 ${profile} ${kind} newer Stop ACK cannot grant authority`,async t=>{
 const h=await new Harness().start(t,null,null,true,false,false,false,false,false,false,false,profile);
 await h.step();h.input.y=true;await h.step();h.input.y=false;await h.step();
 let row;
 if(kind==='calibrate'){
  const id=h.client.requestCalibrate(h.now);assert.ok(id);row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);
 }else{
  await h.prepare();row=await h.grab({ack:false});
 }
 assert.ok(row);assert.equal(decodeAck(row.bytes).accepted,true);const before=h.client.snapshot(),ack=readJson(row.bytes);
 ack.stop_generation=BigInt(before.stamp.stop_generation)+1n;
 assert.equal(h.client.receiveAck('simulator',writeJson(ack),h.now,h.proof),false);
 const after=h.client.snapshot();assert.equal(after.stopped,true);assert.equal(after.enabled,false);assert.equal(after.calibrated,false);
 assert.deepEqual(after.granted,[]);assert.equal(after.stamp.stop_generation,before.stamp.stop_generation+1);
});
test('new displayed frame publishes immediately without waiting for a control sample or renewing input',async t=>{
  const h=await new Harness().start(t,'50000000',null,true,false,false,false,true);
  h.presentation();
  const first=h.actions.splice(0).map(p=>decodeAction(p.bytes));
  assert.equal(first.length,1);assert.equal(first[0].action_type,'presentation');
  assert.equal(first[0].payload.presented_frame.reference.epoch,h.shown.reference.epoch);
  assert.equal(first[0].payload.presented_frame.reference.frame_id,BigInt(h.shown.reference.frame_id));
  assert.equal(first[0].payload.presented_frame.presented_ns,h.shown.presented_ns);
  assert.equal(first[0].payload.presented_frame.valid_until_ns,h.shown.valid_until_ns);
  assert.equal(first[0].source_time_ns,h.now);
  h.presentation();assert.equal(h.actions.length,0,'Same pixels must not create another immediate event');
  h.row=await h.rpc({kind:'advance',ns:1_000_000});h.now=BigInt(h.row.now);h.presentation();
  const next=h.actions.splice(0).map(p=>decodeAction(p.bytes));
  assert.equal(next.length,1);assert.notDeepEqual(next[0].payload.presented_frame.reference,first[0].payload.presented_frame.reference);
  assert.equal(next[0].action_type,'presentation');assert.equal(h.intents.length,0);
  assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('unselected profiles retain sampled presentation heartbeats',async t=>{
  const h=await new Harness().start(t,'50000000');h.presentation();assert.equal(h.actions.length,0);
});
test('causal receipt admits fresh feedback across asymmetric clock uncertainty',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();h.now+=1_000_000n;
  const value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
    stamp:{...h.client.snapshot().stamp},grab_generations:h.client.snapshot().grabGenerations,
    clock_epoch:'robot-clock',original_ns:h.now-1_000_000n,label:'Active',observation_sequence:1,stationary:[false,false]};
  const wide=new ClockProof({epoch:'robot-clock',localSent:String(h.now-80_000_000n),
    sourceReceived:String(h.now-60_000_000n),sourceSent:String(h.now-60_000_000n),
    localReceived:String(h.now),lifetime:'1000000000',driftPpm:0});
  assert.ok(wide.bounds(String(value.original_ns),String(h.now))[1]>h.now);
  assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,wide),true);
  assert.equal(h.client.status(h.now,wide),'Active');
  assert.equal(h.client.status(h.now+229_000_001n,wide),'Disconnected');
  assert.equal(h.client.receiveFeedback('simulator',writeJson({...value,original_ns:h.now+30_000_000n}),h.now,wide),false);
});

test('genuine pose samples survive a stale ACK lease as numerical history without outgoing motion permission',async t=>{
 const numerical=[];const h=await new Harness().start(t,null,numerical);await h.prepare();await h.grab();
 let last;
 for(let i=0;i<24;i++){
  h.input.controllers.left.pose.position[0]+=.0001;
  last=await h.step({ack:false});
 }
 assert.equal(h.client.authority('left',h.now),null);
 const sent=h.intents.length;
 await h.step({ack:false});assert.equal(h.intents.length,sent);
 assert.ok(numerical.length>0,'Missing original numerical samples during ACK-lease gap');
 const sample=numerical.at(-1);assert.equal(sample.source_time_ns,h.now);
 assert.equal(sample.grab_generation,BigInt(h.client.channelStamp('left').grab_generation));
 near(sample.goal.position,[.4+2*h.input.controllers.left.pose.position[0],-.2,.8]);
 h.input.controllers.left.grip=false;const count=numerical.length;await h.step({ack:false});
 assert.equal(numerical.length,count);assert.equal(h.client.authority('left',h.now),null);
});

for(const loss of ['tracking','focus','stop','disconnect','frame','frame_expired','never_grabbed'])
test('numerical history cannot survive '+loss,async t=>{
 const numerical=[],h=await new Harness().start(t,null,numerical);await h.prepare();
 if(loss!=='never_grabbed')await h.grab();
 for(let n=0;n<14;n++)await h.step({ack:false});
 if(loss==='tracking')h.input.controllers.left.tracked=false;
 else if(loss==='focus')h.input.focus=false;
 else if(loss==='stop')h.client.requestStop(h.now);
 else if(loss==='disconnect')h.client.disconnect();
 else if(loss==='frame')h.client.setPresentation(null);
 const count=numerical.length;
 await h.step({ack:false,present:!['frame','frame_expired'].includes(loss),ns:loss==='frame_expired'?201000000:17000000});
 assert.equal(numerical.length,count);assert.equal(h.client.authority('left',h.now),null);
});

test('numerical retention requires its explicit immutable window policy and callback',async t=>{
 const h=await rig(t),bootstrap=structuredClone(h.row.bootstrap);bootstrap.numerical_history_policy='acquired_grab_pose_samples_v2';
 assert.throws(()=>new ControlClient(bootstrap,()=>true,()=>true,()=>true),/numerical history/);
 bootstrap.intent_window_policy='original_browser_intent_window_v1';
 assert.throws(()=>new ControlClient(bootstrap,()=>true,()=>true),/numerical history/);
 bootstrap.numerical_history_policy='typo';
 assert.throws(()=>new ControlClient(bootstrap,()=>true,()=>true,()=>true),/numerical history/);
});

test('visual selection readiness and current goal cannot grant or emit motion and expire with original input',async t=>{
 const h=await rig(t);assert.equal(h.client.selectionReady('left',h.now),false);assert.equal(h.client.goal('left',h.now),null);
 await h.prepare();assert.equal(h.client.selectionReady('left',h.now),true);
 assert.equal(h.client.goal('left',h.now),null);const actions=h.actions.length,intents=h.intents.length;
 for(let i=0;i<20;i++)assert.equal(h.client.selectionReady('left',h.now),true);
 assert.equal(h.actions.length,actions);assert.equal(h.intents.length,intents);
 await h.grab();assert.deepEqual(h.client.goal('left',h.now).position,[.4,-.2,.8]);
 assert.equal(h.client.selectionReady('left',h.now+200_000_000n),false);assert.equal(h.client.goal('left',h.now+200_000_000n),null);
 h.client.requestStop(h.now);assert.equal(h.client.selectionReady('left',h.now),false);assert.equal(h.client.goal('left',h.now),null);
});

test('production native ACK alone grants the measured anchor, frozen at latest acquired controller pose',async t=>{
  const h=await rig(t);await h.prepare();const row=await h.grab({ack:false});
  assert.equal(h.client.authority('left',h.now),null);
  h.input.controllers.left.pose.position=[.23,-.12,.07];await h.step();
  assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),true);
  const grant=h.client.authority('left',h.now);assert.ok(grant);near(grant.mapping.goal(h.input.controllers.left.pose).position,[.4,-.2,.8]);
  for(const distance of [.01,.07]){h.input.controllers.left.pose.position=[.23+distance,-.12,.07];await h.step();
    near(h.intents.at(-1).goal.position.map(Number),[.4+2*distance,-.2,.8]);}
});
test('stereo registration sends crossed targets to the original arms and drops a released arm',async t=>{
  const h=await new Harness().start(t,null,null,true,true);
  h.client.close();
  h.client=new ControlClient({...h.row.bootstrap,gripper_control:'i2rt-linear-4310-trigger-v1',wrist_position_policy:'registered-stereo-v1'},
    (bytes,priority)=>{h.actions.push({bytes,priority});return true;},bytes=>{h.intents.push(readJson(bytes));return true;});
  await h.step();h.input.y=true;await h.step();h.input.y=false;await h.prepare();await h.grab();
  h.input.controllers.right.grip=true;await h.step();
  assert.ok(h.client.requestGrab('right',h.shown,[0,0,0],[1,0,0],h.now));await h.dispatch();
  const registered={left:[.45,-.075,.72],right:[.45,.075,.4]};
  await h.step({registered});
  for(const side of ['left','right']){
    near(h.intents.findLast(intent=>intent.channel===side).goal.position.map(Number),registered[side]);
    near(h.client.goal(side,h.now).position,registered[side]);
  }
  const count=h.intents.length;
  await h.step();assert.equal(h.intents.length,count);
  h.input.controllers.right.grip=false;await h.step({registered});
  assert.equal(h.client.goal('right',h.now),null);
  assert.deepEqual(h.intents.slice(count).map(intent=>intent.channel),['left']);
});
for(const mutation of ['sender','recipient','robot','session','config','model','action_id','sequence','future_ack','frame','expired'])
test('native acquisition ACK rejects '+mutation,async t=>{
  const h=await rig(t);await h.prepare();const row=await h.grab({ack:false}),ack=readJson(row.bytes);let sender='simulator',now=h.now;
  if(mutation==='sender')sender='operator';
  else if(mutation==='recipient')ack.participant_id='other';
  else if(mutation==='robot')ack.robot_id='other';
  else if(['session','config','model'].includes(mutation))ack[{session:'session_epoch',config:'config_hash',model:'model_hash'}[mutation]]='retired';
  else if(mutation==='action_id')ack.action_id='unknown';
  else if(mutation==='sequence')ack.sequence++;
  else if(mutation==='future_ack')ack.ack_time_ns=now+1n;
  else if(mutation==='frame')ack.reference.frame_id++;
  else now+=200_000_000n;
  assert.equal(h.client.receiveAck(sender,writeJson(ack),now,h.proof),false);assert.equal(h.client.authority('left',now),null);
});
for(const reason of ['release','tracking','focus','b','stop'])test('late grant cannot undo local '+reason,async t=>{
  const h=await rig(t);await h.prepare();const row=await h.grab({ack:false});
  if(reason==='stop')h.client.requestStop(h.now);
  else {if(reason==='release')h.input.controllers.left.grip=false;
    else if(reason==='tracking')h.input.controllers.left.tracked=false;
    else h.input[reason]=reason==='b';await h.step();}
  assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);
  assert.equal(h.client.authority('left',h.now),null);
});
test('granted authority expires at original input200ms and original video500ms, and disconnect retires it',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();assert.ok(h.client.authority('left',h.now));
  assert.equal(h.client.authority('left',h.now+200_000_000n),null);
  h.client.close();assert.equal(h.client.authority('left',h.now),null);assert.equal(h.client.snapshot().closed,true);
});
test('initial held grip requires a new release and press before acquisition',async t=>{
  const h=await rig(t);h.input.controllers.left.grip=true;await h.step();
  assert.equal(h.client.requestGrab('left',h.shown,[0,0,0],[1,0,0],h.now),null);
  h.input.controllers.left.grip=false;await h.step();assert.ok(h.client.requestCalibrate(h.now));await h.dispatch();await h.step();
  h.input.controllers.left.grip=true;await h.step();await h.grab();assert.ok(h.client.authority('left',h.now));
});
test('invalid second controller sample cannot partially acquire or release first controller',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();const before=h.client.snapshot();
  const bad=structuredClone(h.input);bad.controllers.left.grip=false;bad.controllers.right.pose.orientation=[0,0,0,0];
  assert.throws(()=>h.client.sample({...bad,source_ns:h.now+1n}));assert.deepEqual(h.client.snapshot(),before);
  assert.ok(h.client.authority('left',h.now));
});
test('frozen bootstrap and immutable grant prevent outside mutation of authority',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();const grant=h.client.authority('left',h.now);
  assert.throws(()=>h.client.bootstrap.rotation_bx[0][0]=9);
  assert.throws(()=>grant.stamp.grab_generation=99);
  assert.throws(()=>grant.mapping=null);
  assert.ok(h.client.authority('left',h.now));
});
test('video loss and stale input cannot be refreshed by calling command APIs with fabricated new times',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();
  assert.equal(h.client.requestCalibrate(h.now+1n),null);
  h.client.setPresentation(null);assert.equal(h.client.authority('left',h.now),null);
  assert.equal(h.client.requestGrab('left',h.shown,[0,0,0],[1,0,0],h.now),null);
});
test('a short B tap retains and retries original priority press after ACK loss',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();h.actions=[];
  h.input.b=true;await h.step({ack:false});const press=h.now;
  h.input.b=false;
  h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();
  h.client.sample({...h.input,source_ns:h.now});
  const retry=h.actions.find(x=>decodeAction(x.bytes).action_type==='b');assert.ok(retry);
  const action=decodeAction(retry.bytes);assert.equal(action.payload.pressed,true);
  assert.equal(action.source_time_ns,press);assert.equal(retry.priority,true);
  assert.equal(h.client.authority('left',h.now),null);
});
test('failed priority offer retries unchanged and expires at original200ms',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();const original=h.now;
  const outgoing=[];h.client.sendAction=(bytes,priority)=>{outgoing.push({bytes,priority});return !priority;};
  assert.equal(h.client.requestStop(original),null);assert.equal(h.client.snapshot().stopped,true);
  await h.step();const priorities=outgoing.filter(x=>x.priority);assert.equal(priorities.length,2);
  assert.deepEqual(priorities[0].bytes,priorities[1].bytes);
  outgoing.length=0;await h.step({ns:183_000_000});assert.equal(h.now-original,200_000_000n);
  assert.equal(outgoing.filter(x=>x.priority).length,0);assert.equal(h.client.authority('left',h.now),null);
});
test('lost B press is delivered before its queued release and cannot reset Stop',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();
  h.input.b=true;h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();
  h.client.sample({...h.input,source_ns:h.now});h.actions=[]; // Actual offer/delivery loss.
  h.input.b=false;const rows=await h.step();assert.ok(rows.some(x=>x.stopped));
  assert.equal(h.client.snapshot().stopped,true);
  const after=await h.step();assert.ok(after.some(x=>x.action.action_type==='b'&&!x.action.payload.pressed));
  assert.equal(h.client.snapshot().stopped,true);
});
test('only a fresh continuous stopped-state two-second B hold and release resets, then fresh release/regrab is required',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();h.client.requestStop(h.now);await h.dispatch();
  h.input.controllers.left.grip=false;await h.step();h.input.b=true;await h.step();
  for(let n=0;n<119;n++)await h.step(); //2023ms since press, continuous fresh acquisition/feedback.
  await h.step();h.input.b=false;const rows=await h.step();
  const reset=rows.map(x=>decodeAck(x.bytes)).find(x=>x.reason==='reset_acknowledged');assert.ok(reset);
  assert.equal(h.client.snapshot().stopped,false);assert.equal(h.client.lastResetSerial,reset.reset_serial);
  assert.equal(h.client.authority('left',h.now),null);
  await h.step();h.input.controllers.left.grip=true;await h.step();await h.grab();assert.ok(h.client.authority('left',h.now));
});
test('calibration cannot mint fresh source time from stale released input',async t=>{
  const h=await rig(t);await h.step();assert.equal(h.client.requestCalibrate(h.now+1n),null);
  assert.equal(h.client.requestCalibrate(h.now+200_000_000n),null);
});
test('grant replay and an older state ACK cannot restore an earlier generation',async t=>{
  const h=await rig(t);await h.prepare();const grant=await h.grab();
  assert.equal(h.client.receiveAck('simulator',grant.bytes,h.now,h.proof),false);
  const rows=await h.step({ack:false});h.input.controllers.left.grip=false;await h.step();
  for(const row of rows)h.client.receiveAck('simulator',row.bytes,h.now,h.proof);
  assert.equal(h.client.authority('left',h.now),null);assert.equal(h.client.snapshot().granted.length,0);
});
test('fresh native feedback arriving before its acquisition ACK cannot cancel that pending grant',async t=>{
  const h=await rig(t);await h.prepare();const row=await h.grab({ack:false}),ack=decodeAck(row.bytes);
  const feedback={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
    stamp:{...h.client.snapshot().stamp},grab_generations:ack.grab_generations,clock_epoch:'robot-clock',
    original_ns:h.now+1n,label:'Holding',observation_sequence:ack.observation_sequence,stationary:[true,true]};
  assert.equal(h.client.receiveFeedback('simulator',writeJson(feedback),h.now+1n,h.proof),true);
  assert.equal(h.client.receiveAck('simulator',row.bytes,h.now+1n,h.proof),true);
  assert.ok(h.client.authority('left',h.now+1n));
});

test('a wider renewed clock proof cannot redate already accepted feedback into the future',async t=>{
  const h=await rig(t);await h.prepare();await h.grab();
  const original=h.now;h.now+=1_000_000n;
  const value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
    stamp:{...h.client.snapshot().stamp},grab_generations:h.client.snapshot().grabGenerations,
    clock_epoch:'robot-clock',original_ns:original,label:'Active',
    observation_sequence:1,stationary:[false,false]};
  assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
  const wide=new ClockProof({epoch:'robot-clock',localSent:String(h.now-20_000_000n),
    sourceReceived:String(h.now-20_000_000n),sourceSent:String(h.now-20_000_000n),
    localReceived:String(h.now),lifetime:'1000000000',driftPpm:0});
  assert.ok(wide.bounds(String(value.original_ns),String(h.now))[1]>h.now);
  assert.equal(h.client.status(h.now,wide),'Active');
  const beforeStatus=h.client.snapshot();
  assert.equal(h.client.status(h.now+249_000_001n,wide),'Disconnected');
  assert.equal(h.client.status(h.now,null),'Disconnected');
  assert.equal(h.client.status(h.now+1_000_000_001n,wide),'Disconnected');
  assert.deepEqual(h.client.snapshot(),beforeStatus);
  const contradictory=new ClockProof({epoch:'robot-clock',localSent:String(h.now-20_000_000n),
    sourceReceived:String(h.now-22_000_000n),sourceSent:String(h.now-22_000_000n),
    localReceived:String(h.now),lifetime:'1000000000',driftPpm:0});
  assert.equal(h.client.status(h.now,contradictory),'Fault');
  assert.equal(h.client.receiveFeedback('simulator',writeJson({...value,original_ns:h.now+1n}),h.now,h.proof),false);
  assert.ok(h.client.authority('left',h.now));
});
test('a fresh genuine owner fault remains Fault and cannot authorize streaming',async t=>{
  const h=await new Harness().start(t,null,null,false,false,true);await h.prepare();await h.grab();
  const value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
    stamp:{...h.client.snapshot().stamp},grab_generations:h.client.snapshot().grabGenerations,
    clock_epoch:'robot-clock',original_ns:h.now,label:'Fault',observation_sequence:1,stationary:[false,false]};
  assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
  assert.equal(h.client.status(h.now,h.proof),'Fault');
  assert.equal(h.client.status(h.now,null),'Disconnected');
  assert.equal(h.client.authority('left',h.now),null);
});
test('50ms unchanged-state heartbeats retain every60Hz pose source and immediate release/Stop edges',async t=>{
  const h=await new Harness().start(t,'50000000');await h.prepare();await h.step({ns:50_000_000});await h.grab();
  const sent=h.client.snapshot().counts.sent,intents=h.intents.length,actual=[];
  for(let n=0;n<60;n++){await h.step({ns:16_666_667});actual.push(h.now);}
  const source=h.intents.slice(intents).map(x=>x.source_time_ns);
  assert.deepEqual(source,actual);assert.ok(h.client.snapshot().counts.sent-sent<=8*22);
  h.input.controllers.left.grip=false;const release=await h.step({ns:1_000_000});
  assert.ok(release.some(x=>x.action.action_type==='release'&&x.action.channel==='left'));
  h.input.b=true;const stop=await h.step({ns:1_000_000});assert.ok(stop.some(x=>x.action.action_type==='b'&&x.action.payload.pressed));
  assert.equal(h.client.snapshot().stopped,true);
});
for(const heartbeat of ['25000000','0'])test(heartbeat+' acquired-state cadence retains tracking under153ms original delivery without widening200ms expiry',async t=>{
  const h=await new Harness().start(t,heartbeat);await h.prepare();await h.step({ns:50_000_000});await h.grab();
  const baseline=(await h.rpc({kind:'snapshot'})).bootstrap.grab_generations[0],queued=[];
  for(let n=0;n<50;n++){
    h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();
    h.client.sample({...h.input,source_ns:h.now});
    for(const packet of h.actions.splice(0))queued.push({...packet,due:h.now+150_000_000n});
    while(queued.length&&queued[0].due<=h.now){const packet=queued.shift();
      assert.equal(h.now-decodeAction(packet.bytes).source_time_ns,153_000_000n);h.actions.push(packet);}
    await h.dispatch();
  }
  assert.equal((await h.rpc({kind:'snapshot'})).bootstrap.grab_generations[0],baseline);
  // A stopped producer still loses permission at its original deadline.
  await h.rpc({kind:'advance',ns:200_000_000});
  assert.ok((await h.rpc({kind:'snapshot'})).bootstrap.grab_generations[0]>baseline);
});
test('a changed grab generation sends fresh tracking and grip on the next real acquisition',async t=>{
  const h=await new Harness().start(t,'50000000');await h.prepare();await h.step({ns:50_000_000});await h.grab();
  const generation=h.client.channelStamp('left').grab_generation;
  const rows=await h.step({ns:1_000_000});
  for(const kind of ['tracking','grip']){
    const row=rows.find(x=>x.action.action_type===kind&&x.action.channel==='left');
    assert.ok(row,'Unchanged '+kind+' was coalesced across acquisition generation');
    assert.equal(row.action.grab_generation,generation);assert.equal(row.action.source_time_ns,h.now);
    assert.equal(decodeAck(row.bytes).accepted,true);
  }
  assert.ok(!rows.some(x=>x.action.action_type==='tracking'&&x.action.channel==='right'));
});
test('delayed grab ACK cannot leave fresh tracking suppressed until the old lease expires',async t=>{
  const h=await new Harness().start(t,'50000000');await h.prepare();await h.step({ns:50_000_000});
  const grab=await h.grab({ack:false});
  // A newly acquired heartbeat still carries the unacknowledged old generation.
  const stale=await h.step({ack:false,ns:120_000_000});
  assert.ok(stale.some(x=>x.action.action_type==='tracking'&&decodeAck(x.bytes).reason==='action_generation'));
  assert.equal(h.client.receiveAck('simulator',grab.bytes,h.now,h.proof),true);
  const fresh=await h.step({ns:1_000_000});
  assert.ok(fresh.some(x=>x.action.action_type==='tracking'&&x.action.channel==='left'&&decodeAck(x.bytes).accepted));
  await h.step({ns:100_000_000});
  assert.ok(h.client.authority('left',h.now),'Original tracking lease expired despite fresh acquired state after ACK');
  for(const row of stale)h.client.receiveAck('simulator',row.bytes,h.now,h.proof);
  assert.ok(h.client.authority('left',h.now),'Late rejected old-generation heartbeat revoked current authority');
});
test('remote-clock ACK uncertainty intersects its authenticated causal request/receipt window',async t=>{
  const h=await rig(t);await h.prepare();const row=await h.grab({ack:false});
  const uncertain=new ClockProof({epoch:'robot-clock',localSent:'900000000',sourceReceived:'920000000',
    sourceSent:'920000000',localReceived:'940000000',lifetime:'2000000000',driftPpm:0});
  assert.equal(h.client.receiveAck('simulator',row.bytes,h.now+1n,uncertain),true);
  assert.ok(h.client.authority('left',h.now+1n));
});
for(const direction of [-1n,1n])test('ACK outside the causal window rejects despite clock uncertainty: '+direction,async t=>{
  const h=await rig(t);await h.prepare();const row=await h.grab({ack:false}),ack=readJson(row.bytes);
  const uncertain=new ClockProof({epoch:'robot-clock',localSent:'900000000',sourceReceived:'920000000',
    sourceSent:'920000000',localReceived:'940000000',lifetime:'2000000000',driftPpm:0});
  ack.ack_time_ns+=direction*100_000_000n;
  assert.equal(h.client.receiveAck('simulator',writeJson(ack),h.now+1n,uncertain),false);
  assert.equal(h.client.authority('left',h.now+1n),null);
});
test('direct-only client sends grip point and retains current measured no-jump ACK basis',async t=>{
 const h=await rig(t),b=structuredClone(h.row.bootstrap);b.selection_policy='direct_proximity_v1';
 h.client.close();h.client=new ControlClient(b,(bytes,priority)=>{h.actions.push({bytes,priority});return true;},bytes=>{h.intents.push(readJson(bytes));return true;});
 await h.prepare();assert.equal(h.client.requestGrab('left',h.shown,[0,0,0],[1,0,0],h.now),null);
 const id=h.client.requestDirectGrab('left',h.shown,[.3,.4,.5],h.now);assert.ok(id);
 const rows=await h.dispatch(),a=rows.find(x=>x.action.action_id===id).action;
 assert.deepEqual(a.payload.selection.point_world.map(Number),[.3,.4,.5]);assert.equal(a.payload.selection.mode,'direct_proximity_v1');
 assert.ok(h.client.authority('left',h.now));near(h.client.goal('left',h.now).position,[.4,-.2,.8]);
 h.input.controllers.left.pose.position[0]+=.01;await h.step();near(h.client.goal('left',h.now).position,[.42,-.2,.8]);
 h.input.controllers.left.grip=false;await h.step();assert.equal(h.client.authority('left',h.now),null);
});
test('recalibration revokes mapping immediately and late earlier calibration ACK cannot restore it',async t=>{
 const h=await rig(t);await h.step();const first=h.client.requestCalibrate(h.now);const old=await h.dispatch({ack:false});
 await h.step();const second=h.client.requestCalibrate(h.now);assert.ok(second&&second!==first);
 assert.equal(h.client.calibrated,false);const row=old.find(x=>x.action.action_id===first);
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);assert.equal(h.client.calibrated,false);
 // The second request used the old remote revision because the first ACK
 // was lost. It must be refused, then a NEW acquired request can calibrate.
 await h.dispatch();assert.equal(h.client.calibrated,false);
 await h.step();assert.ok(h.client.requestCalibrate(h.now));await h.dispatch();assert.equal(h.client.calibrated,true);
});

test('Y startup requires release, waits for owner ACK and never double-acts one press',async t=>{
 const h=await new Harness().start(t,null,null,true);
 assert.equal(h.client.snapshot().enabled,false);h.input.y=true;
 await h.step();await h.step();assert.equal(h.client.snapshot().enabled,false);
 h.input.y=false;await h.step();h.input.y=true;
 const rows=await h.step({ack:false}),enabled=rows.find(r=>decodeAck(r.bytes).reason==='enable_acknowledged');
 assert.ok(enabled);assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.client.receiveAck('simulator',enabled.bytes,h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);
 assert.deepEqual(h.client.snapshot().granted,[]);
 for(let i=0;i<180;i++)await h.step();
 assert.equal(h.client.snapshot().enabled,true); // same press held past3s
 h.input.y=false;await h.step();h.input.y=true;await h.step();
 for(let i=0;i<176;i++)await h.step();
 assert.equal(h.client.snapshot().enabled,true);
 const disable=await h.step();assert.ok(disable.some(r=>decodeAck(r.bytes).reason==='disable_requested'));
 assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
 h.input.y=false;await h.step();assert.equal(h.client.snapshot().enabled,false);
});

test('rejected or superseded Y ACK cannot claim Enable or clear Stop',async t=>{
 const h=await new Harness().start(t,null,null,true);
 await h.step();h.input.y=true;const rows=await h.step({ack:false});
 const enabled=rows.find(r=>decodeAck(r.bytes).reason==='enable_acknowledged');assert.ok(enabled);
 h.input.b=true;await h.step();assert.equal(h.client.snapshot().stopped,true);
 assert.equal(h.client.receiveAck('simulator',enabled.bytes,h.now,h.proof),false);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.snapshot().stopped,true);
});

test('approved body controls pass actual browser bytes through native owner gate',async t=>{
 const h=await new Harness().start(t,null,null,true,true);
 h.input.controllers.left.stick=[1,-1];h.input.controllers.left.stick_pressed=true;
 h.input.controllers.right.stick=[0,-1];h.input.controllers.right.stick_pressed=true;
 let rows=await h.step();assert.ok(!rows.some(r=>r.action.action_type==='body'));
 h.input.controllers.left.stick=[0,0];h.input.controllers.left.stick_pressed=false;
 h.input.controllers.right.stick=[0,0];h.input.controllers.right.stick_pressed=false;
 h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 await h.step();h.client.requestCalibrate(h.now);await h.dispatch();assert.equal(h.client.calibrated,true);
 await h.step({ns:34_000_000}); // Neutral release qualifies both clutches.
 h.input.controllers.left.stick=[1,-1];h.input.controllers.left.stick_pressed=true;
 h.input.controllers.right.stick=[0,-1];h.input.controllers.right.stick_pressed=true;
 rows=await h.step({ns:34_000_000});
 const wire=rows.find(r=>r.action.action_type==='body');assert.ok(wire);
 assert.equal(decodeAck(wire.bytes).reason,'body_input_accepted');
 const snapshot=await h.rpc({kind:'snapshot'});
 assert.equal(snapshot.body.forward_m_s,.2);assert.equal(snapshot.body.yaw_rad_s,-.4);
 assert.equal(snapshot.body.lift_m_s,.02);assert.equal(BigInt(snapshot.body.source.original_ns),h.now);
 h.input.controllers.left.stick_pressed=false;await h.step({ns:34_000_000});
 const release=await h.rpc({kind:'snapshot'});assert.equal(release.body.forward_m_s,0);assert.equal(release.body.lift_m_s,.02);
 h.input.b=true;await h.step();const stopped=await h.rpc({kind:'snapshot'});
 assert.equal(stopped.body.forward_m_s,0);assert.equal(stopped.body.lift_m_s,0);
});

test('body policy rejects unqualified bindings and missing actual stick acquisition',async t=>{
 const h=await rig(t),bootstrap=structuredClone(h.row.bootstrap);
 bootstrap.body_controls='l3-r3-robot-relative-v1';
 assert.throws(()=>new ControlClient(bootstrap,()=>true,()=>true));
 bootstrap.requires_enable=true;bootstrap.body_controls='direct-torso';
 assert.throws(()=>new ControlClient(bootstrap,()=>true,()=>true));
 bootstrap.body_controls='l3-r3-robot-relative-v1';
 const client=new ControlClient(bootstrap,()=>true,()=>true);
 assert.throws(()=>client.sample({...h.input,y:false,source_ns:h.now}));client.close();
});

test('repeated X alignment preserves an active grab, robot stamps and cumulative goals',async t=>{
 const h=await rig(t);await h.prepare();await h.grab();
 h.input.controllers.left.pose.position[0]+=.03;await h.step();
 const before=h.client.snapshot(),goal=h.client.goal('left',h.now),sent=h.actions.length;
 for(let i=0;i<20;i++){
  assert.equal(h.client.requestRecenter(h.now,{rotationBx:[[0,-1,0],[1,0,0],[0,0,1]]}),i+1);
  near(h.client.goal('left',h.now).position,goal.position);
  assert.ok(h.client.authority('left',h.now));
 }
 const after=h.client.snapshot();assert.deepEqual(after.stamp,before.stamp);
 assert.deepEqual(after.grabGenerations,before.grabGenerations);assert.deepEqual(after.granted,before.granted);
 assert.equal(h.actions.length,sent); // View alignment sends no robot command.
 h.input.controllers.left.pose.position[0]+=.01;await h.step();
 near(h.client.goal('left',h.now).position,[goal.position[0]+.02,...goal.position.slice(1)]);
});
test('X while acquisition ACK is pending preserves that acquisition original frame',async t=>{
 const h=await rig(t);await h.prepare();const row=await h.grab({ack:false});
 h.client.requestRecenter(h.now,{rotationBx:[[0,-1,0],[1,0,0],[0,0,1]]});
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),true);
 h.input.controllers.left.pose.position[0]+=.01;await h.step();
 near(h.client.goal('left',h.now).position,[.42,-.2,.8]);
});
test('recenter cannot renew a stale input lease or enable a disabled client',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();
 const before=h.client.snapshot();assert.ok(h.client.requestRecenter(h.now));
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
 assert.deepEqual(h.client.snapshot().stamp,before.stamp);
  assert.equal(h.client.requestRecenter(h.now+1n),null);
});

for(const label of ['Disabled','Parking','Parked'])test('fresh '+label+' feedback retracts permission after a lost Disable ACK',async t=>{
 const h=await new Harness().start(t,null,null,true);
 await h.step();h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 h.input.y=false;await h.step();h.input.y=true;await h.step();
 let lost;
 for(let i=0;i<35&&!lost;i++){
  const rows=await h.step({ack:false,ns:100_000_000});
  lost=rows.find(row=>decodeAck(row.bytes).reason==='disable_requested');
 }
 assert.ok(lost);assert.equal(h.client.snapshot().enabled,true);
 const robot=await h.rpc({kind:'snapshot'});assert.equal(robot.operator_enabled,false);
 const value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
  stamp:robot.bootstrap.stamp,grab_generations:robot.bootstrap.grab_generations,clock_epoch:'robot-clock',
  original_ns:h.now,label,observation_sequence:100,stationary:[true,true]};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
 assert.deepEqual(h.client.snapshot().granted,[]);
 h.input.y=false;await h.step();assert.equal(h.client.snapshot().enabled,false);
 h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 // The old negative sample cannot undo a later, freshly acknowledged Enable.
 assert.equal(h.client.receiveFeedback('simulator',writeJson({...value,original_ns:h.now}),h.now,h.proof),false);
 assert.equal(h.client.snapshot().enabled,true);
});

test('positive feedback cannot substitute for the deliberate Enable acknowledgment',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();
 const before=h.client.snapshot();
 const value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
  stamp:{...before.stamp,calibration_revision:before.stamp.calibration_revision+1},
  grab_generations:before.grabGenerations,clock_epoch:'robot-clock',original_ns:h.now,
  label:'Holding',observation_sequence:100,stationary:[true,true]};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
});

function streamingFeedback(h){
 const value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',stamp:{...h.client.snapshot().stamp},grab_generations:h.client.snapshot().grabGenerations,
  clock_epoch:'robot-clock',original_ns:h.now,label:'Active',observation_sequence:Number(h.now/1000000n),stationary:[false,false]};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
}
for(const numericalCapability of [false,true])test('numerical-only production is optional without bypassing feedback expiry: '+numericalCapability,async t=>{
 const originalSamples=[],h=await new Harness().start(t,null,numericalCapability?originalSamples:null,false,false,true);
 if(!numericalCapability){
   h.client.close();
   h.client=new ControlClient(h.row.bootstrap,(bytes,priority)=>{h.actions.push({bytes,priority});return true;},
     bytes=>{h.intents.push(readJson(bytes));return true;},bytes=>{originalSamples.push(readJson(bytes));return true;});
 }
 await h.prepare();await h.grab();streamingFeedback(h);await h.step({ack:false});
 const sent=h.intents.at(-1);assert.equal(sent.source_time_ns,h.now);
 near(sent.goal.position,[.4,-.2,.8]);assert.ok(h.client.authority('left',h.now));
 const before=h.intents.length,originalsBefore=originalSamples.length;
 await h.step({ack:false,ns:251_000_000});
 assert.equal(h.client.authority('left',h.now),null);assert.equal(h.intents.length,before);
 for(let n=0;n<12;n++){h.input.controllers.left.pose.position[0]+=.01;await h.step({ack:false});}
 const retained=originalSamples.slice(originalsBefore);
 assert.equal(retained.length,numericalCapability?13:0);assert.equal(h.intents.length,before);
 t.diagnostic('Unused feedback-gap numerical samples='+retained.length+';original JSON bytes='+retained.reduce((sum,w)=>sum+writeJson(w).length,0));
 h.input.controllers.left.grip=false;await h.step({ack:false});streamingFeedback(h);
 assert.equal(h.client.authority('left',h.now),null);assert.deepEqual(h.client.snapshot().granted,[]);
});

test('streaming uses fresh acquired input with robot admission while heartbeat ACKs are withheld',async t=>{
 const h=await new Harness().start(t,null,null,false,false,true);await h.prepare();await h.grab();streamingFeedback(h);
 for(let i=0;i<24;i++){await h.step({ack:false});streamingFeedback(h);}
 const count=h.intents.length;await h.step({ack:false});assert.equal(h.intents.length,count+1);assert.ok(h.client.authority('left',h.now));
 h.input.controllers.left.grip=false;await h.step({ack:false});assert.equal(h.client.authority('left',h.now),null);
 assert.equal(h.client.snapshot().granted.length,0);
});
for(const fault of ['feedback','focus','tracking','frame','stop'])test('streaming still retracts on '+fault,async t=>{
 const h=await new Harness().start(t,null,null,false,false,true);await h.prepare();await h.grab();streamingFeedback(h);
 if(fault==='focus')h.input.focus=false;if(fault==='tracking')h.input.controllers.left.tracked=false;if(fault==='stop')h.input.b=true;
 const before=h.intents.length;
 await h.step({ack:false,present:fault!=='frame',ns:['feedback','frame'].includes(fault)?251_000_000:17_000_000});
 assert.equal(h.intents.length,before);assert.equal(h.client.authority('left',h.now),null);
});
test('streaming never creates a grant from an unacknowledged acquisition',async t=>{
 const h=await new Harness().start(t,null,null,false,false,true);await h.prepare();await h.grab({ack:false});streamingFeedback(h);
 const count=h.intents.length;await h.step({ack:false});assert.equal(h.intents.length,count);assert.equal(h.client.authority('left',h.now),null);
});

for(const fault of ['none','release','tracking','stop','deadline'])test('delayed grab ACK remains bounded and fenced: '+fault,async t=>{
 const h=await new Harness().start(t,null,null,false,false,true);await h.prepare();const pending=await h.grab({ack:false});
 for(let i=0;i<(fault==='deadline'?30:15);i++)await h.step({ack:false});
 if(fault==='release'){h.input.controllers.left.grip=false;await h.step({ack:false});}
 if(fault==='tracking'){h.input.controllers.left.tracked=false;await h.step({ack:false});}
 if(fault==='stop'){h.input.b=true;await h.step({ack:false});}
 const admitted=h.client.receiveAck('simulator',pending.bytes,h.now,h.proof);assert.equal(admitted,fault==='none');
 if(fault==='none'){
  assert.equal(h.client.authority('left',h.now),null,'Fresh feedback must also be admitted');streamingFeedback(h);
  const n=h.intents.length;await h.step({ack:false});assert.equal(h.intents.length,n+1);
 }else assert.equal(h.client.authority('left',h.now),null);
});

test('Enable readiness requires acknowledged released Y and current input/video/feedback; it grants no Enable',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();
 const feedback=()=>{const state=h.client.snapshot();return h.client.receiveFeedback('simulator',writeJson({schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',stamp:state.stamp,grab_generations:state.grabGenerations,clock_epoch:'robot-clock',original_ns:h.now,label:'Disabled',observation_sequence:1,stationary:[true,true]}),h.now,h.proof);};
 assert.equal(h.client.enableReady(h.now,h.proof),false);assert.equal(feedback(),true);
 assert.equal(h.client.enableReady(h.now,h.proof),true);assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.client.enableReady(h.now+200_000_000n,h.proof),false);
 assert.equal(h.client.enableReady(h.now,null),false);
 h.input.y=true;h.now+=1_000_000n;h.client.sample({...h.input,source_ns:h.now});
 assert.equal(h.client.enableReady(h.now,h.proof),false);assert.equal(h.client.snapshot().enabled,false);
});

test('Enable readiness never substitutes for missing state ACKs or a held startup press',async t=>{
 const h=await new Harness().start(t,null,null,true);h.input.y=true;await h.step({ack:false});
 const state=h.client.snapshot();h.client.receiveFeedback('simulator',writeJson({schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',stamp:state.stamp,grab_generations:state.grabGenerations,clock_epoch:'robot-clock',original_ns:h.now,label:'Disabled',observation_sequence:1,stationary:[true,true]}),h.now,h.proof);
 assert.equal(h.client.enableReady(h.now,h.proof),false);assert.equal(h.client.snapshot().enabled,false);
 h.input.y=false;await h.step({ack:false});assert.equal(h.client.enableReady(h.now,h.proof),false);
});

test('explicit pose/state profile emits same-acquisition edge bindings only after a real grab ACK',async t=>{
 const h=await new Harness().start(t,null,null,false,false,true,true);await h.prepare();
 assert.equal(h.intents.length,0);await h.grab();streamingFeedback(h);await h.step();
 const p=h.intents.at(-1);assert.ok(p);assert.equal(p.version,2n);assert.equal(p.source_time_ns,h.now);
 assert.deepEqual(p.state_binding,[0n,1n,0n]);const count=h.intents.length;
 h.input.controllers.left.grip=false;await h.step();assert.equal(h.intents.length,count);
});
for(const loss of['tracking','focus','stop'])test('pose/state emitter retracts immediately on acquired '+loss,async t=>{
 const h=await new Harness().start(t,null,null,false,false,true,true);await h.prepare();await h.grab();streamingFeedback(h);await h.step();const count=h.intents.length;
 if(loss==='tracking')h.input.controllers.left.tracked=false;if(loss==='focus')h.input.focus=false;if(loss==='stop')h.input.b=true;
 await h.step();assert.equal(h.intents.length,count);assert.equal(h.client.authority('left',h.now),null);
});

test('an acknowledged grab cannot reacquire the same held edge while feedback is pending',async t=>{
 const h=await new Harness().start(t,null,null,false,false,true);
 await h.prepare();await h.grab();await h.step();
 assert.deepEqual(h.client.snapshot().granted,['left']);
 // The owner admitted this grab; a new feedback sample has not arrived.
 assert.equal(h.client.authority('left',h.now),null);
 const before=h.actions.length;
 assert.equal(h.client.requestGrab('left',h.shown,[0,0,0],[1,0,0],h.now),null);
 assert.equal(h.actions.length,before);
 // A physical release and new squeeze still permit a fresh acquisition.
 h.input.controllers.left.grip=false;await h.step();
 h.input.controllers.left.grip=true;await h.step();await h.grab();
 assert.deepEqual(h.client.snapshot().granted,['left']);
});

test('a pending Enable ACK cannot restore permission after local disconnect',async t=>{
 const h=await new Harness().start(t,null,null,true);
 await h.step();h.input.y=true;const rows=await h.step({ack:false});
 const enabled=rows.find(r=>decodeAck(r.bytes).reason==='enable_acknowledged');assert.ok(enabled);
 h.client.disconnect();assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.client.receiveAck('simulator',enabled.bytes,h.now,h.proof),false);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
});
test('a pending calibration ACK cannot restore mapping after local disconnect',async t=>{
 const h=await rig(t);await h.step();const id=h.client.requestCalibrate(h.now);
 const rows=await h.dispatch({ack:false}),calibrated=rows.find(r=>r.action.action_id===id);
 assert.equal(decodeAck(calibrated.bytes).accepted,true);
 h.client.disconnect();
 assert.equal(h.client.receiveAck('simulator',calibrated.bytes,h.now,h.proof),false);
 assert.equal(h.client.calibrated,false);
});

test('Y status heartbeat cannot replace a lost deliberate Enable ACK after disconnect',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;
 const rows=await h.step({ack:false});assert.ok(rows.some(r=>decodeAck(r.bytes).reason==='enable_acknowledged'));
 h.client.disconnect();
 const held=[];for(let n=0;n<3;n++)held.push(...await h.step());
 assert.equal(held.some(r=>r.action.action_type==='y'),false);
 assert.equal(h.client.snapshot().enabled,false);
 h.input.y=false;const released=await h.step();
 assert.ok(released.some(r=>decodeAck(r.bytes).reason==='y_enabled'));
 assert.equal(h.client.snapshot().enabled,false);
});

test('a pending reset ACK cannot clear Stop after local disconnect',async t=>{
 const h=await rig(t);await h.prepare();await h.grab();h.client.requestStop(h.now);await h.dispatch();
 h.input.controllers.left.grip=false;await h.step();h.input.b=true;await h.step();
 for(let n=0;n<120;n++)await h.step();
 h.input.b=false;const rows=await h.step({ack:false}),reset=rows.find(r=>decodeAck(r.bytes).reason==='reset_acknowledged');
 assert.ok(reset);assert.equal(h.client.snapshot().stopped,true);
 h.client.disconnect();assert.equal(h.client.receiveAck('simulator',reset.bytes,h.now,h.proof),false);
 assert.equal(h.client.snapshot().stopped,true);assert.equal(h.client.resuming,false);
});

const appSource=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const acceptSampleSource=appSource.slice(appSource.indexOf('function acceptSample(input){'),appSource.indexOf('\nasync function clock()'));
for(const invalid of ['head','grip','aim'])test('actual app publishes priority B with malformed '+invalid+' and preserves valid peer',async t=>{
 const h=await new Harness().start(t,null,null,true);
 const leftGrip={},rightGrip={},rightAim={},leftAim={};
 const transform={position:{x:0,y:0,z:0},orientation:{x:0,y:0,z:0,w:1}};
 const pad=pressed=>({mapping:'xr-standard',axes:[0,0,0,0],buttons:Array.from({length:6},(_,i)=>({pressed:pressed&&i===5,value:0}))});
 const xrSession={visibilityState:'visible',inputSources:[
  {handedness:'left',gripSpace:leftGrip,targetRaySpace:leftAim,gamepad:pad(false)},
  {handedness:'right',gripSpace:rightGrip,targetRaySpace:rightAim,gamepad:pad(true)}]};
 const bad={emulatedPosition:false,transform:{...transform,orientation:{x:0,y:0,z:0,w:0}}};
 const xr={getViewerPose:()=>invalid==='head'?bad:{transform},
  getPose:space=>(invalid==='grip'&&space===rightGrip||invalid==='aim'&&space===rightAim)?bad:{transform}};
 const input=acquireXR(xr,xrSession,{},h.now);
 const context=vm.createContext({sessionTransition:false,control:h.client,controlOwner:{checkAvailability(){assert.equal(h.row.bootstrap.ordinary_transport_policy,undefined);return true;}},lastInput:null,lastX:false,pendingCalibration:null,
  session:{bootstrap:h.row.bootstrap},selections:new Map(),shown:null,shownFrame:null,structuredClone,
  view:{recenter(){throw Error('No recenter expected');}}});
 new vm.Script(acceptSampleSource).runInContext(context);context.acceptSample(input);
 const sent=h.actions.map(x=>({...decodeAction(x.bytes),priority:x.priority}));
 const stop=sent.find(x=>x.action_type==='b'&&x.payload.pressed);
 assert.ok(stop?.priority);assert.equal(stop.source_time_ns,h.now);assert.equal(stop.payload.edge_source_ns,h.now);
 assert.equal(sent.find(x=>x.action_type==='tracking'&&x.channel==='left').payload.pressed,true);
 assert.equal(sent.find(x=>x.action_type==='tracking'&&x.channel==='right').payload.pressed,invalid!=='grip');
 assert.equal(sent.find(x=>x.action_type==='focus').payload.pressed,invalid!=='head');
 const rows=await h.dispatch();assert.ok(rows.some(x=>decodeAck(x.bytes).reason==='stopped'));
 assert.equal(h.client.snapshot().stopped,true);assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.intents.length,0);
});
test('disconnect preserves the original priority Stop delivery and its negative ACK',async t=>{
 const h=await rig(t);await h.step();h.input.b=true;
 const rows=await h.step({ack:false}),stop=rows.find(r=>r.action.action_type==='b'&&r.action.payload.pressed);
 assert.ok(stop);const original=stop.action;
 h.client.disconnect();assert.equal(h.client.snapshot().stopped,true);
 h.input.b=false;h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 h.client.sample({...h.input,source_ns:h.now});
 const retry=h.actions.map(x=>decodeAction(x.bytes)).find(x=>x.action_id===original.action_id);
 assert.deepEqual(retry,original);assert.equal(h.client.receiveAck('simulator',stop.bytes,h.now,h.proof),true);
 assert.equal(h.client.snapshot().stopped,true);assert.equal(h.client.calibrated,false);
});
test('fresh park then deliberate Enable recovers lost-ACK local permission without status promotion',async t=>{
 const h=await new Harness().start(t,null,null,true);
 await h.step();h.input.y=true;await h.step({ack:false});h.client.disconnect();
 for(let n=0;n<3;n++)await h.step();assert.equal(h.client.snapshot().enabled,false);
 h.input.y=false;await h.step();h.input.y=true;await h.step();
 let parked=false;for(let n=0;n<32;n++){const rows=await h.step({ns:100_000_000});parked||=rows.some(r=>decodeAck(r.bytes).reason==='disable_requested');}
 assert.equal(parked,true);assert.equal(h.client.snapshot().enabled,false);
 h.input.y=false;await h.step();h.input.y=true;const rows=await h.step();
 assert.ok(rows.some(r=>decodeAck(r.bytes).reason==='enable_acknowledged'));
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);
});

test('routine Y status cannot replace the original lost Enable ACK without a disconnect either',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;
 const first=await h.step({ack:false});assert.ok(first.some(r=>decodeAck(r.bytes).reason==='enable_acknowledged'));
 const after=[];for(let n=0;n<4;n++)after.push(...await h.step());
 assert.ok(after.some(r=>decodeAck(r.bytes).reason==='y_enabled'));
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
});
test('fresh legacy calibration can recover after disconnect but retired calibration cannot',async t=>{
 const h=await rig(t);await h.step();const old=h.client.requestCalibrate(h.now);
 const rows=await h.dispatch({ack:false}),retired=rows.find(r=>r.action.action_id===old);
 h.client.disconnect();assert.equal(h.client.receiveAck('simulator',retired.bytes,h.now,h.proof),false);
 for(let n=0;n<2;n++)await h.step();
 const fresh=h.client.requestCalibrate(h.now);assert.ok(fresh&&fresh!==old);await h.dispatch();
 assert.equal(h.client.calibrated,true);assert.equal(h.client.receiveAck('simulator',retired.bytes,h.now,h.proof),false);
 assert.equal(h.client.calibrated,true);assert.deepEqual(h.client.snapshot().granted,[]);
});

test('undelivered initial Enable cannot be renewed by held-Y publication after local disconnect',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();
 h.client.sample({...h.input,source_ns:h.now});
 const original=h.actions.find(x=>decodeAction(x.bytes).action_type==='y');assert.ok(original);
 h.actions=h.actions.filter(x=>decodeAction(x.bytes).action_type!=='y');await h.dispatch();
 assert.equal((await h.rpc({kind:'snapshot'})).operator_enabled,false);
 h.client.disconnect();
 const held=[];for(let n=0;n<3;n++)held.push(...await h.step());
 assert.equal(held.some(x=>x.action.action_type==='y'),false);
 assert.equal((await h.rpc({kind:'snapshot'})).operator_enabled,false);
 h.input.y=false;await h.step();h.input.y=true;
 const fresh=await h.step();assert.ok(fresh.some(x=>decodeAck(x.bytes).reason==='enable_acknowledged'));
 assert.equal(h.client.snapshot().enabled,true);
});

const lifecycleRig=t=>new Harness().start(t,null,null,true,false,false,false,false,true);
async function nativeLifecycle(h){
 const reply=await h.rpc({kind:'feedback'});return new Uint8Array(Buffer.from(reply.raw,'base64'));
}
test('original producer/native/browser lifecycle roundtrip reports support without restoring lost Enable permission',async t=>{
 const h=await lifecycleRig(t);await h.step();h.input.y=true;await h.step({ack:false});h.client.disconnect();
 await h.step();await h.step();
 const raw=await nativeLifecycle(h),before=h.client.snapshot();
 assert.equal(h.client.receiveFeedback('simulator',raw,h.now,h.proof),true);
 const owner=h.client.ownerState(h.now,h.proof);assert.equal(owner.support_enabled,true);assert.equal(owner.operator_enabled,true);
 assert.equal(owner.observed_ns,h.now);assert.equal(owner.observation_ns,h.now);
 assert.equal(owner.clock_epoch,'local-monotonic');assert.equal(owner.phase,'enabled');assert.equal(owner.operation_generation,1);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
 assert.deepEqual(h.client.snapshot().granted,[]);assert.equal(h.intents.length,0);assert.equal(h.client.enableReady(h.now,h.proof),false);
 assert.equal(h.client.status(h.now,h.proof),'Holding');
 assert.equal(h.client.recoveryHint(h.now,h.proof,true),'Release Y, then hold 3s to park');
 assert.equal(h.client.recoveryHint(h.now,h.proof,false),null,'unacquired release cannot choose the other instruction');
 assert.equal(h.client.recoveryHint(h.now+200_000_000n,h.proof,true),null,'old Y cannot supply a current instruction');
 h.input.y=false;await h.step();
 assert.equal(h.client.recoveryHint(h.now,h.proof,false),'Hold Y 3s to park; then enable');
 assert.equal(h.client.ownerState(h.now+250_000_001n,h.proof),null);
 assert.equal(h.client.recoveryHint(h.now+250_000_001n,h.proof,false),null);
 h.client.disconnect();assert.equal(h.client.ownerState(h.now,h.proof),null);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(before.enabled,false);
});
test('collision Hold gives persistent measured-overlap recovery guidance',async t=>{
 const h=await lifecycleRig(t);await h.step();h.input.y=true;await h.step({ack:false});
 // Synthetic collision lifecycle only: this browser test does not inject or claim measured hazard geometry.
 const collision=readJson(await nativeLifecycle(h));
 collision.label='Holding';
 collision.lifecycle={...collision.lifecycle,support_enabled:true,operator_enabled:false,phase:'supported_hold',reason:'collision_threshold'};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(collision),h.now,h.proof),true);
 const owner=h.client.ownerState(h.now,h.proof);
 assert.equal(owner.phase,'supported_hold');assert.equal(owner.reason,'collision_threshold');
 assert.equal(h.client.enableReady(h.now,h.proof),false);
 assert.equal(h.client.recoveryHint(h.now,h.proof,true),"Recovery needs a fresh Y press\nRelease Y, release grips; center sticks");
 h.input.y=false;await h.step();
 assert.equal(h.client.recoveryHint(h.now,h.proof,false),"Collision Hold: release grips; center sticks\nPress and HOLD Y to recover");
 assert.equal(h.client.snapshot().enabled,false,'recovery wording does not grant operator authority');
 assert.equal(h.client.recoveryHint(h.now+250_000_001n,h.proof,false),null,'expired owner evidence suppresses recovery wording');
});

for(const reason of ['collision_threshold','collision_coverage_stale','collision_coverage_unavailable','collision_coverage_expired','collision_recovery_ended','enable_transaction_rejected','park_horizon_or_health_lost','not_collision_threshold'])
test(`v2 recovery hint distinguishes supported Hold reason ${reason}`,async t=>{
 const h=await new Harness().start(t,null,null,true,false,false,false,false,true,false,true);await h.step();h.input.y=true;await h.step();
 const value=readJson(await nativeLifecycle(h));value.label='Holding';value.lifecycle={...value.lifecycle,support_enabled:true,operator_enabled:false,phase:'supported_hold',reason};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
 const collision=reason.startsWith('collision_');
 const delayed=reason.startsWith('collision_coverage_');
 const held=delayed?'Collision check delayed\nRelease Y and grips, then press Y':
   collision?'Release Y; if clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green':null;
 const released=delayed?'Collision check delayed\nRelease grips, then press Y':
   collision?'If clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green':null;
 assert.equal(h.client.recoveryHint(h.now,h.proof,true),held);
 h.input.y=false;await h.step();
 assert.equal(h.client.recoveryHint(h.now,h.proof,false),released);
});
test('v2 active collision recovery retains the collision enforcement warning',async t=>{
 const h=await recoveryFixture(t);const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);await h.dispatch();await h.step();
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 assert.equal(h.client.recoveryHint(h.now,h.proof,true),'RECOVERY: collisions NOT enforced\nRelease Y when clear to resume');
});
test('legacy feedback remains explicitly unknown support and cannot produce a recovery instruction',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();
 const state=h.client.snapshot(),value={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
 stamp:state.stamp,grab_generations:state.grabGenerations,clock_epoch:'robot-clock',original_ns:h.now,label:'Holding',
 observation_sequence:1,stationary:[true,true]};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),true);
 assert.equal(h.client.ownerState(h.now,h.proof),null);assert.equal(h.client.recoveryHint(h.now,h.proof,false),null);
 assert.equal(h.client.snapshot().enabled,false);
});
test('V2 lifecycle rejects malformed, wrong-identity, future, stale and schema-downgrade originals',async t=>{
 const h=await lifecycleRig(t);await h.step();const original=readJson(await nativeLifecycle(h));
 const cases=[
 x=>delete x.lifecycle,x=>delete x.lifecycle.support_enabled,x=>x.lifecycle.extra=true,
 x=>x.lifecycle.support_enabled=1,x=>x.lifecycle.operator_enabled='false',x=>x.lifecycle.phase='unknown',
 x=>x.lifecycle.operation_generation=-1,x=>x.lifecycle.observed_ns=x.original_ns-1n,
 x=>x.lifecycle.observed_ns=h.now+1n,x=>x.original_ns=h.now-250_000_001n,
 x=>x.lifecycle.reason='',x=>x.lifecycle.operator_enabled=true,x=>x.lifecycle.support_enabled=true,
 x=>x.stamp.session_epoch='retired',x=>x.stamp.model_hash='wrong',x=>x.stamp.config_hash='wrong',
 x=>x.stamp.scene_revision++,x=>x.clock_epoch='retired',x=>{x.schema='operator-feedback-v1';delete x.lifecycle;}];
 for(const mutate of cases){
  const client=new ControlClient(h.row.bootstrap,()=>true,()=>true),value=structuredClone(original);mutate(value);
  assert.equal(client.receiveFeedback('simulator',writeJson(value),h.now,h.proof),false);
  assert.equal(client.ownerState(h.now,h.proof),null);assert.equal(client.recoveryHint(h.now,h.proof,false),null);
  assert.equal(client.snapshot().enabled,false);client.close();
 }
 assert.equal(h.client.receiveFeedback('wrong-owner',writeJson(original),h.now,h.proof),false);
});
test('V2 original lifecycle never regresses operation, observation, time or authority generations',async t=>{
 const h=await lifecycleRig(t);await h.step();const first=readJson(await nativeLifecycle(h));
 first.lifecycle.operation_generation=4;first.stamp.calibration_revision+=2n;
 assert.equal(h.client.receiveFeedback('simulator',writeJson(first),h.now,h.proof),true);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 const next={...first,original_ns:h.now,observation_sequence:first.observation_sequence+1n,
 lifecycle:{...first.lifecycle,observed_ns:h.now}};
 const mutations=[x=>x.lifecycle.operation_generation--,x=>x.observation_sequence--,
 x=>x.lifecycle.observed_ns=first.lifecycle.observed_ns,x=>x.stamp.calibration_revision--];
 for(const mutate of mutations){const bad=structuredClone(next);mutate(bad);
  assert.equal(h.client.receiveFeedback('simulator',writeJson(bad),h.now,h.proof),false);}
 assert.equal(h.client.receiveFeedback('simulator',writeJson(next),h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,false);
});

test('original Parked lifecycle after lost Disable ACK retracts local permission and never enables',async t=>{
 const h=await lifecycleRig(t);await h.step();h.input.y=true;await h.step();
 assert.equal(h.client.snapshot().enabled,true);h.input.y=false;await h.step();h.input.y=true;await h.step();
 let disabled;
 for(let n=0;n<32&&!disabled;n++){const rows=await h.step({ack:false,ns:100_000_000});disabled=rows.find(r=>decodeAck(r.bytes).reason==='disable_requested');}
 assert.ok(disabled);assert.equal(h.client.snapshot().enabled,true);
 await assert.rejects(()=>nativeLifecycle(h),error=>error.actual==='ValueError:stopped_requires_bilateral_measured_rest');
 // Disable changes generations; require the fixture's NEW measured rest
 // observation before it may report Parked. The missing Disable ACK remains lost.
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 const owner=h.client.ownerState(h.now,h.proof);
 assert.equal(owner.support_enabled,false);assert.equal(owner.operator_enabled,false);assert.equal(owner.phase,'parked_disabled');
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.status(h.now,h.proof),'Parked');
 assert.equal(h.client.recoveryHint(h.now,h.proof,true),null);assert.deepEqual(h.client.snapshot().granted,[]);
});

test('V2 owner snapshot cannot outlive its older motor observation under clock renewal',async t=>{
 const h=await lifecycleRig(t);await h.step();const raw=readJson(await nativeLifecycle(h));
 raw.original_ns=h.now-230_000_000n;raw.lifecycle.observed_ns=h.now-5_000_000n;
 assert.equal(h.client.receiveFeedback('simulator',writeJson(raw),h.now,h.proof),true);
 const renewed=new ClockProof({epoch:'local-monotonic',localSent:String(h.now-80_000_000n),
  sourceReceived:String(h.now-60_000_000n),sourceSent:String(h.now-60_000_000n),localReceived:String(h.now+1_000_000n),
  lifetime:'1000000000',driftPpm:0});
 assert.ok(h.client.ownerState(h.now+20_000_000n,renewed));
 assert.equal(h.client.ownerState(h.now+20_000_001n,renewed),null);
 assert.equal(h.client.snapshot().enabled,false);
});
test('V2 owner evidence keeps its original accepted proof expiry and rejects foreign renewal',async t=>{
 const h=await lifecycleRig(t);await h.step();const raw=await nativeLifecycle(h),at=String(h.now);
 const short=new ClockProof({epoch:'local-monotonic',localSent:at,sourceReceived:at,sourceSent:at,localReceived:at,lifetime:'20000000',driftPpm:0});
 assert.equal(h.client.receiveFeedback('simulator',raw,h.now,short),true);
 const later=String(h.now+1_000_000n),renewed=new ClockProof({epoch:'local-monotonic',localSent:later,sourceReceived:later,
  sourceSent:later,localReceived:later,lifetime:'1000000000',driftPpm:0});
 assert.ok(h.client.ownerState(h.now+10_000_000n,renewed));
 assert.equal(h.client.ownerState(h.now+20_000_001n,renewed),null);
 const wrong=new ClockProof({epoch:'retired',localSent:later,sourceReceived:later,sourceSent:later,localReceived:later,lifetime:'1000000000',driftPpm:0});
 assert.equal(h.client.ownerState(h.now+10_000_000n,wrong),null);
 assert.equal(h.client.ownerState(h.now-1n,h.proof),null);
});

for(const lostResetAck of [false,true])test('explicit Enable reset disarms browser and native without restoring old targets; lost ACK='+lostResetAck,async t=>{
 const h=await new Harness().start(t,null,null,true,true,false,false,false,false,true);
 await h.step();h.input.y=true;await h.step();h.input.y=false;await h.step();
 assert.equal(h.client.snapshot().enabled,true);
 await h.prepare();await h.grab();
 const oldCalibrationRevision=h.client.snapshot().stamp.calibration_revision;
 h.client.requestStop(h.now);await h.dispatch();h.input.controllers.left.grip=false;await h.step();
 const stoppedStamp=h.client.snapshot();
 h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();
 h.input.b=false;const rows=await h.step({ack:!lostResetAck});
 const reset=rows.find(r=>decodeAck(r.bytes).reason==='reset_acknowledged');assert.ok(reset);
 const robot=await h.rpc({kind:'snapshot'});
 assert.equal(robot.operator_enabled,false);assert.equal(robot.calibrated,false);
 if(lostResetAck){
   assert.equal(h.client.snapshot().stopped,true);
   assert.equal(h.client.receiveAck('simulator',reset.bytes,h.now,h.proof),true);
 }
 assert.equal(h.client.snapshot().stopped,false);assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.client.calibrated,false);assert.deepEqual(h.client.snapshot().granted,[]);
 assert.ok(h.client.snapshot().stamp.calibration_revision>oldCalibrationRevision);
 const oldFeedback={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
 stamp:stoppedStamp.stamp,grab_generations:stoppedStamp.grabGenerations,clock_epoch:'robot-clock',
 original_ns:h.now,label:'Active',observation_sequence:9999,stationary:[false,false]};
 assert.equal(h.client.receiveFeedback('simulator',writeJson(oldFeedback),h.now,h.proof),false);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
 h.input.controllers.left.stick=[0,-.85];h.input.controllers.right.stick=[0,-.85];
 h.input.controllers.right.stick_pressed=true;h.input.head=zero;
 const blocked=await h.step();assert.equal(blocked.some(r=>['body','head','begin_grab'].includes(r.action.action_type)),false);
 assert.equal(h.client.requestCalibrate(h.now),null);
 h.input.controllers.left.stick=[0,0];h.input.controllers.right.stick=[0,0];h.input.controllers.right.stick_pressed=false;
 h.input.y=false;await h.step();h.input.y=true;const enabled=await h.step();
 assert.ok(enabled.some(r=>decodeAck(r.bytes).reason==='enable_acknowledged'));
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);
 h.input.y=false;await h.step();assert.ok(h.client.requestCalibrate(h.now));await h.dispatch();
 assert.equal(h.client.calibrated,true);assert.deepEqual(h.client.snapshot().granted,[]);
 await h.step();h.input.controllers.left.grip=true;await h.step();await h.grab();assert.ok(h.client.authority('left',h.now));
});

test('Y held across explicit reset cannot become a new Enable press',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;await h.step();
 h.input.y=false;await h.step();await h.prepare();h.input.controllers.left.grip=false;
 h.input.b=true;await h.step();h.input.b=false;await h.step();
 h.input.y=true;h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();
 h.input.b=false;const reset=await h.step();assert.ok(reset.some(r=>decodeAck(r.bytes).reason==='reset_acknowledged'));
 for(let n=0;n<4;n++)await h.step();assert.equal(h.client.snapshot().enabled,false);
 h.input.y=false;await h.step();h.input.y=true;const fresh=await h.step();
 assert.ok(fresh.some(r=>decodeAck(r.bytes).reason==='enable_acknowledged'));
});

test('a delayed reset ACK and old positive feedback cannot cross a newer Stop fence',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;await h.step();
 h.input.y=false;await h.step();await h.prepare();h.input.controllers.left.grip=false;
 h.input.b=true;await h.step();h.input.b=false;await h.step();
 h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();
 h.input.b=false;const rows=await h.step({ack:false}),reset=rows.find(r=>decodeAck(r.bytes).reason==='reset_acknowledged');assert.ok(reset);
 h.client.requestStop(h.now);await h.dispatch();
 assert.equal(h.client.receiveAck('simulator',reset.bytes,h.now,h.proof),false);
 assert.equal(h.client.snapshot().stopped,true);
 const native=await h.rpc({kind:'snapshot'});assert.equal(native.operator_enabled,false);
 const ack=decodeAck(reset.bytes),before=h.client.snapshot();
 const old={schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',
 stamp:{...ack,grab_generation:0},grab_generations:ack.grab_generations,clock_epoch:'robot-clock',
 original_ns:h.now,label:'Active',observation_sequence:9999,stationary:[false,false]};
 // Feedback contains the exact old authority stamp, despite a fresh forged timestamp.
 old.stamp=Object.fromEntries(Object.keys(before.stamp).map(k=>[k,ack[k]]));
 assert.equal(h.client.receiveFeedback('simulator',writeJson(old),h.now,h.proof),false);
 assert.equal(h.client.snapshot().stopped,true);assert.deepEqual(h.client.snapshot().granted,[]);
});


test('genuine local loss recovers only through released Y exact3s Park and fresh Enable',async t=>{
 const h=await lifecycleRig(t);await h.step();h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 h.client.disconnect();await h.step();assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 assert.equal(h.client.enableReady(h.now,h.proof),false);assert.equal(h.client.recoveryHint(h.now,h.proof,true),'Release Y, then hold 3s to park');
 h.input.y=false;await h.step();assert.equal(h.client.recoveryHint(h.now,h.proof,false),'Hold Y 3s to park; then enable');
 h.input.y=true;await h.step();const pressed=h.now;let rows=[];
 for(let n=0;n<29;n++)rows.push(...await h.step({ns:100_000_000}));
 rows.push(...await h.step({ns:99_999_999}));assert.equal(h.now-pressed,2_999_999_999n);
 assert.equal(rows.some(r=>decodeAck(r.bytes).reason==='disable_requested'),false);assert.equal((await h.rpc({kind:'snapshot'})).operator_enabled,true);
 rows=await h.step({ns:1});assert.equal(h.now-pressed,3_000_000_000n);assert.ok(rows.some(r=>decodeAck(r.bytes).reason==='disable_requested'));
 await h.step();assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.ownerState(h.now,h.proof).operator_enabled,false);
 await h.step();assert.equal(h.client.snapshot().enabled,false,'held Y cannot reenable');
 h.input.y=false;await h.step();h.input.y=true;rows=await h.step();assert.ok(rows.some(r=>decodeAck(r.bytes).reason==='enable_acknowledged'));
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);assert.deepEqual(h.client.snapshot().granted,[]);
});


test('Linear 4310 trigger pressure survives original-time browser/Python action wire',async t=>{
 const h=await new Harness().start(t,null,null,true,'direct',false,false,false,false,false,false,null,true);
 await h.step();
 h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 h.input.y=false;await h.step();assert.ok(h.client.requestCalibrate(h.now));await h.dispatch();
 h.input.controllers.left.trigger=.5;
 h.input.controllers.right.trigger=1;
 const body=(await h.step({ns:34_000_000})).find(r=>r.action.action_type==='body');
 assert.ok(body);
 assert.equal(decodeAck(body.bytes).accepted,true);
 assert.equal(body.action.source_time_ns,h.now);
 assert.deepEqual(body.action.payload.controls.triggers.map(Number),[.5,1]);
 h.input.controllers.right.tracked=false;
 h.input.controllers.left.trigger=0;
 const next=(await h.step({ns:34_000_000})).find(r=>r.action.action_type==='body');
 assert.deepEqual(next.action.payload.controls.triggers,[0n,null]);
});

test('direct sticks carry no-click torso bytes and independent neutral/expiry fences through native owner',async t=>{
 const h=await new Harness().start(t,null,null,true,'direct');
 h.input.controllers.left.stick=[0,-1];h.input.controllers.right.stick=[0,-1];
 await h.step();h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 await h.step();h.client.requestCalibrate(h.now);await h.dispatch();
 await h.step({ns:34_000_000});
 let row=await h.rpc({kind:'snapshot'});assert.equal(row.body.forward_m_s,0);assert.equal(row.body.lift_m_s,0);
 h.input.controllers.right.stick=[1,0];await h.step({ns:34_000_000});
 h.input.controllers.right.stick=[1,-1];let rows=await h.step({ns:34_000_000});
 const wire=rows.find(r=>r.action.action_type==='body');assert.ok(wire);
 assert.equal(wire.action.payload.controls.r3,false);assert.equal(wire.action.payload.controls.l3,false);
 row=await h.rpc({kind:'snapshot'});assert.equal(row.body.forward_m_s,0);assert.equal(row.body.lift_m_s,.02);
 h.input.controllers.right.stick_pressed=true;await h.step({ns:34_000_000});
 row=await h.rpc({kind:'snapshot'});assert.equal(row.body.lift_m_s,.02);
 h.input.controllers.left.stick=[0,0];await h.step({ns:34_000_000});
 h.input.controllers.left.stick=[0,-1];h.input.controllers.right.stick=[0,0];await h.step({ns:34_000_000});
 row=await h.rpc({kind:'snapshot'});assert.equal(row.body.forward_m_s,.2);assert.equal(row.body.lift_m_s,0);
 await h.rpc({kind:'advance',ns:200_000_000});row=await h.rpc({kind:'snapshot'});
 assert.equal(row.body.forward_m_s,0);assert.equal(row.body.lift_m_s,0);
 h.input.controllers.right.stick=[0,-1];await h.step({ns:34_000_000});
 row=await h.rpc({kind:'snapshot'});assert.equal(row.body.forward_m_s,0);assert.equal(row.body.lift_m_s,0);
 h.input.controllers.right.stick=[0,0];await h.step({ns:34_000_000});
 h.input.controllers.right.stick=[0,-1];await h.step({ns:34_000_000});
 row=await h.rpc({kind:'snapshot'});assert.equal(row.body.forward_m_s,0);assert.equal(row.body.lift_m_s,.02);
 h.input.b=true;await h.step();row=await h.rpc({kind:'snapshot'});
 assert.equal(row.body.forward_m_s,0);assert.equal(row.body.lift_m_s,0);
});

async function recoveryFixture(t,profile=null,heartbeat=null){
 const h=await new Harness().start(t,heartbeat,null,true,false,false,false,false,true,false,true,profile);
 await h.step();h.input.y=true;await h.step();assert.equal(h.client.snapshot().enabled,true);
 h.input.y=false;await h.step();assert.ok(h.client.requestCalibrate(h.now));await h.dispatch();
 await h.rpc({kind:'collision_hold'});await h.step();
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 await h.step();h.input.y=true;await h.step();
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 await h.step();assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.calibrated,false);
 assert.equal(h.client.selectionReady('left',h.now),true);
 h.input.controllers.left.grip=true;await h.step();
 return h;
}
for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])for(const kind of ['recovery','enable'])
test(`${profile}: ${kind} ACK carrying a newer Stop never grants authority`,async t=>{
 let h,row;
 if(kind==='recovery'){
  h=await recoveryFixture(t,profile);const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
  row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);
 }else{
  h=await new Harness().start(t,null,null,true,false,false,false,false,true,false,true,profile);await h.step();h.input.y=true;
  row=(await h.step({ack:false})).find(x=>decodeAck(x.bytes).reason==='enable_acknowledged');
 }
 assert.ok(row);const before=h.client.snapshot(),wire=readJson(row.bytes);wire.stop_generation+=1n;
 assert.equal(h.client.receiveAck('simulator',writeJson(wire),h.now,h.proof),false);
 const after=h.client.snapshot();assert.equal(after.stopped,true);assert.equal(after.enabled,false);assert.equal(after.calibrated,false);
 assert.deepEqual(after.granted,[]);assert.equal(after.stamp.stop_generation,before.stamp.stop_generation+1);
});
for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])
test(`${profile}: enabled uncalibrated cannot request a direct recovery grab`,async t=>{
 const h=await new Harness().start(t,null,null,true,false,false,false,false,true,false,true,profile);await h.step();h.input.y=true;await h.step();
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);await h.step();h.input.controllers.left.grip=true;await h.step();
 assert.equal(h.client.selectionReady('left',h.now),false);const n=h.actions.length;assert.equal(h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now),null);assert.equal(h.actions.length,n);
});
for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])
test(`${profile}: released and repressed Y cannot validate the prior recovery ACK`,async t=>{
 const h=await recoveryFixture(t,profile);const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);const row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);assert.ok(row);
 const old=h.lastYLease;h.input.y=false;await h.step();h.input.y=true;const repressed=await h.step();
 assert.ok(repressed.some(x=>x.action.action_type==='y'&&x.action.payload.pressed&&decodeAck(x.bytes).accepted));assert.ok(h.lastYLease>old);
 const before=h.client.snapshot();assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);const after=h.client.snapshot();
 assert.equal(after.enabled,before.enabled);assert.equal(after.calibrated,before.calibrated);assert.deepEqual(after.granted,before.granted);assert.deepEqual(after.stamp,before.stamp);
});
test('malformed Y cannot consume an acquired priority B edge',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();const before=h.client.snapshot(),bad={...h.input,source_ns:h.now+1n,b:true,y:undefined};
 assert.throws(()=>h.client.sample(bad));assert.deepEqual(h.client.snapshot(),before);
 h.actions=[];h.client.sample({...h.input,source_ns:h.now+2n,b:true,y:false});const b=h.actions.map(x=>({...decodeAction(x.bytes),priority:x.priority})).find(x=>x.action_type==='b'&&x.payload.pressed);
 assert.ok(b);assert.equal(b.priority,true);assert.equal(b.source_time_ns,h.now+2n);assert.equal(b.payload.edge_source_ns,h.now+2n);
});
for(const type of ['stop','b'])
test(`WAN bounded pending retains exact ${type} Stop ACK through zero-heartbeat saturation`,async t=>{
 const h=await new Harness().start(t,null,null,true,false,false,false,false,false,false,false,'wan-mujoco-v1');await h.step();assert.equal(h.row.bootstrap.state_heartbeat_ns,undefined);
 let row;if(type==='stop'){h.client.requestStop(h.now);row=(await h.dispatch({ack:false})).find(x=>x.action.action_type==='stop');}
 else{h.input.b=true;row=(await h.step({ack:false})).find(x=>x.action.action_type==='b'&&x.action.payload.pressed&&decodeAck(x.bytes).reason==='stopped');}
 assert.ok(row);h.input.y=true;for(let i=0;i<32;i++)await h.step({ack:false,ns:11_000_000});assert.ok(h.client.snapshot().pending<=256);
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),true);assert.equal(h.client.snapshot().stopped,true);
});
test('WAN bounded pending retains an exact B reset ACK through zero-heartbeat saturation',async t=>{
 const h=await new Harness().start(t,null,null,true,false,false,false,false,false,false,false,'wan-mujoco-v1');await h.step();h.input.y=true;await h.step();h.input.y=false;await h.step();await h.prepare();h.input.controllers.left.grip=false;
 h.input.b=true;await h.step();h.input.b=false;await h.step();h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();h.input.b=false;
 const resetRows=await h.step({ack:false});const row=resetRows.find(x=>decodeAck(x.bytes).reason==='reset_acknowledged');assert.ok(row,JSON.stringify(resetRows.map(x=>decodeAck(x.bytes).reason)));assert.equal(h.client.snapshot().stopped,true);
 for(let i=0;i<32;i++)await h.step({ack:false,ns:11_000_000});assert.ok(h.client.snapshot().pending<=256);
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),true);assert.equal(h.client.snapshot().stopped,false);assert.equal(h.client.snapshot().enabled,false);
});
for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])for(const age of [199_999_999n,200_000_000n])
test(`${profile}: Y lease alone gates recovery ACK at ${age}ns`,async t=>{
 const h=await recoveryFixture(t,profile,'50000000'),lease=h.lastYLease;
 const renewals=await h.step({ack:false,ns:100_000_000});for(const update of renewals)if(update.action.action_type!=='y')assert.equal(h.client.receiveAck('simulator',update.bytes,h.now,h.proof),true);
 const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);const row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);assert.ok(row);
 const receipt=lease+age;assert.ok(receipt-row.action.source_time_ns<200_000_000n,'grab request remains inside local 200ms limit');assert.ok(receipt-h.now<200_000_000n,'health and controller remain fresh');h.now=receipt;
 const accepted=h.client.receiveAck('simulator',row.bytes,h.now,h.proof);assert.equal(accepted,age<200_000_000n);assert.equal(h.client.snapshot().enabled,accepted);assert.deepEqual(h.client.snapshot().granted,accepted?['left']:[]);
});
test('invalid recovery witness still latches an authenticated newer Stop',async t=>{
 const h=await recoveryFixture(t,'wan-mujoco-v1');const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);const row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);assert.ok(row);
 h.input.y=false;await h.step();const before=h.client.snapshot(),wire=readJson(row.bytes);wire.stop_generation=BigInt(before.stamp.stop_generation)+1n;
 assert.equal(h.client.receiveAck('simulator',writeJson(wire),h.now,h.proof),false);const after=h.client.snapshot();assert.equal(after.stopped,true);assert.equal(after.enabled,false);assert.equal(after.calibrated,false);assert.deepEqual(after.granted,[]);assert.equal(after.stamp.stop_generation,before.stamp.stop_generation+1);
});
test('release after a discarded recovery ACK reaches the owner with the old generation',async t=>{
 const h=await recoveryFixture(t,'wan-mujoco-v1');const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);const row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);assert.ok(row);assert.equal(decodeAck(row.bytes).accepted,true);
 h.input.y=false;h.input.controllers.left.grip=false;const rows=await h.step();assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);
 const release=rows.find(r=>r.action.action_type==='release'&&r.action.channel==='left');assert.ok(release);assert.equal(decodeAck(release.bytes).accepted,true);assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('WAN recovery ACK requires fresh original focus and both tracking leases',async t=>{
 const h=await recoveryFixture(t,'wan-mujoco-v1');const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);const row=(await h.dispatch({ack:false})).find(x=>x.action.action_id===id);assert.ok(row);const start=h.now;
 const later=await h.step({ack:false,ns:180_000_000});const renewal=later.find(r=>r.action.action_type==='y'&&r.action.payload.pressed&&decodeAck(r.bytes).accepted);assert.ok(renewal);assert.equal(h.client.receiveAck('simulator',renewal.bytes,h.now,h.proof),true);
 h.now=start+201_000_000n;const before=h.client.snapshot();assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);const after=h.client.snapshot();assert.equal(after.enabled,before.enabled);assert.equal(after.calibrated,before.calibrated);assert.deepEqual(after.granted,before.granted);
});

for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])
test(`${profile}: disabled collision recovery permits a fresh right-hand direct grab`,async t=>{
 const h=await recoveryFixture(t,profile);h.input.controllers.left.grip=false;h.input.controllers.right.grip=true;await h.step();
 const id=h.client.requestDirectGrab('right',h.shown,[0,0,0],h.now);assert.ok(id);const row=(await h.dispatch()).find(x=>x.action.action_id===id);assert.ok(row);assert.equal(decodeAck(row.bytes).reason,'recovery_grab_acknowledged');assert.deepEqual(h.client.snapshot().granted,['right']);
});
test('held-Y direct recovery acquires from collision Hold through exact owner ACK, not feedback',async t=>{
 const h=await recoveryFixture(t);
 const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
 const rows=await h.dispatch({ack:false}),row=rows.find(x=>x.action.action_id===id);assert.ok(row);
 const ack=decodeAck(row.bytes);assert.equal(ack.accepted,true);assert.equal(ack.reason,'recovery_grab_acknowledged');
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,false,'positive lifecycle never supplies recovery authority');
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,true);
 assert.deepEqual(h.client.snapshot().granted,['left']);
});
for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])for(const age of [199_999_999n,200_000_000n])
test(`${profile}: recovery grab ACK requires original Y lease younger than 200ms at ${age}ns`,async t=>{
 const h=await recoveryFixture(t,profile);const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
 const rows=await h.dispatch({ack:false}),row=rows.find(x=>x.action.action_id===id);assert.ok(row);assert.equal(decodeAck(row.bytes).reason,'recovery_grab_acknowledged');
 assert.equal(typeof h.lastYLease,'bigint');const receipt=h.lastYLease+age;assert.ok(receipt>=h.now);h.now=receipt;
 const accepted=h.client.receiveAck('simulator',row.bytes,h.now,h.proof);assert.equal(accepted,age<200_000_000n);
 assert.equal(h.client.snapshot().enabled,accepted);assert.equal(h.client.calibrated,accepted);assert.deepEqual(h.client.snapshot().granted,accepted?['left']:[]);
});

for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])
test(`${profile}: same-edge renewed Y lease permits a fresh recovery ACK`,async t=>{
 const h=await recoveryFixture(t,profile,'50000000'),old=h.lastYLease;const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
 const rows=await h.dispatch({ack:false}),row=rows.find(x=>x.action.action_id===id);assert.ok(row);
 await h.step({ns:100_000_000});assert.ok(h.lastYLease>old,'renewal must have its own acknowledged original source');
 h.now=old+200_000_000n;assert.ok(h.now>=h.lastYLease);assert.ok(h.now-h.lastYLease<200_000_000n);
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),true);assert.deepEqual(h.client.snapshot().granted,['left']);
});
for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])for(const loss of ['release','grip','focus','stop','controller'])
test(`${profile}: ${loss} fences pending recovery ACK`,async t=>{
 const h=await recoveryFixture(t,profile);const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
 const rows=await h.dispatch({ack:false}),row=rows.find(x=>x.action.action_id===id);assert.ok(row);
 if(loss==='release'){h.input.y=false;await h.step();}
 if(loss==='grip'){h.input.controllers.left.grip=false;await h.step();}
 if(loss==='focus'){h.input.focus=false;await h.step();}
 if(loss==='stop'){h.client.requestStop(h.now);}
 if(loss==='controller'){
  // Reordered callback: receipt predates the latest acquired controller pose.
  const receipt=h.now+50_000_000n;await h.step({ack:false,ns:100_000_000});h.now=receipt;
 }
 const before=h.client.snapshot(),calibrated=h.client.calibrated;
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);
 const after=h.client.snapshot();assert.equal(after.enabled,before.enabled);assert.equal(h.client.calibrated,calibrated);
 assert.deepEqual(after.granted,before.granted);assert.deepEqual(after.stamp,before.stamp);assert.deepEqual(after.grabGenerations,before.grabGenerations);
});

test('Y release fences a pending recovery grab ACK',async t=>{
 const h=await recoveryFixture(t);const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
 const rows=await h.dispatch({ack:false}),row=rows.find(x=>x.action.action_id===id);
 h.input.y=false;await h.step();
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);
 assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('B Stop defeats held-Y direct recovery',async t=>{
 const h=await recoveryFixture(t);h.client.requestStop(h.now);await h.dispatch();
 assert.equal(h.client.selectionReady('left',h.now),false);
 assert.equal(h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now),null);
 assert.equal(h.client.snapshot().stopped,true);
});
test('collision Stop requires deliberate B reset, then released/fresh Y and a new direct grab',async t=>{
 const h=await recoveryFixture(t);h.client.requestStop(h.now);await h.dispatch();
 h.input.controllers.left.grip=false;await h.step();
 assert.equal(h.client.snapshot().stopped,true);
 assert.equal(h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now),null);
 // Y stays held through Stop and reset; it cannot clear Stop or rearm.
 h.input.b=true;await h.step();for(let n=0;n<120;n++)await h.step();
 h.input.b=false;const rows=await h.step();
 assert.ok(rows.some(r=>decodeAck(r.bytes).reason==='reset_acknowledged'));
 assert.equal(h.client.snapshot().stopped,false);assert.equal(h.client.snapshot().enabled,false);
 assert.equal(h.client.calibrated,false);assert.deepEqual(h.client.snapshot().granted,[]);
 await h.step();assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 assert.equal(h.client.selectionReady('left',h.now),false,'held Y across reset cannot resume');
 h.input.y=false;await h.step();h.input.y=true;await h.step();
 assert.equal(h.client.receiveFeedback('simulator',await nativeLifecycle(h),h.now,h.proof),true);
 await h.step();assert.equal(h.client.selectionReady('left',h.now),true);
 h.input.controllers.left.grip=true;await h.step();
 const id=h.client.requestDirectGrab('left',h.shown,[0,0,0],h.now);assert.ok(id);
 const grabbed=await h.dispatch();assert.ok(grabbed.some(r=>decodeAck(r.bytes).reason==='recovery_grab_acknowledged'));
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,true);
 assert.deepEqual(h.client.snapshot().granted,['left']);
});

const BATCH_PRESENTATION='latest_presented_with_genuine_input_v1';
const batchRig=t=>new Harness().start(t,'50000000',null,true,false,true,false,BATCH_PRESENTATION);
test('batched presentation keeps latest original shown identity until a genuine input batch and exact ACK',async t=>{
 const h=await batchRig(t);h.presentation();const old=h.shown;
 h.row=await h.rpc({kind:'advance',ns:1_000_000});h.now=BigInt(h.row.now);h.presentation();
 const shown=structuredClone(h.shown);assert.equal(h.actions.length,0);assert.equal(h.client.snapshot().pending,0);
 h.row=await h.rpc({kind:'advance',ns:17_000_000,frame:false});h.now=BigInt(h.row.now);
 assert.equal(h.row.metadata.capture.source.original_ns,String(shown.presented_ns));
 h.client.sample({...h.input,source_ns:h.now});
 const wire=h.actions.map(p=>decodeAction(p.bytes)),p=wire.at(-1);
 assert.equal(wire.length,9);assert.equal(p.action_type,'presentation');assert.equal(p.source_time_ns,shown.presented_ns);
 assert.equal(p.payload.presented_frame.presented_ns,shown.presented_ns);assert.equal(p.payload.presented_frame.valid_until_ns,shown.valid_until_ns);
 assert.equal(p.payload.presented_frame.reference.frame_id,BigInt(shown.reference.frame_id));
 assert.notEqual(p.payload.presented_frame.reference.frame_id,BigInt(old.reference.frame_id));
 const rows=await h.dispatch({ack:false}),pr=rows.find(r=>r.action.action_type==='presentation');assert.equal(decodeAck(pr.bytes).accepted,true);
 for(const r of rows)assert.equal(h.client.receiveAck('simulator',r.bytes,h.now,h.proof),true);
 assert.equal(h.client.receiveAck('simulator',pr.bytes,h.now,h.proof),false,'An original ACK has one consumer');
 assert.equal(h.client.snapshot().enabled,false);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('batched presentation never sends idle or suppressed-input standalone traffic and does not repeat a shown source',async t=>{
 const h=await batchRig(t);await h.step();h.presentation();assert.equal(h.actions.length,0);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();
 const shown=structuredClone(h.shown);h.client.sample({...h.input,source_ns:h.now});
 assert.equal(h.actions.length,0,'Every physical state is still within its50ms publication interval');
 h.row=await h.rpc({kind:'advance',ns:34_000_000});h.now=BigInt(h.row.now);h.client.sample({...h.input,source_ns:h.now});
 const packets=h.actions.map(p=>decodeAction(p.bytes));assert.equal(packets.length,9);
 assert.equal(packets.at(-1).source_time_ns,shown.presented_ns);await h.dispatch();
 h.row=await h.rpc({kind:'advance',ns:50_000_000});h.now=BigInt(h.row.now);h.client.sample({...h.input,source_ns:h.now});
 assert.equal(h.actions.map(p=>decodeAction(p.bytes)).some(a=>a.action_type==='presentation'),false);
});
for(const missing of ['null','expired','unusable','retired'])
test('batched presentation clears '+missing+' without a later replay',async t=>{
 const h=await batchRig(t);h.presentation();
 if(missing==='null')h.client.setPresentation(null);
 if(missing==='expired')h.now=h.shown.valid_until_ns;
 if(missing==='unusable')assert.throws(()=>h.client.setPresentation(h.shown,{},h.now,h.proof));
 if(missing==='retired')h.client.close();
 h.client.sample({...h.input,source_ns:h.now});
 assert.equal(h.actions.map(p=>decodeAction(p.bytes)).some(a=>a.action_type==='presentation'),false);
 h.now+=50_000_000n;h.client.sample({...h.input,source_ns:h.now});
 assert.equal(h.actions.map(p=>decodeAction(p.bytes)).some(a=>a.action_type==='presentation'),false);
});
for(const age of [199_999_999n,200_000_000n])
test('batched presentation original source lifetime is strict at '+age,async t=>{
 const h=await batchRig(t),frame=h.presentation(),shown={...h.shown,valid_until_ns:h.now+500_000_000n};h.client.setPresentation(shown,frame,h.now,h.proof);
 h.now+=age;h.client.sample({...h.input,source_ns:h.now});
 const packets=h.actions.map(p=>decodeAction(p.bytes)).filter(a=>a.action_type==='presentation');assert.equal(packets.length,age<200_000_000n?1:0);
 if(packets.length)assert.equal(packets[0].source_time_ns,shown.presented_ns);
});
test('batched presentation shares a genuine Y-only edge without changing Stop priority or Enable ACK requirements',async t=>{
 const h=await batchRig(t);await h.step();
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();h.input.y=true;
 h.client.sample({...h.input,source_ns:h.now});assert.deepEqual(h.actions.map(p=>decodeAction(p.bytes).action_type),['y','presentation']);
 const rows=await h.dispatch({ack:false}),enabled=rows.find(r=>decodeAck(r.bytes).reason==='enable_acknowledged');assert.ok(enabled);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.receiveAck('simulator',enabled.bytes,h.now,h.proof),true);
 assert.equal(h.client.snapshot().enabled,true);assert.equal(h.client.calibrated,false);assert.equal(h.intents.length,0);
 h.row=await h.rpc({kind:'advance',ns:17_000_000});h.now=BigInt(h.row.now);h.presentation();h.input.b=true;
 h.client.sample({...h.input,source_ns:h.now});assert.ok(h.actions.some(p=>p.priority&&decodeAction(p.bytes).action_type==='b'));
 await h.dispatch();assert.equal(h.client.snapshot().stopped,true);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('batched presentation creates no accepted action when all genuine ordinary offers are refused',async t=>{
 const h=await batchRig(t);h.presentation();h.client.sendAction=()=>false;
 h.client.sample({...h.input,source_ns:h.now});assert.equal(h.actions.length,0);assert.equal(h.client.snapshot().counts.sent,0);
});
test('batched presentation bootstrap startup still requires all exact state and presentation ACKs',async t=>{
 const h=await batchRig(t);await h.step({ack:false});const state=h.client.snapshot();
 h.client.receiveFeedback('simulator',writeJson({schema:'operator-feedback-v1',robot_id:'sim',participant_id:'operator',stamp:state.stamp,grab_generations:state.grabGenerations,clock_epoch:'robot-clock',original_ns:h.now,label:'Disabled',observation_sequence:1,stationary:[true,true]}),h.now,h.proof);
 assert.equal(h.client.enableReady(h.now,h.proof),false);assert.equal(h.client.snapshot().enabled,false);
});

test('batched presentation stays absent when only independent priority B and Stop are accepted',async t=>{
 const h=await batchRig(t);h.presentation();
 h.client.sendAction=(bytes,priority)=>{if(!priority)return false;h.actions.push({bytes,priority});return true;};
 h.input.b=true;h.client.sample({...h.input,source_ns:h.now});
 assert.deepEqual(h.actions.map(p=>[decodeAction(p.bytes).action_type,p.priority]),[['b',true]]);
 assert.ok(h.client.requestStop(h.now));
 assert.deepEqual(h.actions.map(p=>[decodeAction(p.bytes).action_type,p.priority]),[['b',true],['stop',true]]);
 assert.equal(h.actions.some(p=>decodeAction(p.bytes).action_type==='presentation'),false);
 assert.equal(h.client.snapshot().enabled,false);assert.equal(h.intents.length,0);
});

for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])test(`${profile}: delayed exact B ACK never renews authority`,async t=>{
 const h=await rig(t);h.client.close();
 h.client=new ControlClient({...h.row.bootstrap,latency_profile:profile},(bytes,priority)=>{h.actions.push({bytes,priority});return true;},bytes=>{h.intents.push(readJson(bytes));return true;});
 h.input.b=true;const rows=await h.step({ack:false});
 const stop=rows.find(r=>r.action.action_type==='b'&&decodeAck(r.bytes).accepted);assert.ok(stop);
 h.now+=300_000_000n;
 assert.equal(h.client.receiveAck('simulator',stop.bytes,h.now,h.proof),profile!=='local-v1');
 assert.equal(h.client.snapshot().stopped,true);assert.deepEqual(h.client.snapshot().granted,[]);assert.equal(h.intents.length,0);
 assert.equal(h.client.receiveAck('simulator',stop.bytes,h.now,h.proof),false,'each ACK has a single consumer');
});

for(const profile of ['local-v1','wan-mujoco-v1','wan-mujoco-v2'])test(`${profile}: late ACK retires expired pending without an acquired sample or authority`,async t=>{
 const h=await rig(t);h.client.close();
 h.client=new ControlClient({...h.row.bootstrap,latency_profile:profile},(bytes,priority)=>{h.actions.push({bytes,priority});return true;},bytes=>{h.intents.push(readJson(bytes));return true;});
 h.input.b=true;const rows=await h.step({ack:false});assert.ok(h.client.snapshot().pending>0);
 const before=h.client.snapshot();h.now+=1_500_000_000n;
 for(const row of rows)assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),false);
 const after=h.client.snapshot();assert.equal(after.pending,0);assert.equal(after.stopped,true);assert.equal(after.calibrated,false);assert.deepEqual(after.granted,[]);assert.equal(h.intents.length,0);
 assert.equal(after.counts.sent,before.counts.sent);assert.ok(after.counts.expired>before.counts.expired);
});

for(const age of [499_999_999n,500_000_000n])
test(`wan-mujoco-v2: ordinary tracking ACK expires at ${age}ns`,async t=>{
 const h=await new Harness().start(t,null,null,true,false,false,false,false,false,false,false,'wan-mujoco-v2');
 const rows=await h.step({ack:false}),row=rows.find(x=>x.action.action_type==='tracking'&&x.action.channel==='left');assert.ok(row);
 h.now=row.action.source_time_ns+age;
 assert.equal(h.client.receiveAck('simulator',row.bytes,h.now,h.proof),age<500_000_000n);
});

test('local 1000ms ordinary wait: late Enable ACK cannot renew expired input authority',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;
 const rows=await h.step({ack:false}),enabled=rows.find(r=>decodeAck(r.bytes).reason==='enable_acknowledged');assert.ok(enabled);
 h.row=await h.rpc({kind:'advance',ns:201_000_000});h.now=BigInt(h.row.now);
 h.client.receiveAck('simulator',enabled.bytes,h.now,h.proof);
 assert.equal(h.client.calibrated,false);assert.equal(h.client.selectionReady('left',h.now),false);assert.equal(h.client.authority('left',h.now),null);assert.equal(h.client.goal('left',h.now),null);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('local 1000ms ordinary wait: Enable ACK at 500ms remains expired',async t=>{
 const h=await new Harness().start(t,null,null,true);await h.step();h.input.y=true;
 const rows=await h.step({ack:false}),enabled=rows.find(r=>decodeAck(r.bytes).reason==='enable_acknowledged');assert.ok(enabled);
 h.row=await h.rpc({kind:'advance',ns:500_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveAck('simulator',enabled.bytes,h.now,h.proof),false);assert.equal(h.client.snapshot().enabled,false);assert.equal(h.client.authority('left',h.now),null);
});
test('local 1000ms ordinary wait: tracking ACK after 200ms cannot refresh original input',async t=>{
 const h=await new Harness().start(t,null,null,true);const rows=await h.step({ack:false});
 const tracking=rows.find(r=>r.action.action_type==='tracking'&&r.action.channel==='left');assert.ok(tracking);
 h.row=await h.rpc({kind:'advance',ns:201_000_000});h.now=BigInt(h.row.now);
 assert.equal(h.client.receiveAck('simulator',tracking.bytes,h.now,h.proof),false);assert.equal(h.client.selectionReady('left',h.now),false);assert.equal(h.client.authority('left',h.now),null);
});
