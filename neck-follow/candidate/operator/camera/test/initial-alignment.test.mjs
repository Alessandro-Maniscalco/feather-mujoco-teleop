import test from 'node:test';import assert from 'node:assert/strict';
import fs from 'node:fs';
import {ControlClient} from '../control-client.mjs';
import {ClockProof} from '../rgb-view.mjs';
import {decodeAction,writeJson} from '../control-wire.mjs';
const I=[[1,0,0],[0,1,0],[0,0,1]],zero={position:[0,0,0],orientation:[0,0,0,1]},CAL=2_000_000_000n,AGE=277_400_000n;
function fixture(policy='enable_reserved_revision_exact500ms_v1'){
 const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser-clock',robot_clock_epoch:'robot-clock',feedback_schema:'operator-feedback-v2',requires_enable:true,...(policy==='legacy'?{}:{initial_alignment_policy:policy}),
 stamp:{session_epoch:'session',config_hash:'config',model_hash:'model',grab_generation:0,stop_generation:0,scene_revision:0,calibration_revision:0},grab_generations:[1,1],rotation_bx:I};
 const actions=[],intents=[],client=new ControlClient(bootstrap,b=>{actions.push(decodeAction(b));return true;},b=>{intents.push(b);return true;});
 const input={focus:true,neutral:true,b:false,y:false,head:structuredClone(zero),controllers:{left:{tracked:true,grip:false,pose:structuredClone(zero)},right:{tracked:true,grip:false,pose:structuredClone(zero)}}};
 const sample=(at,y=input.y)=>{input.y=y;client.sample({...input,source_ns:at});return actions.at(-1);};
 const proof=at=>new ClockProof({epoch:'robot-clock',localSent:String(at),sourceReceived:String(at),sourceSent:String(at),localReceived:String(at),lifetime:'10000000000',driftPpm:0});
 const ack=(a,at,reason='calibration_result',calibration=1)=>writeJson({version:1,kind:'action_ack',action_type:a.action_type,action_id:a.action_id,sequence:a.sequence,robot_id:a.robot_id,participant_id:a.participant_id,channel:a.channel,accepted:true,reason,ack_time_ns:at,
 session_epoch:a.session_epoch,config_hash:a.config_hash,model_hash:a.model_hash,scene_revision:a.scene_revision,calibration_revision:calibration,stop_generation:0,grab_generation:0,grab_generations:[2,2],anchor:null,observation_sequence:null,reference:null,reset_serial:null});
 sample(CAL-100_000_000n,false);sample(CAL-90_000_000n,true);const y=actions.findLast(a=>a.action_type==='y'&&a.payload.pressed);assert.ok(y);assert.equal(client.receiveAck('simulator',ack(y,CAL-85_000_000n,'enable_acknowledged'),CAL-80_000_000n,proof(CAL-80_000_000n)),true);sample(CAL,false);assert.equal(client.snapshot().enabled,true);
 const request=()=>{const id=client.requestCalibrate(CAL);return actions.find(a=>a.action_id===id);};
 const feedback=at=>writeJson({schema:'operator-feedback-v2',robot_id:'sim',participant_id:'operator',stamp:{...bootstrap.stamp,calibration_revision:1},grab_generations:[2,2],clock_epoch:'robot-clock',original_ns:at,label:'Holding',observation_sequence:1,stationary:[true,true],lifecycle:{observed_ns:at,support_enabled:true,operator_enabled:true,phase:'enabled',operation_generation:1,reason:'measured_support_enabled'}});
 return {client,bootstrap,actions,intents,input,sample,proof,ack,request,feedback};
}

const altered=(bytes,changes)=>writeJson({...JSON.parse(new TextDecoder().decode(bytes)),...changes});
test('exact initial277.4ms positive survives acquisitions without grants or motion',()=>{
 const h=fixture(),a=h.request();assert.equal(h.client.pendingCalibrationDeadline(a.action_id),CAL+500_000_000n);h.sample(CAL+200_000_000n);const at=CAL+AGE;
 assert.equal(h.client.receiveAck('simulator',h.ack(a,CAL+60_000_000n),at,h.proof(at)),true);assert.equal(h.client.calibrated,true);assert.deepEqual(h.client.snapshot().granted,[]);assert.equal(h.intents.length,0);assert.equal(h.client.authority('left',at),null);
});
for(const [age,accepted]of [[499_999_999n,true],[500_000_000n,false]])test(`initial fixed boundary${age}`,()=>{
 const h=fixture(),a=h.request();h.sample(CAL+age);const at=CAL+age;assert.equal(h.client.receiveAck('simulator',h.ack(a,CAL+60_000_000n),at,h.proof(at)),accepted);assert.equal(h.client.calibrated,accepted);
});
for(const reason of ['negative','wrong_reason'])test(`initial receipt remains exact:${reason}`,()=>{
 const h=fixture(),a=h.request(),at=CAL+(reason==='negative'?AGE:100_000_000n);const bytes=altered(h.ack(a,CAL+60_000_000n),reason==='negative'?{accepted:false}:{reason:'not_calibration_result'});assert.equal(h.client.receiveAck('simulator',bytes,at,h.proof(at)),false);assert.equal(h.client.calibrated,false);
});
for(const fault of ['focus','left','right','grip','stop','reset','recenter','superseded','session','model','config','scene','sequence','calibration','grab'])test(`initial receipt cannot cross${fault}`,()=>{
 const h=fixture(),a=h.request();let bytes=h.ack(a,CAL+60_000_000n);
 if(['focus','left','right','grip'].includes(fault)){
  if(fault==='focus')h.input.focus=false;else h.input.controllers[fault==='grip'?'left':fault][fault==='grip'?'grip':'tracked']=fault==='grip';h.sample(CAL+20_000_000n);
  if(fault==='focus')h.input.focus=true;else h.input.controllers[fault==='grip'?'left':fault][fault==='grip'?'grip':'tracked']=fault!=='grip';h.sample(CAL+40_000_000n);
 }else if(fault==='stop')h.client.requestStop(CAL+20_000_000n);
 else if(fault==='reset'){h.client.disconnect();}
 else if(fault==='recenter'){h.client.requestRecenter(CAL);}
 else if(fault==='superseded'){h.sample(CAL+20_000_000n);assert.ok(h.client.requestCalibrate(CAL+20_000_000n));}
 else {const changes={session:{session_epoch:'other'},model:{model_hash:'other'},config:{config_hash:'other'},scene:{scene_revision:2},sequence:{sequence:a.sequence+1},calibration:{calibration_revision:2},grab:{grab_generations:[3,3]}};bytes=altered(bytes,changes[fault]);}
 const at=CAL+AGE;assert.equal(h.client.receiveAck('simulator',bytes,at,h.proof(at)),false);assert.equal(h.client.calibrated,false);assert.deepEqual(h.client.snapshot().granted,[]);
});
test('later calibration remains ordinary200ms and X remains local recenter',()=>{
 const h=fixture(),a=h.request();let at=CAL+100_000_000n;assert.equal(h.client.receiveAck('simulator',h.ack(a,CAL+60_000_000n),at,h.proof(at)),true);
 h.sample(CAL+150_000_000n);const stamp=h.client.snapshot().stamp;const before=h.actions.length;assert.equal(h.client.requestRecenter(CAL+150_000_000n),1);assert.deepEqual(h.client.snapshot().stamp,stamp);assert.equal(h.actions.length,before);
 const id=h.client.requestCalibrate(CAL+150_000_000n);const later=h.actions.find(a=>a.action_id===id);assert.equal(h.client.pendingCalibrationDeadline(id),CAL+350_000_000n);
 at=CAL+150_000_000n+AGE;assert.equal(h.client.receiveAck('simulator',h.ack(later,CAL+200_000_000n,'calibration_result',2),at,h.proof(at)),false);assert.equal(h.client.calibrated,false);
});
function appStep(){const app=fs.readFileSync(new URL('../app.mjs',import.meta.url),'utf8'),lo=app.indexOf('  if(pendingCalibration&&('),hi=app.indexOf("  for(const side of ['left','right'])",lo);return new Function('control','input','session','view','calibrationRotation','pendingCalibration',`const source=input.source_ns;const freshX=false;${app.slice(lo,hi)};return pendingCalibration;`);}
for(const receipt of [true,false])test(`exact app block retains one initial request:${receipt}`,()=>{
 const h=fixture(),step=appStep(),view={frame:null,recenter:()=>{}},session={bootstrap:h.bootstrap};let pending=step(h.client,{...h.input,source_ns:CAL},session,view,()=>I,null);const first=h.actions.find(a=>a.action_id===pending.id);
 for(const age of [200_000_000n,250_000_000n]){h.sample(CAL+age);pending=step(h.client,{...h.input,source_ns:CAL+age},session,view,()=>I,pending);assert.equal(pending.id,first.action_id);assert.equal(h.actions.filter(a=>a.action_type==='calibrate').length,1);}
 if(receipt){assert.equal(h.client.receiveAck('simulator',h.ack(first,CAL+60_000_000n),CAL+AGE,h.proof(CAL+AGE)),true);h.sample(CAL+280_000_000n);pending=step(h.client,{...h.input,source_ns:CAL+280_000_000n},session,view,()=>I,pending);assert.equal(pending,null);}
 else {h.sample(CAL+500_000_000n);pending=step(h.client,{...h.input,source_ns:CAL+500_000_000n},session,view,()=>I,pending);assert.equal(pending,null);assert.equal(h.client.calibrated,false);}
 assert.equal(h.actions.filter(a=>a.action_type==='calibrate').length,1);assert.equal(h.intents.length,0);
});
test('positive owner feedback cannot replace exact initial receipt',()=>{const h=fixture();h.request();const at=CAL+250_000_000n;assert.equal(h.client.receiveFeedback('simulator',h.feedback(CAL+200_000_000n),at,h.proof(at)),true);assert.equal(h.client.calibrated,false);});
test('legacy absent policy remains200ms; bad policy rejected',()=>{
 const h=fixture('legacy'),a=h.request(),at=CAL+AGE;assert.equal(h.client.pendingCalibrationDeadline(a.action_id),CAL+200_000_000n);assert.equal(h.client.receiveAck('simulator',h.ack(a,CAL+60_000_000n),at,h.proof(at)),false);assert.throws(()=>fixture('unknown'));
});


test('initial failure is visible and deliberate Stop/reset/fresh Enable recovers',()=>{
 const h=fixture();const old=h.request();h.sample(CAL+500_000_000n);assert.match(h.client.initialCalibrationHint(CAL+500_000_000n),/Initial alignment failed.*B Stop/s);
 assert.equal(h.client.initialCalibrationReady(),false);assert.equal(h.client.pendingCalibrationDeadline(old.action_id),null);
 h.client.requestStop(CAL+500_000_000n);assert.equal(h.client.initialCalibrationHint(CAL+500_000_000n),null);
 h.input.b=true;h.sample(CAL+510_000_000n);const b=h.actions.findLast(a=>a.action_type==='b'&&a.payload.pressed);assert.ok(b);
 const reset=altered(h.ack(b,CAL+515_000_000n,'reset_acknowledged',2),{stop_generation:1,grab_generations:[3,3],reset_serial:1});assert.equal(h.client.receiveAck('simulator',reset,CAL+520_000_000n,h.proof(CAL+520_000_000n)),true);
 assert.equal(h.client.snapshot().enabled,false);h.input.b=false;h.sample(CAL+530_000_000n,false);h.sample(CAL+540_000_000n,true);const y=h.actions.findLast(a=>a.action_type==='y'&&a.payload.pressed);
 const enable=altered(h.ack(y,CAL+545_000_000n,'enable_acknowledged',3),{stop_generation:1,grab_generations:[4,4]});assert.equal(h.client.receiveAck('simulator',enable,CAL+550_000_000n,h.proof(CAL+550_000_000n)),true);
 assert.equal(h.client.initialCalibrationHint(CAL+550_000_000n),null);assert.equal(h.client.initialCalibrationReady(),true);h.sample(CAL+560_000_000n,false);const id=h.client.requestCalibrate(CAL+560_000_000n);const a=h.actions.find(a=>a.action_id===id);assert.ok(a);
 const calibrated=altered(h.ack(a,CAL+570_000_000n,'calibration_result',3),{stop_generation:1,grab_generations:[4,4]});assert.equal(h.client.receiveAck('simulator',calibrated,CAL+580_000_000n,h.proof(CAL+580_000_000n)),true);assert.equal(h.client.calibrated,true);assert.deepEqual(h.client.snapshot().granted,[]);
});

test('loss before requesting alignment is visible without an automatic request',()=>{const h=fixture();h.input.controllers.left.grip=true;h.sample(CAL+10_000_000n);h.input.controllers.left.grip=false;h.sample(CAL+20_000_000n);assert.equal(h.client.initialCalibrationReady(),false);assert.match(h.client.initialCalibrationHint(CAL+20_000_000n),/Initial alignment failed/);assert.equal(h.actions.filter(a=>a.action_type==='calibrate').length,0);});
