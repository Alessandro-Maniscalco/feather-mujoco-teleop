import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import {ControlHttp} from '../control-http.mjs';import {createControlOwner} from '../control-owner.mjs';
import {CLIENT_BUNDLE,CLIENT_PROTOCOL} from '../client-build.mjs';import {ClockProof} from '../rgb-view.mjs';
import {decodeAction,writeJson,readJson} from '../control-wire.mjs';
const original=JSON.parse(fs.readFileSync(new URL('./fixtures/availability-original-feedback.json',import.meta.url)));
const wire=JSON.parse(fs.readFileSync(new URL('./control-wire-fixtures.json',import.meta.url)));
const packet=Uint8Array.from(Buffer.from(wire.find(r=>r.name==='grip').bytes_b64,'base64'));
const flush=async()=>{for(let n=0;n<60;n++)await Promise.resolve();};
function httpFixture({selected=true,error='AbortError'}={}){
 let ws,reads=0;const failures=[],feedback=[];
 const http=new ControlHttp({ordinaryLanes:1,streamFactory:selected?()=>ws={bufferedAmount:0,sent:[],send(x){this.sent.push(JSON.parse(x));},close(){}}:undefined,
 onFailure:e=>failures.push(e),onFeedback:(sender,raw,received)=>{feedback.push({sender,raw,received});return true;},
 fetcher:async(path,options={})=>{if(options.method)return {ok:true,json:async()=>[true]};if(++reads===1)throw Object.assign(Error('original poll548 abort'),{name:error});return new Promise(()=>{});}});
 http.start();if(selected){ws.onopen();ws.onmessage({data:'{"ready":true}'});}return {http,ws,failures,feedback};
}
test('original poll548 AbortError reproduces legacy disarm; selected stream keeps timeout diagnostic only',async()=>{
 assert.equal(original.poll_failure.poll_id,548);assert.equal(original.poll_failure.error_name,'AbortError');
 for(const selected of [false,true]){const f=httpFixture({selected});try{await flush();assert.equal(f.failures.length,selected?0:1);
 const row=f.http.history.find(r=>r.kind==='poll-failure');assert.equal(row.disposition,selected?'unconfirmed_feedback_poll_timeout':'notify_control_failure');}finally{f.http.close();}}
});
test('non-timeout poll refusal remains fatal on selected stream',async()=>{const f=httpFixture({error:'Error'});try{await flush();assert.equal(f.failures.length,1);}finally{f.http.close();}});
test('ordered receipts deliver exact original feedback and retired or out-of-order receipts cannot deliver',async()=>{
 const f=httpFixture();try{await flush();f.http.sendAction(packet);await flush();const raw=original.feedback.at(-1).bytes;
 f.ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:raw})});assert.equal(f.feedback.length,1);
 assert.equal(Buffer.from(f.feedback[0].raw).toString('base64'),raw);assert.equal(f.feedback[0].sender,'simulator');
 assert.equal(f.http.history.find(r=>r.kind==='feedback-receipt').path,'/control-stream');
 f.http.sendAction(packet);await flush();f.ws.onmessage({data:JSON.stringify({request_id:3,offered:[true],feedback:raw})});
 assert.equal(f.feedback.length,1);assert.equal(f.http.snapshot().ordinaryTransport.failed,true);
 f.http.close();f.ws.onmessage({data:JSON.stringify({request_id:2,offered:[true],feedback:raw})});assert.equal(f.feedback.length,1);
 }finally{f.http.close();}
});
const session=()=>({viewOnly:false,expected:{model:'model',mount:'mount',profile:'profile'},client_bundle:CLIENT_BUNDLE,client_protocol:CLIENT_PROTOCOL,bootstrap:{robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',robot_clock_epoch:'robot-clock',clock_epoch:'browser-clock',requires_enable:true,feedback_schema:'operator-feedback-v2',ordinary_transport_policy:'ordered-websocket-v1',stamp:{session_epoch:'session',config_hash:'config',model_hash:'model',grab_generation:0,stop_generation:0,scene_revision:0,calibration_revision:0},grab_generations:[0,0],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],translation_gain:2}});
function ownerFixture({enable=true,sessionOverride=null}={}){
 const selectedSession=sessionOverride??session();
 let current=true,failures=0;const sent=[];let proof=new ClockProof({epoch:selectedSession.bootstrap.robot_clock_epoch,localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'10000000000',driftPpm:0});
 const owner=createControlOwner(selectedSession,{isCurrent:()=>current,proof:()=>proof,onFailure:()=>failures++});owner.http.sendAction=raw=>{sent.push(decodeAction(raw));return true;};
 const input={focus:true,neutral:true,b:false,y:false,controllers:{left:{tracked:true,grip:false,pose:{position:[0,0,0],orientation:[0,0,0,1]}},right:{tracked:true,grip:false,pose:{position:[0,0,0],orientation:[0,0,0,1]}}}};
 const sample=(now,y)=>owner.client.sample({...input,y,source_ns:now});
 const ack=(a,now)=>{const stamp=Object.fromEntries(Object.keys(session().bootstrap.stamp).map(k=>[k,a[k]]));return owner.http.onAck('simulator',writeJson({...stamp,version:1,kind:'action_ack',action_type:a.action_type,action_id:a.action_id,sequence:a.sequence,robot_id:a.robot_id,participant_id:a.participant_id,channel:a.channel,accepted:true,reason:a.action_type==='y'?'enable_acknowledged':'calibrated',ack_time_ns:now,grab_generations:selectedSession.bootstrap.grab_generations,anchor:null,observation_sequence:null,reference:null,reset_serial:null}),now);};
 const feedback=(now,changes={})=>{const s=owner.client.snapshot();return {schema:'operator-feedback-v2',robot_id:'sim',participant_id:'operator',stamp:s.stamp,grab_generations:s.grabGenerations,clock_epoch:'robot-clock',original_ns:now,label:'Active',observation_sequence:Number(now),stationary:[true,true],lifecycle:{observed_ns:now,support_enabled:true,operator_enabled:true,phase:'enabled',operation_generation:1,reason:'fixture'},...changes};};
 const receive=(v,now)=>owner.http.onFeedback('simulator',writeJson(v),now);
 if(enable){sample(1n,false);sample(2n,true);const y=sent.find(a=>a.action_type==='y'&&a.payload.pressed);assert.ok(y);assert.equal(ack(y,2n),true);assert.equal(owner.client.snapshot().enabled,true);}
 return {owner,sent,feedback,receive,sample,ack,get failures(){return failures;},retire:()=>current=false,setProof:p=>proof=p};
}
test('source feedback boundary disarms exactly after250ms; later positive feedback never rearms',()=>{
 const f=ownerFixture();try{assert.equal(f.receive(f.feedback(10n),10n),true);assert.equal(f.owner.checkAvailability(250000010n),true);
 assert.equal(f.owner.checkAvailability(250000011n),false);assert.equal(f.failures,1);assert.equal(f.owner.client.snapshot().enabled,false);
 assert.equal(f.receive(f.feedback(250000012n),250000012n),true);assert.equal(f.owner.client.snapshot().enabled,false);
 assert.equal(f.owner.client.enableReady(250000012n,new ClockProof({epoch:'robot-clock',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'10000000000',driftPpm:0})),false);
 assert.deepEqual(f.owner.client.snapshot().granted,[]);
 }finally{f.owner.close();}
});
test('pending calibration feedbackFloor waits while original fresh, then still expires without matching feedback',()=>{
 const f=ownerFixture();try{assert.equal(f.receive(f.feedback(10n),10n),true);f.sample(20n,true);assert.ok(f.owner.client.requestCalibrate(20n));const a=f.sent.find(a=>a.action_type==='calibrate');assert.equal(f.ack(a,20n),true);
 assert.equal(f.owner.checkAvailability(21n),true);assert.equal(f.owner.client.snapshot().enabled,true);assert.equal(f.owner.checkAvailability(250000011n),false);
 }finally{f.owner.close();}
});
test('wrong identity, delayed/regressing feedback and retired callbacks cannot extend original availability',()=>{
 const f=ownerFixture();try{assert.equal(f.receive(f.feedback(10n),10n),true);
 for(const change of [{robot_id:'wrong'},{participant_id:'wrong'},{clock_epoch:'wrong'},{stamp:{...f.owner.client.snapshot().stamp,session_epoch:'retired'}},{original_ns:9n},{original_ns:11n,observation_sequence:9}])assert.equal(f.receive(f.feedback(11n,change),11n),false);
 assert.equal(f.receive(f.feedback(12n),250000013n),false);f.retire();assert.equal(f.receive(f.feedback(20n),20n),false);
 assert.equal(f.owner.client.snapshot().feedback.original_ns,'10');
 }finally{f.owner.close();}
});
test('expired accepted clock proof disarms; fresh newer-context feedback never grants Enable',()=>{
 const f=ownerFixture();try{f.setProof(new ClockProof({epoch:'robot-clock',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'100',driftPpm:0}));assert.equal(f.receive(f.feedback(10n),10n),true);assert.equal(f.owner.checkAvailability(101n),false);
 f.setProof(new ClockProof({epoch:'robot-clock',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'10000000000',driftPpm:0}));
 const next=f.feedback(102n);next.stamp.calibration_revision++;assert.equal(f.receive(next,102n),true);assert.equal(f.owner.client.snapshot().enabled,false);
 }finally{f.owner.close();}
});

test('fresh Enable ACK waits for matching new feedback while prior original remains fresh',()=>{
 const f=ownerFixture({enable:false});try{const v=f.feedback(1n);v.label='Disabled';v.lifecycle={...v.lifecycle,operator_enabled:false,support_enabled:false,phase:'disabled'};
 assert.equal(f.receive(v,1n),true);f.sample(2n,false);f.sample(3n,true);const y=f.sent.find(a=>a.action_type==='y'&&a.payload.pressed);assert.ok(y);assert.equal(f.ack(y,3n),true);
 assert.equal(f.owner.client.snapshot().enabled,true);assert.equal(f.owner.checkAvailability(4n),true);assert.equal(f.failures,0);
 assert.equal(f.owner.checkAvailability(250000002n),false);assert.equal(f.owner.client.snapshot().enabled,false);
 }finally{f.owner.close();}
});
test('oversized feedback receipt is terminal and never admitted',async()=>{const f=httpFixture();try{await flush();f.http.sendAction(packet);await flush();f.ws.onmessage({data:JSON.stringify({request_id:1,offered:[true],feedback:'a'.repeat(1601)})});assert.equal(f.feedback.length,0);assert.equal(f.http.snapshot().ordinaryTransport.failed,true);}finally{f.http.close();}});

const firstLoss=JSON.parse(fs.readFileSync(new URL('./fixtures/guarded-browser-first-loss.json',import.meta.url)));
test('original guarded browser callback order legitimately expires250ms and newer owner status cannot rearm',()=>{
 const rows=firstLoss.rows,first=JSON.parse(Buffer.from(rows[0].feedback_receipts[0].bytes,'base64'));
 const selected=session();Object.assign(selected.bootstrap,{robot_id:first.robot_id,participant_id:first.participant_id,robot_clock_epoch:first.clock_epoch,stamp:first.stamp,grab_generations:first.grab_generations});
 selected.expected.model=first.stamp.model_hash;
 const f=ownerFixture({sessionOverride:selected});
 const clock=rows[1].clock_proof;
 const proof=Object.freeze(Object.assign(Object.create(ClockProof.prototype),Object.fromEntries(Object.entries(clock).map(([k,v])=>[k,k==='epoch'?v:BigInt(v)]))));
 f.setProof(proof);
 try{
  const receipts=rows.flatMap(r=>r.feedback_receipts).filter(r=>BigInt(r.received_ns)>=proof.established);
  const receive=r=>f.owner.http.onFeedback('simulator',Uint8Array.from(Buffer.from(r.bytes,'base64')),BigInt(r.received_ns));
  assert.equal(receive(receipts[0]),true); // original observation277, receipt5.0257s
  assert.equal(f.owner.checkAvailability(5233700000n),true);
  assert.equal(receive(receipts[1]),true); // observation279, receipt5.2786s
  const accepted=f.owner.client.snapshot().feedback;
  assert.ok(5278600000n-BigInt(accepted.early_ns)>220000000n);
  assert.equal(f.owner.checkAvailability(BigInt(accepted.early_ns)+250000000n),true);
  assert.equal(f.owner.checkAvailability(5402500000n),false); // next original controller sample
  assert.equal(f.failures,1);assert.equal(f.owner.client.snapshot().enabled,false);
  assert.equal(receive(receipts[2]),true); // observation287 remains owner-enabled
  assert.equal(f.owner.client.snapshot().enabled,false);assert.equal(f.owner.client.snapshot().calibrated,false);
  assert.deepEqual(f.owner.client.snapshot().granted,[]);
 }finally{f.owner.close();}
});
