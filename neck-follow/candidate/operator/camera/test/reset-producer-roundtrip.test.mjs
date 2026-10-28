// An actual Python owner-produced packet is read from a synthetic test artifact.
import test from 'node:test';import assert from 'node:assert/strict';import vm from 'node:vm';import {readFile} from 'node:fs/promises';
import {ControlClient} from '../control-client.mjs';import {ClockProof} from '../rgb-view.mjs';import {readJson} from '../control-wire.mjs';import {resetHint} from '../control-wire.mjs';import {controlTransportStatus} from '../control-owner.mjs';
test('owner packet crosses strict decoder and original clock gates into the actual HUD',{skip:process.env.TELEOP_RESET_PACKET?false:'generate synthetic owner packet first'},async()=>{
 const raw=new Uint8Array(await readFile(process.env.TELEOP_RESET_PACKET));const data=readJson(raw),t=data.lifecycle.observed_ns;
 const b={robot_id:data.robot_id,participant_id:data.participant_id,executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:data.clock_epoch,stamp:Object.fromEntries(Object.entries(data.stamp).map(([k,v])=>[k,typeof v==='bigint'?Number(v):v])),grab_generations:data.grab_generations.map(Number),rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],requires_enable:true,feedback_schema:'operator-feedback-v3',stop_latched:true};
 const proof=new ClockProof({epoch:data.clock_epoch,localSent:String(t),sourceReceived:String(t),sourceSent:String(t),localReceived:String(t),lifetime:'1000000000',driftPpm:0});
 const control=new ControlClient(b,()=>true,()=>true);assert.equal(control.receiveFeedback('simulator',raw,t,proof),true);assert.deepEqual(control.resetBlockers(t,proof),['focus']);
 const app=await readFile(new URL('../app.mjs',import.meta.url),'utf8');const loop=app.slice(app.indexOf('view.renderer.setAnimationLoop('),app.indexOf('\nfunction updateInteraction()'));
 let hint=null;const context=vm.createContext({control,resetHint,controlOwner:null,controlTransportStatus,http:{snapshot:()=>({})},BigInt,nsNow:()=>String(t),sessionTransition:false,immersive:null,innerWidth:640,innerHeight:400,lastInput:{y:false},session:{bootstrap:b},view:{proof,label:'Stopped',setEnableHint:x=>hint=x,setLabel:()=>{},renderer:{setAnimationLoop:fn=>context.callback=fn},renderDesktop:()=>({displayed:false})},updateInteraction(){},presentation(){}});
 new vm.Script(loop).runInContext(context);context.callback(0,null);assert.match(hint,/Check focus/);
 assert.equal(control.resetBlockers(t+250_000_001n,proof),null);assert.equal(control.snapshot().enabled,false);assert.equal(control.snapshot().stopped,true);
});
