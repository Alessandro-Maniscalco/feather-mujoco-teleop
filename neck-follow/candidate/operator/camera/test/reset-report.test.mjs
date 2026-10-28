import test from 'node:test';import assert from 'node:assert/strict';import vm from 'node:vm';import {readFile} from 'node:fs/promises';
import {ControlClient} from '../control-client.mjs';import {ClockProof} from '../rgb-view.mjs';import {decodeFeedback,writeJson} from '../control-wire.mjs';
import {resetHint,validResetHint} from '../control-wire.mjs';import {controlTransportStatus} from '../control-owner.mjs';
const t=1_000_000_000n,stamp={session_epoch:'s',grab_generation:0,stop_generation:2,config_hash:'c',model_hash:'m',scene_revision:0,calibration_revision:1};
const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',clock_epoch:'browser',robot_clock_epoch:'robot',stamp,grab_generations:[2,3],rotation_bx:[[1,0,0],[0,1,0],[0,0,1]],requires_enable:true,feedback_schema:'operator-feedback-v3',stop_latched:true};
const proof=new ClockProof({epoch:'robot',localSent:String(t),sourceReceived:String(t),sourceSent:String(t),localReceived:String(t),lifetime:'1000000000',driftPpm:0});
const sample=()=>({schema:'operator-feedback-v3',robot_id:'sim',participant_id:'operator',stamp,grab_generations:[2,3],clock_epoch:'robot',original_ns:t,label:'Stopped',observation_sequence:1,stationary:[true,true],lifecycle:{observed_ns:t,support_enabled:true,operator_enabled:true,phase:'enabled',operation_generation:1,reason:'stop'},reset_blockers:['focus','video']});
const client=()=>new ControlClient(bootstrap,()=>true,()=>true);
test('authenticated fresh v3 owner report is advisory and expires on original time',()=>{
 const c=client();assert.equal(c.receiveFeedback('simulator',writeJson(sample()),t,proof),true);
 assert.deepEqual(c.resetBlockers(t,proof),['focus','video']);assert.equal(c.snapshot().stopped,true);assert.equal(c.snapshot().enabled,false);
 assert.equal(c.resetBlockers(t+250_000_001n,proof),null);c.disconnect();assert.equal(c.resetBlockers(t,proof),null);
});
test('old, future and wrong-clock owner evidence is never displayed',()=>{
 const stale=client();assert.equal(stale.receiveFeedback('simulator',writeJson(sample()),t+250_000_001n,proof),false);assert.equal(stale.resetBlockers(t+250_000_001n,proof),null);
 const future=client(),f=sample();f.lifecycle.observed_ns=t+1n;assert.equal(future.receiveFeedback('simulator',writeJson(f),t,proof),false);
 const c=client();assert.equal(c.receiveFeedback('simulator',writeJson(sample()),t,proof),true);
 const wrong=new ClockProof({epoch:'retired',localSent:String(t),sourceReceived:String(t),sourceSent:String(t),localReceived:String(t),lifetime:'1000000000',driftPpm:0});
 assert.equal(c.resetBlockers(t,wrong),null);
});
test('a newer local Stop immediately retires earlier blocker evidence',()=>{
 const c=client();assert.equal(c.receiveFeedback('simulator',writeJson(sample()),t,proof),true);
 assert.deepEqual(c.resetBlockers(t,proof),['focus','video']);c.requestStop(t+1n);
 assert.equal(c.resetBlockers(t+1n,proof),null);assert.equal(c.snapshot().stopped,true);
});
test('an older subsequent Stop source cannot lower the diagnostic fence',()=>{
 const c=client();assert.equal(c.receiveFeedback('simulator',writeJson(sample()),t,proof),true);
 c.requestStop(t+5n);c.requestStop(t+1n);
 const v=sample();v.original_ns=t+3n;v.lifecycle.observed_ns=t+3n;v.observation_sequence=2;
 assert.equal(c.receiveFeedback('simulator',writeJson(v),t+5n,proof),true);
 assert.equal(c.resetBlockers(t+5n,proof),null);
});
test('wrong identity, stale generation, bad schema and malformed blockers fail closed',()=>{
 for(const mutate of [x=>x.stamp.session_epoch='old',x=>x.stamp.stop_generation=1,x=>x.grab_generations[0]=1,x=>x.reset_blockers=['video','focus'],x=>x.reset_blockers=['focus','focus'],x=>x.reset_blockers=['bogus'],x=>x.schema='operator-feedback-v2']){
  const c=client(),v=structuredClone(sample());mutate(v);assert.equal(c.receiveFeedback('simulator',writeJson(v),t,proof),false);assert.equal(c.resetBlockers(t,proof),null);
 }
});
test('every simultaneous blocker is displayed in a bounded cycle and unknown never claims readiness',()=>{
 const names=['focus','grip_left','video'];for(let i=0;i<2;i++){
  const h=resetHint(names,BigInt(i)*800_000_000n);assert.ok(validResetHint(h));assert.match(h,new RegExp(`${i+1}/2:`));assert.match(h,/more/);
 }
 assert.match(resetHint(null,t),/unavailable/);assert.match(resetHint([],t),/No current blockers reported/);assert.equal(validResetHint('B: release, hold 2s, release\n99/99: bogus'),false);
});
const app=await readFile(new URL('../app.mjs',import.meta.url),'utf8');const loop=app.slice(app.indexOf('view.renderer.setAnimationLoop('),app.indexOf('\nfunction updateInteraction()'));
function render(label,blockers,transportFailed=false){let hint='unset',shown=label;const context=vm.createContext({resetHint,controlOwner:null,controlTransportStatus,http:{snapshot:()=>({ordinaryTransport:{failed:transportFailed}})},BigInt,nsNow:()=>String(t),sessionTransition:false,immersive:null,innerWidth:640,innerHeight:400,lastInput:{y:false,focus:false},session:{bootstrap:{requires_enable:true,feedback_schema:'operator-feedback-v3'}},control:{calibrated:false,status:()=>label,snapshot:()=>({enabled:false,stopped:true}),initialCalibrationHint:()=>null,ownerState:()=>({operator_enabled:false}),resetBlockers:()=>blockers,recoveryHint:()=>null,enableReady:()=>false},view:{proof:null,label,setEnableHint:x=>hint=x,setLabel:x=>shown=x,renderer:{setAnimationLoop:fn=>context.callback=fn},renderDesktop:()=>({displayed:false})},updateInteraction(){},presentation(){}});new vm.Script(loop).runInContext(context);context.callback(0,null);return {hint,shown};}
test('actual HUD presents owner blocker, unknown, and preserves fault/transport precedence',()=>{
 assert.match(render('Stopped',['focus']).hint,/focus/i);assert.match(render('Stopping',null).hint,/unavailable/i);assert.match(render('Disconnected',null).hint,/unavailable/i);
 assert.equal(render('Fault',['focus']).hint,null);assert.deepEqual(render('Stopped',['focus'],true),{hint:'Control link failed; restart operator session',shown:'Stopped'});
});

test('the real display accepts every generated blocker hint',async()=>{
 const source=await readFile(new URL('../stereo-display.mjs',import.meta.url),'utf8');
 const method=source.slice(source.indexOf('  setEnableHint(hint){'),source.indexOf('  accept(decoded)'));
 const context=vm.createContext({validResetHint});new vm.Script('globalThis.view={label:"Stopped",setLabel(){},'+method+'};').runInContext(context);
 const list=['b_release','clock','feedback_left','feedback_right','focus','grip_left','grip_right','health','neutral','rest','tracking_left','tracking_right','unknown','video'];
 const shown=new Set();for(let i=0;i<Math.ceil(list.length/2);i++){const h=resetHint(list,BigInt(i)*800_000_000n);context.view.setEnableHint(h);assert.equal(context.view.enableHint,h);assert.match(h,/\(\+12 more\)/);for(const code of list)if(h.includes(resetHint([code],0n).split('\n')[1].split(': ')[1]))shown.add(code);}
 assert.equal(shown.size,list.length);
 context.view.setEnableHint(resetHint(null,0n));context.view.setEnableHint(resetHint([],0n));
});
