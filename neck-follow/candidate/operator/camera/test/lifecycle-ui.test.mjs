import {validResetHint} from '../control-wire.mjs';
import {controlTransportStatus} from '../control-owner.mjs';
// Actual app/hint methods with controlled DOM/render I/O; no GPU.
import test from 'node:test';import assert from 'node:assert/strict';
import vm from 'node:vm';import {readFile} from 'node:fs/promises';
const app=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const loop=app.slice(app.indexOf('view.renderer.setAnimationLoop('),app.indexOf('\nfunction updateInteraction()'));
const held='Release Y, then hold 3s to park',released='Hold Y 3s to park; then enable';
const collisionHeld="Recovery needs a fresh Y press\nRelease Y, release grips; center sticks",collisionReleased="Collision Hold: release grips; center sticks\nPress and HOLD Y to recover";
const stopped='Y cannot clear Stop. Release B/grips\nCenter sticks; hold B 2s, release to reset';
const stopping='Stop: waiting for rest; Y cannot resume\nRelease B and grips; center sticks';
const lowPark='Park blocked: torso too low\nRaise torso; release Y and retry';
const alignmentFailed='Initial alignment failed\nB Stop, reset, then fresh Y';
for(const row of [
 {name:'initial alignment failure remains visible',alignment:alignmentFailed,owner:{operator_enabled:true},enabled:true,expected:alignmentFailed},
 {name:'plant fault overrides alignment recovery hint',alignment:alignmentFailed,owner:{operator_enabled:true},enabled:true,label:'Fault',expected:null},
 {name:'invalid park endpoint explains geometry blocker',owner:{operator_enabled:true,reason:'park_endpoint_floor_blocked'},enabled:true,expected:'Park blocked: floor clearance\nCheck robot pose before retry'},
 {name:'low-torso park rejection explains raise and retry',owner:{operator_enabled:true,reason:'park_torso_too_low'},enabled:true,direct:true,calibrated:true,expected:lowPark},
 {name:'low-torso park hint never masks a plant fault',owner:{operator_enabled:true,reason:'park_torso_too_low'},enabled:true,label:'Fault',expected:null},
 {name:'latched Stop explains deliberate reset instead of Y recovery',stopped:true,label:'Stopped',owner:{operator_enabled:false},y:true,hint:collisionReleased,expected:stopped},
 {name:'latched Stop waits for measured rest before reset',stopped:true,label:'Stopping',owner:{operator_enabled:false},expected:stopping},
 {name:'plant fault cannot advertise a Stop reset',stopped:true,label:'Fault',owner:{operator_enabled:false},expected:null},
 {name:'held owner-enabled/local-disabled',owner:{operator_enabled:true},hint:held,y:true,expected:held},
 {name:'released owner-enabled/local-disabled',owner:{operator_enabled:true},hint:released,expected:released},
 {name:'unknown owner',owner:null,expected:null},
 {name:'owner enabled but no qualified current instruction',owner:{operator_enabled:true},expected:null},
 {name:'disabled owner permits ordinary Enable hint',owner:{operator_enabled:false},ready:true,expected:'Press Y to enable'},
 {name:'collision Hold explains measured-overlap recovery',owner:{operator_enabled:false},hint:collisionReleased,expected:collisionReleased},
 {name:'held Y explains collision Hold recovery',owner:{operator_enabled:false},y:true,hint:collisionHeld,expected:collisionHeld},
 {name:'parked owner held Y requires release',owner:{operator_enabled:false},label:'Parked',y:true,expected:'Release Y, then press to enable'},
 {name:'active collision recovery warns',owner:{operator_enabled:true,reason:'collision_recovery_held_y'},enabled:true,expected:'RECOVERY: collisions NOT enforced\nKeep Y held; release to Hold'},
 {name:'locally enabled',owner:{operator_enabled:true},enabled:true,expected:null},
 {name:'direct sticks show centered no-click mapping',direct:true,calibrated:true,owner:{operator_enabled:true},enabled:true,expected:'Center sticks; left drive, right lift'},
 {name:'direct mapping waits for calibration',direct:true,owner:{operator_enabled:true},enabled:true,expected:null},
 {name:'direct mapping preserves recovery priority',direct:true,calibrated:true,owner:{operator_enabled:true},enabled:true,hint:held,expected:held},
 {name:'Fault overrides recovery',owner:{operator_enabled:true},label:'Fault',expected:null},
 ...['Stopped','Stopping','Fault'].map(label=>({name:'terminal transport preserves '+label,transportFailed:true,label,owner:{operator_enabled:true},expected:'Control link failed; restart operator session',expectedLabel:label})),
 {name:'terminal transport failure overrides fresh Active',transportFailed:true,label:'Active',owner:{operator_enabled:true},enabled:true,expected:'Control link failed; restart operator session',expectedLabel:'Disconnected'},
 {name:'image remains controls-disabled',owner:{operator_enabled:false},image:true,expected:'Image test; controls disabled'}
])test('actual lifecycle UI: '+row.name,()=>{
 let hint='unset',renderedLabel=row.label??'Holding';
 const context=vm.createContext({controlOwner:null,controlTransportStatus,http:{snapshot:()=>({ordinaryTransport:{failed:row.transportFailed===true}})},BigInt,nsNow:()=> '1000',sessionTransition:false,
  immersive:null,innerWidth:640,innerHeight:400,lastInput:{y:row.y===true},
  session:{bootstrap:{...(row.direct?{body_controls:'direct-stick-robot-relative-v1'}:{}),requires_enable:true,feedback_schema:'operator-feedback-v2',...(row.image?{image_detail:{}}:{})}},
  control:{calibrated:row.calibrated===true,status:()=>row.label??'Holding',snapshot:()=>({enabled:row.enabled===true,stopped:row.stopped===true}),
   initialCalibrationHint:()=>row.alignment??null,ownerState:()=>row.owner,recoveryHint:()=>row.hint??null,enableReady:()=>row.ready===true},
  view:{proof:null,label:row.label??'Holding',setEnableHint:x=>hint=x,setLabel:x=>renderedLabel=x,
   renderer:{setAnimationLoop:fn=>context.callback=fn},renderDesktop:()=>({displayed:false})},
  updateInteraction(){},presentation(){}});
 new vm.Script(loop).runInContext(context);context.callback(0,null);assert.equal(hint,row.expected);assert.equal(renderedLabel,row.expectedLabel??row.label??'Holding');
});
test('actual display accepts only exact selected recovery wording and keeps one hint',async()=>{
 const source=await readFile(new URL('../stereo-display.mjs',import.meta.url),'utf8');
 const method=source.slice(source.indexOf('  setEnableHint(hint){'),source.indexOf('  accept(decoded)'));
 let redraws=0;const context=vm.createContext({validResetHint});
 new vm.Script('globalThis.view={label:"Holding",setLabel(){},'+method+'};').runInContext(context);
 context.view.setLabel=()=>redraws++;
 for(const hint of [alignmentFailed,held,released,collisionHeld,collisionReleased,stopped,stopping,lowPark,'RECOVERY: collisions NOT enforced\nKeep Y held; release to Hold','Control link failed; restart operator session','Center sticks; left drive, right lift',null]){context.view.setEnableHint(hint);assert.equal(context.view.enableHint,hint);}
 assert.equal(redraws,12);context.view.setEnableHint(null);assert.equal(redraws,12);
 for(const stale of ['Collision Hold; release Y','Collision Hold; fresh Y after clear','Parking in 3...2...1'])assert.throws(()=>context.view.setEnableHint(stale),/Unknown Enable hint/);
});
test('collision recovery display keeps clearance and restart steps visible',async()=>{
 const source=await readFile(new URL('../stereo-display.mjs',import.meta.url),'utf8');
 const method=source.slice(source.indexOf('  setLabel(label) {'),source.indexOf('  setEnableHint(hint){'));
 const calls=[],context=vm.createContext({LABELS:['Holding'],calls});
 new vm.Script('globalThis.canvas={font:"",clearRect(){},fillRect(){},fillText(text,x,y){calls.push([this.font,text,x,y]);}};'+
  'globalThis.view={enableHint:'+JSON.stringify(collisionReleased)+',labelCanvas:{getContext:()=>canvas},labelTexture:{},'+method+'};').runInContext(context);
 context.view.setLabel('Holding');
 assert.equal(JSON.stringify(calls),JSON.stringify([
  ['43px sans-serif','Holding',256,29],
  ['17px sans-serif','Collision Hold: release grips; center sticks',256,64],
  ['17px sans-serif','Press and HOLD Y to recover',256,84]
 ]));
});
test('stopped display renders both reset instruction lines',async()=>{
 const source=await readFile(new URL('../stereo-display.mjs',import.meta.url),'utf8');
 const method=source.slice(source.indexOf('  setLabel(label) {'),source.indexOf('  setEnableHint(hint){'));
 const calls=[],context=vm.createContext({LABELS:['Stopped'],calls});
 new vm.Script('globalThis.canvas={font:"",clearRect(){},fillRect(){},fillText(text,x,y){calls.push([text,x,y]);}};'+
  'globalThis.view={enableHint:'+JSON.stringify(stopped)+',labelCanvas:{getContext:()=>canvas},labelTexture:{},'+method+'};').runInContext(context);
 context.view.setLabel('Stopped');
 assert.equal(JSON.stringify(calls),JSON.stringify([['Stopped',256,29],...stopped.split('\n').map((line,i)=>[line,256,64+20*i])]));
});
