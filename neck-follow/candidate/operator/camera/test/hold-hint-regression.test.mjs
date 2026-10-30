// Actual ControlClient, StereoDisplay and app callbacks; fake XR and WebGL only.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFile} from 'node:fs/promises';
import {pathToFileURL,fileURLToPath} from 'node:url';
import {ControlClient} from '../control-client.mjs';
import {ClockProof} from '../rgb-view.mjs';
import {writeJson,decodeAction} from '../control-wire.mjs';
import {acquireXR} from '../xr-input.mjs';
import {controlTransportStatus} from '../control-owner.mjs';

const candidate=process.env.TELEOP_CANDIDATE??fileURLToPath(new URL('../../../',import.meta.url));
const vendor=process.env.TELEOP_THREE_MODULE??fileURLToPath(new URL('../../preview/node_modules/three/build/three.module.js',import.meta.url));
const THREE=await import(pathToFileURL(vendor));
const rgb=await import(pathToFileURL(candidate+'/operator/camera/rgb-view.mjs'));
const mapping=await import(pathToFileURL(candidate+'/operator/camera/controller-mapping.mjs'));
const wire=await import(pathToFileURL(candidate+'/operator/camera/control-wire.mjs'));
const latency=await import(pathToFileURL(candidate+'/operator/camera/latency-profile.mjs'));
let displaySource=await readFile(candidate+'/operator/camera/stereo-display.mjs','utf8');
assert.equal((displaySource.match(/^import /gm)||[]).length,5);
displaySource=displaySource.replace(/^import .*;\n/gm,'')
  .replace('export class StereoDisplay','globalThis.StereoDisplay=class StereoDisplay');

let ctx;
class FakeRenderer {
  constructor(){
    this.xr={enabled:false,getReferenceSpace:()=>({})};
    this.domElement={};
    this.renders=0;
  }
  setPixelRatio(){}
  setAnimationLoop(callback){ctx.callback=callback;}
  getContext(){
    return {drawingBufferWidth:640,drawingBufferHeight:400,
      isContextLost:()=>false,getError:()=>0,NO_ERROR:0};
  }
  render(){this.renders++;}
  dispose(){}
}
const canvas=()=>({width:0,height:0,getContext:()=>({clearRect(){},fillRect(){},fillText(){}})});
const displayContext=vm.createContext({
  THREE:{...THREE,WebGLRenderer:FakeRenderer},...rgb,...mapping,...wire,...latency,
  Uint8Array,Uint8ClampedArray,structuredClone,document:{createElement:canvas}
});
new vm.Script(displaySource).runInContext(displayContext);

const app=await readFile(candidate+'/operator/camera/app.mjs','utf8');
const loop=app.slice(app.indexOf('view.renderer.setAnimationLoop('),app.indexOf('\nfunction updateInteraction()'));
const acquire=app.slice(app.indexOf('function acceptSample('),app.indexOf('\nasync function clock()'));
const interaction=app.slice(app.indexOf('function updateInteraction()'),app.indexOf('const button=',app.indexOf('function updateInteraction()')));
assert.ok(loop.startsWith('view.renderer.setAnimationLoop('));
assert.ok(acquire.startsWith('function acceptSample('));
assert.ok(interaction.startsWith('function updateInteraction()'));

const stamp={session_epoch:'session',config_hash:'config',model_hash:'model',
  grab_generation:0,stop_generation:1,scene_revision:0,calibration_revision:0};
const identity=[[1,0,0],[0,1,0],[0,0,1]];
const zero={position:[0,0,0],orientation:[0,0,0,1]};

function setup({heldY=false,tracked=true,throwHint=false,throwStatus=false,
  throwGetStatus=false,throwInteraction=false,throwAvailability=false,bPressed=true,wan=false}={}){
  const bootstrap={robot_id:'sim',participant_id:'operator',executor_participant_id:'simulator',
    clock_epoch:'browser',robot_clock_epoch:'robot',feedback_schema:'operator-feedback-v2',
    requires_enable:true,initial_alignment_policy:'enable_reserved_revision_exact500ms_v1',
    collision_recovery_policy:'held_y_grab_simulation_v2',...(wan?{latency_profile:'wan-mujoco-v2'}:{}),
    stamp,grab_generations:[1,1],rotation_bx:identity};
  const sent=[],priority=[],events=[];
  const client=new ControlClient(bootstrap,(bytes,urgent)=>{
    const action=decodeAction(bytes);
    sent.push(action);
    if(urgent){priority.push(action);events.push('priority:'+action.action_type);}
    return true;
  },()=>true);
  let revokedPresentations=0,presentations=0;
  const setPresentation=client.setPresentation.bind(client);
  client.setPresentation=(...args)=>{
    if(args[0]===null){revokedPresentations++;events.push('presentation:null');}
    return setPresentation(...args);
  };
  const first={source_ns:1_000_000_000n,focus:true,neutral:true,b:false,x:false,y:heldY,head:zero,
    controllers:{left:{tracked,grip:false,pose:zero},right:{tracked,grip:false,pose:zero}}};
  client.sample(first);
  const at=1_100_000_000n;
  const proof=new ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',
    localReceived:'0',lifetime:'2000000000',driftPpm:0});
  const feedback=writeJson({schema:'operator-feedback-v2',robot_id:'sim',participant_id:'operator',
    stamp,grab_generations:[1,1],clock_epoch:'robot',original_ns:1_050_000_000n,label:'Holding',
    observation_sequence:1,stationary:[true,true],lifecycle:{observed_ns:1_050_000_000n,
      support_enabled:true,operator_enabled:false,phase:'supported_hold',operation_generation:1,
      reason:'collision_threshold'}});
  assert.equal(client.receiveFeedback('simulator',feedback,at,proof),true);
  assert.equal(client.snapshot().enabled,false);
  if(throwStatus)client.recoveryHint=()=>{throw Error('injected status lookup failure');};
  if(throwGetStatus)client.status=()=>{throw Error('injected status getter failure');};
  if(throwInteraction){
    const status=client.status.bind(client);let count=0;
    client.status=(...args)=>{if(++count===2)throw Error('injected interaction status failure');return status(...args);};
  }
  const view=new displayContext.StereoDisplay(canvas());
  view.proof=proof;view.setLabel('Holding');
  if(throwHint)view.setEnableHint=()=>{throw Error('injected status canvas failure');};
  const transform={position:{x:0,y:0,z:0},orientation:{x:0,y:0,z:0,w:1}};
  const pad=side=>({mapping:'xr-standard',axes:[0,0,0,0],buttons:Array.from({length:6},(_,i)=>({
    pressed:i===5&&(side==='right'?bPressed:heldY),value:0
  }))});
  const immersive={visibilityState:'visible',inputSources:['left','right'].map(side=>({
    handedness:side,gamepad:pad(side),gripSpace:side
  }))};
  const xr={getViewerPose:()=>({transform,views:[]}),getPose:()=>tracked?{transform}:null};
  const errors=[],selections=new Map();let disarms=0;
  ctx=vm.createContext({
    control:client,controlOwner:throwAvailability?{checkAvailability(){throw Error('owner availability failure');}}:null,
    controlTransportStatus,http:{snapshot:()=>({})},acquireXR,BigInt,initialXr:false,
    sessionTransition:false,session:{bootstrap},lastInput:first,lastX:false,pendingCalibration:null,
    shown:null,shownFrame:null,selections,structuredClone,errors,innerWidth:640,innerHeight:400,
    immersive,nsNow:()=>String(at+1n),view,disarm(){disarms++;},
    displayUnavailable(){throw Error('unexpected display failure');},sessionEvent(){},
    calibrationRotation:()=>identity,presentation(){presentations++;}
  });
  new vm.Script(acquire).runInContext(ctx);
  new vm.Script(interaction).runInContext(ctx);
  new vm.Script(loop).runInContext(ctx);
  return {ctx,xr,view,client,sent,priority,events,errors,at,
    get revokedPresentations(){return revokedPresentations;},
    get presentations(){return presentations;},get disarms(){return disarms;}};
}

function assertOriginalPriorityStop(f){
  assert.equal(f.ctx.lastInput.b,true);
  assert.equal(f.ctx.lastInput.source_ns,f.at+1n);
  assert.ok(f.priority.some(action=>action.action_type==='b'&&action.payload.pressed===true&&
    action.source_time_ns===f.at+1n));
  assert.equal(f.client.snapshot().enabled,false);
  assert.equal(f.disarms,0);
}

for(const y of [false,true])for(const tracked of [false,true]){
  test(`actual callback Hold y=${y} visible=${tracked} continues original B and render`,()=>{
    const f=setup({heldY:y,tracked});
    assert.doesNotThrow(()=>f.ctx.callback(0,f.xr));
    assert.equal(f.view.renderer.renders,1);
    assertOriginalPriorityStop(f);
    assert.equal(f.presentations,1);
    if(tracked)assert.equal(f.view.enableHint,y?
      'Release Y; if clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green':
      'If clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green');
  });
}

for(const tracked of [false,true]){
  test('status canvas failure cannot prevent original B or render, visible='+tracked,()=>{
    const f=setup({tracked,throwHint:true});
    assert.doesNotThrow(()=>f.ctx.callback(0,f.xr));
    assert.equal(f.view.renderer.renders,1);
    assertOriginalPriorityStop(f);
    assert.ok(f.errors.some(x=>x.includes('status')));
    assert.equal(f.revokedPresentations,1);
    assert.equal(f.presentations,0);
    assert.ok(f.events.indexOf('presentation:null')<f.events.indexOf('priority:b'));
  });
}

for(const [option,message] of [['throwStatus','status lookup'],['throwGetStatus','status getter']]){
  test(`${message} failure retracts presentation before original B and still renders`,()=>{
    const f=setup({tracked:true,[option]:true});
    assert.doesNotThrow(()=>f.ctx.callback(0,f.xr));
    assert.equal(f.view.renderer.renders,1);
    assertOriginalPriorityStop(f);
    assert.equal(f.revokedPresentations,1);
    assert.equal(f.presentations,0);
    assert.ok(f.errors.some(x=>x.includes(message)));
    assert.ok(f.events.indexOf('presentation:null')<f.events.indexOf('priority:b'));
  });
}

test('interaction status failure after original B still renders and retracts presentation',()=>{
  const f=setup({tracked:true,throwInteraction:true});
  assert.doesNotThrow(()=>f.ctx.callback(0,f.xr));
  assert.equal(f.view.renderer.renders,1);
  assertOriginalPriorityStop(f);
  assert.equal(f.revokedPresentations,1);
  assert.equal(f.presentations,0);
  assert.ok(f.errors.some(x=>x.includes('interaction status')));
});

test('collision Hold remains responsive across original 500 ms source expiry',()=>{
  const f=setup({tracked:true,heldY:false,bPressed:false,wan:true});
  let t=1_100_000_000n;f.ctx.nsNow=()=>String(t);let failures=0;const successes=[];
  for(;t<=1_950_000_000n;t+=10_000_000n){
    try{f.ctx.callback(0,f.xr);successes.push(t);}
    catch(error){assert.match(String(error),/Unknown Enable hint/);failures++;}
  }
  assert.equal(f.ctx.lastInput.b,false);
  assert.equal(f.client.snapshot().enabled,false);
  assert.equal(failures,0);
  assert.equal(successes.length,86);
  assert.equal(f.ctx.lastInput.source_ns,1_950_000_000n);
});

test('owner availability failures are not swallowed as status errors',()=>{
  const f=setup({tracked:true,throwAvailability:true});
  assert.throws(()=>f.ctx.callback(0,f.xr),/owner availability failure/);
  assert.equal(f.view.renderer.renders,0);
  assert.equal(f.errors.length,0);
  assert.equal(f.presentations,0);
});
