import {controlTransportStatus} from '../control-owner.mjs';
// Actual animation callback with fake XR/renderer I/O; no GPU or owner.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFile} from 'node:fs/promises';
import {acquireXR} from '../xr-input.mjs';
const source=await readFile(new URL('../app.mjs',import.meta.url),'utf8');
const loop=source.slice(source.indexOf('view.renderer.setAnimationLoop('),source.indexOf("\nfunction updateInteraction()"));
assert.ok(loop.startsWith('view.renderer.setAnimationLoop('));
for(const failure of ['head_query','malformed_head','drawing_query'])test('animation publishes B before '+failure+' prevents drawing',()=>{
 let queries=0,disarms=0,disconnects=0,renders=0;const samples=[],events=[];
 const transform={position:{x:0,y:0,z:0},orientation:{x:0,y:0,z:0,w:1}};
 const xr={getViewerPose(){
  queries++;events.push('head_query');
  if(failure==='head_query'||failure==='drawing_query'&&queries===2)throw Error('controlled head query loss');
  return {transform:failure==='malformed_head'?{...transform,orientation:{x:0,y:0,z:0,w:0}}:transform};
 },getPose:()=>({transform})};
 const pad={mapping:'xr-standard',axes:[0,0,0,0],buttons:Array.from({length:6},(_,i)=>({pressed:i===5,value:0}))};
 const context=vm.createContext({controlOwner:null,controlTransportStatus,http:{snapshot:()=>({ordinaryTransport:{failed:true}})},acquireXR,BigInt,initialXr:false,sessionTransition:false,
  session:{bootstrap:{}},lastInput:null,errors:[],innerWidth:640,innerHeight:400,
  immersive:{visibilityState:'visible',inputSources:[{handedness:'right',gamepad:pad,gripSpace:{}}]},
  nsNow:()=>String(2n**60n+123n),acceptSample:x=>{events.push('sample');samples.push(x);},
  control:{status:()=> 'Holding',snapshot:()=>({enabled:false,stopped:false}),ownerState:()=>null,recoveryHint:()=>null,initialCalibrationHint:()=>null,setPresentation(){}},
  view:{label:'Holding',setLabel(){},setEnableHint(){},disconnect(){disconnects++;},renderXR(){renders++;},
   renderer:{xr:{getReferenceSpace:()=>({})},setAnimationLoop(callback){context.callback=callback;}}},
  disarm(){disarms++;},updateInteraction(){},presentation(){throw Error('No invalid head presentation');}});
 new vm.Script(loop).runInContext(context);assert.doesNotThrow(()=>context.callback(0,xr));
 assert.equal(samples.length,1);assert.equal(samples[0].b,true);assert.equal(samples[0].source_ns,2n**60n+123n);
 assert.equal(disconnects,1);assert.equal(disarms,1);assert.equal(renders,0);
 if(failure==='drawing_query')assert.ok(events.indexOf('sample')<events.lastIndexOf('head_query'));
 else {assert.equal(samples[0].focus,false);assert.equal(samples[0].head,null);}
});

const entry=source.slice(source.indexOf("const button=document.querySelector('#vr');"),source.indexOf("addEventListener('pagehide'"));
class TestSession extends EventTarget {
  ends=0;
  async end(){this.ends++;this.dispatchEvent(new Event('end'));}
}
async function testEntry({attach=async()=>{},getReferenceSpace=()=>new EventTarget()}={}){
  const button={hidden:true,disabled:false,textContent:'Enter VR',addEventListener(_name,click){this.click=click;}};
  const sessions=[],events=[];
  const context=vm.createContext({
    closed:false,immersive:null,enteringXR:false,initialXr:false,pendingCalibration:1,errors:[],
    document:{querySelector:()=>button},
    navigator:{xr:{isSessionSupported:async()=>true,requestSession(mode,options){
      assert.equal(mode,'immersive-vr');assert.equal(options.requiredFeatures[0],'local-floor');
      const session=new TestSession();sessions.push(session);return Promise.resolve(session);
    }}},
    view:{disconnect(){events.push('disconnect');},renderer:{xr:{setReferenceSpaceType(){},setSession:attach,getReferenceSpace},
      setAnimationLoop(callback){context.frame=callback;}}},
    disarm(reason){events.push(reason??'disarm');},
    sessionEvent(kind){events.push(kind);},
  });
  vm.runInContext(loop,context);
  await vm.runInContext('(async()=>{'+entry+'})()',context);
  return {button,sessions,events,context};
}

for(const failure of ['attachment','reference space'])test('XR entry releases its own session on '+failure+' failure and can retry',async()=>{
  const referenceSpace=new EventTarget();let attachments=0;
  const {button,sessions,events,context}=await testEntry({
    attach:async()=>{if(++attachments===1&&failure==='attachment')throw Error('attachment failed');},
    getReferenceSpace:()=>attachments===1&&failure==='reference space'?null:referenceSpace,
  });
  const first=button.click();
  assert.equal(sessions.length,1,'requestSession runs inside the click activation');
  await button.click();
  assert.equal(sessions.length,1,'second click cannot request another session during setup');
  await first;
  assert.equal(sessions[0].ends,1);
  assert.equal(context.immersive,null);
  assert.equal(button.disabled,false);
  assert.match(button.textContent,/Retry/);
  assert.match(context.errors[0],/XR entry:/);
  assert.deepEqual(events,['disconnect','xr_entry_failed']);
  await button.click();
  assert.equal(context.immersive,sessions[1]);
  assert.equal(sessions[1].ends,0);
  assert.equal(button.textContent,'Enter VR');
  referenceSpace.dispatchEvent(new Event('reset'));
  assert.equal(context.pendingCalibration,null);
  assert.equal(events.at(-1),'xr_reference_reset');
  await sessions[1].end();
  assert.equal(context.immersive,null);
  assert.equal(button.disabled,false);
  referenceSpace.dispatchEvent(new Event('reset'));
  assert.equal(events.filter(event=>event==='xr_reference_reset').length,1);
});

test('XR session ending during attachment is never published and allows retry',async()=>{
  let completeAttach,startedAttach;
  const started=new Promise(resolve=>{startedAttach=resolve;});
  const {button,sessions,context}=await testEntry({attach:()=>completeAttach?Promise.resolve():
    new Promise(resolve=>{completeAttach=resolve;startedAttach();})});
  const first=button.click();
  await started;
  assert.equal(context.immersive,null);
  assert.doesNotThrow(()=>context.frame(0,{}),'a frame during setup cannot reach input or desktop drawing');
  await sessions[0].end();
  assert.equal(button.disabled,true);
  completeAttach();
  await first;
  assert.equal(sessions[0].ends,1);
  assert.equal(context.immersive,null);
  assert.equal(button.disabled,false);
  await button.click();
  assert.equal(context.immersive,sessions[1]);
});
