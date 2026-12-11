// Actual StereoDisplay methods + real Three matrices; fake renderer, no GPU.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import {readFile} from 'node:fs/promises';
import {pathToFileURL,fileURLToPath} from 'node:url';
const candidate=process.env.TELEOP_CANDIDATE??fileURLToPath(new URL('../../../',import.meta.url));
const vendor=process.env.TELEOP_THREE_MODULE??fileURLToPath(new URL('../../preview/node_modules/three/build/three.module.js',import.meta.url));
const THREE=await import(pathToFileURL(vendor));
const rgb=await import(pathToFileURL(candidate+'/operator/camera/rgb-view.mjs'));
const mapping=await import(pathToFileURL(candidate+'/operator/camera/controller-mapping.mjs'));
const wire=await import(pathToFileURL(candidate+'/operator/camera/control-wire.mjs'));
const latency=await import(pathToFileURL(candidate+'/operator/camera/latency-profile.mjs'));
let source=await readFile(candidate+'/operator/camera/stereo-display.mjs','utf8');
assert.equal((source.match(/^import /gm)||[]).length,5);
const names=/^import \{([^}]+)\} from '\.\/controller-mapping\.mjs';$/m.exec(source)[1].split(',').map(x=>x.trim());
const mappingImports=Object.fromEntries(names.map(name=>[name,mapping[name]]));
source=source.replace(/^import .*;\n/gm,'').replace('export class StereoDisplay','globalThis.StereoDisplay=class StereoDisplay');
class NoGpuRenderer{
 constructor(){this.xr={enabled:false};this.domElement={width:0,height:0};this.sizes=[];this.renders=0;this.errors=0;this.lost=false;this.glError=0;}
 setPixelRatio(value){this.pixelRatio=value;}
 setAnimationLoop(){}
 getSize(target){return target.set(this.domElement.width,this.domElement.height);}
 setSize(width,height){this.domElement.width=width;this.domElement.height=height;this.sizes.push([width,height]);}
 getContext(){return{drawingBufferWidth:this.domElement.width||960,drawingBufferHeight:this.domElement.height||720,isContextLost:()=>this.lost,getError:()=>{this.errors++;const value=this.glError;this.glError=0;return value;},NO_ERROR:0};}
 render(){this.renders++;if(this.errorOnRender)this.glError=this.errorOnRender;}
 dispose(){}
}
const canvas=()=>({width:0,height:0,getContext:()=>({clearRect(){},fillRect(){},fillText(){}})});
const context=vm.createContext({THREE:{...THREE,WebGLRenderer:NoGpuRenderer},
 ...rgb,...mappingImports,...wire,...latency,Uint8Array,Uint8ClampedArray,structuredClone,document:{createElement:canvas}});
new vm.Script(source,{filename:'actual-stereo-display-no-gpu.mjs'}).runInContext(context);
const Display=context.StereoDisplay;
const rows=m=>Array.from(m.elements).map((_,i)=>m.elements[(i%4)*4+Math.floor(i/4)]);
const close=(a,b,tol=1e-11)=>a.forEach((x,i)=>assert.ok(Math.abs(x-b[i])<tol,a+' != '+b));
const expected={model:'declared-model',mount:'measured-camera',profile:'declared-profile'};
const optical=new THREE.Matrix4().set(0,0,1,0,-1,0,0,0,0,-1,0,0,0,0,0,1);
function captured({id=1,position=[0,0,0],yaw=0,lift=0,pitch=0,wrists=[],baseline=.12}={}){
 const base=new THREE.Matrix4().makeRotationZ(yaw).setPosition(...position);
 const centre=base.clone().multiply(new THREE.Matrix4().makeTranslation(.05,-.03,1.4+lift))
  .multiply(new THREE.Matrix4().makeRotationY(pitch)).multiply(optical);
 const eyes=Object.fromEntries(['left','right'].map((s,i)=>[s,rows(centre.clone().multiply(new THREE.Matrix4().makeTranslation((i?1:-1)*baseline/2,0,0)))]));
 const time=String(1000000000n+BigInt(id)*40000000n),reference={epoch:'capture',frame_id:id,profile_hash:expected.profile};
 const capture={reference,source:{clock_epoch:'robot',original_ns:time},model_hash:expected.model,mount_hash:expected.mount,
  left:{width:8,height:6,fx:7,fy:7,cx:4,cy:3},right:{width:8,height:6,fx:7,fy:7,cx:4,cy:3},
  left_world:eyes.left,right_world:eyes.right,base_world:rows(base),wrists_world:wrists};
 const metadata={schema:'stereo-rgb-v1',capture,raster:{width:16,height:6}};
 const frame=new rgb.CapturedStereo(metadata,{reference,original_ns:time,clock_epoch:'robot',width:16,height:6},expected);
 return {frame,centre,rgba:new Uint8Array(16*6*4),receipt:{}};
}
function display(){
 const view=new Display(canvas(),{ipd:.064}),first=captured({pitch:.45});
 view.accept(first);
 const head={position:[.3,1.6,-.2],orientation:[0,Math.sin(.2),0,Math.cos(.2)]};
 view.recenter(head);
 view.scene.updateMatrixWorld(true);
 return {view,first,head};
}
function cameraInView(view,centre){
 view.scene.updateMatrixWorld(true);
 return view.images.matrixWorld.clone().multiply(centre);
}
test('recenter aligns the exact measured camera centre and leaves the capture immutable',()=>{
 const {view,first}=display(),before=first.frame.capture();
 close(new THREE.Vector3().setFromMatrixPosition(cameraInView(view,first.centre)).toArray(),[0,0,0]);
 assert.deepEqual(first.frame.capture(),before);
 assert.equal(first.frame.originalNs,1040000000n);
 view.close();
});
test('measured base yaw/translation and lift carry the origin without artificial view rotation',()=>{
 const {view,first}=display(),initial=cameraInView(view,first.centre);
 const next=captured({id:2,position:[.7,-.4,.1],yaw:.8,lift:.25,pitch:.45});
 view.accept(next);
 close(cameraInView(view,next.centre).elements,initial.elements);
 assert.notDeepEqual(next.frame.capture().base_world,first.frame.capture().base_world);
 view.close();
});
test('new measured neck rotation remains visible while its measured centre stays aligned',()=>{
 const {view,first}=display(),initial=cameraInView(view,first.centre);
 const next=captured({id:2,pitch:.75});view.accept(next);
 const current=cameraInView(view,next.centre);
 close(new THREE.Vector3().setFromMatrixPosition(current).toArray(),[0,0,0]);
 const a=new THREE.Vector3(0,0,1).transformDirection(initial);
 const b=new THREE.Vector3(0,0,1).transformDirection(current);
 assert.ok(Math.abs(a.angleTo(b)-.3)<1e-12);
 view.close();
});
test('direct grip conversion and its base rotation use the same measured display transform',()=>{
 const {view}=display(),next=captured({id:2,position:[.7,-.4,.1],yaw:.8,lift:.25,pitch:.45});
 view.accept(next);view.scene.updateMatrixWorld(true);
 const hand={position:[.1,1.4,-.6],orientation:[0,0,0,1]},point=view.sourceGrip(hand);
 const roundtrip=new THREE.Vector3(...point).applyMatrix4(view.images.matrixWorld).applyMatrix4(view.rig.matrixWorld.clone().invert());
 close(roundtrip.toArray(),hand.position);
 const R=view.controlRotation();
 for(let i=0;i<3;i++)for(let j=0;j<3;j++)assert.ok(Math.abs(R[i].reduce((s,x,k)=>s+x*R[j][k],0)-(i===j?1:0))<1e-12);
 view.close();
});
test('a changed measured-base availability rejects without qualifying a substituted frame',()=>{
 const {view}=display(),next=captured({id:2}),metadata={schema:'stereo-rgb-v1',capture:next.frame.capture(),raster:{width:16,height:6}};
 delete metadata.capture.base_world;
 const c=metadata.capture;
 const unbound=new rgb.CapturedStereo(metadata,{reference:c.reference,original_ns:c.source.original_ns,clock_epoch:'robot',width:16,height:6},expected);
 assert.throws(()=>view.accept({...next,frame:unbound}),/base availability/);
 assert.equal(view.frame.reference,captured().frame.reference);
 view.close();
});

function gravityDisplay(pitch=0){
 const view=new Display(canvas(),{ipd:.064});view.setPlacementPolicy('gravity-centered-capture-v1');
 const first=captured({pitch:1.2});view.accept(first);
 const head={position:[.3,1.6,-.2],orientation:[Math.sin(-pitch/2),0,0,Math.cos(pitch/2)]};
 view.recenter(head);view.accept(captured({id:2,pitch}));view.scene.updateMatrixWorld(true);return{view,head};
}
for(const pitch of[0,.3,-.2])test('gravity camera responds to absolute pitch without startup down offset '+pitch,()=>{
 const{view,head}=gravityDisplay(pitch),c=view.frame.capture(),centre=new THREE.Vector3().setFromMatrixPosition(cameraCenterForTest(c));
 const forward=new THREE.Vector3(0,0,1).transformDirection(view.images.matrixWorld.clone().multiply(cameraCenterForTest(c)));
 const expectedForward=new THREE.Vector3(0,0,-1).applyQuaternion(new THREE.Quaternion(...head.orientation));
 close(forward.toArray(),expectedForward.toArray());
 const R=view.controlRotation();assert.ok(R.flat().every(Number.isFinite));view.close();
});
function cameraCenterForTest(c){return new THREE.Matrix4().fromArray(c.left_world).transpose().setPosition((c.left_world[3]+c.right_world[3])/2,(c.left_world[7]+c.right_world[7])/2,(c.left_world[11]+c.right_world[11])/2);}
test('gravity recenter preserves direct source grip roundtrip and leaves original pose mapping code untouched',()=>{
 const{view}=gravityDisplay(.3);const hand={position:[.2,1.3,-.7],orientation:[0,0,0,1]};
 const point=view.sourceGrip(hand);const roundtrip=new THREE.Vector3(...point).applyMatrix4(view.images.matrixWorld).applyMatrix4(view.rig.matrixWorld.clone().invert());
 close(roundtrip.toArray(),hand.position);view.close();
});
test('placement selection is explicit and cannot change after a frame',()=>{
 const view=new Display(canvas());assert.throws(()=>view.setPlacementPolicy('offset-guess'));
 view.accept(captured());assert.throws(()=>view.setPlacementPolicy('gravity-centered-capture-v1'),/disarmed/);view.close();
});

test('current eye translation and measured asymmetric frusta balance vertical image margins',()=>{
 const{view}=gravityDisplay(0),head={position:[.1,.9,-.3],orientation:[0,0,0,1]};
 view.setInteraction({source_ns:1200000000n,focus:true,head,controllers:{}});
 const projection=new THREE.Matrix4().makePerspective(-.1,.1,.12,-.11,.1,30).elements;
 const before=view.controlRotation();view.renderXR('1200000000',{views:[{projectionMatrix:projection},{projectionMatrix:projection}]});
 view.scene.updateMatrixWorld(true);const c=view.frame.capture(),camera=cameraCenterForTest(c);
 const C=view.images.matrixWorld.clone().multiply(camera),eyeWorld=view.rig.matrixWorld.clone().multiply(new THREE.Matrix4().makeTranslation(...head.position));
 const centre=new THREE.Vector3(0,0,1).applyMatrix4(C).applyMatrix4(eyeWorld.clone().invert()).applyMatrix4(new THREE.Matrix4().fromArray(projection));
 assert.ok(Math.abs(centre.y)<1e-12);close(view.controlRotation().flat(),before.flat());view.close();
});
test('legacy startup down-camera calibration reproduces vertical displacement without an arbitrary offset',()=>{
 const view=new Display(canvas()),first=captured({pitch:1.2});view.accept(first);
 view.recenter({position:[0,1.6,0],orientation:[0,0,0,1]});view.accept(captured({id:2,pitch:0}));view.scene.updateMatrixWorld(true);
 const forward=new THREE.Vector3(0,0,1).transformDirection(view.images.matrixWorld.clone().multiply(cameraCenterForTest(view.frame.capture())));
 assert.ok(forward.y>Math.sin(1.1));view.close();
 const fixed=gravityDisplay(0);const actual=new THREE.Vector3(0,0,1).transformDirection(fixed.view.images.matrixWorld.clone().multiply(cameraCenterForTest(fixed.view.frame.capture())));
 close(actual.toArray(),[0,0,-1]);fixed.view.close();
});

// Keep source raster quality and local head response while avoiding canvas resets.
test('desktop redraw preserves dimensions until a real viewport resize',()=>{
 const {view}=display(),r=view.renderer;view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'2000000000',driftPpm:0});
 assert.equal(view.renderDesktop({width:960,height:720,nowNs:'1200000000',samplingPolicy:'native_v1'}).displayed,true);
 for(let n=1;n<20;n++)view.renderDesktop({width:960,height:720,translation:[n*.001,0,0],nowNs:'1200000000',samplingPolicy:'native_v1'});
 assert.deepEqual(r.sizes,[[960,720]]);assert.equal(r.renders,20);
 assert.equal(r.errors,20); // One post-render health observation per witness.
 view.renderDesktop({width:720,height:960,nowNs:'1200000000',samplingPolicy:'native_v1'});
 assert.deepEqual(r.sizes,[[960,720],[720,960]]);assert.equal(r.renders,21);
 view.renderDesktop({width:720,height:960,nowNs:'1200000000',samplingPolicy:'native_v1'});
 assert.equal(r.sizes.length,2);view.close();
});
test('desktop DPR changes retain the explicit pixel ratio and real viewport changes resize',()=>{
 const {view}=display(),r=view.renderer;
 for(const dpr of [1,2,1.25]){context.devicePixelRatio=dpr;view.renderDesktop({width:960,height:720,nowNs:'1200000000',samplingPolicy:'native_v1'});}
 assert.deepEqual(r.sizes,[[960,720]]);assert.equal(r.renders,3);assert.equal(r.pixelRatio,1);view.close();
});
for(const route of ['desktop','xr'])for(const failure of ['lost','glError','errorOnRender'])test(route+' rejects '+failure+' before presentation',()=>{
 const {view}=display(),r=view.renderer;r[failure]=failure==='lost'?true:1282;
 const draw=route==='xr'?view.renderXR('1200000000'):view.renderDesktop({width:960,height:720,nowNs:'1200000000',samplingPolicy:'native_v1'});
 assert.equal(draw.displayed,false);assert.equal(draw.reason,'drawing_buffer_unavailable');assert.equal(view.selection.current('1200000000',view.proof),null);view.close();
});
test('XR renders retain their viewport and query errors only after each render',()=>{
 const {view}=display(),r=view.renderer;
 for(let n=0;n<3;n++)view.renderXR('1200000000');
 assert.equal(r.sizes.length,0);assert.equal(r.renders,3);assert.equal(r.errors,3);view.close();
});

test('engaged wrist shows its mapped goal and hides only its own acquisition sphere',()=>{
 const {view,first}=display(),c=first.frame.capture();
 const wrist=new THREE.Vector3(0,0,.7).applyMatrix4(new THREE.Matrix4().set(...c.left_world));
 const R=[1,0,0,0,1,0,0,0,1];
 view.accept(captured({id:2,position:[.08,-.04,0],yaw:.18,pitch:.45,wrists:[['left',wrist.toArray(),R],['right',wrist.clone().add(new THREE.Vector3(0,.1,0)).toArray(),R]]}));
 view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'2000000000',driftPpm:0});
 view.scene.updateMatrixWorld(true);
 const base=new THREE.Matrix4().set(...view.frame.capture().base_world);
 const anchor=wrist.clone().applyMatrix4(base.clone().invert()).toArray();
 const grip=wrist.clone().add(new THREE.Vector3(.025,0,0)).applyMatrix4(view.images.matrixWorld).applyMatrix4(view.rig.matrixWorld.clone().invert()).toArray();
 const input={source_ns:1200000000n,focus:true,controllers:{left:{tracked:true,pose:{position:grip,orientation:[0,0,0,1]}}}};
 view.setInteraction(input,{eligible:{left:true}});view.visible('1200000000');
 assert.equal(view.gripMarkers.left.visible,true);assert.equal(view.interactionReceipt.grips.left.green,true);
 const grab=new mapping.GrabMapping({position:anchor,orientation:[0,0,0,1]},input.controllers.left.pose,view.controlRotation(),{translationGain:1});
 const showGoal=sample=>{
  const goal=grab.goal(sample.controllers.left.pose).position;
  view.setInteraction(sample,{engaged:{left:true},goals:{left:goal}});view.visible('1200000000');
  const world=new THREE.Vector3(...goal).applyMatrix4(base);
  close(view.interactionReceipt.grips.left.point_world,world.toArray());
  close(view.gripMarkers.left.position.clone().applyMatrix4(view.rig.matrixWorld).toArray(),world.applyMatrix4(view.images.matrixWorld).toArray());
 };
 showGoal(input);
 close(view.interactionReceipt.grips.left.point_world,wrist.toArray());
 assert.equal(view.gripMarkers.left.visible,true);
 assert.equal(view.interactionReceipt.grips.left.engaged,true);
 for(const eye of ['left','right']){
  assert.equal(view.eyes[eye].goals,undefined);
  assert.equal(view.eyes[eye].rings.find(r=>r.wrist==='left').ring.visible,false);
  assert.equal(view.eyes[eye].rings.find(r=>r.wrist==='right').ring.visible,true);
 }
 const movedGrip=grip.map((value,i)=>value+(i===0?.12:0));
 const moved={...input,controllers:{left:{tracked:true,pose:{position:movedGrip,orientation:[0,0,0,1]}}}};
 showGoal(moved);
 assert.ok(new THREE.Vector3(...movedGrip).distanceTo(view.gripMarkers.left.position)>.02);
 view.recenter({position:[.5,1.2,-.1],orientation:[0,0,0,1]});showGoal(moved);
 view.setInteraction(moved,{engaged:{left:true}});view.visible('1200000000');
 assert.equal(view.gripMarkers.left.visible,false);
 assert.equal(view.eyes.left.rings.find(r=>r.wrist==='left').ring.visible,false);
 view.setInteraction(input,{eligible:{left:true}});view.visible('1200000000');assert.equal(view.gripMarkers.left.visible,true);
 assert.equal(view.eyes.left.rings.find(r=>r.wrist==='left').ring.visible,true);
 view.setInteraction(null);view.visible('1200000000');
 assert.equal(view.gripMarkers.left.visible,false);
 view.close();
});

test('registered controller dots stay put on release, then follow the unheld controller',()=>{
 const {view}=display();
 view.accept(captured({id:2,position:[.13,-.04,0],yaw:.27,pitch:.4}));
 view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'2000000000',driftPpm:0});
 const hand={tracked:true,grip:true,pose:{position:[.1,1.2,-.4],orientation:[0,0,0,1]}};
 const input={source_ns:1200000000n,focus:true,controllers:{left:hand}};
 const goal=[.4,.3,.8];
 view.setInteraction(input,{engaged:{left:true},goals:{left:goal},controllerMarkers:true});view.visible('1200000000');
 close(view.gripMarkers.left.position.toArray(),hand.pose.position);
 view.setInteraction({...input,controllers:{left:{...hand,grip:false}}},{controllerMarkers:true});view.visible('1200000000');
 close(view.gripMarkers.left.position.toArray(),hand.pose.position);
 const released={...hand,grip:false,pose:{...hand.pose,position:[.2,1.1,-.2]}};
 view.setInteraction({...input,controllers:{left:released}},{controllerMarkers:true});view.visible('1200000000');
 assert.equal(view.gripMarkers.left.visible,true);
 assert.equal(view.interactionReceipt.grips.left.engaged,false);
 close(view.gripMarkers.left.position.toArray(),released.pose.position);
 view.close();
});

test('registered hands preserve their screen locations through reach and crossing',()=>{
 const {view}=display();
 view.accept(captured({id:2,position:[.08,-.12,0],yaw:.4,pitch:.2,baseline:.116}));
 view.beginView(rows(new THREE.Matrix4().makeRotationY(.25).setPosition(.12,1.6,-.1)),.058);
 view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'2000000000',driftPpm:0});
 const frameTransform=view.captureGripTransform();
 const input=positions=>({source_ns:1200000000n,focus:true,controllers:Object.fromEntries(Object.entries(positions).map(([side,position])=>
   [side,{tracked:true,grip:true,pose:{position,orientation:[0,0,0,1]}}]))});
 const draw=positions=>{
   const sample=input(positions),goals=view.registeredGrips(sample,[0,0,0],frameTransform,{left:true,right:true});
   view.setInteraction(sample,{engaged:{left:true,right:true},goals,controllerMarkers:true});view.visible('1200000000');
   for(const side of ['left','right'])close(view.gripMarkers[side].position.toArray(),positions[side]);
   return goals;
 };
 const start=draw({left:[-.16,1.2,-.44],right:[.16,1.07,-.44]});
 const extended=draw({left:[-.16,1.2,-.54],right:[.16,1.07,-.44]});
 close([new THREE.Vector3(...extended.left).distanceTo(new THREE.Vector3(...start.left))],[.2]);
 const crossed=draw({left:[.07,1.2,-.54],right:[-.07,1.07,-.45]});
 assert.ok(start.left[1]>start.right[1]&&crossed.left[1]<crossed.right[1]);
 view.close();
});

test('registered handoff reduces jaw spacing without shifting the tracked dots or the stagger',()=>{
 const {view}=display();
 try{
  view.accept(captured({id:2,baseline:.116}));
  view.beginView(rows(new THREE.Matrix4().makeTranslation(0,1.6,0)),.058);
  view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'2000000000',driftPpm:0});
  const transform=view.captureGripTransform(),orientation=[0,0,0,1];
  const controllers={
   left:{tracked:true,grip:true,pose:{position:[-.06,1.218,-.423],orientation}},
   right:{tracked:true,grip:true,pose:{position:[.06,1.182,-.377],orientation}},
  };
  const input={source_ns:1050000000n,focus:true,head:{position:[0,1.6,0],orientation},controllers};
  const engaged={left:true,right:true};
  let goals;
  for(let i=0;i<=38;i++){
   input.source_ns=1050000000n+BigInt(i)*10_000_000n;
   goals=view.registeredGrips(input,[0,0,0],transform,engaged);
  }
  const tipXr=Object.fromEntries(Object.entries(goals).map(([side,goal])=>
    [side,new THREE.Vector3(...goal).applyMatrix4(transform.clone().invert()).toArray()]));
  close(tipXr.left,[-.02625,1.218,-.423]);close(tipXr.right,[.02625,1.182,-.377]);
  const rawBase=new THREE.Vector3(...controllers.right.pose.position).applyMatrix4(transform);
  close([rawBase.distanceTo(new THREE.Vector3(...goals.right))],[.0675]);
  view.setInteraction(input,{engaged,controllerMarkers:true});
  view.visible(String(input.source_ns));
  for(const side of ['left','right'])close(view.gripMarkers[side].position.toArray(),controllers[side].pose.position);
 }finally{view.close();}
});

test('Wi-Fi freezes an expired image only for display, then keeps a visible waiting state',()=>{
 const {view}=display();
 view.previewReadRecovery=true;
 view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',
   localReceived:'0',lifetime:'5000000000',driftPpm:0});
 try{
  assert.equal(view.renderXR('1100000000').displayed,true);
  const paused=view.renderXR('1600000000');
  assert.equal(paused.displayed,false);
  assert.equal(paused.reference,null);
  assert.equal(view.images.visible,true);
  assert.equal(view.displayNotice,'Video paused · last frame');
  const waiting=view.renderXR('2600000000');
  assert.equal(view.images.visible,false);
  assert.equal(waiting.displayed,false);
  assert.equal(view.displayNotice,'Waiting for live video');
  assert.notEqual(view.scene.background.getHex(),0);
  view.accept(captured({id:41}));
  assert.equal(view.renderXR('2670000000').displayed,true);
  assert.equal(view.displayNotice,null);
  view.disconnect();
  view.renderTrackingUnavailable();
  assert.equal(view.images.visible,false);
  assert.equal(view.displayNotice,'Waiting for headset tracking');
 }finally{view.close();}
});
