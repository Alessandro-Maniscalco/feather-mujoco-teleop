import test from 'node:test';import assert from 'node:assert/strict';import {acquireXR} from '../xr-input.mjs';
function fixture(){
  const grip={name:'grip'},aim={name:'aim'},pad={mapping:'xr-standard',axes:[0,0,0,0],buttons:Array.from({length:6},()=>({pressed:false}))};
  const t=x=>({position:{x,y:2,z:3},orientation:{x:0,y:0,z:0,w:1}});
  const frame={getViewerPose:()=>({transform:t(0),emulatedPosition:false}),getPose:space=>({transform:t(space===grip?1:9),emulatedPosition:false})};
  const source={handedness:'right',gripSpace:grip,targetRaySpace:aim,gamepad:pad};
  return {frame,session:{visibilityState:'visible',inputSources:[source]},space:{},pad,source};
}
test('actual acquisition keeps grip and aim poses distinct and original64bit time exact',()=>{
  const f=fixture();f.pad.buttons[1].pressed=true;const s=acquireXR(f.frame,f.session,f.space,2n**60n+12345n);
  assert.equal(s.source_ns,2n**60n+12345n);assert.equal(s.controllers.right.pose.position[0],1);
  assert.equal(s.controllers.right.aim.position[0],9);assert.equal(s.controllers.right.grip,true);
  assert.equal(s.controllers.left.tracked,false);assert.equal(s.focus,true);
});
test('B Stop remains readable with missing grip, malformed axes and lost tracking',()=>{
  for(const fault of ['grip','axes','tracking']){
    const f=fixture();f.pad.buttons[5].pressed=true;
    if(fault==='grip')f.source.gripSpace=null;
    if(fault==='axes')f.pad.axes=[NaN];
    if(fault==='tracking')f.frame.getPose=()=>null;
    const s=acquireXR(f.frame,f.session,f.space,100n);assert.equal(s.b,true);assert.equal(s.controllers.right.tracked,false);
  }
});
test('focus and emulated head revoke while missing controllers never reuse a pose',()=>{
  const f=fixture();assert.equal(acquireXR(f.frame,f.session,f.space,100n).controllers.right.tracked,true);
  f.session.inputSources=[];const missing=acquireXR(f.frame,f.session,f.space,101n);assert.deepEqual(missing.controllers.right,{tracked:false,grip:false});
  f.session.visibilityState='hidden';assert.equal(acquireXR(f.frame,f.session,f.space,102n).focus,false);
  f.session.visibilityState='visible';f.frame.getViewerPose=()=>({emulatedPosition:true});assert.equal(acquireXR(f.frame,f.session,f.space,103n).focus,false);
});
test('direct grip tracking remains valid when target ray is absent or emulated',()=>{
 for(const fault of ['absent','emulated']){
  const f=fixture(),original=f.frame.getPose;f.frame.getPose=s=>s===f.source.targetRaySpace?(fault==='absent'?null:{emulatedPosition:true}):original(s);
  const x=acquireXR(f.frame,f.session,f.space,123n);assert.equal(x.controllers.right.tracked,true);assert.equal(x.controllers.right.aim,undefined);
 }
});

test('Y/A and both stick inputs preserve their actual per-hand identities',()=>{
 for(const side of ['left','right']){
  const f=fixture();f.source.handedness=side;f.pad.buttons[5].pressed=true;f.pad.buttons[4].pressed=true;f.pad.buttons[3].pressed=true;f.pad.buttons[0].value=.375;f.pad.axes=[0,0,-.6,.8];
  const s=acquireXR(f.frame,f.session,f.space,123456789012345678n);
  assert.equal(s[side==='left'?'y':'b'],true);assert.equal(s[side==='left'?'x':'a'],true);
  assert.equal(s[side==='left'?'b':'y'],false);assert.deepEqual(s.controllers[side].stick,[-.6,.8]);assert.equal(s.controllers[side].stick_pressed,true);assert.equal(s.controllers[side].trigger,.375);
  assert.equal(s.neutral,false);assert.equal(s.source_ns,123456789012345678n);
 }
});
test('bad stick or trigger revokes that controller while Stop is still available',()=>{
 for(const [name,bad]of [['axis',Infinity],['axis',1.01],['trigger',NaN],['trigger',-1],['trigger',1.1]]){
  const f=fixture();f.pad.buttons[5].pressed=true;if(name==='axis')f.pad.axes[2]=bad;else f.pad.buttons[0].value=bad;
  const s=acquireXR(f.frame,f.session,f.space,100n);assert.equal(s.b,true);assert.equal(s.controllers.right.tracked,false);assert.equal(s.neutral,false);
 }
});

for(const bad of ['head','grip','aim'])test('readable B survives malformed '+bad+' pose',()=>{
 const f=fixture();f.pad.buttons[5].pressed=true;
 const original=f.frame.getPose,badPose={emulatedPosition:false,transform:{position:{x:0,y:0,z:0},orientation:{x:0,y:0,z:0,w:0}}};
 if(bad==='head')f.frame.getViewerPose=()=>badPose;
 else f.frame.getPose=s=>(s===(bad==='grip'?f.source.gripSpace:f.source.targetRaySpace))?badPose:original(s);
 const sample=acquireXR(f.frame,f.session,f.space,100n);assert.equal(sample.b,true);
 if(bad==='head'){assert.equal(sample.focus,false);assert.equal(sample.head,null);}
 if(bad==='grip')assert.equal(sample.controllers.right.tracked,false);
 if(bad==='aim')assert.equal(sample.controllers.right.tracked,true);
});

for(const failure of ['head_query','grip_query','aim_query','position','orientation','transform'])test('XR '+failure+' loss preserves original buttons and valid peer',()=>{
 const f=fixture();f.pad.buttons[5].pressed=true;
 const peerGrip={},peerPad={mapping:'xr-standard',axes:[0,0,0,0],buttons:Array.from({length:6},()=>({pressed:false,value:0}))};
 f.session.inputSources.push({handedness:'left',gripSpace:peerGrip,gamepad:peerPad});
 const original=f.frame.getPose;
 if(failure==='head_query')f.frame.getViewerPose=()=>{throw Error('controlled head loss');};
 else f.frame.getPose=space=>{
  if(space===peerGrip)return original(space);
  if(failure==='grip_query'&&space===f.source.gripSpace||failure==='aim_query'&&space===f.source.targetRaySpace)throw Error('controlled pose loss');
  const value=original(space);
  if(space===f.source.gripSpace){
   if(failure==='position')value.transform.position.x=NaN;
   if(failure==='orientation')value.transform.orientation.w=Infinity;
   if(failure==='transform')value.transform=null;
  }
  return value;
 };
 const s=acquireXR(f.frame,f.session,f.space,2n**60n+7n);
 assert.equal(s.b,true);assert.equal(s.source_ns,2n**60n+7n);assert.equal(s.controllers.left.tracked,true);
 if(failure==='head_query'){assert.equal(s.head,null);assert.equal(s.focus,false);}
 else if(failure==='aim_query'){assert.equal(s.controllers.right.tracked,true);assert.equal(s.controllers.right.aim,undefined);}
 else {assert.equal(s.controllers.right.tracked,false);assert.equal(s.controllers.right.pose,undefined);}
});
test('duplicate same-hand sources retract that side without suppressing readable Stop or its valid peer',()=>{
 const f=fixture();f.pad.buttons[5].pressed=true;
 f.session.inputSources.push({...f.source,handedness:'left'},{...f.source});
 const s=acquireXR(f.frame,f.session,f.space,123n);
 assert.equal(s.b,true);assert.equal(s.neutral,false);assert.equal(s.controllers.left.tracked,true);
 assert.deepEqual(s.controllers.right,{tracked:false,grip:false});
});

test('ambiguous left-hand buttons cannot recenter or Enable while an independent right B remains readable',()=>{
 const f=fixture();f.pad.buttons[5].pressed=true;f.pad.buttons[4].pressed=true;
 f.session.inputSources.push({...f.source,handedness:'left'},{...f.source,handedness:'left'});
 const s=acquireXR(f.frame,f.session,f.space,321n);
 assert.equal(s.b,true);assert.equal(s.x,false);assert.equal(s.y,false);assert.equal(s.controllers.left.tracked,false);
 assert.equal(s.controllers.right.tracked,true);assert.equal(s.neutral,false);
});
