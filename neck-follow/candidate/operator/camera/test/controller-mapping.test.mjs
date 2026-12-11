import test from 'node:test';import assert from 'node:assert/strict';
import {GrabMapping,quaternionMatrix,imageSelectionRay,calibrationRotation,measuredWristHit,ControllerClearance,gripPoint,tipAttachment,opposedControllerNoses} from '../controller-mapping.mjs';
const identity=[[1,0,0],[0,1,0],[0,0,1]],origin={position:[0,0,0],orientation:[0,0,0,1]};
const near=(a,b)=>a.forEach((x,i)=>assert.ok(Math.abs(x-b[i])<=1e-12,`${a} != ${b}`));

test('touching Touch Plus noses map to the same point with uncrossed grip origins',()=>{
 const a=Math.SQRT1_2;
 const left={touchPlus:true,pose:{position:[-.049,0,0],orientation:[0,-a,0,a]}};
 const right={touchPlus:true,pose:{position:[.049,0,0],orientation:[0,a,0,a]}};
 assert(opposedControllerNoses(left,right));
 const l=gripPoint(left.pose,tipAttachment(left,'left'));
 const r=gripPoint(right.pose,tipAttachment(right,'right'));
 near(l,r);
 near(l,[0,-.019,.006]);
 assert.deepEqual(tipAttachment({pose:left.pose},'left',[.01,0,0]),[.01,0,0]);
 assert(!opposedControllerNoses({...left,pose:{...left.pose,orientation:[0,0,0,1]}},right));
 const c=new ControllerClearance();
 const staggered={left:[-.06,0,0],right:[.06,0,0]},engaged={left:true,right:true};
 c.apply(staggered,engaged,0n,origin,false);
 assert.deepEqual(c.apply(staggered,engaged,40000000n,origin,false),staggered);
});

test('close side-by-side grips keep a 52.5 mm lateral gap and ease out on release',()=>{
 const clearance=new ControllerClearance(),engaged={left:true,right:true};
 const touch={left:[-.06,.018,-.023],right:[.06,-.018,.023]};
 assert.deepEqual(clearance.apply(touch,engaged,0n,origin),touch);
 const firstStep=clearance.apply(touch,engaged,10_000_000n,origin);
 near(firstStep.left,[-.059,.018,-.023]);
 for(let i=2;i<=35;i++)clearance.apply(touch,engaged,BigInt(i)*10_000_000n,origin);
 const together=clearance.apply(touch,engaged,360_000_000n,origin);
 near(together.left,[-.02625,.018,-.023]);near(together.right,[.02625,-.018,.023]);
 const leftOnly={left:touch.left};
 const first=clearance.apply(leftOnly,{left:true},370_000_000n,origin);
 near(first.left,[-.02725,.018,-.023]);
 for(let i=38;i<=72;i++)clearance.apply(leftOnly,{left:true},BigInt(i)*10_000_000n,origin);
 near(clearance.apply(leftOnly,{left:true},730_000_000n,origin).left,touch.left);
});
test('the pair keeps its acquired lateral axis and its left/right identities',()=>{
 const clearance=new ControllerClearance(),engaged={left:true,right:true};
 const sideOn={...origin,orientation:[0,Math.SQRT1_2,0,Math.SQRT1_2]};
 const touch={left:[.022,0,.06],right:[-.022,0,-.06]};
 clearance.apply(touch,engaged,0n,sideOn);
 for(let i=1;i<=36;i++)clearance.apply(touch,engaged,BigInt(i)*10_000_000n,origin);
 const together=clearance.apply(touch,engaged,370_000_000n,origin);
 near(together.left,[.022,0,.02625]);near(together.right,[-.022,0,-.02625]);
 const crossed={left:[.022,0,-.06],right:[-.022,0,.06]};
 const reversed=clearance.apply(crossed,engaged,380_000_000n,origin);
 near(reversed.left,[.022,0,-.059]);near(reversed.right,[-.022,0,.059]);
});
test('clearance leaves far, stacked, fore-aft, and already-close grips alone',()=>{
 const crossed={left:[.07,.1,0],right:[-.07,-.1,0]};
 const far={left:[-.13,0,0],right:[.13,0,0]};
 const depth={left:[-.06,0,-.07],right:[.06,0,.07]};
 const closer={left:[-.02,0,0],right:[.02,0,0]};
 const engaged={left:true,right:true};
 const clearance=new ControllerClearance();
 clearance.apply(far,engaged,0n,origin);
 for(const [index,sample] of [crossed,far,depth,closer].entries())
   assert.deepEqual(clearance.apply(sample,engaged,BigInt(index+1)*20_000_000n,origin),sample);
});
test('hover chooses nearest measured wrist along the exact capture ray and never substitutes a goal',()=>{
 const c={wrists_world:[['left',[0,0,1],[]],['right',[0,0,.7],[]]],goal:[0,0,.2]},r={ray_origin:[0,0,0],ray_direction:[0,0,1]};
 assert.equal(measuredWristHit(c,r),'right');c.wrists_world[1][1]=[.03,0,.7];assert.equal(measuredWristHit(c,r),'left');
 c.wrists_world=[];assert.equal(measuredWristHit(c,r),null);assert.equal(measuredWristHit(c,null),null);
 assert.equal(measuredWristHit({wrists_world:[['left',[0,0,-1],[]]]},r),null);
 assert.throws(()=>measuredWristHit(c,{...r,ray_direction:[0,0,2]}));
});
test('signed gain2 and cumulative70mm remain correct when40mm sample is missing',()=>{
 const R=[[0,-1,0],[0,0,-1],[1,0,0]],anchor={position:[.3,-.2,.7],orientation:[0,0,0,1]};
 for(const axis of [0,1,2])for(const sign of [-1,1]){
  const mapping=new GrabMapping(anchor,origin,R);
  for(const amount of [.01,.07]){
   const p=[0,0,0];p[axis]=sign*amount;
   near(mapping.goal({...origin,position:p}).position,anchor.position.map((x,i)=>x+2*R[i][axis]*sign*amount));
  }
 }
});
test('gain one preserves the measured grab anchor and maps 70 mm of grip travel to 70 mm of wrist travel',()=>{
 const anchor={...origin,position:[.3,-.2,.7]};
 const held={...origin,position:[.03,0,0]};
 const rotation=[[0,-1,0],[1,0,0],[0,0,1]];
 const mapping=new GrabMapping(anchor,held,rotation,{translationGain:1});
 near(mapping.goal(held).position,anchor.position);
 near(mapping.goal({...held,position:[.10,0,0]}).position,[.3,-.13,.7]);
});
test('rotation is unscaled at pi and quaternion signs have identical effect',()=>{
 for(const angle of [0,.3,Math.PI-1e-8,Math.PI]){
  const mapping=new GrabMapping(origin,origin,identity),q=[0,0,Math.sin(angle/2),Math.cos(angle/2)];
  const expected=[Math.cos(angle),-Math.sin(angle),0,Math.sin(angle),Math.cos(angle),0,0,0,1];
  near(quaternionMatrix(mapping.goal({...origin,orientation:q}).orientation),expected);
  near(quaternionMatrix(mapping.goal({...origin,orientation:q.map(x=>-x)}).orientation),expected);
 }
});
test('dynamic offset distinguishes fixed grip from fixed selected point',()=>{
 const map=new GrabMapping(origin,origin,identity,{attachment:[.1,0,0]}),q=[0,0,Math.SQRT1_2,Math.SQRT1_2];
 near(map.goal({...origin,orientation:q}).position,[-.2,.2,0]);
 near(map.goal({position:[.1,-.1,0],orientation:q}).position,[0,0,0]);
});
test('accepted anchor is continuous after far controller reposition and mutable inputs cannot alter it',()=>{
 const anchor={position:[.3,-.7,.9],orientation:[0,0,0,1]},controller={position:[10,-3,7],orientation:[0,0,.6,.8]};
 const map=new GrabMapping(anchor,controller,identity,{attachment:[.1,-.2,.3]}),goal=map.goal(controller);
 near(goal.position,anchor.position);near(quaternionMatrix(goal.orientation),quaternionMatrix(anchor.orientation));
 anchor.position[0]=99;identity[0][0]=2;near(map.goal(controller).position,[.3,-.7,.9]);identity[0][0]=1;
});
test('image picking uses the displayed hit pixel despite controller parallax',()=>{
 const T=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
 const capture={left_world:T,left:{width:320,height:240,fx:200,fy:200,cx:160,cy:120}};
 const direction=[-.1,0,1],length=Math.hypot(...direction);
 const selected=imageSelectionRay(capture,'left',[.1,0,.2],direction.map(x=>x/length));
 near(selected.pixel,[164,120]);near(selected.ray_origin,[0,0,0]);
 // The reprojected camera ray passes through (.016,0,.8), not through the
 // raw controller ray at that depth. This is RGB image selection semantics.
 near(selected.ray_direction.map(x=>x/selected.ray_direction[2]*.8),[.016,0,.8]);
 assert.equal(imageSelectionRay(capture,'left',[0,0,.2],[0,0,-1]),null);
});
test('nonfinite/reflected/scaled inputs and zero quaternion refuse mapping',()=>{
 for(const R of [[[-1,0,0],[0,1,0],[0,0,1]],[[2,0,0],[0,1,0],[0,0,1]],[[NaN,0,0],[0,1,0],[0,0,1]]])
  assert.throws(()=>new GrabMapping(origin,origin,R));
 assert.throws(()=>new GrabMapping(origin,{...origin,orientation:[0,0,0,0]},identity));
});
test('head yaw calibration aligns operator forward to base forward and preserves handedness',()=>{
 const base=[[0,0,-1],[-1,0,0],[0,1,0]];
 for(const yaw of [-Math.PI,-.3,0,.8,Math.PI]){
  const head={...origin,orientation:[0,Math.sin(yaw/2),0,Math.cos(yaw/2)]},R=calibrationRotation(head,base);
  const forward=[-Math.sin(yaw),0,-Math.cos(yaw)];near(R.map(row=>row.reduce((a,x,i)=>a+x*forward[i],0)),[1,0,0]);
  near(R.map(row=>row[1]),[0,0,1]);
 }
 // Looking straight down/up at Enable is valid. Heading comes from the
 // horizontal head-right axis; neither pose redefines pitch as forward.
 for(const sign of [-1,1])for(const yaw of [-2,.0,.9]){
  const sy=Math.sin(yaw/2),cy=Math.cos(yaw/2),sp=sign*Math.SQRT1_2,cp=Math.SQRT1_2;
  const head={...origin,orientation:[cy*sp,sy*cp,-sy*sp,cy*cp]},R=calibrationRotation(head,base);
  near(R.map(row=>row[1]),[0,0,1]);
  const right=[Math.cos(yaw),0,-Math.sin(yaw)];
  near(R.map(row=>row.reduce((a,x,i)=>a+x*right[i],0)),[0,-1,0]);
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)
   assert.ok(Math.abs(R[i].reduce((s,x,k)=>s+x*R[j][k],0)-(i===j?1:0))<1e-12);
 }
});
