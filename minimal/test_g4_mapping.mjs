import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import {observeGrabRequestBases,bindFreshGrants} from './g4_browser_support.mjs';
import {GrabMapping,quaternionMatrix} from '../neck-follow/candidate/operator/camera/controller-mapping.mjs';
const F=JSON.parse(fs.readFileSync(new URL('./g4_mapping_fixture.json',import.meta.url)));
const identity=[[1,0,0],[0,1,0],[0,0,1]];
function setup(){
  const calls=[];let id='grab';const original=function(...args){calls.push({self:this,args});if(id instanceof Error)throw id;return id;};
  const control={requestDirectGrab:original,authority:side=>({actionId:side==='left'?'grab':'right',anchor:{},controllerAnchor:{},reference:{},observationSequence:1})};
  globalThis.teleopCamera={control,nsNow:()=> '1000'};globalThis.qualification={phase:'acquire',controllerBasis:{left:{rotation_bx:identity},right:{}},grants:{},currentGrant:{}};
  observeGrabRequestBases();return {calls,control,original,setId:x=>{id=x;},close:()=>{qualification.closeRequestBases?.();delete globalThis.teleopCamera;delete globalThis.qualification;}};
}
test('actual request this, argument identities, return, exception and rejection remain exact',()=>{
  const h=setup();try{const args=['left',{},[1,2,3],100n,{rotationBx:identity}];assert.equal(h.control.requestDirectGrab(...args),'grab');assert.equal(h.calls[0].self,h.control);args.forEach((x,i)=>assert.equal(h.calls[0].args[i],x));assert.notEqual(qualification.requestBases.left.rotation_bx,identity);assert.equal(qualification.requestBases.left.source_ns,'100');h.setId(null);assert.equal(h.control.requestDirectGrab(...args),null);assert.equal(qualification.requestBases.left.action_id,'grab');const error=Error('original');h.setId(error);assert.throws(()=>h.control.requestDirectGrab(...args),x=>x===error);}finally{h.close();}
});
test('bounded two slots overwrite new attempts and cleanup restores the exact method',()=>{
  const h=setup();try{for(let i=0;i<1000;i++){h.setId('id'+i);h.control.requestDirectGrab(i%2?'left':'right',{},[],BigInt(i),{rotationBx:identity});}assert.deepEqual(Object.keys(qualification.requestBases),['left','right']);const p=qualification;p.closeRequestBases();assert.equal(h.control.requestDirectGrab,h.original);assert.deepEqual(p.requestBases,{left:null,right:null});assert.equal(p.closeRequestBases,undefined);}finally{h.close();}
});
test('serialized observer has no module closure and preserves original argument count',()=>{
  const h=setup();try{h.setId(null);h.control.requestDirectGrab('left');assert.equal(h.calls[0].args.length,1);qualification.closeRequestBases();qualification.requestBases=undefined;const serialized=(0,eval)('('+observeGrabRequestBases.toString()+')');serialized();h.setId('serialized');h.control.requestDirectGrab('left',{},[],100n,{rotationBx:identity});assert.equal(qualification.requestBases.left.action_id,'serialized');}finally{h.close();}
});
test('final harness cleanup stops the ticker, restores observer and reports cleanup failure',async()=>{
  const source=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');const begin=source.lastIndexOf('  if (page) await page.evaluate');const end=source.indexOf('  memoryObserver?.stop();',begin);assert.ok(begin>0&&end>begin);const body=source.slice(begin,end);
  for(const failing of [false,true]){let stopped=0;const p={stopped:false,timer:123,closeRequestBases:()=>{stopped++;if(failing)throw Error('replaced');}};const result={verdict:'Pass'};const page={evaluate:async fn=>vm.runInNewContext('('+fn.toString()+')()',{qualification:p,clearTimeout:x=>assert.equal(x,123)})};await new Function('page','result','return (async()=>{'+body+'})();')(page,result);assert.equal(p.stopped,true);assert.equal(stopped,1);assert.equal(result.verdict,failing?'Fail':'Pass');if(failing)assert.match(result.grab_request_observer_cleanup_error,/replaced/);}
});
for(const damage of ['absent','wrong_action','duplicate','late','missing_options','double_install','replaced'])test('request observation rejects '+damage,()=>{
  const h=setup();try{
    if(damage==='absent'||damage==='wrong_action'){qualification.requestBases.left=damage==='absent'?null:{action_id:'other'};assert.throws(()=>bindFreshGrants(),/grab_request_basis_identity/);}
    else if(damage==='double_install')assert.throws(()=>observeGrabRequestBases(),/grab_request_observer_state/);
    else if(damage==='replaced'){h.control.requestDirectGrab=()=>null;assert.throws(()=>qualification.closeRequestBases(),/grab_request_observer_replaced/);assert.equal(h.control.requestDirectGrab,h.original);}
    else {if(damage==='late')qualification.phase='course';const args=['left',{},[],100n,damage==='missing_options'?undefined:{rotationBx:identity}];if(damage==='duplicate')h.control.requestDirectGrab(...args);assert.throws(()=>h.control.requestDirectGrab(...args),new RegExp(damage==='duplicate'?'grab_request_basis_duplicate':damage==='late'?'grab_request_basis_late':'grab_request_basis_unavailable'));}
  }finally{h.close();}
});
test('recenter between stimulus and request records request basis without changing physical stimulus',()=>{
  const h=setup();try{const actual=F.independent_basis.actual_rotation_bx;const physical=structuredClone(qualification.controllerBasis);h.control.requestDirectGrab('left',{},[],100n,{rotationBx:actual});h.setId('right');h.control.requestDirectGrab('right',{},[],101n,{rotationBx:actual});assert.equal(bindFreshGrants(),true);assert.deepEqual(qualification.controllerBasis,physical);assert.deepEqual(qualification.bindings[0].rotation_bx,actual);assert.notDeepEqual(qualification.bindings[0].rotation_bx,physical.left.rotation_bx);assert.equal(qualification.bindings[0].request_basis.action_id,'grab');assert.deepEqual(qualification.requestBases,{left:null,right:null});assert.throws(()=>bindFreshGrants(),/grab_request_basis_identity/);}finally{h.close();}
});
test('unchanged production GrabMapping reproduces105 original admitted wires with independent request basis',()=>{
  let maxP=0,maxR=0;for(const c of F.nearby_cases){const b=c.binding,w=c.wire;const goal=new GrabMapping(b.anchor,b.controller_anchor,F.independent_basis.actual_rotation_bx,{translationGain:F.gain,attachment:F.attachment}).goal(c.sample.controllers[w.channel].pose);maxP=Math.max(maxP,Math.hypot(...goal.position.map((x,i)=>x-w.position[i])));const a=quaternionMatrix(goal.orientation),r=quaternionMatrix(w.orientation);maxR=Math.max(maxR,...a.map((x,i)=>Math.abs(x-r[i])));}assert.ok(maxP<1e-12);assert.ok(maxR<1e-12);assert.equal(F.nearby_cases.length,105);
});
