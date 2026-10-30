import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
const source=fs.readFileSync(new URL('qualification_browser.mjs',import.meta.url),'utf8');
const begin=source.indexOf('async function captureCourseGrants('),end=source.indexOf('\nfs.mkdirSync',begin);
assert.ok(begin>=0&&end>begin);
const capture=vm.runInThisContext('('+source.slice(begin,end)+'\n)');
const page={evaluate:async(fn,...args)=>fn(...args)};
function fixture(){
 let original='100',now=150n,valid=false,sideMissing=null;
 const grants={left:{controllerAnchor:{side:'left'},anchor:{side:'l'},actionId:'left-id',reference:{id:1},observationSequence:4},right:{controllerAnchor:{side:'right'},anchor:{side:'r'},actionId:'right-id',reference:{id:1},observationSequence:5}};
 globalThis.qualification={grants:{},rotation:[[1,0,0],[0,1,0],[0,0,1]]};
 globalThis.teleopCamera={nsNow:()=>String(now),control:{snapshot:()=>({enabled:true,calibrated:true,granted:['left','right'],feedback:original===null?null:{original_ns:original}}),authority:(side,t)=>valid&&t<200n&&side!==sideMissing?grants[side]:null}};
 return {feedback:x=>original=x,valid:x=>valid=x,now:x=>now=x,missing:x=>sideMissing=x};
}
function cleanup(){delete globalThis.teleopCamera;delete globalThis.qualification;}
test('withheld then advancing real feedback and two current authorities captures exact grants once',async()=>{
 const f=fixture();try{
  assert.equal(await capture(page,'100'),false);assert.deepEqual(qualification.grants,{});assert.equal(qualification.bindings,undefined);
  f.feedback('101');assert.equal(await capture(page,'100'),false);assert.equal(qualification.bindings,undefined);
  f.valid(true);assert.equal(await capture(page,'100'),true);assert.deepEqual(qualification.grants,{left:{side:'left'},right:{side:'right'}});assert.deepEqual(qualification.bindings.map(b=>[b.side,b.action_id,b.observed_ns]),[['left','left-id','150'],['right','right-id','150']]);
 }finally{cleanup();}
});
test('missing, unadvanced, expired or partial authority never captures either side',async()=>{
 const f=fixture();try{
  f.valid(true);f.feedback(null);assert.equal(await capture(page,'100'),false);
  f.feedback('100');assert.equal(await capture(page,'100'),false);
  f.feedback('101');f.now(201n);assert.equal(await capture(page,'100'),false);
  f.now(150n);f.missing('right');assert.equal(await capture(page,'100'),false);
  assert.deepEqual(qualification.grants,{});assert.equal(qualification.bindings,undefined);
 }finally{cleanup();}
});
test('course still uses the existing 4s acquire deadline and 32s motion',()=>{
 assert.match(source,/const deadline=performance\.now\(\)\+4000/);assert.match(source,/await pump\(4000,async r=>/);assert.match(source,/captured&&performance\.now\(\)<deadline/);assert.match(source,/await pump\(32000\);await mark\('motion_end'\)/);
});

test('patched acquire waits through an unavailable authority for advancing feedback within the existing deadline',async()=>{
 const start=source.indexOf(' const acquire=async()=>{'),end=source.indexOf('\n await pump(350',start);
 assert.ok(start>=0&&end>start);
 const acquire=new Function('page','pump','captureCourseGrants','performance',source.slice(start,end)+';return acquire();');
 const f=fixture();qualification.lastInput={controllers:{left:{pose:{position:[0,0,0]}},right:{pose:{position:[0,0,0]}}}};teleopCamera.view={controlRotation:()=>[[1,0,0],[0,1,0],[0,0,1]]};
 let now=0,attempts=0;const clock={now:()=>now};
 const pump=async(ms,predicate)=>{assert.equal(ms,4000);for(const sample of ['100','101','102']){now+=100;f.feedback(sample);f.valid(attempts++===2);const r={state:{enabled:true,calibrated:true,granted:['left','right'],feedback:{original_ns:sample}}};if(await predicate(r))return r;}throw Error('completion not observed: '+ms+'ms');};
 try{const r=await acquire(page,pump,capture,clock);assert.equal(r.state.feedback.original_ns,'102');assert.equal(attempts,3);assert.deepEqual(qualification.bindings.map(x=>x.side),['left','right']);}finally{cleanup();}
});
test('patched acquire fails within the original deadline when authority remains unavailable',async()=>{
 const start=source.indexOf(' const acquire=async()=>{'),end=source.indexOf('\n await pump(350',start);
 const acquire=new Function('page','pump','captureCourseGrants','performance',source.slice(start,end)+';return acquire();');
 const f=fixture();qualification.lastInput={controllers:{left:{pose:{position:[0,0,0]}},right:{pose:{position:[0,0,0]}}}};teleopCamera.view={controlRotation:()=>[[1,0,0],[0,1,0],[0,0,1]]};
 let now=0;const clock={now:()=>now};
 const pump=async(ms,predicate)=>{assert.equal(ms,4000);for(const sample of ['100','101','102']){now+=1000;f.feedback(sample);const r={state:{enabled:true,calibrated:true,granted:['left','right'],feedback:{original_ns:sample}}};if(await predicate(r))return r;}now=4000;throw Error('completion not observed: '+ms+'ms');};
 try{await assert.rejects(()=>acquire(page,pump,capture,clock),/completion not observed: 4000ms/);assert.equal(now,4000);assert.equal(qualification.bindings,undefined);assert.deepEqual(qualification.grants,{});}finally{cleanup();}
});
