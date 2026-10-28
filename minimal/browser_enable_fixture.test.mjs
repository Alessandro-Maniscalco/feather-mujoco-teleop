import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
for(const name of ['qualification_browser.mjs','g4_browser.mjs']){
 const source=fs.readFileSync(new URL(name,import.meta.url),'utf8');
 const helper=source.match(/p\.maybeEnable=source=>\{[^\n]+\};/)?.[0];
 if(!helper)throw Error('exact page-side fresh-Enable helper required:'+name);
 const rig=()=>{const calls=[],proof={},p={y:false,phase:'enable_wait_ready',enableRequested:true};let ready=false;
  const app={view:{proof},control:{enableReady(source,receivedProof){calls.push([source,receivedProof]);return ready;}}};
  new Function('app','p',helper)(app,p);return {p,proof,calls,setReady:value=>{ready=value;}};};
 test(name+' waits for authoritative readiness without pressing Y',()=>{
  const r=rig();r.p.maybeEnable(1n);r.p.maybeEnable(2n);
  assert.equal(r.p.y,false);assert.equal(r.p.enableRequested,true);assert.equal(r.p.phase,'enable_wait_ready');
  assert.deepEqual(r.calls,[[1n,r.proof],[2n,r.proof]]);
 });
 test(name+' presses once on the fresh ready acquisition',()=>{
  const r=rig();r.p.maybeEnable(1n);r.setReady(true);r.p.maybeEnable(2n);r.p.maybeEnable(3n);
  assert.equal(r.p.y,true);assert.equal(r.p.enableRequested,false);assert.equal(r.p.phase,'enable');
  assert.deepEqual(r.calls,[[1n,r.proof],[2n,r.proof]]);
 });
 test(name+' canceled request never presses even when ready',()=>{
  const r=rig();r.p.enableRequested=false;r.setReady(true);r.p.maybeEnable(2n);
  assert.equal(r.p.y,false);assert.deepEqual(r.calls,[]);
 });
 test(name+' checks readiness in the source tick and retains 3000ms completion',()=>{
  const tick=source.indexOf('p.maybeEnable(source);'),input=source.indexOf('const input',tick);
  assert.ok(tick>0&&input>tick);assert.match(source,/enableRequested: ?true, ?phase: ?'enable_wait_ready'/);
  assert.match(source,/(pump|pulse)\(3000, ?(r|row) ?=> ?(r|row)\.state\.enabled\)/);
  assert.doesNotMatch(source,/await set\(\{y: ?true, ?phase: ?'enable'\}/);
 });
}
