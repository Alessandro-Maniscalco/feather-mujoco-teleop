import test from "node:test";
import assert from "node:assert/strict";
import vm from "node:vm";
import fs from "node:fs";
import {installRenderStages} from "./g4_render_stages.mjs";

function fixture(factory=installRenderStages) {
  let clock=0n; const sentinel={value:42};
  const gl={isContextLost(...a){assert.equal(this,gl);return a[0]??false;},getError(...a){assert.equal(this,gl);return a[0]??0;}};
  const renderer={getContext(){return gl;},render(...a){assert.equal(this,renderer);if(a[0]==="throw")throw sentinel;return a[0];},setSize(...a){assert.equal(this,renderer);return a;}};
  const view={renderer,visible(...a){assert.equal(this,view);return a[0];}};
  const now=()=>clock;
  return {gl,renderer,view,sentinel,inst:factory(view,now),advance(n){clock+=BigInt(n);},now};
}
for(const [label,factory] of [["module",installRenderStages],["serialized",vm.runInNewContext("("+installRenderStages.toString()+")")]]) {
 test(label+" preserves receivers, arguments, returns and records timed slow stages",()=>{
  const f=fixture(factory), {inst}=f;inst.begin();assert.equal(f.view.visible("yes"),"yes");f.advance(1_000_000);
  assert.deepEqual(f.renderer.setSize(3,4),[3,4]);f.advance(1_000_000);assert.equal(f.renderer.render("pixels"),"pixels");
  f.advance(1_000_000);assert.equal(f.gl.isContextLost(false),false);f.advance(1_000_000);
  assert.equal(f.gl.getError(7),7);f.advance(52_000_000);const r=inst.finish(0n,f.now());
  assert.equal(r.status,"observed");assert.equal(r.events.length,5);assert.deepEqual(Array.from(r.events,x=>x.stage),["visible","setSize","render","isContextLost","getError"]);assert.equal(r.events[4].begin_ns,4_000_000n);assert.equal(r.events[4].end_ns,4_000_000n);inst.close();
 });
 test(label+" fast draws and canceled or throwing originals do not emit stage data",()=>{
  const f=fixture(factory);f.inst.begin();f.view.visible(1);f.advance(49_999_999);assert.equal(f.inst.finish(0n,f.now()),null);
  f.inst.begin();assert.throws(()=>f.renderer.render("throw"),e=>e===f.sentinel);f.inst.cancel();assert.equal(f.inst.finish(0n,60_000_000n),null);f.inst.close();
 });
 test(label+" capped calls report overflow and clock failure without changing results",()=>{
  const f=fixture(factory);f.inst.begin();for(let i=0;i<40;i++)assert.equal(f.gl.getError(i),i);f.advance(60_000_000);let r=f.inst.finish(0n,f.now());assert.equal(r.events.length,32);assert.equal(r.status,"overflow");
  f.inst.begin();f.view.visible("x");f.advance(60_000_000);r=f.inst.finish(100n,0n);assert.equal(r.status,"clock_unavailable");f.inst.close();
 });
 test(label+" unavailable hooks and clock errors are diagnostic only",()=>{
  const gl={getError(){return 9;}};Object.defineProperty(gl,"getError",{value:gl.getError,configurable:false});
  const renderer={getContext(){return gl;},render(){return 3;}};const view={renderer,visible(){return 5;}};const inst=factory(view,()=>{throw Error("clock")});inst.begin();assert.equal(renderer.render(),3);assert.equal(gl.getError(),9);const r=inst.finish(0n,60_000_000n);assert.equal(r.status,"clock_unavailable");assert.equal(r.hooks.getError,false);assert.equal(r.hooks.isContextLost,false);inst.close();
 });
 test(label+" close restores descriptors and preserves later replacements",()=>{
  const proto={visible(){return this;}};const view=Object.create(proto);let fn=()=>8;view.renderer={getContext(){return null;},render:fn,setSize(){}};const d=Object.getOwnPropertyDescriptor(view.renderer,"render"),inst=factory(view,()=>0n);assert.equal(view.visible(),view);const replacement=()=>10;view.renderer.render=replacement;inst.close();inst.close();assert.equal(Object.hasOwn(view,"visible"),false);assert.equal(view.renderer.render,replacement);assert.notEqual(view.renderer.render,d.value);inst.begin();assert.equal(inst.finish(0n,100_000_000n),null);
 });
}
test("draw wrapper wiring preserves timestamps and only adds slow detail",()=>{
 const source=fs.readFileSync(new URL("./g4_browser.mjs",import.meta.url),"utf8");assert.match(source,/qualificationInstallRenderStages=\(\$\{installRenderStages\.toString\(\)\}\)/);assert.match(source,/const began = ns\(\);stages.begin\(\)/);assert.match(source,/catch\(error\) \{stages.cancel\(\);throw error;\}/);assert.match(source,/const finished = ns\(\), render_stages=stages.finish\(began,finished\)/);assert.equal((source.match(/closeRenderStages\?\.\(\)/g)||[]).length,2);
});

test("actual injected wrappers match the nontraced preimage for ordinary draws and exceptions",()=>{
 const original=fs.readFileSync("/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/qualification/evidence/rolling-evidence-20261026/before-browser-pause-v2/minimal/g4_browser.mjs","utf8");
 const changed=fs.readFileSync(new URL("./g4_browser.mjs",import.meta.url),"utf8");
 const block=s=>s.slice(s.indexOf("    for (const method of ["),s.indexOf("    p.mark(\x27ready\x27);"));
 function run(source,instrumented) {
  let tick=0n;const log=[],err=Error("identical");const ns=()=>tick;const capture={reference:"frame"};
  const gl={isContextLost(){return false;},getError(){return 0;}};const renderer={getContext(){return gl;},render(x){tick+=2_000_000n;log.push(["render",x]);return x;},setSize(x){return x;}};
  const view={renderer,frame:{capture(){return capture;}},visible(x){tick+=1_000_000n;return x;},renderDesktop(arg){assert.equal(this,view);if(arg==="error")throw err;this.visible(arg);this.renderer.render(arg);gl.isContextLost();gl.getError();return {displayed:true,reference:"frame",value:arg};},renderXR(arg){return this.renderDesktop(arg);}};
  const p={phase:"course",draws:[],captures:[]};const app={view};const stages=instrumented?installRenderStages(view,ns):null;
  const globalThis={qualificationFrameReferenceKey:x=>x,qualificationRecordOriginalCapture:(p,c,t,k)=>{log.push(["capture",c.reference,t,k]);p.captures.push(k);}};
  vm.runInNewContext(block(source),{app,p,ns,stages,globalThis,Error});
  const a=view.renderDesktop("one"),b=view.renderXR("two");let e;try{view.renderDesktop("error");}catch(x){e=x;}assert.equal(e,err);stages?.close();
  return {a,b,draws:JSON.parse(JSON.stringify(p.draws,(_k,v)=>typeof v==="bigint"?String(v):v)),log:JSON.parse(JSON.stringify(log,(_k,v)=>typeof v==="bigint"?String(v):v))};
 }
 assert.deepEqual(run(changed,true),run(original,false));
});

test("slow payload remains bounded and serializes with the original snapshot replacer",()=>{
 const f=fixture();f.inst.begin();for(let i=0;i<40;i++)f.gl.getError();f.advance(60_000_000);const r=f.inst.finish(0n,f.now());
 const json=JSON.stringify({draws:[{began_ns:0n,finished_ns:f.now(),render_stages:r}]},(_k,v)=>typeof v==="bigint"?String(v):v);
 assert.ok(Buffer.byteLength(json)<3000);const wire=JSON.parse(json);assert.equal(wire.draws[0].render_stages.events.length,32);assert.equal(wire.draws[0].render_stages.status,"overflow");f.inst.close();
});
