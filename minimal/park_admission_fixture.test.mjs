import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
const source=fs.readFileSync(new URL('qualification_browser.mjs',import.meta.url),'utf8');
const helper=source.match(/const parkAdmissionObserved=row=>[^;]+;/)?.[0];
assert.ok(helper);
const observed=new Function(helper+'return parkAdmissionObserved;')();
const row=(label,enabled=false,stopped=false)=>({state:{enabled,stopped,feedback:{label}}});
for(const label of ['Ready','Active','Holding','Stopping','Stopped','Disabled','Fault',undefined])
 test('no park admission from '+label,()=>assert.equal(observed(row(label)),false));
for(const label of ['Parking','Parked']){
 test('authoritative '+label+' confirms admission separately from arrival',()=>assert.equal(observed(row(label)),true));
 test(label+' with local Enable or Stop cannot confirm admission',()=>{assert.equal(observed(row(label,true)),false);assert.equal(observed(row(label,false,true)),false);});
}
const begin=source.indexOf("await set({y:true,phase:'park_gesture'})"),end=source.indexOf("await mark('parked');",begin)+"await mark('parked');".length;
const run=new (Object.getPrototypeOf(async function(){}).constructor)('set','pump','mark','parkAdmissionObserved',source.slice(begin,end));
test('genuine Y remains held until authoritative admission, then original20s completion',async()=>{
 let y=false;const events=[];
 await run(async v=>{y=v.y;events.push(['set',v]);},async(ms,predicate)=>{
  assert.equal(typeof predicate,'function');
  if(ms===4000){assert.equal(y,true);assert.equal(predicate(row('Ready',true)),false);assert.equal(predicate(row('Parking')),true);events.push(['admitted']);}
  else {assert.equal(ms,20000);assert.equal(y,false);assert.equal(predicate(row('Parking')),false);assert.equal(predicate(row('Parked')),true);events.push(['parked']);}
 },async name=>events.push(['mark',name]),observed);
 assert.deepEqual(events.map(e=>e[0]==='mark'?e[1]:e[0]),['set','admitted','park_admission_observed','set','park_y_released','parked','parked']);
 assert.match(source,/await pump\(32000\);await mark\('motion_end'\)/);
});
test('admission timeout preserves failed held gesture and never starts completion wait',async()=>{
 const events=[];await assert.rejects(run(async v=>events.push(v),async(ms,predicate)=>{assert.equal(ms,4000);assert.equal(predicate(row('Ready',true)),false);throw Error('admission timeout');},async name=>events.push(name),observed),/admission timeout/);
 assert.deepEqual(events,[{y:true,phase:'park_gesture'}]);
});
test('G4 ends with its existing B Stop and contains no fixed park hold',()=>{
 const g4=fs.readFileSync(new URL('g4_browser.mjs',import.meta.url),'utf8');
 assert.ok(g4.includes("await set({b: true, phase: 'end_stop'})"));
 assert.doesNotMatch(g4,/pump\(3100\)|pulse\(3100\)|park_gesture/);
});
