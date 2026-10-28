// Pure original-course/source replay; no browser, GPU, owner or network.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import crypto from 'node:crypto';
import * as THREE from '../neck-follow/candidate/operator/preview/node_modules/three/build/three.module.js';
import {projectPageCourse,armMotifPhase} from './g4_browser_support.mjs';
const originalFile='/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/qualification/evidence/g4-rolling7200-20261027-exact-v6/g4-course.json';
const raw=fs.readFileSync(originalFile),course=JSON.parse(raw),projected=projectPageCourse(course);
const source=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');
const first=source.indexOf('    const sourcePair = t => {'),last=source.indexOf('    p.mark =',first);
assert.ok(first>0&&last>first);
const snippet=source.slice(first,last);
const pair=motif=>new Function('motif',snippet.slice(0,snippet.indexOf('    p.nominalGoalAt ='))+'return sourcePair;')(motif);
const goal=motif=>new Function('motif','THREE','const p={};'+snippet+'return p.goalAt;')(motif,THREE);
const fullPair=pair(course.motif.samples),smallPair=pair(projected.motif.samples);
const fullGoal=goal(course.motif.samples),smallGoal=goal(projected.motif.samples);

function neighbors(x){
 const v=new DataView(new ArrayBuffer(8));v.setFloat64(0,x);const bits=v.getBigUint64(0);
 v.setBigUint64(0,bits-1n);const below=v.getFloat64(0);v.setBigUint64(0,bits+1n);
 return [below,x,v.getFloat64(0)];
}

test('page projection retains exact used original rows and no whole-course copy',()=>{
 assert.deepEqual(Object.keys(projected),['motif']);assert.deepEqual(Object.keys(projected.motif),['samples']);
 assert.equal(projected.motif.samples.length,722);
 assert.equal(projected.motif.samples.at(-1),course.motif.samples[721]);
 assert.equal(course.motif.samples.length,10801);assert.equal(course.event_schedule.length,99);
 assert.equal(crypto.createHash('sha256').update(raw).digest('hex'),crypto.createHash('sha256').update(fs.readFileSync(originalFile)).digest('hex'));
 const body=source.slice(source.indexOf('  await page.evaluate(async () => {'),source.indexOf('  const observe ='));
 assert.deepEqual([...body.matchAll(/course\.([A-Za-z_][A-Za-z_0-9]*)/g)].map(x=>x[1]),['motif','periodic_source']);
 assert.match(source,/JSON\.stringify\(\{\.\.\.projectPageCourse\(course\), periodic_source: course\.periodic_source\}\)/);
 assert.match(source,/for \(const event of course\.event_schedule\)/);
});

test('unchanged production interpolation pairs match for full7200s and physical clutch/recovery phases',()=>{
 const state={start:0n,grip:true,tracking:true,phase:'course'},visited=new Set();let event=0,checks=0;
 for(let sample=0;sample<=432600;sample++){
  const ns=BigInt(sample)*16666667n,t=sample/60;
  while(event<course.event_schedule.length&&t>=course.event_schedule[event].at_s){event++;state.grip=false;state.tracking=false;state.phase='paired_tracking_loss';}
  const at=event?course.event_schedule[event-1].at_s:-100;
  if(t>=at+.5){state.tracking=true;state.phase='acquire';}
  if(t>=at+1){state.grip=true;state.phase='course';}
  const phase=Number(armMotifPhase(state,ns))/1e9;
  for(const originalTime of [t,phase]){
   const a=fullPair(originalTime),b=smallPair(originalTime);
   assert.equal(b.a,a.a);assert.equal(b.b,a.b);assert.equal(b.u,a.u);assert.ok(b.a&&b.b);
   visited.add(a.a);visited.add(a.b);checks++;
  }
 }
 assert.equal(event,99);assert.ok(checks>860000);assert.ok(visited.size<=722);
});

test('exact boundaries and adjacent IEEE754 inputs preserve quaternion/position interpolation',()=>{
 for(let boundary=2;boundary<=7352;boundary+=10)
  for(const t of neighbors(boundary))assert.deepEqual(smallGoal(t),fullGoal(t));
 for(const t of [0,1/60,2-1e-12,2,2+1e-12,11.999999999999998,12,7210,7350])
  assert.deepEqual(smallGoal(t),fullGoal(t));
 // The interpolation successor is required; a wrongly shortened table fails.
 const broken=goal(course.motif.samples.slice(0,720));
 assert.throws(()=>broken(11.999),TypeError);
});
