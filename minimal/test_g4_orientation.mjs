// Cross-language source oracle; Three.js import performs no renderer/owner work.
import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as THREE from '../neck-follow/candidate/operator/preview/node_modules/three/build/three.module.js';
const fixture=JSON.parse(fs.readFileSync(new URL('./g4_orientation_fixture.json',import.meta.url)));const course=JSON.parse(fs.readFileSync(fixture.course));
const source=fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url),'utf8');const first=source.indexOf('    const sourcePair = t => {'),last=source.indexOf('    p.mark =',first);
const goal=new Function('motif','THREE','const p={};'+source.slice(first,last)+'return p.goalAt;')(course.motif.samples,THREE);
const matrix=q=>new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...q)).elements;
test('every original source orientation matches the actual pinned browser interpolation',()=>{let count=0,max=0;for(const row of fixture.rows)for(const s of row.samples){const expected=goal(Number(s.arm_phase_ns)/1e9);for(const side of ['left','right']){const a=matrix(s.arm_goals[side].orientation),b=matrix(expected[side].orientation);max=Math.max(max,...a.map((x,i)=>Math.abs(x-b[i])));count++;}}assert.equal(count,308);assert.ok(max<=1e-14);});
function adjacent(x){const v=new DataView(new ArrayBuffer(8));v.setFloat64(0,x);const bits=v.getBigUint64(0);v.setBigUint64(0,bits-1n);const below=v.getFloat64(0);v.setBigUint64(0,bits+1n);return[below,x,v.getFloat64(0)];}
const phases=new Set(Array.from({length:7201},(_,i)=>i/600));for(let t=2;t<=7352;t+=10)for(const x of adjacent(t))phases.add(x);
const family=[...phases].sort((a,b)=>a-b).map(phase=>({phase,goals:goal(phase)}));
const branches=[];for(const dot of [.9994999,.9995,.9995001,.5,-.5,-.9995,1,-1])for(const u of [0,.1,.25,.5,.77,1]){const a=[0,0,0,1],b=[0,Math.sqrt(Math.max(0,1-dot*dot)),0,dot];branches.push({a,b,u,expected:new THREE.Quaternion(...a).slerp(new THREE.Quaternion(...b),u).toArray()});}
const raw=JSON.stringify({family,branches})+'\n',target=new URL('./g4_orientation_expected.json',import.meta.url);if(fs.existsSync(target))assert.equal(fs.readFileSync(target,'utf8'),raw);else fs.writeFileSync(target,raw,{flag:'wx'});
test('dense real arm family and long fold boundaries are pinned alongside both interpolation branches',()=>{assert.ok(family.length>9000);assert.equal(branches.length,48);});
