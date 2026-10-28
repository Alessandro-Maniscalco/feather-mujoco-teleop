import assert from 'node:assert/strict';import {bindFreshGrants} from './g1_stimulus.mjs';
const g={controllerAnchor:{position:[1,2,3],orientation:[0,0,0,1]},anchor:{position:[4,5,6]},actionId:'fresh',reference:{frame_id:1},observationSequence:9};let valid=false;
globalThis.teleopCamera={nsNow:()=>123n,control:{authority:(side,now)=>{assert.equal(now,123n);return valid?g:null;},snapshot:()=>({granted:['left','right']})}};
globalThis.qualification={rotation:[[1,0,0],[0,1,0],[0,0,1]],grants:{},bindings:[],acquisitionTransition:{phase:'moving',marker:'motion_start'},mark(name){this.marker=name;}};
assert.equal(bindFreshGrants(),false);assert.equal(qualification.bindings.length,0);assert.deepEqual(qualification.grants,{});
valid=true;assert.equal(bindFreshGrants(),true);assert.equal(qualification.stopStart,123n);assert.equal(qualification.marker,'motion_start');assert.equal(qualification.bindings.length,2);assert.notEqual(qualification.grants.left,g.controllerAnchor);assert.equal(qualification.bindings[0].observed_ns,'123');
valid=false;qualification.bindings=[];qualification.grants={};teleopCamera.control.authority=(side)=>side==='left'?g:null;assert.equal(bindFreshGrants(),false);assert.deepEqual(qualification.grants,{});assert.deepEqual(qualification.bindings,[]);
console.log('3 fresh-grant atomicity controls pass');
