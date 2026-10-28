import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as THREE from '../neck-follow/candidate/operator/preview/node_modules/three/build/three.module.js';
import {captureTorso,controllerPoseAt} from './g4_browser_support.mjs';
const fixture=JSON.parse(fs.readFileSync(new URL('./g4_torso_fixture.json',import.meta.url)));
const geometry=fixture.geometry;
test('original rotated camera/base/head lift matches independent physics originals',()=>{for(const x of fixture.rows)assert.ok(Math.abs(captureTorso(THREE,x.capture,geometry)-x.original_torso)<1e-12);});
test('missing and malformed measured geometry fail',()=>{for(const damage of ['missing','mount','nan','rigid']){const c=structuredClone(fixture.rows[0].capture);if(damage==='missing')delete c.base_world;if(damage==='mount')c.mount_hash='x';if(damage==='nan')c.left_world[0]=NaN;if(damage==='rigid')c.base_world[0]*=2;assert.throws(()=>captureTorso(THREE,c,geometry));}});
test('body-coherent change retains relative excursion and physical squeeze continuity',()=>{const basis={source_goal:{position:[.5,.2,.3],orientation:[0,0,0,1]},controller_anchor:{position:[0,0,0],orientation:[0,0,0,1]},rotation_bx:[[1,0,0],[0,1,0],[0,0,1]]};for(const lift of [0,.064]){const b=structuredClone(basis);b.source_goal.position[2]+=lift;assert.deepEqual(controllerPoseAt(THREE,b,b.source_goal,2,[0,0,0]).position,[0,0,0]);const goal={position:[.8,.2,.3+lift],orientation:[0,0,0,1]};assert.ok(Math.abs(controllerPoseAt(THREE,b,goal,2,[0,0,0]).position[0]-.15)<1e-12);}});
