import test from 'node:test';import assert from 'node:assert/strict';
import {anchor,target} from '../head-mapping.mjs';
import {calibrationRotation} from '../controller-mapping.mjs';
const qx=t=>[Math.sin(t/2),0,0,Math.cos(t/2)],qy=t=>[0,Math.sin(t/2),0,Math.cos(t/2)];
const lower=[-.7,-.25],upper=[.7,1.38],close=(a,b)=>a.forEach((x,i)=>assert.ok(Math.abs(x-b[i])<1e-12));
test('Enable while looking down retains physical down pitch instead of zeroing it',()=>{
 const down=-1.2,a=anchor(qx(down),[.1,1.36]);
 close(target(qx(down),a,.1,lower,upper),[.1,1.2]);
 close(target(qx(0),a,.1,lower,upper),[.1,0]);
 close(target(qx(.2),a,.1,lower,upper),[.1,-.2]);
});
test('fully downward first gaze establishes heading and holds yaw through the pole',()=>{
 const q=qx(-Math.PI/2),a=anchor(q,[.2,1.36]);
 close(target(q,a,.2,lower,upper),[.2,upper[1]]);
 close(target(qx(0),a,.2,lower,upper),[.2,0]);
 assert.doesNotThrow(()=>calibrationRotation({position:[0,0,0],orientation:q},[[1,0,0],[0,1,0],[0,0,1]]));
});
test('physical head yaw keeps its sign and pure roll does not change pitch',()=>{
 const a=anchor(qy(.3),[.1,1.36]);close(target(qy(.5),a,.1,lower,upper),[.3,0]);
 const b=anchor([0,0,0,1],[0,1.36]);close(target([0,0,Math.sin(.4),Math.cos(.4)],b,0,lower,upper),[0,0]);
});
