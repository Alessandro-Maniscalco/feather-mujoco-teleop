import test from 'node:test';
import assert from 'node:assert/strict';
import {WorkerRgbPacketDecoder} from '../worker-rgb-decoder.mjs';
const expected={model:'model',mount:'mount',profile:'profile'},I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
function result(serial,id){
 const left=I.slice(),right=I.slice();left[3]=-.032;right[3]=.032;
 const reference={epoch:'test',frame_id:id,profile_hash:'profile'},source={clock_epoch:'robot',original_ns:String(1_000_000_000+id)};
 const metadata={schema:'stereo-rgb-v1',capture:{reference,source,model_hash:'model',mount_hash:'mount',left:{width:1,height:1,fx:2,fy:2,cx:.5,cy:.5},right:{width:1,height:1,fx:2,fy:2,cx:.5,cy:.5},left_world:left,right_world:right,wrists_world:[]},raster:{width:2,height:1}};
 return {serial,packetDigest:String(id).padStart(64,'0'),metadata,pixels:new Uint8Array([255,0,0,255,0,255,0,255]).buffer,
  receipt:{reference:JSON.stringify(['test',id,'profile']),originalNs:source.original_ns,encodedSha256:'a'.repeat(64),decodedSha256:'b'.repeat(64),decodeNs:'123'}};
}
function rig(onFrame=()=>{}){
 const workers=[],errors=[],delivered=[];
 const d=new WorkerRgbPacketDecoder(expected,x=>{onFrame(x);delivered.push(x);},e=>errors.push(e),{workerFactory:()=>{
  const w={requests:[],terminated:false,postMessage(v,transfer){this.requests.push(structuredClone(v,{transfer}));},terminate(){this.terminated=true;},reply(v){this.onmessage({data:v});}};workers.push(w);return w;
 }});return {d,workers,errors,delivered};
}
test('one in-flight plus latest packet; source and pixel ownership survive transfer',()=>{
 const {d,workers,delivered,errors}=rig(),w=workers[0];
 d.offer(new Uint8Array([1]));d.offer(new Uint8Array([2]));d.offer(new Uint8Array([3]));
 assert.equal(w.requests.length,1);assert.equal(d.replaced,1);w.reply(result(1,1));
 assert.equal(w.requests.length,2);assert.deepEqual([...new Uint8Array(w.requests[1].packet)],[3]);w.reply(result(2,3));
 assert.deepEqual(delivered.map(x=>String(x.frame.originalNs)),['1000000001','1000000003']);
 assert.deepEqual([...delivered[0].rgba],[255,0,0,255,0,255,0,255]);assert.deepEqual(errors,[]);assert.equal(d.idle,true);d.close();
});
test('retired worker output cannot survive reopen; accepted duplicates do not refresh',()=>{
 const {d,workers,delivered}=rig();d.offer(new Uint8Array([1]));workers[0].reply(result(1,1));
 d.offer(new Uint8Array([2]));d.close();assert.equal(workers[0].terminated,true);assert.equal(d.reopen(),true);
 workers[0].reply(result(2,2));assert.equal(delivered.length,1);d.offer(new Uint8Array([1]));
 assert.equal(workers[1].requests[0].acceptedDigest,'1'.padStart(64,'0'));
 workers[1].reply({serial:3,duplicate:true,packetDigest:'1'.padStart(64,'0')});assert.equal(delivered.length,1);assert.equal(d.duplicates,1);d.close();
});
test('wrong identity/raster and rejected view never establish an accepted binding',()=>{
 const {d,workers,delivered,errors}=rig();d.offer(new Uint8Array([1]));const bad=result(1,1);bad.receipt.originalNs='2';workers[0].reply(bad);
 assert.equal(delivered.length,0);assert.equal(errors.length,1);d.offer(new Uint8Array([1]));assert.equal(workers[0].requests[1].acceptedDigest,null);workers[0].reply(result(2,1));assert.equal(delivered.length,1);d.close();
 const second=rig(()=>{throw Error('view rejected');});second.d.offer(new Uint8Array([1]));second.workers[0].reply(result(1,1));assert.equal(second.d.decoded,0);second.d.offer(new Uint8Array([1]));assert.equal(second.workers[0].requests[1].acceptedDigest,null);second.d.close();
});
test('a stuck decoder is terminated in a bounded time while the main loop advances',{timeout:2000},async()=>{
 const {d,workers,errors}=rig();let ticks=0;const timer=setInterval(()=>ticks++,10);d.offer(new Uint8Array([1]));
 await new Promise(r=>setTimeout(r,320));clearInterval(timer);
 assert.ok(ticks>=10);assert.equal(d.closed,true);assert.equal(d.idle,true);assert.equal(workers[0].terminated,true);assert.deepEqual(errors,['RGB decode exceeded250ms']);assert.equal(d.reopen(),true);d.close();
});
