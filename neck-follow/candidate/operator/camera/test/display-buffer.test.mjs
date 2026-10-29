// Production display methods and pinned Three; no browser, codec, GPU or owner.
import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import fs from 'node:fs';
import {pathToFileURL,fileURLToPath} from 'node:url';
const candidate=process.env.TELEOP_CANDIDATE??fileURLToPath(new URL('../../../',import.meta.url));
const vendor=process.env.TELEOP_THREE_MODULE??fileURLToPath(new URL('../../preview/node_modules/three/build/three.module.js',import.meta.url));
const THREE=await import(pathToFileURL(vendor));
const rgb=await import(pathToFileURL(candidate+'/operator/camera/rgb-view.mjs'));
const mapping=await import(pathToFileURL(candidate+'/operator/camera/controller-mapping.mjs'));
const wire=await import(pathToFileURL(candidate+'/operator/camera/control-wire.mjs'));
const latency=await import(pathToFileURL(candidate+'/operator/camera/latency-profile.mjs'));
const current=process.env.DISPLAY_TEST_SOURCE??candidate+'/operator/camera/stereo-display.mjs';
const baseline=fileURLToPath(new URL('./fixtures/stereo-display-before-buffer-reuse.mjs',import.meta.url));
const I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],SIZE=1280*400*4;
const expected={model:'model',mount:'mount',profile:'profile'};
const canvas=()=>({width:0,height:0,getContext:()=>({clearRect(){},fillRect(){},fillText(){}})});
class NoGpuRenderer{
 constructor(){this.xr={enabled:false};this.domElement=canvas();}
 setPixelRatio(){}setAnimationLoop(){}dispose(){}
}
function display(source=current){
 const allocations=[];
 const ArrayType=new Proxy(Uint8Array,{construct(target,args){const value=Reflect.construct(target,args);allocations.push(value.byteLength);return value;}});
 let code=fs.readFileSync(source,'utf8');assert.equal((code.match(/^import /gm)||[]).length,source===baseline?3:5);
 code=code.replace(/^import .*;\n/gm,'').replace('export class StereoDisplay','globalThis.StereoDisplay=class StereoDisplay');
 const context=vm.createContext({THREE:{...THREE,WebGLRenderer:NoGpuRenderer},...rgb,...mapping,...wire,...latency,
  Uint8Array:ArrayType,Uint8ClampedArray,structuredClone,document:{createElement:canvas}});
 new vm.Script(code,{filename:source}).runInContext(context);
 const view=new context.StereoDisplay(canvas());allocations.length=0;
 return {view,allocations};
}
function decoded(id,{width=640,height=400,pixels,video=false}={}){
 const left=I.slice(),right=I.slice();left[3]=-.032;right[3]=.032;
 const reference={epoch:'capture',frame_id:id,profile_hash:expected.profile},time=String(1000000000n+BigInt(id));
 const eye={width,height,fx:600,fy:600,cx:width/2,cy:height/2};
 const capture={reference,source:{clock_epoch:'robot',original_ns:time},model_hash:expected.model,mount_hash:expected.mount,
  left:eye,right:eye,left_world:left,right_world:right,wrists_world:[]};
 const frame=new rgb.CapturedStereo({schema:'stereo-rgb-v1',capture,raster:{width:2*width,height}},
  {reference,original_ns:time,clock_epoch:'robot',width:2*width,height},expected);
 const receipt=Object.freeze({reference:frame.reference,originalNs:time,encodedSha256:String(id)});
 if(video)return {frame,receipt,videoFrame:true,image:{closes:0,close(){this.closes++;}}};
 return {frame,receipt,rgba:pixels??new Uint8Array(width*height*8).fill(id%256)};
}
function disposeCount(texture){let count=0;texture.addEventListener('dispose',()=>count++);return()=>count;}
function compareAllocations(source,count){
 const {view,allocations}=display(source),buffers=new Set(),descriptors=new Set();
 for(let id=1;id<=count;id++){
  const input=decoded(id);view.accept(input);
  assert.deepEqual(view.atlasTexture.image.data,input.rgba);
  assert.notEqual(view.atlasTexture.image.data.buffer,input.rgba.buffer);
  buffers.add(view.atlasTexture.image.data);descriptors.add(view.atlasTexture.image);
  input.rgba.fill(255);assert.equal(view.atlasTexture.image.data[0],id);
 }
 const result={accepted_frames:count,view_pixel_allocations:allocations.filter(n=>n===SIZE).length,
  view_pixel_allocated_bytes:allocations.filter(n=>n===SIZE).reduce((a,b)=>a+b,0),distinct_buffers:buffers.size,distinct_descriptors:descriptors.size};
 view.close();return result;
}
test('repeated current accepts reuse one owned buffer and descriptor',()=>{
 const after=compareAllocations(current,24);
 assert.equal(after.view_pixel_allocations,1);assert.equal(after.distinct_buffers,1);assert.equal(after.distinct_descriptors,1);
 assert.equal(after.view_pixel_allocated_bytes,SIZE);
});
test('historical baseline allocates each atlas', {skip:!fs.existsSync(baseline)},()=>{
 const count=24,before=compareAllocations(baseline,count),after=compareAllocations(current,count);
 const result={scope:'Pure VM view-array construction counts only; decoder allocations excluded; no Chromium RSS/leak claim',before,after};
 if(process.env.DISPLAY_ALLOCATION_OUTPUT)fs.writeFileSync(process.env.DISPLAY_ALLOCATION_OUTPUT,JSON.stringify(result,null,2)+'\n');
 console.log('display allocation comparison '+JSON.stringify(result));
 assert.equal(before.view_pixel_allocations,count);assert.equal(before.distinct_descriptors,count);
 assert.equal(before.view_pixel_allocated_bytes,count*SIZE);
});
test('exact newest bytes replace all prior pixels and preserve decoder independence in both directions',()=>{
 const {view}=display(),first=decoded(1);for(let i=0;i<first.rgba.length;i++)first.rgba[i]=i%251;
 view.accept(first);const descriptor=view.atlasTexture.image,owned=descriptor.data;
 assert.deepEqual(owned,first.rgba);assert.notEqual(owned.buffer,first.rgba.buffer);
 const second=decoded(2,{pixels:new Uint8ClampedArray(SIZE)});for(let i=0;i<SIZE;i++)second.rgba[i]=(i*17+29)%256;
 const before=new Uint8Array(second.rgba);view.accept(second);
 assert.ok(view.atlasTexture.image===descriptor,'Reuse the image descriptor');assert.ok(descriptor.data===owned,'Reuse view storage');assert.deepEqual(owned,before);
 second.rgba.fill(9);assert.deepEqual(owned,before);owned.fill(7);assert.ok(second.rgba.every(x=>x===9));
 view.close();
});
test('typed-array subview copies only its exact bytes without sharing the backing store',()=>{
 const {view}=display(),backing=new Uint8Array(SIZE+32).fill(211),pixels=backing.subarray(16,SIZE+16);pixels.fill(37);
 view.accept(decoded(1,{pixels}));assert.equal(view.atlasTexture.image.data.length,SIZE);
 assert.ok(view.atlasTexture.image.data.every(x=>x===37));pixels.fill(88);
 assert.ok(view.atlasTexture.image.data.every(x=>x===37));assert.equal(backing[0],211);view.close();
});
for(const [name,pixels]of[['missing',undefined],['null',null],['array',[]],['wrong typed array',new Uint16Array(SIZE)],
 ['short',new Uint8Array(SIZE-1)],['long',new Uint8Array(SIZE+1)]])test('malformed '+name+' RGBA still rejects without writing old pixels',()=>{
 const {view}=display();view.accept(decoded(1));const descriptor=view.atlasTexture.image,version=view.atlasTexture.version;
 const invalid=decoded(2);invalid.rgba=pixels;assert.throws(()=>view.accept(invalid),/Exact owned RGBA atlas/);
 assert.ok(view.atlasTexture.image===descriptor,'Malformed input must not replace pixels');assert.ok(descriptor.data.every(x=>x===1));assert.equal(view.atlasTexture.version,version);view.close();
});
test('each accepted atlas advances exact frame/receipt/selection and marks an upload on both shared eyes',()=>{
 const {view}=display(),texture=view.atlasTexture,disposed=disposeCount(texture);let version=texture.version;
 view.proof=new rgb.ClockProof({epoch:'robot',localSent:'0',sourceReceived:'0',sourceSent:'0',localReceived:'0',lifetime:'3000000000',driftPpm:0});
 for(let id=1;id<=3;id++){
  const input=decoded(id);view.accept(input);assert.equal(view.frame,input.frame);assert.equal(view.receipt,input.receipt);
  assert.equal(view.selection.current('1000000100',view.proof),input.frame);assert.equal(view.atlasTexture,texture);
  assert.equal(texture.version,++version);for(const eye of Object.values(view.eyes)){
   assert.equal(eye.texture,texture);assert.equal(eye.mesh.material.map,texture);
  }
 }
 assert.equal(disposed(),0);view.close();view.close();assert.equal(disposed(),1);
});
test('changed raster and nonadvancing frame remain rejected by the existing selection fence',()=>{
 const {view}=display();view.accept(decoded(1));const descriptor=view.atlasTexture.image;
 assert.throws(()=>view.accept(decoded(1)),/Nonadvancing/);
 assert.throws(()=>view.accept(decoded(2,{width:320,height:200})),/disarmed route/);
 assert.ok(view.atlasTexture.image===descriptor,'Rejected frame must not replace pixels');assert.ok(descriptor.data.every(x=>x===1));view.close();
});
test('data/video/data transitions dispose once and allocate a new isolated data atlas only on return',()=>{
 const {view,allocations}=display();view.accept(decoded(1));const dataTexture=view.atlasTexture,old=view.atlasTexture.image,disposeData=disposeCount(dataTexture);
 const video=decoded(2,{video:true});view.accept(video);const videoTexture=view.atlasTexture,disposeVideo=disposeCount(videoTexture);
 assert.equal(disposeData(),1);assert.equal(videoTexture.image,video.image);assert.equal(video.image.closes,0);
 assert.equal(allocations.filter(n=>n===SIZE).length,1);const newer=decoded(3);view.accept(newer);
 assert.equal(video.image.closes,1);assert.equal(disposeVideo(),1);assert.notEqual(view.atlasTexture,dataTexture);
 assert.ok(view.atlasTexture.image!==old,'Data transition has new descriptor');assert.ok(view.atlasTexture.image.data!==old.data,'Data transition has new storage');
 assert.notEqual(view.atlasTexture.image.data.buffer,newer.rgba.buffer);assert.deepEqual(view.atlasTexture.image.data,newer.rgba);
 assert.equal(allocations.filter(n=>n===SIZE).length,2);const last=disposeCount(view.atlasTexture);
 view.close();view.close();assert.equal(last(),1);assert.equal(video.image.closes,1);
});
test('VideoFrame upload/replacement/teardown close each image once across transitions',()=>{
 const {view}=display(),first=decoded(1,{video:true});view.accept(first);const texture=view.atlasTexture,upload=texture.onUpdate;
 upload();upload();assert.equal(first.image.closes,1);
 const second=decoded(2,{video:true});view.accept(second);assert.equal(view.atlasTexture,texture);assert.equal(first.image.closes,1);
 const lateUpload=texture.onUpdate;view.accept(decoded(3));assert.equal(second.image.closes,1);lateUpload();assert.equal(second.image.closes,1);
 const third=decoded(4,{video:true});view.accept(third);const thirdUpload=view.atlasTexture.onUpdate;
 view.close();view.close();thirdUpload();assert.equal(third.image.closes,1);assert.equal(first.image.closes,1);assert.equal(second.image.closes,1);
});
test('non-video decoded image retains its existing single successful-accept close',()=>{
 const {view}=display(),input=decoded(1);input.image={closes:0,close(){this.closes++;}};
 view.accept(input);assert.equal(input.image.closes,1);view.close();assert.equal(input.image.closes,1);
});
