import test from 'node:test';
import assert from 'node:assert/strict';
import {deflateSync} from 'node:zlib';
import {createHash} from 'node:crypto';
import {RgbPacketDecoder} from '../rgb-packet.mjs';
import {FrameSelection} from '../rgb-view.mjs';

// Two independently specified opaque pixels; never read camera data.
const rgba=Uint8Array.from([255,0,0,255, 0,0,255,255]);
function pngChunk(type,data){
 const name=Buffer.from(type,'ascii'),body=Buffer.concat([name,data]);let crc=0xffffffff;
 for(const byte of body){crc^=byte;for(let bit=0;bit<8;bit++)crc=(crc>>>1)^(0xedb88320&-(crc&1));}
 const size=Buffer.alloc(4),check=Buffer.alloc(4);size.writeUInt32BE(data.length);check.writeUInt32BE((crc^0xffffffff)>>>0);
 return Buffer.concat([size,body,check]);
}
const ihdr=Buffer.alloc(13);ihdr.writeUInt32BE(2,0);ihdr.writeUInt32BE(1,4);ihdr[8]=8;ihdr[9]=6;
const png=Uint8Array.from(Buffer.concat([Buffer.from([137,80,78,71,13,10,26,10]),
 pngChunk('IHDR',ihdr),pngChunk('IDAT',deflateSync(Buffer.concat([Buffer.from([0]),rgba]))),pngChunk('IEND',Buffer.alloc(0))]));
const hash=v=>createHash('sha256').update(v).digest('hex');
const I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
const expected={model:'model',mount:'measured-camera',profile:'profile'};
function packet(id,fx=2){
 const left=I.slice(),right=I.slice();left[3]=-.032;right[3]=.032;
 const capture={reference:{epoch:'stream',frame_id:id,profile_hash:'profile'},
  source:{clock_epoch:'robot-clock',original_ns:String(1000000000+id)},model_hash:'model',mount_hash:'measured-camera',
  left:{width:1,height:1,fx,fy:2,cx:.5,cy:.5},right:{width:1,height:1,fx,fy:2,cx:.5,cy:.5},
  left_world:left,right_world:right,wrists_world:[]};
 const header={version:1,frame:{schema:'stereo-rgb-v1',capture,raster:{width:2,height:1}},
  rgb:{codec:'png',bytes:png.length,sha256:hash(png),rgba_sha256:hash(rgba)},decoder:{clock_epoch:'operator-monotonic',decoded_ns:'1'}};
 const text=new TextEncoder().encode(JSON.stringify(header)),bytes=new Uint8Array(8+text.length+png.length);
 bytes.set([82,71,66,49]);new DataView(bytes.buffer).setUint32(4,text.length);bytes.set(text,8);bytes.set(png,8+text.length);return bytes;
}
const idle=async decoder=>{const end=performance.now()+1000;while(!decoder.idle&&performance.now()<end)await new Promise(r=>setTimeout(r,2));assert.equal(decoder.idle,true);};
function canvas(t){
 const previous=globalThis.OffscreenCanvas;
 globalThis.OffscreenCanvas=class{getContext(){return {drawImage(){},getImageData(){return {data:rgba.slice()};}};}};
 t.after(()=>{globalThis.OffscreenCanvas=previous;});
}
test('retired in-flight image closes exactly once; queued old packet cannot survive idle-only reopen',{timeout:2000},async t=>{
 canvas(t);const previous=globalThis.createImageBitmap;t.after(()=>{globalThis.createImageBitmap=previous;});
 let release,entered,images=0,closed=0;const gate=new Promise(r=>release=r),started=new Promise(r=>entered=r);
 globalThis.createImageBitmap=async()=>{const number=++images;if(number===1){entered();await gate;}return {width:2,height:1,close(){closed++;}};};
 const delivered=[],errors=[],decoder=new RgbPacketDecoder(expected,x=>{delivered.push(JSON.parse(x.frame.reference)[1]);x.image.close();},e=>errors.push(e));
 assert.equal(decoder.reopen(),false);decoder.offer(packet(1));await started;decoder.offer(packet(2));decoder.close();
 assert.equal(decoder.closed,true);assert.equal(decoder.idle,false);assert.equal(decoder.reopen(),false);
 release();await idle(decoder);assert.deepEqual(delivered,[]);assert.equal(images,1);assert.equal(closed,1);
 assert.equal(decoder.reopen(),true);assert.equal(decoder.closed,false);decoder.offer(packet(3));await idle(decoder);
 assert.deepEqual(delivered,[3]);assert.equal(images,2);assert.equal(closed,2);assert.deepEqual(errors,[]);
 assert.equal(decoder.offered,3);assert.equal(decoder.decoded,1);decoder.close();assert.equal(decoder.idle,true);
});
test('decode failure may retire itself; reopening inside its callback refuses and later fresh decode works',{timeout:2000},async t=>{
 canvas(t);const previous=globalThis.createImageBitmap;t.after(()=>{globalThis.createImageBitmap=previous;});
 let fail=true,imagesClosed=0,inCallback=null,decoder;const errors=[],delivered=[];
 globalThis.createImageBitmap=async()=>{if(fail)throw Error('controlled decoder failure');return {width:2,height:1,close(){imagesClosed++;}};};
 decoder=new RgbPacketDecoder(expected,x=>{delivered.push(JSON.parse(x.frame.reference)[1]);x.image.close();},e=>{errors.push(e);decoder.close();inCallback=decoder.reopen();});
 decoder.offer(packet(1));await idle(decoder);assert.equal(inCallback,false);assert.equal(errors.length,1);assert.deepEqual(delivered,[]);
 assert.equal(decoder.closed,true);assert.equal(decoder.rejected,1);fail=false;assert.equal(decoder.reopen(),true);
 decoder.offer(packet(2));await idle(decoder);assert.deepEqual(delivered,[2]);assert.equal(imagesClosed,1);decoder.close();
});

test('exact accepted packet after close/reopen cannot allocate or refresh the displayed frame',{timeout:2000},async t=>{
 canvas(t);const previous=globalThis.createImageBitmap;t.after(()=>{globalThis.createImageBitmap=previous;});
 let created=0,closed=0;globalThis.createImageBitmap=async()=>{created++;return {width:2,height:1,close(){closed++;}};};
 const selection=new FrameSelection(),delivered=[],errors=[],decoder=new RgbPacketDecoder(expected,x=>{
  selection.select(x.frame);delivered.push(x.receipt);x.image.close();
 },e=>errors.push(e));
 const original=packet(1);decoder.offer(original);await idle(decoder);assert.equal(delivered.length,1);
 selection.disconnect();decoder.close();assert.equal(decoder.reopen(),true);
 decoder.offer(original);await idle(decoder);decoder.offer(original);await idle(decoder);
 assert.equal(delivered.length,1);assert.equal(decoder.decoded,1);assert.equal(decoder.duplicates,2);
 assert.equal(created,1);assert.equal(closed,1);assert.deepEqual(errors,[]);
 decoder.offer(packet(2));await idle(decoder);assert.equal(delivered.length,2);assert.equal(created,2);assert.equal(closed,2);
 assert.equal(delivered[0].originalNs,'1000000001');assert.equal(delivered[1].originalNs,'1000000002');decoder.close();
});

test('same reference and timestamp with altered metadata never passes the exact duplicate shortcut',{timeout:2000},async t=>{
 canvas(t);const previous=globalThis.createImageBitmap;t.after(()=>{globalThis.createImageBitmap=previous;});
 let created=0,closed=0;globalThis.createImageBitmap=async()=>{created++;return {width:2,height:1,close(){closed++;}};};
 const selection=new FrameSelection(),errors=[],decoder=new RgbPacketDecoder(expected,x=>{selection.select(x.frame);x.image.close();},e=>errors.push(e));
 decoder.offer(packet(1));await idle(decoder);decoder.offer(packet(1,3));await idle(decoder);
 assert.equal(decoder.duplicates,0);assert.equal(decoder.rejected,1);assert.equal(errors.length,1);
 assert.match(errors[0],/New disarmed route required/);assert.equal(created,2);assert.equal(closed,2);decoder.close();
});

test('a failed view callback cannot mark its packet accepted for duplicate suppression',{timeout:2000},async t=>{
 canvas(t);const previous=globalThis.createImageBitmap;t.after(()=>{globalThis.createImageBitmap=previous;});
 let fail=true,created=0,closed=0,delivered=0;globalThis.createImageBitmap=async()=>{created++;return {width:2,height:1,close(){closed++;}};};
 const errors=[],decoder=new RgbPacketDecoder(expected,x=>{if(fail)throw Error('controlled view rejection');delivered++;x.image.close();},e=>errors.push(e));
 const same=packet(1);decoder.offer(same);await idle(decoder);assert.equal(closed,1);
 fail=false;decoder.offer(same);await idle(decoder);assert.equal(delivered,1);assert.equal(decoder.duplicates,0);
 assert.equal(created,2);assert.equal(closed,2);assert.equal(errors.length,1);decoder.close();
});
