import test from 'node:test';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {AvcPacketDecoder,avcHeader} from '../avc-packet.mjs';
const expected={model:'model',mount:'mount',profile:'profile'},I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
const digest=b=>createHash('sha256').update(b).digest('hex');
function packet(id=1,modify=()=>{}){
 const left=I.slice(),right=I.slice();left[3]=-.032;right[3]=.032;
 const eye={width:640,height:400,fx:600,fy:600,cx:320,cy:200};
 const data=new Uint8Array([0,0,0,1,0x67,0x42,0xc0,0x20,0,0,1,0x68,8,0,0,1,0x65,9]);
 const h={version:1,frame:{schema:'stereo-rgb-v1',capture:{reference:{epoch:'test',frame_id:id,profile_hash:'profile'},
  source:{clock_epoch:'robot',original_ns:String(1_000_000_000+id)},model_hash:'model',mount_hash:'mount',
  left:eye,right:eye,left_world:left,right_world:right,wrists_world:[]},raster:{width:1280,height:400}},
  rgb:{codec:'avc1.42c020',format:'annexb',key:true,timestamp:id,bytes:data.length,sha256:digest(data),
   upstream_rgba_sha256:'b'.repeat(64),bit_rate:16000000,color:'bt709-srgb-limited'},decoder:{clock_epoch:'operator-monotonic',decoded_ns:'123'}};
 modify(h,data);const head=new TextEncoder().encode(JSON.stringify(h)),p=new Uint8Array(8+head.length+data.length);
 p.set([65,86,67,49]);new DataView(p.buffer).setUint32(4,head.length);p.set(head,8);p.set(data,8+head.length);return p;
}
const pause=ms=>new Promise(r=>setTimeout(r,ms));
function rig({hold=false,refuse=false,wrong=false,hardware=true,unsupported=false,copy='normal',decoderOptions={}}={}){
 const codecs=[],frames=[],errors=[],delivered=[],copies=[];
 globalThis.EncodedVideoChunk=class{constructor(v){Object.assign(this,v);}};
 globalThis.VideoDecoder=class{
  static async isConfigSupported(c){return {supported:!unsupported&&(hardware||c.hardwareAcceleration==='no-preference'),config:c};}
  state='unconfigured';constructor(callbacks){this.callbacks=callbacks;codecs.push(this);}
  configure(c){this.config=c;this.state='configured';}
  decode(chunk){const image={timestamp:chunk.timestamp+(wrong?1:0),displayWidth:1280,displayHeight:400,closes:0,close(){this.closes++;},
   copyTo(bytes,options){
    const row={bytes,options};copies.push(row);bytes.fill(chunk.timestamp);
    if(copy==='reject')return Promise.reject(Error('copy failed'));
    if(copy==='hold')return new Promise(resolve=>{row.resolve=()=>resolve([{offset:0,stride:5120}]);});
    return Promise.resolve([{offset:copy==='wrong'?1:0,stride:5120}]);
   }};
   frames.push(image);this.image=image;if(!hold)queueMicrotask(()=>this.callbacks.output(image));}
  close(){this.state='closed';}
 };
 const d=new AvcPacketDecoder(expected,x=>{if(refuse)throw Error('view refused');delivered.push(x);},e=>errors.push(e),decoderOptions);
 return {d,codecs,frames,errors,delivered,copies};
}
test('AVC header binds exact identity, original capture and declared raster',()=>{
 const p=avcHeader(packet(19),expected);assert.equal(p.frame.originalNs,1000000019n);assert.equal(p.header.rgb.timestamp,19);
 for(const change of [h=>h.rgb.timestamp++,h=>h.rgb.key=1,h=>h.rgb.codec='other',h=>h.frame.capture.model_hash='commanded',
  h=>h.frame.raster.width=640,h=>h.rgb.color='other',h=>h.rgb.extra=1])assert.throws(()=>avcHeader(packet(1,change),expected));
});
test('successful decoder transfers VideoFrame once without readback or invented decoded hash',async()=>{
 const r=rig();r.d.offer(packet(1));await pause(30);assert.equal(r.delivered.length,1);
 const x=r.delivered[0];assert.equal(x.image,r.frames[0]);assert.equal(x.image.closes,0);assert.equal(x.rgba,undefined);
 assert.equal(x.receipt.decodedSha256,null);assert.equal(x.receipt.lossy,true);assert.equal(x.receipt.originalNs,'1000000001');
 r.d.offer(packet(1));await pause(20);assert.equal(r.d.duplicates,1);assert.equal(r.frames.length,1);x.image.close();r.d.close();
});
test('one in-flight and one latest; close fences retired output and preserves duplicate identity',async()=>{
 const r=rig({hold:true});r.d.offer(packet(1));await pause(20);r.d.offer(packet(2));r.d.offer(packet(3));
 assert.equal(r.d.replaced,1);r.d.close();await pause(10);assert.equal(r.d.idle,true);assert.equal(r.d.reopen(),true);
 r.codecs[0].callbacks.output(r.codecs[0].image);assert.equal(r.frames[0].closes,1);assert.equal(r.delivered.length,0);r.d.close();
});
test('wrong output identity and callback refusal close images and do not establish acceptance',async()=>{
 for(const options of [{wrong:true},{refuse:true}]){
  const r=rig(options);r.d.offer(packet());await pause(20);assert.equal(r.delivered.length,0);assert.equal(r.frames[0].closes,1);
  assert.equal(r.d.decoded,0);assert.equal(r.errors.length,1);r.d.close();
 }
});
test('corrupt encoded bytes reject before codec construction',async()=>{
 const r=rig();r.d.offer(packet(1,(_h,b)=>b[b.length-1]^=1));await pause(20);
 assert.equal(r.codecs.length,0);assert.equal(r.errors.length,1);r.d.close();
});
test('unsupported hardware uses supported declared codec; entirely unavailable codec refuses',async()=>{
 let r=rig({hardware:false});r.d.offer(packet());await pause(20);assert.equal(r.delivered.length,1);
 assert.equal(r.codecs[0].config.hardwareAcceleration,'no-preference');r.delivered[0].image.close();r.d.close();
 r=rig({unsupported:true});r.d.offer(packet());await pause(20);assert.equal(r.delivered.length,0);assert.equal(r.errors.length,1);assert.equal(r.codecs.length,0);r.d.close();
});
test('decoder stall is bounded while main loop continues',async()=>{
 const r=rig({hold:true});let ticks=0;const timer=setInterval(()=>ticks++,10);r.d.offer(packet());await pause(320);clearInterval(timer);
 assert.ok(ticks>=10);assert.equal(r.d.idle,true);assert.equal(r.errors.length,1);assert.equal(r.codecs[0].state,'closed');r.d.close();
});
test('upload policy and original observer must be explicit supported values',()=>{
 for(const decoderOptions of [{uploadPolicy:null},{uploadPolicy:'bitmap'},{onDecodedVideoFrame:true}])assert.throws(()=>rig({decoderOptions}),/upload\/observer/);
});
test('RGBA upload owns exact pixels and preserves original identity without inventing a lossless digest',async()=>{
 const observed=[],r=rig({decoderOptions:{uploadPolicy:'owned_rgba_v1',onDecodedVideoFrame:x=>observed.push(x)}});
 r.d.offer(packet(7));await pause(30);
 assert.equal(observed.length,1);assert.equal(observed[0].image,r.frames[0]);assert.equal(observed[0].videoFrame,true);
 assert.equal(r.delivered.length,1);const x=r.delivered[0];assert.equal(x.image,undefined);assert.equal(x.videoFrame,undefined);
 assert.ok(x.rgba instanceof Uint8Array);assert.equal(x.rgba.length,1280*400*4);assert.ok(x.rgba.every(n=>n===7));
 assert.equal(x.frame,observed[0].frame);assert.equal(x.receipt,observed[0].receipt);assert.equal(x.receipt.decodedSha256,null);assert.equal(x.receipt.originalNs,'1000000007');
 assert.equal(r.frames[0].closes,1);assert.deepEqual(r.copies[0].options,{format:'RGBA',colorSpace:'srgb',rect:{x:0,y:0,width:1280,height:400},layout:[{offset:0,stride:5120}]});
 r.d.offer(packet(7));await pause(20);assert.equal(r.d.duplicates,1);assert.equal(r.copies.length,1);r.d.close();
});
test('original observer failure cannot publish or leak the decoded image',async()=>{
 const r=rig({decoderOptions:{uploadPolicy:'owned_rgba_v1',onDecodedVideoFrame:()=>{throw Error('raw observer refused');}}});
 r.d.offer(packet());await pause(25);assert.equal(r.frames[0].closes,1);assert.equal(r.copies.length,0);assert.equal(r.delivered.length,0);assert.equal(r.d.decoded,0);assert.equal(r.errors.length,1);r.d.close();
});
test('closing from original observer fences delivery before conversion',async()=>{
 let r;r=rig({decoderOptions:{uploadPolicy:'owned_rgba_v1',onDecodedVideoFrame:()=>r.d.close()}});
 r.d.offer(packet());await pause(25);assert.equal(r.frames[0].closes,1);assert.equal(r.copies.length,0);assert.equal(r.delivered.length,0);assert.equal(r.d.idle,true);
});
test('retired copy cannot cross reopen; one pending latest packet is bounded',async()=>{
 const r=rig({copy:'hold',decoderOptions:{uploadPolicy:'owned_rgba_v1'}});r.d.offer(packet(1));await pause(25);
 r.d.offer(packet(2));r.d.offer(packet(3));assert.equal(r.d.replaced,1);r.d.close();assert.equal(r.d.reopen(),false);
 r.copies[0].resolve();await pause(20);assert.equal(r.d.idle,true);assert.equal(r.delivered.length,0);assert.equal(r.frames[0].closes,1);assert.equal(r.frames.length,1);
 assert.equal(r.d.reopen(),true);r.d.offer(packet(4));await pause(20);r.copies[1].resolve();await pause(20);
 assert.equal(r.delivered.length,1);assert.equal(r.delivered[0].frame.originalNs,1000000004n);assert.equal(r.frames[1].closes,1);r.d.close();
});
test('copy failure, bad layout and refusing view close original and establish no acceptance',async()=>{
 for(const options of [{copy:'reject'},{copy:'wrong'},{refuse:true}]){
  const r=rig({...options,decoderOptions:{uploadPolicy:'owned_rgba_v1'}});r.d.offer(packet());await pause(25);
  assert.equal(r.frames[0].closes,1);assert.equal(r.delivered.length,0);assert.equal(r.d.decoded,0);assert.equal(r.errors.length,1);r.d.close();
 }
});
test('copy stall is bounded; late completion cannot publish after timeout',async()=>{
 const r=rig({copy:'hold',decoderOptions:{uploadPolicy:'owned_rgba_v1'}});let ticks=0;const timer=setInterval(()=>ticks++,10);
 r.d.offer(packet());await pause(320);clearInterval(timer);assert.ok(ticks>=10);assert.equal(r.d.idle,true);assert.equal(r.errors.length,1);assert.equal(r.frames[0].closes,1);assert.equal(r.delivered.length,0);
 r.copies[0].resolve();await pause(10);assert.equal(r.delivered.length,0);assert.equal(r.frames[0].closes,1);r.d.close();
});

test('push framing preserves original AVC capture, replay and model rejection',async()=>{
 const {consumeFrameStream}=await import('../control-http.mjs');const r=rig();
 const feed=async original=>{const bytes=new Uint8Array(original.length+4);new DataView(bytes.buffer).setUint32(0,original.length);bytes.set(original,4);
  await consumeFrameStream(new ReadableStream({start(c){c.enqueue(bytes);c.close();}}),p=>r.d.offer(p));await pause(30);};
 try{await feed(packet(19));assert.equal(r.delivered[0].receipt.originalNs,'1000000019');
  await feed(packet(19));assert.equal(r.d.duplicates,1);assert.equal(r.delivered.length,1);
  await feed(packet(20,h=>h.frame.capture.model_hash='wrong'));assert.equal(r.delivered.length,1);assert.ok(r.errors.length>0);
 }finally{for(const x of r.delivered)x.image.close();r.d.close();}
});
