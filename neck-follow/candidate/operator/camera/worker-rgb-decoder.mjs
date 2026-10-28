// One owned decoder worker, one in-flight packet and one latest replacement.
// All source identities/times survive; a worker result never grants motion.
import {CapturedStereo} from './rgb-view.mjs';
import {MAX_PACKET_BYTES} from './rgb-packet.mjs';
const hash=x=>typeof x==='string'&&/^[0-9a-f]{64}$/.test(x);
export class WorkerRgbPacketDecoder{
  #worker=null;#running=false;#pending=null;#closed=false;#handling=false;#generation=0;#serial=0;#timer=null;#acceptedDigest=null;#factory;
  constructor(expected,onFrame,onError,{workerFactory=()=>new Worker(new URL('./rgb-decode-worker.mjs',import.meta.url),{type:'module'})}={}){
    if(typeof onFrame!=='function'||typeof onError!=='function'||typeof workerFactory!=='function')throw Error('Frame/error/worker callbacks required');
    this.expected=Object.freeze({...expected});this.onFrame=onFrame;this.onError=onError;this.#factory=workerFactory;
    this.offered=0;this.replaced=0;this.decoded=0;this.rejected=0;this.duplicates=0;
    this.#open();
  }
  #open(){
    const worker=this.#factory(),generation=++this.#generation;this.#worker=worker;
    worker.onmessage=event=>this.#message(event.data,generation);
    worker.onerror=event=>{event.preventDefault?.();if(generation===this.#generation)this.#fail('RGB worker failure');};
  }
  offer(bytes){
    if(this.#closed)throw Error('Decoder closed');
    if(!(bytes instanceof Uint8Array)||bytes.length>MAX_PACKET_BYTES)throw Error('RGB packet size');
    this.offered++;if(this.#pending)this.replaced++;
    this.#pending=bytes.slice();this.#pump();
  }
  #pump(){
    if(this.#closed||this.#running||!this.#pending)return;
    const bytes=this.#pending;this.#pending=null;this.#running=true;const serial=++this.#serial;
    this.#timer=setTimeout(()=>this.#fail('RGB decode exceeded250ms'),250);
    try{this.#worker.postMessage({serial,packet:bytes.buffer,expected:this.expected,acceptedDigest:this.#acceptedDigest},[bytes.buffer]);}
    catch{this.#fail('RGB worker submission failed');}
  }
  #message(data,generation){
    if(generation!==this.#generation||this.#closed)return;
    this.#handling=true;
    try{
      if(!this.#running||data?.serial!==this.#serial)throw Error('RGB worker response identity');
      clearTimeout(this.#timer);this.#timer=null;
      if(data.error)throw Error(data.error);
      if(!hash(data.packetDigest))throw Error('RGB worker content binding');
      if(data.duplicate){if(data.packetDigest!==this.#acceptedDigest)throw Error('RGB duplicate binding');this.duplicates++;return;}
      const m=data.metadata,c=m?.capture,r=data.receipt,w=m?.raster?.width,h=m?.raster?.height;
      if(!(data.pixels instanceof ArrayBuffer)||!Number.isSafeInteger(w)||!Number.isSafeInteger(h)||w*h*4!==data.pixels.byteLength||
          data.pixels.byteLength>MAX_PACKET_BYTES||!r||!hash(r.encodedSha256)||!hash(r.decodedSha256))throw Error('RGB worker raster/receipt');
      const frame=new CapturedStereo(m,{reference:c.reference,original_ns:c.source.original_ns,clock_epoch:c.source.clock_epoch,width:w,height:h},this.expected);
      if(r.reference!==frame.reference||r.originalNs!==String(frame.originalNs))throw Error('RGB worker capture binding');
      this.onFrame({frame,rgba:new Uint8ClampedArray(data.pixels),receipt:Object.freeze({...r})});
      this.decoded++;this.#acceptedDigest=data.packetDigest;
    }catch(error){this.rejected++;this.onError(String(error));}
    finally{this.#running=false;this.#handling=false;this.#pump();}
  }
  #fail(reason){
    if(this.#closed)return;this.rejected++;this.close();this.#handling=true;
    try{this.onError(reason);}finally{this.#handling=false;}
  }
  close(){
    if(this.#closed)return;this.#closed=true;this.#generation++;clearTimeout(this.#timer);this.#timer=null;
    this.#pending=null;this.#running=false;this.#worker?.terminate();this.#worker=null;
  }
  reopen(){
    if(!this.#closed||!this.idle)return false;
    this.#closed=false;this.#open();return true;
  }
  get closed(){return this.#closed;}
  get idle(){return !this.#running&&!this.#handling&&this.#pending===null;}
}
