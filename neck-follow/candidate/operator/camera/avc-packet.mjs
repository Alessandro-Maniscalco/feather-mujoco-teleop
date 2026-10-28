// Independently decodable AVC chunks. Codec timestamps bind original capture
// identities; they are never interpreted as browser or capture wall clocks.
import {CapturedStereo,ns} from './rgb-view.mjs';
import {MAX_PACKET_BYTES} from './rgb-packet.mjs';
const keys=(o,k)=>o!==null&&typeof o==='object'&&!Array.isArray(o)&&Object.keys(o).sort().join(',')===k.slice().sort().join(',');
const hash=x=>typeof x==='string'&&/^[0-9a-f]{64}$/.test(x);
const digest=async b=>Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',b)),x=>x.toString(16).padStart(2,'0')).join('');
export function avcHeader(input,expected){
  if(!(input instanceof Uint8Array)||input.length<49||input.length>MAX_PACKET_BYTES)throw Error('AVC packet size');
  const bytes=input.slice(),size=new DataView(bytes.buffer).getUint32(4);
  if(String.fromCharCode(...bytes.slice(0,4))!=='AVC1'||size<1||size>32768||8+size>=bytes.length)throw Error('AVC header size');
  const header=JSON.parse(new TextDecoder('utf-8',{fatal:true}).decode(bytes.slice(8,8+size))),r=header.rgb;
  if(!keys(header,['version','frame','rgb','decoder'])||header.version!==1||
      !keys(r,['codec','format','key','timestamp','bytes','sha256','upstream_rgba_sha256','bit_rate','color'])||
      r.codec!=='avc1.42c020'||r.format!=='annexb'||r.key!==true||r.bit_rate!==16000000||r.color!=='bt709-srgb-limited'||
      !hash(r.sha256)||!hash(r.upstream_rgba_sha256)||!Number.isSafeInteger(r.timestamp)||r.timestamp<0||
      !keys(header.decoder,['clock_epoch','decoded_ns'])||header.decoder.clock_epoch!=='operator-monotonic')throw Error('AVC schema');
  ns(header.decoder.decoded_ns);
  const data=bytes.slice(8+size),types=new Set(),codecs=new Set();
  for(let i=0;i+3<data.length;i++)if(data[i]===0&&data[i+1]===0&&data[i+2]===1){
    types.add(data[i+3]&31);
    if((data[i+3]&31)===7&&i+6<data.length)codecs.add('avc1.'+Array.from(data.slice(i+4,i+7),x=>x.toString(16).padStart(2,'0')).join(''));
  }
  if(r.bytes!==data.length||![5,7,8].every(t=>types.has(t))||
      codecs.size!==1||!codecs.has(r.codec)||
      header.frame?.raster?.width!==1280||header.frame?.raster?.height!==400||
      header.frame?.capture?.reference?.frame_id!==r.timestamp)throw Error('AVC key/raster/identity binding');
  const c=header.frame.capture,frame=new CapturedStereo(header.frame,{reference:c.reference,
    original_ns:c.source.original_ns,clock_epoch:c.source.clock_epoch,width:1280,height:400},expected);
  return {header,data,frame};
}

export class AvcPacketDecoder {
  #pending=null;#running=false;#closed=false;#accepted=null;#decoder=null;#awaiting=null;#generation=0;
  constructor(expected,onFrame,onError,{uploadPolicy='direct_video_frame_v1',onDecodedVideoFrame=null}={}){
    if(typeof onFrame!=='function'||typeof onError!=='function')throw Error('Frame/error callbacks required');
    if(!['direct_video_frame_v1','owned_rgba_v1'].includes(uploadPolicy)||
        onDecodedVideoFrame!==null&&typeof onDecodedVideoFrame!=='function')throw Error('Explicit AVC upload/observer policy required');
    this.expected=Object.freeze({...expected});this.onFrame=onFrame;this.onError=onError;
    this.uploadPolicy=uploadPolicy;this.onDecodedVideoFrame=onDecodedVideoFrame;
    this.offered=0;this.replaced=0;this.decoded=0;this.rejected=0;this.duplicates=0;
  }
  offer(bytes){
    if(this.#closed)throw Error('Decoder closed');
    if(!(bytes instanceof Uint8Array)||bytes.length>MAX_PACKET_BYTES)throw Error('AVC packet size');
    this.offered++;if(this.#pending)this.replaced++;this.#pending=bytes.slice();if(!this.#running)void this.#run();
  }
  #retire(){
    const awaiting=this.#awaiting;this.#awaiting=null;
    awaiting?.reject(Error('AVC decoder retired'));
    if(this.#decoder){if(this.#decoder.state!=='closed')this.#decoder.close();this.#decoder=null;}
  }
  async #decode(parsed){
    if(!this.#decoder){
      const generation=this.#generation;
      const config={codec:'avc1.42c020',codedWidth:1280,codedHeight:400,optimizeForLatency:true,hardwareAcceleration:'prefer-hardware'};
      if(!(await VideoDecoder.isConfigSupported(config)).supported){
        config.hardwareAcceleration='no-preference';
        if(!(await VideoDecoder.isConfigSupported(config)).supported)throw Error('Declared AVC decoder unavailable');
      }
      if(this.#closed||generation!==this.#generation)throw Error('AVC decoder retired');
      this.#decoder=new VideoDecoder({output:image=>{
        const a=this.#awaiting;
        if(this.#closed||generation!==this.#generation||!a){image.close();return;}
        this.#awaiting=null;
        if(image.timestamp!==a.timestamp||image.displayWidth!==1280||image.displayHeight!==400){image.close();a.reject(Error('AVC decoded identity/raster'));}
        else a.resolve(image);
      },error:error=>{const a=this.#awaiting;this.#awaiting=null;a?.reject(error);}});
      this.#decoder.configure(config);
    }
    return new Promise((resolve,reject)=>{
      const timeout=setTimeout(()=>{if(this.#awaiting){this.#retire();}},250);
      const done=fn=>value=>{clearTimeout(timeout);fn(value);};
      this.#awaiting={timestamp:parsed.header.rgb.timestamp,resolve:done(resolve),reject:done(reject)};
      try{this.#decoder.decode(new EncodedVideoChunk({type:'key',timestamp:parsed.header.rgb.timestamp,data:parsed.data}));}
      catch(error){const a=this.#awaiting;this.#awaiting=null;a.reject(error);}
    });
  }
  async #run(){
    this.#running=true;
    try{while(this.#pending&&!this.#closed){
      const bytes=this.#pending;this.#pending=null;let image;
      try{
        const packet=await digest(bytes);if(this.#closed)continue;
        if(packet===this.#accepted){this.duplicates++;continue;}
        const p=avcHeader(bytes,this.expected);
        if(await digest(p.data)!==p.header.rgb.sha256)throw Error('AVC encoded content mismatch');
        if(this.#closed)continue;
        image=await this.#decode(p);
        if(this.#closed){image.close();image=null;continue;}
        const receipt=Object.freeze({reference:p.frame.reference,originalNs:String(p.frame.originalNs),
          encodedSha256:p.header.rgb.sha256,decodedSha256:null,decodeNs:p.header.decoder.decoded_ns,
          contentBinding:'annexb-key-timestamp-v1',lossy:true,upstreamRgbaSha256:p.header.rgb.upstream_rgba_sha256});
        // Observe the exact original decoded VideoFrame before any optional
        // upload conversion. Diagnostic pixel capture never sees a relabelled
        // bitmap or a later frame's metadata.
        const decoded={frame:p.frame,image,videoFrame:true,receipt};
        this.onDecodedVideoFrame?.(decoded);
        if(this.#closed){image.close();image=null;continue;}
        if(this.uploadPolicy==='owned_rgba_v1'){
          const generation=this.#generation,rgba=new Uint8Array(1280*400*4);let timer;
          const options={format:'RGBA',colorSpace:'srgb',rect:{x:0,y:0,width:1280,height:400},layout:[{offset:0,stride:1280*4}]};
          let layout;
          try{
            layout=await Promise.race([image.copyTo(rgba,options),new Promise((_,reject)=>{
              timer=setTimeout(()=>reject(Error('AVC RGBA copy exceeded250ms')),250);
            })]);
          }finally{clearTimeout(timer);}
          if(this.#closed||generation!==this.#generation){image.close();image=null;continue;}
          if(layout.length!==1||layout[0].offset!==0||layout[0].stride!==1280*4)throw Error('AVC RGBA copy layout');
          this.onFrame({frame:p.frame,rgba,receipt});image.close();image=null;
        }else{this.onFrame(decoded);image=null;}
        this.decoded++;this.#accepted=packet;
      }catch(error){image?.close();this.#retire();this.rejected++;if(!this.#closed)this.onError(String(error));}
    }}finally{this.#running=false;}
  }
  close(){this.#closed=true;this.#pending=null;this.#generation++;this.#retire();}
  reopen(){if(!this.#closed||this.#running||this.#pending!==null)return false;this.#closed=false;return true;}
  get closed(){return this.#closed;}
  get idle(){return !this.#running&&this.#pending===null;}
}
