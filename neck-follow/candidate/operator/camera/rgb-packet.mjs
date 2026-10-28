// Lossless delivery from the native operator decoder to the local view client.
// The robot/operator transport remains independent of this byte-only adapter.
import {CapturedStereo,ns} from './rgb-view.mjs';

const MAX_PIXELS=1920*600;
export const MAX_PACKET_BYTES=8+32768+MAX_PIXELS*4+65536;
const keys=(object,names)=>object!==null&&typeof object==='object'&&!Array.isArray(object)&&
  Object.keys(object).sort().join(',')===names.slice().sort().join(',');
const hash=x=>typeof x==='string'&&/^[0-9a-f]{64}$/.test(x);
const digest=async bytes=>Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),b=>b.toString(16).padStart(2,'0')).join('');

export function packetHeader(input) {
  if (!(input instanceof Uint8Array)||input.length<49||input.length>MAX_PACKET_BYTES)throw Error('RGB packet size');
  const bytes=input.slice(),view=new DataView(bytes.buffer);
  if (String.fromCharCode(...bytes.slice(0,4))!=='RGB1')throw Error('RGB packet version');
  const length=view.getUint32(4);
  if (length<1||length>32768||8+length+33>bytes.length)throw Error('RGB header size');
  const header=JSON.parse(new TextDecoder('utf-8',{fatal:true}).decode(bytes.slice(8,8+length)));
  if (!keys(header,['version','frame','rgb','decoder'])||header.version!==1||
      !keys(header.rgb,['codec','bytes','sha256','rgba_sha256'])||header.rgb.codec!=='png'||
      !hash(header.rgb.sha256)||!hash(header.rgb.rgba_sha256)||
      !keys(header.decoder,['clock_epoch','decoded_ns'])||header.decoder.clock_epoch!=='operator-monotonic')
    throw Error('RGB packet schema');
  ns(header.decoder.decoded_ns);
  const png=bytes.slice(8+length),p=new DataView(png.buffer);
  if (!Number.isSafeInteger(header.rgb.bytes)||header.rgb.bytes!==png.length||png.length>MAX_PIXELS*4+65536||
      ![137,80,78,71,13,10,26,10].every((x,i)=>png[i]===x)||p.getUint32(8)!==13||
      String.fromCharCode(...png.slice(12,16))!=='IHDR')throw Error('RGB PNG structure');
  const width=p.getUint32(16),height=p.getUint32(20);
  if (width<1||height<1||width*height>MAX_PIXELS||
      header.frame?.raster?.width!==width||header.frame?.raster?.height!==height)
    throw Error('RGB PNG raster mismatch');
  return {header,png,width,height};
}

export async function decodeRgbPacket(input,expected) {
  const {header,png,width,height}=packetHeader(input);
  if (await digest(png)!==header.rgb.sha256)throw Error('RGB encoded content mismatch');
  // Native decode receipt, metadata and lossless PNG travel in one bounded
  // packet. Neither a video callback counter nor newest metadata supplies ID.
  const c=header.frame.capture;
  const frame=new CapturedStereo(header.frame,{reference:c.reference,original_ns:c.source.original_ns,
    clock_epoch:c.source.clock_epoch,width,height},expected);
  let image;
  try {
    image=await createImageBitmap(new Blob([png],{type:'image/png'}),
      {imageOrientation:'none',premultiplyAlpha:'none',colorSpaceConversion:'none'});
    if (image.width!==width||image.height!==height)throw Error('RGB decoded raster mismatch');
    const canvas=new OffscreenCanvas(width,height),context=canvas.getContext('2d',{willReadFrequently:true});
    context.drawImage(image,0,0);
    const rgba=context.getImageData(0,0,width,height).data;
    if (await digest(rgba)!==header.rgb.rgba_sha256)throw Error('RGB decoded content mismatch');
    return {frame,image,rgba,receipt:Object.freeze({reference:frame.reference,originalNs:String(frame.originalNs),
      encodedSha256:header.rgb.sha256,decodedSha256:header.rgb.rgba_sha256,decodeNs:header.decoder.decoded_ns})};
  } catch(error) {image?.close();throw error;}
}

// Local head rendering and input sampling never await this worker. One decode
// and one latest packet are retained. Retired in-flight output closes on return.
export class RgbPacketDecoder {
  #pending=null; #running=false; #closed=false; #acceptedPacket=null;
  constructor(expected,onFrame,onError) {
    if (typeof onFrame!=='function'||typeof onError!=='function')throw Error('Frame/error callbacks required');
    this.expected=Object.freeze({...expected});this.onFrame=onFrame;this.onError=onError;
    this.offered=0;this.replaced=0;this.decoded=0;this.rejected=0;this.duplicates=0;
  }
  offer(bytes) {
    if(this.#closed)throw Error('Decoder closed');
    if(!(bytes instanceof Uint8Array)||bytes.length>MAX_PACKET_BYTES)throw Error('RGB packet size');
    this.offered++;if(this.#pending)this.replaced++;
    this.#pending=bytes.slice();if(!this.#running)void this.#run();
  }
  async #run() {
    this.#running=true;
    try {
      while(this.#pending&&!this.#closed) {
        const bytes=this.#pending;this.#pending=null;let result;
        try {
          // Reopening the HTTP/decoder path may offer the exact same valid
          // packet again. Retain its original freshness; allocate no bitmap
          // and never present it as a newly acquired frame. Metadata or pixel
          // changes are not duplicates and still traverse every validator.
          const packet=await digest(bytes);
          if(this.#closed)continue;
          if(packet===this.#acceptedPacket){this.duplicates++;continue;}
          result=await decodeRgbPacket(bytes,this.expected);
          if(this.#closed){result.image.close();continue;}
          this.decoded++;this.onFrame(result);this.#acceptedPacket=packet;result=null; // Ownership transfers to view.
        } catch(error) {
          result?.image.close();this.rejected++;if(!this.#closed)this.onError(String(error));
        }
      }
    } finally {this.#running=false;}
  }
  close(){this.#closed=true;this.#pending=null;}
  // Reopen only after the retired in-flight decode has closed its output.
  // The application must invalidate displayed/control state before recovery.
  reopen(){
    if(!this.#closed||this.#running||this.#pending!==null)return false;
    this.#closed=false;return true;
  }
  get closed(){return this.#closed;}
  get idle(){return !this.#running&&this.#pending===null;}
}
