// Owns bitmap/PNG readback and digest work. No control, clock or robot owner.
import {decodeRgbPacket} from './rgb-packet.mjs';
const hash=async bytes=>Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),b=>b.toString(16).padStart(2,'0')).join('');
self.onmessage=async({data})=>{
  const {serial,packet,expected,acceptedDigest}=data;let decoded;
  try{
    const bytes=new Uint8Array(packet),packetDigest=await hash(bytes);
    if(packetDigest===acceptedDigest){self.postMessage({serial,duplicate:true,packetDigest});return;}
    decoded=await decodeRgbPacket(bytes,expected);
    const capture=decoded.frame.capture(),rgba=decoded.rgba,receipt=decoded.receipt;
    const pixels=rgba.byteOffset===0&&rgba.byteLength===rgba.buffer.byteLength?rgba.buffer:rgba.slice().buffer;
    const metadata={schema:'stereo-rgb-v1',capture,raster:{width:capture.left.width+capture.right.width,height:capture.left.height}};
    // Pixel verification already succeeded; transfer the exact owned bytes.
    decoded.image.close();decoded=null;
    self.postMessage({serial,packetDigest,metadata,pixels,receipt},[pixels]);
  }catch(error){decoded?.image.close();self.postMessage({serial,error:String(error).slice(0,1024)});}
};
