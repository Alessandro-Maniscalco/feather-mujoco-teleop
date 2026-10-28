// Optional diagnostic pixels only. No input, grant, frame-age or view mutation.
const WIDTH=1280,HEIGHT=400,SIZE=WIDTH*HEIGHT*4,IDS=[120,130,140];
const sha=async bytes=>Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),x=>x.toString(16).padStart(2,'0')).join('');
const plain=value=>JSON.parse(JSON.stringify(value,(_,v)=>typeof v==='bigint'?String(v):v));
export class ImageDetailCapture {
 #seen=new Set();#records=[];#retired=false;#first=null;#pending=0;
 constructor(plan,identity,{now=()=>BigInt(Math.floor(performance.now()*1e6)),fresh=()=>false,validUntil=()=>{throw Error('Original frame deadline required');},timeout=200}={}){
  if(plan?.chart_sha256!=='ea351443f366677b68984fa3404fdab7e6b59cce08de7a00e429de8e186ce538'||plan?.criteria_sha256!=='7c5455a44ec8312f7f0fad39be66e6512b8fc4041716445514c70d8e3b184e22'||plan?.schema!=='motor-off-chart-capture-v1'||JSON.stringify(plan.frame_ids)!==JSON.stringify(IDS)||plan.maximum_elapsed_ns!==15000000000||timeout!==200)
    throw Error('Exact bounded image-detail plan required');
  this.plan=plain(plan);this.identity=plain(identity);this.now=now;this.fresh=fresh;this.validUntil=validUntil;this.timeout=timeout;
  this.overflow=0;this.failures=0;
 }
 offer(decoded){
  const id=decoded?.frame?.capture()?.reference?.frame_id,now=this.now();
  if(this.#first===null)this.#first=now;
  if(!IDS.includes(id))return false;
  if(this.#retired||this.#seen.has(id)||this.#pending>=3){this.failures++;this.overflow++;return false;}
  this.#seen.add(id);
  const capture=decoded.frame.capture(),record={frame_id:id,metadata:plain({schema:'stereo-rgb-v1',capture,raster:{width:WIDTH,height:HEIGHT}}),
    identity:this.identity,receipt:plain(decoded.receipt),received_ns:String(now),copy_started_ns:String(now),complete:false};
  this.#records.push(record);
  if(now-this.#first>15000000000n||!this.fresh(decoded.frame,now)||decoded.videoFrame!==true||
      decoded.image.timestamp!==id||decoded.image.displayWidth!==WIDTH||decoded.image.displayHeight!==HEIGHT||
      decoded.image.visibleRect?.x!==0||decoded.image.visibleRect?.y!==0||
      decoded.image.visibleRect?.width!==WIDTH||decoded.image.visibleRect?.height!==HEIGHT){
    record.error='fresh_exact_full_frame_required';this.failures++;return false;
  }
  let clone;
  try{
   const until=this.validUntil(decoded.frame,now);if(typeof until!=='bigint'||until<=now)throw Error('Original deadline');
   record.original_valid_until_ns=String(until);clone=decoded.image.clone();
  }catch{record.error='deadline_or_clone_failed';this.failures++;return false;}
  this.#pending++;
  void this.#copy(clone,decoded.frame,record);
  return true;
 }
 async #copy(clone,frame,record){
  let timer;
  const options={format:'RGBA',colorSpace:'srgb',rect:{x:0,y:0,width:WIDTH,height:HEIGHT},layout:[{offset:0,stride:WIDTH*4}]};
  try{
   const pixels=new Uint8Array(SIZE);
   const layout=await Promise.race([clone.copyTo(pixels,options),new Promise((_,reject)=>{timer=setTimeout(()=>reject(Error('copy_deadline')),this.timeout);})]);
   if(this.#retired||!this.fresh(frame,this.now()))throw Error('retired_or_expired_original');
   if(layout.length!==1||layout[0].offset!==0||layout[0].stride!==WIDTH*4)throw Error('copy_layout');
   record.rgba_sha256=await sha(pixels);
   if(this.#retired||!this.fresh(frame,this.now()))throw Error('retired_or_expired_original');
   record.pixels=pixels;record.copy_options=options;record.copy_finished_ns=String(this.now());record.complete=true;
  }catch(error){record.error=String(error);this.failures++;}
  finally{clearTimeout(timer);clone.close();this.#pending--;}
 }
 snapshot(){return {schema:'browser-image-pixels-v1',plan:this.plan,identity:this.identity,first_ns:this.#first===null?null:String(this.#first),
  pending:this.#pending,overflow:this.overflow,failures:this.failures,retired:this.#retired,
  complete:!this.#retired&&!this.failures&&!this.overflow&&!this.#pending&&this.#records.length===3&&this.#records.every(r=>r.complete),
  records:this.#records.map(({pixels,...record})=>plain(record))};}
 sample(id){
  const r=this.#records.find(r=>r.frame_id===id);if(!r?.complete||this.#retired)throw Error('Completed original sample required');
  let text='';for(let i=0;i<r.pixels.length;i+=32768)text+=String.fromCharCode(...r.pixels.subarray(i,i+32768));
  return {frame_id:id,rgba_sha256:r.rgba_sha256,base64:btoa(text)};
 }
 retire(){this.#retired=true;}
}
