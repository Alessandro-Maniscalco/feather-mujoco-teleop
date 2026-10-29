// Synthetic controller source through the real current browser. No robot model here.
import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';
import {createParkReadiness} from './park_readiness.mjs';
const [out, coursePath, url='http://127.0.0.1:17890/'] = process.argv.slice(2);
if(!out||!coursePath)throw Error('usage: qualification_browser.mjs NEW_OUTPUT COURSE [URL]');
const course=JSON.parse(fs.readFileSync(coursePath,'utf8'));
if(course.schema!=='minimal-qualification-course-v1'||course.duration_s!==32||course.source_hz!==60||course.samples.length!==1921)throw Error('exact32s60Hz source required');
if(!/^http:\/\/(127\.0\.0\.1|localhost):17890\/?$/.test(url))throw Error('declared local route required');
const modulePath=process.env.TELEOP_PLAYWRIGHT_MODULE||'/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/operator/preview/node_modules/playwright/index.mjs';
// Stop only the qualification input source, then collect existing receipts.
// No new controller sample, input timestamp or motion authority is created.
async function terminalDrain(page,observe,wait,{maxAttempts=5,finalWaitMs=250}={}){
 if(!Number.isSafeInteger(maxAttempts)||maxAttempts<1||maxAttempts>24||![250,1000].includes(finalWaitMs))throw Error('bounded terminal receipt options');
 let last=null,initialPending=null,attempts=0,error=null,confirmedReceiptRequest=false,settled=false,submitted=new Set(),completed=new Set(),baseline=-1;
 const inspect=()=>{
  for(const row of last?.http?.rows??[]){
   if(row.kind==='stream-submission'&&row.packet_count===0&&Number.isSafeInteger(row.request_id)&&row.request_id>baseline)submitted.add(row.request_id);
   if(row.kind==='request-timing'&&row.path==='/control-stream'&&row.packet_count===0&&row.valid_receipt===true&&Number.isSafeInteger(row.request_id)&&row.request_id>baseline)completed.add(row.request_id);
  }
  confirmedReceiptRequest=[...submitted].some(id=>completed.has(id));
  const count=last?.state?.counts,transport=last?.http_transport,stream=transport?.stream;
  settled=Number.isSafeInteger(last?.state?.pending)&&last.state.pending===0&&
   Number.isSafeInteger(count?.sent)&&Number.isSafeInteger(count?.accepted)&&Number.isSafeInteger(count?.rejected)&&count.sent===count.accepted+count.rejected&&
   transport?.pendingActions===0&&transport?.pendingPoses===0&&stream?.pendingOffers===0;
 };
 try{
  await page.evaluate(()=>{qualification.stopped=true;clearTimeout(qualification.timer);});
  last=await observe();initialPending=last.state.pending;baseline=last.http_transport?.requests;
  if(!Number.isSafeInteger(baseline)||baseline<0)throw Error('terminal receipt baseline unavailable');
  inspect();
  while(attempts<maxAttempts&&!(settled&&confirmedReceiptRequest)){
   try{await page.evaluate(()=>teleopCamera.http.requestReceipts());}
   catch(e){error=String(e);}
   await wait(75);last=await observe();attempts++;inspect();
   if(error)break;
  }
  // A request returns at submission, not response. Bound one final readback
  // of any outstanding ordinary-stream receipt without issuing more input.
  if(!error&&last?.http_transport?.stream?.pendingOffers>0){await wait(finalWaitMs);last=await observe();inspect();}
 }catch(e){error=error?error+'; '+String(e):String(e);}
 return {last,initialPending,attempts,error,settled,confirmedReceiptRequest};
}
const {chromium}=await import(modulePath);
// Capture both real authorities together; stale or missing evidence never grants motion.
async function captureCourseGrants(page,baseline){
 return page.evaluate(baseline=>{
  const a=teleopCamera,p=qualification,state=a.control.snapshot(),feedback=state.feedback;
  if(!state.enabled||!state.calibrated||!['left','right'].every(side=>state.granted.includes(side)))return false;
  const original=feedback?.original_ns;
  if(typeof original!=='string'||!/^\d+$/.test(original)||baseline!==null&&BigInt(original)<=BigInt(baseline))return false;
  const now=a.nsNow(),grants=['left','right'].map(side=>a.control.authority(side,BigInt(now)));
  if(grants.some(g=>!g))return false;
  p.bindings??=[];
  for(const [i,side] of ['left','right'].entries()){
   const g=grants[i];p.grants[side]=structuredClone(g.controllerAnchor);
   p.bindings.push({side,observed_ns:now,anchor:structuredClone(g.anchor),controller_anchor:structuredClone(g.controllerAnchor),rotation_bx:structuredClone(p.rotation),action_id:g.actionId,reference:g.reference,observation_sequence:g.observationSequence});
  }
  return true;
 },baseline);
}
fs.mkdirSync(out,{recursive:true});
const stream=fs.createWriteStream(path.join(out,'browser-originals.jsonl.gz'),{flags:'wx'}),zip=zlib.createGzip({level:1});zip.pipe(stream);
let written=0;const write=row=>{const raw=JSON.stringify(row,(_,v)=>typeof v==='bigint'?String(v):v)+'\n';written+=Buffer.byteLength(raw);if(written>64*1024**2)throw Error('bounded_browser_originals_exceeded');zip.write(raw);};
const browser=await chromium.launch({headless:true,executablePath:process.env.TELEOP_CHROMIUM||'/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome',args:['--use-gl=angle','--use-angle=vulkan','--enable-features=Vulkan','--disable-vulkan-surface','--disable-gpu-compositing']});
let courseAuthorityEstablished=false;
let parkReadiness=null;
const checkCourseAuthority=row=>{
 if(!courseAuthorityEstablished||row.phase!=='course')return;
 const missing=[];if(row.state.enabled!==true)missing.push('enabled');if(row.state.calibrated!==true)missing.push('calibrated');
 for(const side of ['left','right'])if(!row.state.granted?.includes(side))missing.push('grant:'+side);
 if(missing.length){const error=Error('course_authority_lost original_ns='+row.original_ns+' missing='+missing.join(','));error.course_failure={original_ns:row.original_ns,phase:row.phase,missing};throw error;}
};
const parkAdmissionObserved=row=>row.state.enabled===false&&row.state.stopped===false&&['Parking','Parked'].includes(row.state.feedback?.label);
let parkOperation=null;
const checkParkOperation=row=>{
 if(!['park_gesture','parking'].includes(row.phase))return;
 for(const receipt of row.http?.rows??[]){
  if(receipt.kind!=='feedback-receipt'||receipt.clientAdmitted!==true)continue;
  const feedback=JSON.parse(Buffer.from(receipt.bytes,'base64').toString('utf8')),life=feedback.lifecycle;
  if(!life||feedback.stamp.session_epoch!==row.state.stamp.session_epoch)continue;
  if(life.phase==='parking'&&!parkOperation)parkOperation={session:feedback.stamp.session_epoch,generation:life.operation_generation,original_ns:feedback.original_ns};
  if(parkOperation&&feedback.stamp.session_epoch===parkOperation.session&&
      BigInt(feedback.original_ns)>BigInt(parkOperation.original_ns)&&life.operation_generation>parkOperation.generation&&life.phase==='supported_hold'){
   const error=Error('park_operation_aborted original_ns='+row.original_ns+' reason='+life.reason);
   error.park_failure={original_ns:row.original_ns,feedback_original_ns:feedback.original_ns,operation_generation:life.operation_generation,admission_generation:parkOperation.generation,reason:life.reason};throw error;
  }
 }
};
let page,result={verdict:'Incomplete',g1_admission:false},errors=[],clocksDrained=0;
try{
 page=await browser.newPage({viewport:{width:640,height:480}});page.on('pageerror',e=>errors.push(String(e)));
 // Transfer/parse the complete fixture before the document starts ordinary control.
 await page.addInitScript({content:`Object.defineProperty(globalThis,'qualificationCourse',{value:${JSON.stringify(course)}});`});
 await page.goto(url);await page.waitForFunction(()=>globalThis.teleopCamera?.frames>=4&&teleopCamera.view.proof,null,{timeout:20000});
 await page.evaluate(async()=>{
  const course=globalThis.qualificationCourse;
  const THREE=await import('three'),app=teleopCamera;
  const p=globalThis.qualification={phase:'disabled',y:false,b:false,grip:false,anchors:{},grants:{},rotation:null,start:null,stopStart:null,stopped:false,errors:[],samples:[],markers:[],draws:[],captures:[],lastCapture:null};
  const ns=()=>BigInt(app.nsNow()),period=16666667n;let next=ns();
  p.mark=name=>{const cp=app.view.proof;p.markers.push({name,original_ns:ns(),session_epoch:app.session.bootstrap.stamp.session_epoch,clock_proof:cp?{epoch:cp.epoch,lower:cp.lower,upper:cp.upper,established:cp.established,expires:cp.expires,drift:cp.drift}:null});};
  for(const method of ['renderDesktop','renderXR']){
   const original=app.view[method].bind(app.view);app.view[method]=(...args)=>{const began=ns(),draw=original(...args),finished=ns();p.draws.push({began_ns:began,finished_ns:finished,phase:p.phase,...draw});if(draw.displayed){const key=JSON.stringify(draw.reference);if(key!==p.lastCapture){p.lastCapture=key;p.captures.push({received_ns:finished,capture:app.view.frame.capture()});}}if(p.draws.length>512||p.captures.length>512)throw Error('display recorder not drained');return draw;};
  }
  p.mark('ready');
  p.maybeEnable=source=>{if(p.enableRequested&&app.control.enableReady(source,app.view.proof)){p.enableRequested=false;p.y=true;p.phase='enable';}};
  const tick=()=>{
   try{
    const source=ns(),t=p.start===null?0:Math.min(32,Number(source-p.start)/1e9),stopT=p.stopStart===null?null:Number(source-p.stopStart)/1e9;
    p.maybeEnable(source);
    const i=Math.min(1919,Math.floor(t*60)),a=course.samples[i],b=course.samples[i+1],u=Math.min(1,Math.max(0,(t-a.time_s)/(b.time_s-a.time_s)));
    const row=p.start===null?null:a,controllers={};
    for(const side of ['left','right']){
     let position=p.anchors[side],orientation=[0,0,0,1];
     if(!position){const wrist=app.view.frame?.capture().wrists_world.find(x=>x[0]===side);if(!wrist)throw Error('missing current measured wrist');app.view.scene.updateMatrixWorld(true);position=new THREE.Vector3(...wrist[1]).applyMatrix4(app.view.images.matrixWorld).applyMatrix4(app.view.rig.matrixWorld.clone().invert()).toArray();position=position.map((x,k)=>x-(app.session.bootstrap.attachment??[0,0,0])[k]);}
     if(p.grants[side]&&(row||stopT!==null)){
      // Give the parked base time to align, then put B inside the original
      // arm source at a realistic0.6 playback rate for this Stop probe only.
      // The normal32s course and original60Hz input acquisition are unchanged.
      const target=row?{position:a.goals[side].position.map((x,k)=>x+u*(b.goals[side].position[k]-x)),orientation:new THREE.Quaternion(...a.goals[side].orientation).slerp(new THREE.Quaternion(...b.goals[side].orientation),u).toArray()}:course.samples[Math.min(360,Math.floor(Math.max(0,stopT-course.workflow.moving_stop_arm_delay_s)*.6*60))].goals[side];
      const first=course.samples[0].goals[side],g=p.grants[side],B=new THREE.Matrix4().set(...[...p.rotation[0],0,...p.rotation[1],0,...p.rotation[2],0,0,0,0,1]),inverse=B.clone().transpose();
      const gain=app.session.bootstrap.translation_gain??2;
      position=new THREE.Vector3(...target.position).sub(new THREE.Vector3(...first.position)).multiplyScalar(1/gain).applyMatrix4(inverse).add(new THREE.Vector3(...g.position)).toArray();
      const targetR=new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...target.orientation)),initialR=new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...first.orientation)).transpose(),c0=new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...g.orientation));
      orientation=new THREE.Quaternion().setFromRotationMatrix(inverse.clone().multiply(targetR).multiply(initialR).multiply(B).multiply(c0)).toArray();
      const attachment=new THREE.Vector3(...(app.session.bootstrap.attachment??[0,0,0])),old=attachment.clone().applyQuaternion(new THREE.Quaternion(...g.orientation)),current=attachment.applyQuaternion(new THREE.Quaternion(...orientation));position=position.map((x,k)=>x+old.toArray()[k]-current.toArray()[k]);
     }
     // Bend the arms before lifting the torso: parked, extended wrists cannot stay fixed as the shoulder rises.
     const stick=stopT!==null?(side==='left'?(stopT<.3?[0,0]:[0,-.9]):(stopT<course.workflow.moving_stop_lift_delay_s?[0,0]:[0,-.7])):row?(side==='left'?row.left_stick:row.right_stick):[0,0];
     controllers[side]={tracked:true,grip:p.grip,pose:{position,orientation},aim:{position:[99,99,99],orientation:[0,0,0,1]},stick,stick_pressed:false};
    }
    const yaw=row?row.head_yaw_rad:stopT!==null?.2*Math.sin(stopT):0,pitch=row?row.head_pitch_rad:stopT!==null?.15*Math.sin(stopT):0,ya=yaw/2,pi=pitch/2;
    const input={source_ns:source,focus:true,neutral:controllers.left.stick.every(x=>x===0)&&controllers.right.stick.every(x=>x===0),y:p.y,b:p.b,x:row?.x===true,controllers,head:{position:[0,0,0],orientation:[Math.cos(ya)*Math.sin(pi),Math.sin(ya)*Math.cos(pi),-Math.sin(ya)*Math.sin(pi),Math.cos(ya)*Math.cos(pi)]}};
    const acquiredState=app.acceptSample(input);p.lastInput=structuredClone(input);p.samples.push({...structuredClone(input),state:acquiredState,presented_frame:app.shown,phase:p.phase,course_time_s:p.start===null?null:t,stop_time_s:stopT});if(p.samples.length>512)throw Error('input recorder not drained');
   }catch(e){if(p.errors.length<32)p.errors.push(String(e));}
   if(!p.stopped){next+=period;const now=ns();while(next<now)next+=period;p.timer=setTimeout(tick,Math.max(1,Math.ceil(Number(next-now)/1e6)));}
  };tick();
 });
 const observe=async()=>{const r=JSON.parse(await page.evaluate(()=>{const a=teleopCamera,p=qualification,cp=a.view.proof;return JSON.stringify({kind:'browser_snapshot',original_ns:a.nsNow(),phase:p.phase,state:a.control.snapshot(),frames:a.frames,shown:a.shown,capture:a.view.frame?.capture(),interaction:a.view.interactionReceipt,samples:p.samples.splice(0,512),markers:p.markers.splice(0,32),grant_bindings:p.bindings??[],attachment:a.session.bootstrap.attachment??[0,0,0],translation_gain:a.session.bootstrap.translation_gain??2,draws:p.draws.splice(0,512),captures:p.captures.splice(0,512),frameHistory:a.drainFrameHistory(512),frameRequests:a.drainFrameRequestHistory(512),http:a.http.drainHistory(2048),http_transport:a.http.snapshot(),clocks:a.clocks,sessions:a.sessions,errors:a.errors,probe_errors:p.errors,clock_proof:cp?{epoch:cp.epoch,lower:cp.lower,upper:cp.upper,established:cp.established,expires:cp.expires,drift:cp.drift}:null},(_,v)=>typeof v==='bigint'?String(v):v);}));const exchanges=r.clocks.exchanges;r.clocks={dropped:r.clocks.dropped,start:clocksDrained,exchanges:exchanges.slice(clocksDrained)};clocksDrained=exchanges.length;write(r);checkCourseAuthority(r);checkParkOperation(r);return r;};
 const pump=async(ms,predicate=null)=>{const end=performance.now()+ms;do{await new Promise(r=>setTimeout(r,Math.min(100,Math.max(1,end-performance.now()))));const row=await observe();parkReadiness?.observe(row);if(row.errors.length||row.probe_errors.length)throw Error('browser errors: '+JSON.stringify([row.errors,row.probe_errors]));if(predicate&&await predicate(row))return row;}while(performance.now()<end);if(predicate)throw Error('completion not observed: '+ms+'ms');};
 const set=async fields=>page.evaluate(fields=>Object.assign(qualification,fields),fields);
 const mark=async name=>page.evaluate(name=>qualification.mark(name),name);
 const enable=async()=>{await set({y:false,enableRequested:false,grip:false,start:null,stopStart:null,anchors:{},grants:{},phase:'enable_released'});await pump(300);await set({enableRequested:true,phase:'enable_wait_ready'});await pump(3000,r=>r.state.enabled);await set({y:false,phase:'calibrating'});await pump(4000,r=>r.state.calibrated&&r.state.enabled);await pump(300);};
 const acquire=async()=>{await page.evaluate(()=>{const a=teleopCamera,p=qualification;p.rotation=a.view.controlRotation();p.anchors={};for(const side of ['left','right'])p.anchors[side]=structuredClone(p.lastInput.controllers[side].pose.position);p.grip=true;p.phase='acquire';});const deadline=performance.now()+4000;let baseline=null;const acquired=await pump(4000,async r=>{if(r.state.granted.length!==2||performance.now()>=deadline)return false;const original=r.state.feedback?.original_ns;if(baseline===null){if(typeof original!=='string'||!/^\d+$/.test(original))return false;baseline=original;return false;}const captured=await captureCourseGrants(page,baseline);return captured&&performance.now()<deadline;});return acquired;};
 await pump(350,r=>!r.state.enabled&&!r.state.stopped);await mark('disabled_observed');await enable();const acquired=await acquire();
 courseAuthorityEstablished=acquired.state.enabled===true&&acquired.state.calibrated===true&&['left','right'].every(side=>acquired.state.granted.includes(side));
 if(!courseAuthorityEstablished)throw Error('course_authority_baseline_required original_ns='+acquired.original_ns);
 await page.evaluate(()=>{qualification.phase='course';qualification.start=BigInt(teleopCamera.nsNow());qualification.mark('motion_start');});
 await pump(32000);await mark('motion_end');
 await set({start:null,grip:false,phase:'release'});const releaseInfo=await page.evaluate(()=>{qualification.mark('release');return {original_ns:qualification.markers.at(-1).original_ns.toString(),profile:teleopCamera.session.bootstrap.latency_profile??'local-v1'};});parkReadiness=createParkReadiness(releaseInfo.original_ns,acquired.state.stamp.session_epoch,releaseInfo.profile);await pump(2000,r=>parkReadiness.ready(r));await mark('park_health_ready');
 await set({y:true,phase:'park_gesture'});await pump(4000,parkAdmissionObserved);await mark('park_admission_observed');await set({y:false,phase:'parking'});await mark('park_y_released');await pump(20000,r=>r.state.feedback?.label==='Parked');await mark('parked');
 await enable();await acquire();await page.evaluate(()=>{qualification.phase='moving_stop';qualification.stopStart=BigInt(teleopCamera.nsNow());qualification.mark('stop_motion_start');});await pump(5500);
 await set({b:true,phase:'stop'});await mark('b_pressed');await pump(2000,r=>r.state.stopped);await set({b:false,stopStart:null,phase:'stopped'});await pump(1000);await mark('end');
 const last=await observe();result={verdict:errors.length===0&&last.state.stopped?'Pass browser stimulus':'Fail',g1_admission:false,errors,course_sha256:(await import('node:crypto')).createHash('sha256').update(fs.readFileSync(coursePath)).digest('hex'),scope:'Original synthetic controller input over real local RGB/native/browser decode and software submissions. Independent readers required; no Quest/optical/cloud/hardware claim.'};
 const terminalOptions=await page.evaluate(()=>['wan-mujoco-v1','wan-mujoco-v2'].includes(teleopCamera.session.bootstrap.latency_profile)?{maxAttempts:24,finalWaitMs:1000}:{});
 const drain=await terminalDrain(page,observe,ms=>new Promise(r=>setTimeout(r,ms)),terminalOptions);result.terminal_drain={initial_pending:drain.initialPending,final_pending:drain.last?.state.pending??null,attempts:drain.attempts,error:drain.error,settled:drain.settled,confirmed_receipt_request:drain.confirmedReceiptRequest};
}catch(e){result={...result,verdict:'Fail',error:String(e),stack:e.stack,errors,...(e.course_failure?{course_failure:e.course_failure}:{}),...(e.park_failure?{park_failure:e.park_failure}:{})};}
finally{if(page)await page.evaluate(()=>{qualification.stopped=true;clearTimeout(qualification.timer);}).catch(()=>{});await browser.close();zip.end();await new Promise((resolve,reject)=>{stream.on('finish',resolve);stream.on('error',reject);zip.on('error',reject);});fs.writeFileSync(path.join(out,'browser-result.json'),JSON.stringify({...result,uncompressed_original_bytes:written},null,2)+'\n',{flag:'wx'});}
console.log(JSON.stringify(result));if(result.verdict!=='Pass browser stimulus')process.exitCode=1;
