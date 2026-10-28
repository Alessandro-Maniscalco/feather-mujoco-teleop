// Synthetic controller source through the real current browser. No robot model here.
import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';
import {bindFreshGrants} from './g1_stimulus.mjs';
const [scenario,out, coursePath, url='http://127.0.0.1:17890/'] = process.argv.slice(2);
if(!['input-loss','video-loss','feedback-loss','recovery-only','head-saturation','worker-stall-5','worker-stall-20','worker-stall-100','worker-stall-500','worker-death','focus-loss','state-positive','state-negative','death-renderer','death-broker','death-operator','death-transport','death-encoder'].includes(scenario))throw Error('Declared short scenario required');
if(!out||!coursePath)throw Error('usage: qualification_browser.mjs NEW_OUTPUT COURSE [URL]');
const course=JSON.parse(fs.readFileSync(coursePath,'utf8'));
if(course.schema!=='minimal-qualification-course-v1'||course.duration_s!==32||course.source_hz!==60||course.samples.length!==1921)throw Error('exact32s60Hz source required');
if(!/^http:\/\/(127\.0\.0\.1|localhost):17890\/?$/.test(url))throw Error('declared local route required');
const modulePath=process.env.TELEOP_PLAYWRIGHT_MODULE||'/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/operator/preview/node_modules/playwright/index.mjs';
const {chromium}=await import(modulePath);
fs.mkdirSync(out,{recursive:true});
const stream=fs.createWriteStream(path.join(out,'browser-originals.jsonl.gz'),{flags:'wx'}),zip=zlib.createGzip({level:1});zip.pipe(stream);
let written=0;const write=row=>{const raw=JSON.stringify(row,(_,v)=>typeof v==='bigint'?String(v):v)+'\n';written+=Buffer.byteLength(raw);if(written>64*1024**2)throw Error('bounded_browser_originals_exceeded');zip.write(raw);};
const browser=await chromium.launch({headless:true,executablePath:process.env.TELEOP_CHROMIUM||'/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome',args:['--use-gl=angle','--use-angle=vulkan','--enable-features=Vulkan','--disable-vulkan-surface','--disable-gpu-compositing']});
let page,result={scenario,verdict:'Incomplete',g1_admission:false},errors=[],clocksDrained=0;
try{
 page=await browser.newPage({viewport:{width:640,height:480}});page.on('pageerror',e=>errors.push(String(e)));
 await page.goto(url);await page.waitForFunction(()=>globalThis.teleopCamera?.frames>=4&&teleopCamera.view.proof,null,{timeout:20000});
 await page.evaluate(async ({course,scenario})=>{
  const THREE=await import('three'),app=teleopCamera;
  const p=globalThis.qualification={phase:'disabled',y:false,b:false,grip:false,anchors:{},grants:{},rotation:null,start:null,stopStart:null,stopped:false,errors:[],samples:[],markers:[],draws:[],captures:[],lastCapture:null};
  const ns=()=>BigInt(app.nsNow()),period=16666667n;let next=ns();
  p.rejectedStates=[];p.rejectedStateCount=0;p.rejectedStateDrops=0;p.forwardedEdges=new Map();
  const {decodeAction}=await import('/control-wire.mjs'),forward=app.control.sendAction.bind(app.control);
  app.control.sendAction=(bytes,priority)=>{const a=decodeAction(bytes),key=a.action_type+':'+a.channel,prior=p.forwardedEdges.get(key),edge=a.payload?.edge_generation,source=a.payload?.edge_source_ns;
   const renewal=['tracking','grip','focus'].includes(a.action_type)&&a.payload.pressed===true&&prior&&prior.edge===edge&&prior.source===source;
   if(p.injectedFault==='state-positive'&&!priority&&renewal){p.rejectedStateCount++;if(p.rejectedStates.length<2048)p.rejectedStates.push({observed_ns:app.nsNow(),bytes_b64:btoa(String.fromCharCode(...bytes)),offered:false});else p.rejectedStateDrops++;return false;}
   const offered=forward(bytes,priority);if(offered===true&&edge!==undefined)p.forwardedEdges.set(key,{edge,source});return offered;};
  const sendIntent=app.control.sendIntent.bind(app.control);app.control.sendIntent=bytes=>{if(p.injectedFault==='state-negative'){const wire=JSON.parse(new TextDecoder().decode(bytes));if(!Array.isArray(wire.state_binding))throw Error('Bound pose required');wire.state_binding[0]++;bytes=new TextEncoder().encode(JSON.stringify(wire));}return sendIntent(bytes);};
  p.mark=name=>{const cp=app.view.proof;p.markers.push({name,original_ns:ns(),session_epoch:app.session.bootstrap.stamp.session_epoch,clock_proof:cp?{epoch:cp.epoch,lower:cp.lower,upper:cp.upper,established:cp.established,expires:cp.expires,drift:cp.drift}:null});};
  for(const method of ['renderDesktop','renderXR']){
   const original=app.view[method].bind(app.view);app.view[method]=(...args)=>{const began=ns(),draw=original(...args),finished=ns();p.draws.push({began_ns:began,finished_ns:finished,phase:p.phase,...draw});if(draw.displayed){const key=JSON.stringify(draw.reference);if(key!==p.lastCapture){p.lastCapture=key;p.captures.push({received_ns:finished,capture:app.view.frame.capture()});}}if(p.draws.length>512||p.captures.length>512)throw Error('display recorder not drained');return draw;};
  }
  p.mark('ready');
  const tick=()=>{
   try{
    const source=ns(),t=p.start===null?0:Math.min(32,Number(source-p.start)/1e9),stopT=p.stopStart===null?null:Number(source-p.stopStart)/1e9;
    const i=Math.min(1919,Math.floor(t*60)),a=course.samples[i],b=course.samples[i+1],u=Math.min(1,Math.max(0,(t-a.time_s)/(b.time_s-a.time_s)));
    const row=p.start===null?null:a,controllers={};if(row||stopT!==null){p.commandedNs=(p.commandedNs??0n)+(p.lastCommandNs===undefined?0n:source-p.lastCommandNs);p.lastCommandNs=source;if(p.commandedNs>6000000000n)throw Error('six_second_command_ceiling');}else p.lastCommandNs=undefined;
    for(const side of ['left','right']){
     let position=p.anchors[side],orientation=[0,0,0,1];
     if(!position){const wrist=app.view.frame?.capture().wrists_world.find(x=>x[0]===side);if(!wrist)throw Error('missing current measured wrist');app.view.scene.updateMatrixWorld(true);position=new THREE.Vector3(...wrist[1]).applyMatrix4(app.view.images.matrixWorld).applyMatrix4(app.view.rig.matrixWorld.clone().invert()).toArray();position=position.map((x,k)=>x-(app.session.bootstrap.attachment??[0,0,0])[k]);}
     if(p.grants[side]&&(row||stopT!==null)){
      // Exercise the original fast arm segment before the short fault.
      // Every sample keeps its original60Hz time and source identity.
      const target=row?{position:a.goals[side].position.map((x,k)=>x+u*(b.goals[side].position[k]-x)),orientation:new THREE.Quaternion(...a.goals[side].orientation).slerp(new THREE.Quaternion(...b.goals[side].orientation),u).toArray()}:course.samples[Math.min(360,Math.floor(Math.max(0,stopT)*60))].goals[side];
      const first=course.samples[0].goals[side],g=p.grants[side],B=new THREE.Matrix4().set(...[...p.rotation[0],0,...p.rotation[1],0,...p.rotation[2],0,0,0,0,1]),inverse=B.clone().transpose();
      const gain=app.session.bootstrap.translation_gain??2;
      position=new THREE.Vector3(...target.position).sub(new THREE.Vector3(...first.position)).multiplyScalar(1/gain).applyMatrix4(inverse).add(new THREE.Vector3(...g.position)).toArray();
      const targetR=new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...target.orientation)),initialR=new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...first.orientation)).transpose(),c0=new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...g.orientation));
      orientation=new THREE.Quaternion().setFromRotationMatrix(inverse.clone().multiply(targetR).multiply(initialR).multiply(B).multiply(c0)).toArray();
      const attachment=new THREE.Vector3(...(app.session.bootstrap.attachment??[0,0,0])),old=attachment.clone().applyQuaternion(new THREE.Quaternion(...g.orientation)),current=attachment.applyQuaternion(new THREE.Quaternion(...orientation));position=position.map((x,k)=>x+old.toArray()[k]-current.toArray()[k]);
     }
     const stick=p.headSaturation?[0,0]:stopT!==null?(stopT<.3?[0,0]:side==='left'?[0,-.9]:[0,-.7]):row?(side==='left'?row.left_stick:row.right_stick):[0,0];
     controllers[side]={tracked:true,grip:p.grip,pose:{position,orientation},aim:{position:[99,99,99],orientation:[0,0,0,1]},stick,stick_pressed:false};
    }
    const yaw=p.headSaturation?0:row?row.head_yaw_rad:stopT!==null?.2*Math.sin(stopT):0,pitch=p.headSaturation?(stopT<2?-2:stopT<4?2:-2):row?row.head_pitch_rad:stopT!==null?.15*Math.sin(stopT):0,ya=yaw/2,pi=pitch/2;
    const input={source_ns:source,focus:true,neutral:controllers.left.stick.every(x=>x===0)&&controllers.right.stick.every(x=>x===0),y:p.y,b:p.b,x:row?.x===true,controllers,head:{position:[0,0,0],orientation:[Math.cos(ya)*Math.sin(pi),Math.sin(ya)*Math.cos(pi),-Math.sin(ya)*Math.sin(pi),Math.cos(ya)*Math.cos(pi)]}};
    input.focus=p.injectedFault!=='focus-loss';const acquiredState=p.injectedFault==='input-loss'?null:app.acceptSample(input);p.lastInput=structuredClone(input);p.samples.push({...structuredClone(input),state:acquiredState,presented_frame:app.shown,phase:p.phase,course_time_s:p.start===null?null:t,stop_time_s:stopT,input_offered:p.injectedFault!=='input-loss'});if(p.samples.length>512)throw Error('input recorder not drained');
   }catch(e){if(p.errors.length<32)p.errors.push(String(e));}
   if(!p.stopped){next+=period;const now=ns();while(next<now)next+=period;p.timer=setTimeout(tick,Math.max(1,Math.ceil(Number(next-now)/1e6)));}
  };tick();
 },{course,scenario});
 const observe=async()=>{const r=await page.evaluate(()=>{const a=teleopCamera,p=qualification,cp=a.view.proof;return {kind:'browser_snapshot',original_ns:a.nsNow(),phase:p.phase,rejectedStates:p.rejectedStates.splice(0,2048),rejectedStateCount:p.rejectedStateCount,rejectedStateDrops:p.rejectedStateDrops,state:a.control.snapshot(),frames:a.frames,shown:a.shown,capture:a.view.frame?.capture(),interaction:a.view.interactionReceipt,samples:p.samples.splice(0,512),markers:p.markers.splice(0,32),grant_bindings:p.bindings??[],attachment:a.session.bootstrap.attachment??[0,0,0],translation_gain:a.session.bootstrap.translation_gain??2,draws:p.draws.splice(0,512),captures:p.captures.splice(0,512),frameHistory:a.drainFrameHistory(512),frameRequests:a.drainFrameRequestHistory(512),http:a.http.drainHistory(2048),clocks:a.clocks,sessions:a.sessions,errors:a.errors,probe_errors:p.errors,clock_proof:cp?{epoch:cp.epoch,lower:cp.lower,upper:cp.upper,established:cp.established,expires:cp.expires,drift:cp.drift}:null};});const exchanges=r.clocks.exchanges;r.clocks={dropped:r.clocks.dropped,start:clocksDrained,exchanges:exchanges.slice(clocksDrained)};clocksDrained=exchanges.length;write(r);return r;};
 const pump=async(ms,predicate=null)=>{const end=performance.now()+ms;do{await new Promise(r=>setTimeout(r,Math.min(100,Math.max(1,end-performance.now()))));const row=await observe();if(!scenario.startsWith('death-')&&!scenario.startsWith('worker-')&&(row.errors.length||row.probe_errors.length))throw Error('browser errors: '+JSON.stringify([row.errors,row.probe_errors]));if(predicate&&predicate(row))return row;}while(performance.now()<end);if(predicate)throw Error('completion not observed: '+ms+'ms');};
 const set=async fields=>page.evaluate(fields=>Object.assign(qualification,fields),fields);
 const mark=async name=>page.evaluate(name=>qualification.mark(name),name);
 const enable=async()=>{await set({y:false,grip:false,start:null,stopStart:null,anchors:{},grants:{},phase:'enable_released'});await pump(300);await set({y:true,phase:'enable'});await mark('fresh_enable_pressed');await pump(3000,r=>r.state.enabled);await set({y:false,phase:'calibrating'});await pump(4000,r=>r.state.calibrated&&r.state.enabled);await pump(300);};
 const acquire=async(phase='moving',marker='motion_start')=>{await page.evaluate(({phase,marker})=>{const a=teleopCamera,p=qualification;p.rotation=a.view.controlRotation();p.anchors={};for(const side of ['left','right'])p.anchors[side]=structuredClone(p.lastInput.controllers[side].pose.position);p.grip=true;p.phase='acquire';p.acquisitionTransition={phase,marker};},{phase,marker});await page.waitForFunction(bindFreshGrants,null,{timeout:4000});await observe();};
 await pump(350,r=>!r.state.enabled&&!r.state.stopped);await mark('disabled_observed');await enable();if(scenario==='head-saturation'){await page.evaluate(()=>{const p=qualification;p.headSaturation=true;p.stopStart=BigInt(teleopCamera.nsNow());p.phase='head_saturation';p.mark('head_saturation_start');});await pump(5500);await set({headSaturation:false,stopStart:null,b:true,phase:'stop'});await mark('b_pressed');await pump(2000,r=>r.state.stopped);await set({b:false,phase:'stopped'});await pump(500);}else{await acquire('moving','motion_start');await pump(2500);if(scenario==='recovery-only'){await set({b:true,stopStart:null,start:null,phase:'stop'});await mark('b_pressed');await pump(2000,r=>r.state.stopped);await set({b:false,stopStart:null,phase:'stopped'});await pump(500);}else{
 await set({injectedFault:scenario,phase:'fault'});await mark('fault_begin');
 let frameBlocked=false;
 if(scenario==='video-loss'){frameBlocked=true;await page.route('**/frame',async route=>{if(frameBlocked){write({kind:'withheld_actual_frame_response',node_wall_ms:Date.now()});await route.fulfill({status:304});}else await route.continue();});}
 if(scenario.startsWith('death-')||scenario.startsWith('worker-')||scenario==='feedback-loss'){
  await page.evaluate(()=>{const a=teleopCamera,n=BigInt(a.nsNow());if(['left','right'].some(s=>a.control.authority(s,n)===null))throw Error('fresh_both_authorities_required_at_owned_injection');});const trigger=await observe();fs.writeFileSync(path.join(out,'trigger-ready.json'),JSON.stringify({schema:'root-owned-death-trigger-v1',scenario,browser_original_ns:trigger.original_ns,state:trigger.state,course_sha256:(await import('node:crypto')).createHash('sha256').update(fs.readFileSync(coursePath)).digest('hex')},null,2),{flag:'wx'});
  if(scenario.startsWith('death-'))await set({stopStart:null,phase:'owned_death_observation'});const deadline=performance.now()+5000;
  while(!fs.existsSync(path.join(out,'injection-receipt.json'))&&performance.now()<deadline)await pump(100);
  if(!fs.existsSync(path.join(out,'injection-receipt.json')))throw Error('Root owned-process injection receipt missing');
  result.injection=JSON.parse(fs.readFileSync(path.join(out,'injection-receipt.json'),'utf8'));await pump(scenario==='feedback-loss'?1200:600);await mark('fault_end');await set({stopStart:null,phase:'recovered_held'});await pump(500);if(scenario==='feedback-loss'||scenario.startsWith('worker-')){await set({grip:false,phase:'fresh_release',anchors:{},grants:{}});await pump(350);await acquire('fresh_regrab_motion','fresh_motion_start');await pump(1500);}await set({b:true,stopStart:null,start:null,phase:'stop'});await mark('b_pressed');await pump(scenario.startsWith('death-')?800:2000,scenario.startsWith('death-')?null:r=>r.state.stopped);await set({b:false,phase:'stopped'});await pump(500);
 }else{
  await pump(1200);frameBlocked=false;if(scenario==='video-loss')await page.unroute('**/frame');await mark('fault_end');
  await set(scenario==='state-positive'?{injectedFault:null,phase:'recovered_bound'}:{injectedFault:null,stopStart:null,anchors:{},grants:{},phase:'recovered_held'});await pump(700);await mark('held_recovery_end');
  if(scenario!=='state-positive'){
   await set({grip:false,phase:'fresh_release',anchors:{},grants:{}});await pump(350);await acquire('fresh_regrab_motion','fresh_motion_start');await pump(1800);
  }
  await set({b:true,stopStart:null,start:null,phase:'stop'});await mark('b_pressed');await pump(2000,r=>r.state.stopped);await set({b:false,stopStart:null,phase:'stopped'});await pump(500);
 }
 }}
 await mark('end');const last=await observe();result={...result,scenario,verdict:'Complete browser stimulus; independent original reader required',g1_admission:false,errors,course_sha256:(await import('node:crypto')).createHash('sha256').update(fs.readFileSync(coursePath)).digest('hex'),commanded_motion_bound_s:6,scope:'Bounded synthetic source over root-owned actual native browser route. Source, frame and state losses are explicit; no Quest/optical/cloud/hardware claim.'};
}catch(e){result={...result,verdict:'Fail',error:String(e),stack:e.stack,errors};}
finally{if(page)await page.evaluate(()=>{qualification.stopped=true;clearTimeout(qualification.timer);}).catch(()=>{});await browser.close();zip.end();await new Promise((resolve,reject)=>{stream.on('finish',resolve);stream.on('error',reject);zip.on('error',reject);});fs.writeFileSync(path.join(out,'browser-result.json'),JSON.stringify({...result,uncompressed_original_bytes:written},null,2)+'\n',{flag:'wx'});}
console.log(JSON.stringify(result));if(!result.verdict.startsWith('Complete browser stimulus'))process.exitCode=1;
