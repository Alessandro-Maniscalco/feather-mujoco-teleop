import {latencyProfile} from './latency-profile.mjs';
import {resetHint} from './control-wire.mjs';
import {ClockProof,drawMatchesFrame} from './rgb-view.mjs';
import {RgbPacketDecoder} from './rgb-packet.mjs';
import {WorkerRgbPacketDecoder} from './worker-rgb-decoder.mjs';
import {AvcPacketDecoder} from './avc-packet.mjs';
import {ImageDetailCapture} from './image-detail-capture.mjs';
import {StereoDisplay} from './stereo-display.mjs';
import {confirmClock,clientHeaders,controlHeaders,consumeFrameStream,readOperatorResponse,TemporaryOperatorReadError,renewPreviewDocument} from './control-http.mjs';
import {sessionIdentity,compatibleSession,createControlOwner,controlTransportStatus} from './control-owner.mjs';
import {acquireXR} from './xr-input.mjs';
import {directWristProximity,calibrationRotation,tipAttachment} from './controller-mapping.mjs';
import {BoundedOriginalHistory} from './bounded-history.mjs';

const nsNow=()=>String(BigInt(Math.floor(performance.now()*1e6)));
async function fetchSession(){
  const response=await readOperatorResponse(()=>fetch('/session',{cache:'no-store',signal:AbortSignal.timeout(1000)}));
  if(!response.ok)throw Error('Session unavailable ('+response.status+')');
  return readOperatorResponse(()=>response.json());
}

async function claimOperator(session){
  const response=await fetch('/operator-ready',{cache:'no-store',signal:AbortSignal.timeout(1000),
    headers:controlHeaders(session.bootstrap.stamp.session_epoch)});
  return response.status===204;
}

async function connectInitialSession(status){
  let waitingForOperator=false;
  for(let attempt=1;;attempt++){
    try{
      const next=await fetchSession();
      sessionIdentity(next);
      if(next.bootstrap?.browser_resume===true){
        waitingForOperator=true;
        if(document.visibilityState==='hidden'||!await claimOperator(next))throw Error('Operator connection pending');
      }
      status.hidden=true;
      return next;
    }catch(error){
      if(attempt===5&&!waitingForOperator){
        status.textContent='Feather is unavailable. Reload to try again.';
        throw error;
      }
    }
    await new Promise(resolve=>setTimeout(resolve,200));
  }
}

let session=await connectInitialSession(document.querySelector('#connection-status'));
const view=new StereoDisplay(document.querySelector('#view'));
const history=[],errors=[],clockHistory=new BoundedOriginalHistory(512,'clock-exchanges');let frames=0,etag=null,closed=false,immersive=null,enteringXR=false,initialXr=true,frameHistoryDropped=0,frameHistoryDrained=0;
let control=null,http=null,controlOwner=null,controlGeneration=0,sessionTransition=false,transitionStop=false;
let shown=null,shownFrame=null,shownGripTransform=null,lastInput=null,lastX=false,pendingCalibration=null;
const retiredControls=[],retiredEpochs=new Set(),sessionEvents=new BoundedOriginalHistory(128,'session-events');let retiredEvidenceDropped=0;
const sessionEvent=(kind,details={})=>sessionEvents.push({kind,observed_ns:nsNow(),generation:controlGeneration,...details});
const selections=new Map(),mediaEvents=[];
let mediaRecovery=null,mediaAttempts=0,mediaReopens=0,mediaFaulted=false,mediaEventsDropped=0;
let displayFaulted=false;
let retireFrameTransport=()=>{};
let operatorPaused=false;
let recoveringPreview=false,rejoinAfterClockLoss=false,clockReadLostAt=null;
// Controls keep their existing deadlines. This delay only selects the
// disarmed rejoin path instead of reloading the immersive page.
const PREVIEW_REJOIN_AFTER_NS=1_000_000_000n;
const operatorVisible=()=>document.visibilityState!=='hidden'||enteringXR||immersive?.visibilityState==='visible';
const previewReadRecovery=()=>session.bootstrap?.browser_resume===true&&
  session.bootstrap.preview_read_recovery==='original_deadlines_v1';
const missedPreviewRead=error=>previewReadRecovery()&&error instanceof TemporaryOperatorReadError;
const operatorInactive=()=>session.bootstrap?.browser_resume===true&&(operatorPaused||recoveringPreview||!operatorVisible());
const mediaEvent=(kind,details={})=>{const row={kind,source_ns:nsNow(),...details};if(mediaEvents.length<128)mediaEvents.push(row);else mediaEventsDropped++;};
function disarm(reason='unspecified'){sessionEvent('disarm',{reason:String(reason).slice(0,256),callsite:String(new Error().stack).split('\n').slice(1,4).join('\n').slice(0,768)});control?.disconnect();shown=null;shownFrame=null;selections.clear();}
function displayUnavailable(reason){
  if(closed)return;
  if(!displayFaulted)mediaEvent('display_unavailable',{reason});
  displayFaulted=true;view.disconnect();disarm();
}
view.renderer.domElement.addEventListener('webglcontextlost',()=>displayUnavailable('context_lost'));
function installControl(inheritStop=false){
  view.setLatencyProfile(session.bootstrap?.latency_profile);
  view.previewReadRecovery=previewReadRecovery();
  view.setPlacementPolicy(session.bootstrap?.view_placement_policy??'capture-calibrated-v1');
  if(session.bootstrap?.frame_poll_policy!==undefined&&!['distinct_packet_no_idle_v1','distinct_frame_long_poll40_v1','distinct_frame_long_poll40_idle_cycle16_v1','distinct_frame_long_poll40_lookahead1_v1'].includes(session.bootstrap.frame_poll_policy))
    throw Error('Explicit frame poll policy required');
  if(session.bootstrap?.frame_transport_policy!==undefined&&session.bootstrap.frame_transport_policy!=='latest-packet-push-v1')throw Error('Explicit frame transport policy required');
  const generation=controlGeneration;let created;
  created=createControlOwner(session,{isCurrent:()=>controlOwner===created&&controlGeneration===generation&&!sessionTransition&&!recoveringPreview,
    proof:()=>view.proof,onFailure:error=>disarm(String(error)),inheritStop});
  controlOwner=created;control=created?.client??null;http=created?.http??null;
  created?.start();
}
const inheritedResumeStop=session.bootstrap?.browser_resume===true&&sessionStorage.getItem('feather-resume-stop')==='1';
if(inheritedResumeStop)sessionStorage.removeItem('feather-resume-stop');
installControl(inheritedResumeStop);
const detailCapture=session.bootstrap?.image_detail?new ImageDetailCapture(session.bootstrap.image_detail,
  {session_epoch:session.bootstrap.stamp.session_epoch,clock_epoch:session.bootstrap.clock_epoch,document_epoch:clientHeaders['X-Teleop-Document-Epoch'],client_bundle:clientHeaders['X-Teleop-Client-Bundle'],generation:controlGeneration},
  {now:()=>BigInt(nsNow()),fresh:(frame,now)=>frame.usable(String(now),view.proof,latencyProfile(session.bootstrap?.latency_profile).video),validUntil:(frame,now)=>frame.validUntilNs(String(now),view.proof,latencyProfile(session.bootstrap?.latency_profile).video)}):null;
const Decoder=session.bootstrap?.media_codec==='annexb_intra_h264_16m_v1'?AvcPacketDecoder:
  session.bootstrap?.rgb_decoder_policy==='off_main_rgba_v1'?WorkerRgbPacketDecoder:RgbPacketDecoder;
if(session.bootstrap?.avc_upload_policy!==undefined&&Decoder!==AvcPacketDecoder)throw Error('AVC upload policy requires AVC');
const observeDecodedFrame=decoded=>{decoded.frame.noteReceipt(nsNow());detailCapture?.offer(decoded);};
const decoder=new Decoder(session.expected,decoded=>{
  // The decoder retains ownership if accepting the frame throws.
  if(Decoder!==AvcPacketDecoder)observeDecodedFrame(decoded);
  view.accept(decoded);mediaAttempts=0;frames++;if(history.length<4096)history.push({...decoded.receipt,receivedNs:nsNow(),generation:controlGeneration});else frameHistoryDropped++;
},error=>{if(errors.length<128)errors.push(error);void recoverMedia('decode_failed');},Decoder===AvcPacketDecoder?
  {uploadPolicy:session.bootstrap?.avc_upload_policy??'direct_video_frame_v1',onDecodedVideoFrame:observeDecodedFrame}:undefined);

function recoverMedia(reason){
  if(closed||mediaFaulted||sessionTransition)return Promise.resolve(false);
  if(mediaRecovery)return mediaRecovery;
  const generation=controlGeneration;
  // No surviving grant or displayed selection may cross decoder recovery.
  retireFrameTransport();detailCapture?.retire();decoder.close();view.disconnect();disarm();mediaEvent('retire',{reason,frames});
  mediaRecovery=(async()=>{
    const deadline=performance.now()+1000;
    while(!closed&&!decoder.idle&&performance.now()<deadline)await new Promise(r=>setTimeout(r,10));
    if(closed||generation!==controlGeneration)return false;
    if(!decoder.idle||mediaAttempts>=3){mediaFaulted=true;mediaEvent('recovery_blocked',{idle:decoder.idle,attempts:mediaAttempts});return false;}
    const delayMs=100*2**mediaAttempts++;
    await new Promise(r=>setTimeout(r,delayMs));
    if(closed||generation!==controlGeneration)return false;
    if(!decoder.reopen()){mediaFaulted=true;mediaEvent('recovery_blocked',{idle:decoder.idle,attempts:mediaAttempts});return false;}
    etag=null;mediaReopens++;mediaEvent('reopen',{delayMs,frames});return true;
  })().finally(()=>{mediaRecovery=null;});
  return mediaRecovery;
}

async function adoptSession(next){
  if(sessionTransition)return false;
  const nextEpoch=compatibleSession(next,session),oldEpoch=sessionIdentity(session);
  if(nextEpoch===oldEpoch)return false;
  if(!nextEpoch||retiredEpochs.has(nextEpoch)||retiredEpochs.size>=1024)throw Error('Retired or exhausted control session');
  const previous=controlOwner,previousSession=session,generation=controlGeneration;
  transitionStop=transitionStop||previous?.client.snapshot().stopped===true||lastInput?.b===true||next.bootstrap.stop_latched===true;
  detailCapture?.retire();
  retireFrameTransport();sessionTransition=true;controlGeneration++;
  disarm();view.disconnect();view.proof=null;decoder.close();etag=null;pendingCalibration=null;
  const before=previous?.close();
  if(previous){
    if(retiredControls.length<4)retiredControls.push({owner:previous,session:previousSession,before,generation,retiredNs:nsNow()});
    else retiredEvidenceDropped++;
  }
  retiredEpochs.add(oldEpoch);controlOwner=null;control=null;http=null;
  sessionEvent('retire',{oldEpoch,newEpoch:nextEpoch});
  try{
    if(mediaRecovery)await mediaRecovery;
    const deadline=performance.now()+1000;
    while(!closed&&!decoder.idle&&performance.now()<deadline)await new Promise(r=>setTimeout(r,10));
    if(closed)return false;
    if(!decoder.idle)throw Error('Retired decoder did not quiesce');
    session=next;mediaFaulted=false;mediaAttempts=0;
    installControl(transitionStop);
    if(!decoder.reopen())throw Error('Retired decoder could not reopen');
    sessionEvent('adopt',{session:nextEpoch,inheritedLocalStop:transitionStop});
    return true;
  }catch(error){
    mediaFaulted=true;control?.close();http?.close();view.disconnect();view.setLabel('Fault');
    sessionEvent('blocked',{error:String(error)});throw error;
  }finally{sessionTransition=false;transitionStop=false;}
}

async function sessions(){
  while(!closed){
    const generation=controlGeneration;
    try{
      if(session.bootstrap?.browser_resume===true&&!operatorVisible()){
        if(!operatorPaused){
          operatorPaused=true;
          if(control?.snapshot().stopped)sessionStorage.setItem('feather-resume-stop','1');
          retireFrameTransport();view.disconnect();view.proof=null;disarm('operator_hidden');controlOwner?.close();
        }
        await new Promise(r=>setTimeout(r,200));continue;
      }
      const next=await fetchSession();
      if(generation===controlGeneration&&!sessionTransition){
        if(session.bootstrap?.browser_resume===true&&(operatorPaused||next.client_bundle!==session.client_bundle)){
          if(control?.snapshot().stopped)sessionStorage.setItem('feather-resume-stop','1');
          location.reload();return;
        }
        const changed=compatibleSession(next,session)!==sessionIdentity(session);
        if(rejoinAfterClockLoss&&!recoveringPreview){
          recoveringPreview=true;
          rejoinAfterClockLoss=false;
          transitionStop=control?.snapshot().stopped===true;
          retireFrameTransport();view.proof=null;disarm('preview link lost');controlOwner?.close();
          renewPreviewDocument();
          sessionEvent('preview_rejoin_requested');
        }
        if(recoveringPreview){
          // The old owner sees an idle lease, brakes, and builds a disarmed
          // session for this new document identifier. We never reuse a grant.
          const claimed=await claimOperator(next);
          if(changed&&claimed&&await adoptSession(next)){
            clockReadLostAt=null;recoveringPreview=false;
            sessionEvent('preview_rejoined_disarmed');
          }
          await new Promise(r=>setTimeout(r,200));continue;
        }
        if(session.bootstrap?.browser_resume===true&&!changed&&http?.snapshot().ordinaryTransport?.failed){
          if(control?.snapshot().stopped)sessionStorage.setItem('feather-resume-stop','1');
          // A new document forces the owner to retire the old control context.
          location.reload();return;
        }
        if(changed&&(next.bootstrap?.browser_resume!==true||await claimOperator(next)))await adoptSession(next);
      }
    }catch(error){
      if(generation===controlGeneration&&!sessionTransition&&!recoveringPreview&&!missedPreviewRead(error)){
        disarm();view.disconnect();sessionEvent('unavailable',{error:String(error)});
      }
    }
    await new Promise(r=>setTimeout(r,200));
  }
}

function presentation(draw){
  if(!control||sessionTransition)return;
  const now=BigInt(nsNow()),frame=view.selection.current(String(now),view.proof,latencyProfile(session.bootstrap?.latency_profile).video);
  if(!frame||!drawMatchesFrame(draw,frame)){control.setPresentation(null);shown=null;shownFrame=null;return;}
  displayFaulted=false;
  shown={reference:frame.capture().reference,presented_ns:now,valid_until_ns:frame.validUntilNs(String(now),view.proof,latencyProfile(session.bootstrap?.latency_profile).video)};
  shownFrame=frame;
  shownGripTransform=null;
  if(session.bootstrap.wrist_position_policy==='registered-stereo-v1'){
    try{shownGripTransform=view.captureGripTransform();}catch{}
  }
  control.setPresentation(shown,frame,now,view.proof);
}
function acceptSample(input){
  if(sessionTransition||control?.snapshot().closed){if(input.b)transitionStop=true;lastInput=structuredClone(input);lastX=input.x===true;return null;}
  if(!control)throw Error('View-only session');
  controlOwner?.checkAvailability(input.source_ns);
  let registered={};
  if(shown&&shownGripTransform&&session.bootstrap.wrist_position_policy==='registered-stereo-v1'){
    const granted=control.snapshot().granted;
    try{registered=view.registeredGrips(input,session.bootstrap.attachment,shownGripTransform,
      {left:granted.includes('left'),right:granted.includes('right')});}catch{}
  }
  control.sample(input,registered);
  const source=input.source_ns;
  const freshX=input.x&&!lastX;
  if(freshX&&input.head&&input.focus){
    view.recenter(input.head);
    const rotationBx=view.frame?.capture().base_world?view.controlRotation():calibrationRotation(input.head,session.bootstrap.rotation_bx);
    const revision=control.requestRecenter(source,{rotationBx});
    if(revision!==null)sessionEvent('recenter',{source_ns:String(source),alignment_revision:revision});
  }
  lastX=input.x===true;
  if(pendingCalibration&&(control.calibrated||control.snapshot().stamp.calibration_revision>pendingCalibration.revision||
      source>=pendingCalibration.deadline)){
    pendingCalibration=null;
  }
  // First session alignment follows deliberate Enable, not an X gesture.
  // X thereafter only affects display alignment and future grab bases.
  const state=control.snapshot(),enabled=state.enabled;
  if(!control.calibrated&&!pendingCalibration&&input.head&&input.focus&&
      !input.controllers.left.grip&&!input.controllers.right.grip&&
      !state.stopped&&(session.bootstrap.requires_enable===true?enabled:freshX)&&
      (session.bootstrap.initial_alignment_policy!=='enable_reserved_revision_exact500ms_v1'||control.initialCalibrationReady())){
    if(session.bootstrap.requires_enable===true)view.recenter(input.head);
    const rotationBx=view.frame?.capture().base_world?view.controlRotation():calibrationRotation(input.head,session.bootstrap.rotation_bx);
    const id=control.requestCalibrate(source,{rotationBx});
    if(id)pendingCalibration={id,revision:control.snapshot().stamp.calibration_revision,deadline:control.pendingCalibrationDeadline(id)};
  }
  for(const side of ['left','right']){
    const hand=input.controllers[side];
    if(hand.grip&&!lastInput?.controllers[side].grip)selections.set(side,source+500_000_000n);
    if(!hand.grip||!hand.tracked||!input.focus){selections.delete(side);continue;}
    if(!shown||shownFrame!==view.frame||!hand.pose||source>=(selections.get(side)??0n)||control.grabPending(side)||control.authority(side,source))continue;
    const attachment=session.bootstrap.wrist_position_policy==='registered-stereo-v1'
      ?tipAttachment(hand,side,session.bootstrap.attachment):session.bootstrap.attachment;
    const point=view.sourceGrip(hand.pose,attachment);
    if(directWristProximity(view.frame.capture(),side,point)){
      const options=view.frame.capture().base_world?{rotationBx:view.controlRotation()}:{};
      control.requestDirectGrab(side,shown,point,source,options);
    }
  }
  lastInput=structuredClone(input);
  return control.snapshot();
}

function missedPreviewReadRecoveryDue(now){
  return previewReadRecovery()&&clockReadLostAt!==null&&now-clockReadLostAt>=PREVIEW_REJOIN_AFTER_NS;
}

async function clock() {
  while(!closed) {
    const generation=controlGeneration,active=session;
    if(!sessionTransition&&!operatorInactive())try {
      const sent=nsNow(),response=await readOperatorResponse(()=>fetch('/clock?sent='+sent,
        {headers:active.viewOnly?clientHeaders:controlHeaders(active.bootstrap.stamp.session_epoch),cache:'no-store',signal:AbortSignal.timeout(1000)}));
      if(!response.ok)throw Error('Clock exchange refused');
      const exchange=await readOperatorResponse(()=>response.json()),received=nsNow();
      if(generation===controlGeneration&&!sessionTransition){
        if(exchange.localSent!==sent)throw Error('Clock exchange identity');
        const proof=new ClockProof({...exchange,localReceived:received}).refine(view.proof);
        if(control)await confirmClock(exchange,received,active.bootstrap.clock_epoch,nsNow,{sessionEpoch:active.bootstrap.stamp.session_epoch,latencyProfileName:active.bootstrap.latency_profile});
        if(generation===controlGeneration&&!sessionTransition){
          if(missedPreviewReadRecoveryDue(BigInt(nsNow())))rejoinAfterClockLoss=true;
          clockReadLostAt=null;
          view.proof=proof;
          clockHistory.push({...exchange,localReceived:received,generation});
        }
      }
    }catch(error){
      const clockNow=BigInt(nsNow()),proof=view.proof;
      if(generation===controlGeneration&&!sessionTransition&&!recoveringPreview&&missedPreviewRead(error)){
        clockReadLostAt??=clockNow;
        if(missedPreviewReadRecoveryDue(clockNow))rejoinAfterClockLoss=true;
      }
      const originalStillCurrent=proof&&clockNow>=proof.established&&clockNow<=proof.expires;
      if(generation===controlGeneration&&!sessionTransition&&!(missedPreviewRead(error)&&originalStillCurrent)){
        view.proof=null;disarm('clock unavailable');
      }
    }
    await new Promise(resolve=>setTimeout(resolve,latencyProfile(session.bootstrap?.latency_profile).clockIdleMs));
  }
}
const frameRequestHistory=[];let frameRequestDropped=0,frameRequestDrained=0;
function recordFrameRequest(row){if(frameRequestHistory.length<4096)frameRequestHistory.push(row);else frameRequestDropped++;}
async function pushPixels(){
  let serial=0,streamSerial=0;
  while(!closed){
    if(sessionTransition||decoder.closed||operatorInactive()){
      if(decoder.closed&&!sessionTransition)await recoverMedia('decoder_closed');
      await new Promise(r=>setTimeout(r,16));continue;
    }
    const generation=controlGeneration,abort=new AbortController(),started=nsNow(),streamId=++streamSerial;
    let retired=false,idleTimer=null;
    const sameGeneration=()=>!closed&&!sessionTransition&&generation===controlGeneration;
    const current=()=>sameGeneration()&&!retired&&!decoder.closed&&!abort.signal.aborted;
    const deadline=()=>{clearTimeout(idleTimer);idleTimer=setTimeout(()=>abort.abort(),1000);};
    retireFrameTransport=()=>{retired=true;abort.abort();};deadline();
    try{
      const response=await fetch('/frame-stream',{headers:controlHeaders(session.bootstrap.stamp.session_epoch),cache:'no-store',signal:abort.signal});
      const responseNs=nsNow();
      if(!response.ok||response.headers.get('Content-Type')!=='application/x-teleop-frame-stream')throw Error('Original frame stream refused');
      await consumeFrameStream(response.body,packet=>{
        if(!current())return;
        deadline();const now=nsNow();decoder.offer(packet);
        recordFrameRequest({request_id:++serial,stream_request_id:streamId,generation,started_ns:started,response_ns:responseNs,
          body_ns:now,offered_ns:now,finished_ns:now,status:200,bytes:packet.length,
          transport:'latest-packet-push-v1',network_request:false,generation_current:true});
      },{current});
      if(current())throw Error('Original frame stream ended');
    }catch(error){if(sameGeneration()&&!retired){mediaEvent('stream_failed',{error:String(error)});view.disconnect();disarm();}}
    finally{clearTimeout(idleTimer);abort.abort();retireFrameTransport=()=>{};}
    if(!closed)await new Promise(r=>setTimeout(r,100));
  }
}

async function pixels() {
  if(session.bootstrap?.frame_transport_policy==='latest-packet-push-v1')return pushPixels();
  if(!closed&&session.bootstrap?.frame_poll_policy==='distinct_frame_long_poll40_lookahead1_v1')return lookaheadPixels();
  let requestSerial=0;
  while(!closed) {
    const generation=controlGeneration;let distinctPacketOffered=false;
    if(sessionTransition||operatorInactive()){await new Promise(r=>setTimeout(r,100));continue;}
    if(decoder.closed){await recoverMedia('decoder_closed');await new Promise(r=>setTimeout(r,16));continue;}
    const cycleIdle=session.bootstrap?.frame_poll_policy==='distinct_frame_long_poll40_idle_cycle16_v1';
    const request={request_id:++requestSerial,generation,started_ns:nsNow(),request_etag:etag,
      wait_ms:['distinct_frame_long_poll40_v1','distinct_frame_long_poll40_idle_cycle16_v1'].includes(session.bootstrap?.frame_poll_policy)?40:0};
    try {
      const headers=etag?{'If-None-Match':etag}:{};
      if(request.wait_ms===40)headers['X-Teleop-Frame-Wait-Ms']='40';
      const response=await readOperatorResponse(()=>fetch('/frame',{headers,cache:'no-store',signal:AbortSignal.timeout(1000)}));
      request.response_ns=nsNow();request.status=response.status;request.response_etag=response.headers.get('ETag');
      if(response.status===200){
        const body=new Uint8Array(await readOperatorResponse(()=>response.arrayBuffer()));request.body_ns=nsNow();request.bytes=body.length;
        if(generation===controlGeneration&&!sessionTransition){
          const nextEtag=response.headers.get('ETag');
          // The owned gateway's ETag is the exact packet SHA, not freshness or
          // decoded acceptance. Only distinct successful offers skip idle time.
          const distinct=typeof nextEtag==='string'&&/^[0-9a-f]{64}$/.test(nextEtag)&&nextEtag!==etag;
          etag=nextEtag;decoder.offer(body);request.offered_ns=nsNow();
          distinctPacketOffered=['distinct_packet_no_idle_v1','distinct_frame_long_poll40_v1','distinct_frame_long_poll40_idle_cycle16_v1'].includes(session.bootstrap?.frame_poll_policy)&&distinct;
        }
      }else if(![204,304].includes(response.status))throw Error('Frame delivery failed');
    }catch(error){
      request.failed=true;
      if(generation===controlGeneration&&!sessionTransition&&!missedPreviewRead(error)){
        view.disconnect();disarm('frame unavailable');
      }
    }
    finally{request.finished_ns=nsNow();request.generation_current=generation===controlGeneration&&!sessionTransition;recordFrameRequest(request);}
    let retryDelay=16;
    // Only this explicit policy credits original local request time. A fast
    // matching304 still has a16ms cycle floor; errors/fences keep full backoff.
    if(cycleIdle&&!request.failed&&request.status===304&&request.generation_current&&
        typeof request.request_etag==='string'&&/^[0-9a-f]{64}$/.test(request.request_etag)&&
        request.response_etag===request.request_etag&&
        [request.started_ns,request.response_ns,request.finished_ns].every(
          value=>typeof value==='string'&&/^(0|[1-9][0-9]{0,18})$/.test(value))){
      const start=BigInt(request.started_ns),response=BigInt(request.response_ns),finish=BigInt(request.finished_ns);
      if(start<=response&&response<=finish){
        const remaining=16000000n-(finish-start);
        retryDelay=remaining>0n?Number((remaining+999999n)/1000000n):0;
      }
    }
    if(!distinctPacketOffered&&retryDelay>0)await new Promise(resolve=>setTimeout(resolve,retryDelay));
  }
}
// One lookahead overlaps transport only. Packets are consumed in request order;
// header identity never grants a decoded frame, freshness or control authority.
async function lookaheadPixels(){
  let requestSerial=0,pending=null,transportEpoch=0;
  const active=new Set();
  const retire=()=>{transportEpoch++;for(const ticket of active)ticket.abort.abort();};
  retireFrameTransport=retire;
  const current=ticket=>ticket.generation===controlGeneration&&!sessionTransition&&ticket.epoch===transportEpoch;
  function readBody(ticket,response){
    if(ticket.bodyResult)return ticket.bodyResult;
    ticket.bodyResult=(async()=>{
      try{
        const body=new Uint8Array(await response.arrayBuffer());
        ticket.request.body_ns=nsNow();ticket.request.bytes=body.length;
        return {body};
      }catch(error){return {error};}
    })();
    return ticket.bodyResult;
  }
  function begin(requestEtag,generation,eagerBody=false){
    const abort=new AbortController();
    const request={request_id:++requestSerial,generation,started_ns:nsNow(),request_etag:requestEtag,wait_ms:40};
    const ticket={request,generation,epoch:transportEpoch,abort,result:null,bodyResult:null};active.add(ticket);
    ticket.result=(async()=>{
      try{
        const headers={'X-Teleop-Frame-Wait-Ms':'40'};
        if(requestEtag)headers['If-None-Match']=requestEtag;
        const response=await fetch('/frame',{headers,cache:'no-store',signal:AbortSignal.any([abort.signal,AbortSignal.timeout(1000)])});
        request.response_ns=nsNow();request.status=response.status;request.response_etag=response.headers.get('ETag');
        // Consume the single reserved body while the current packet completes.
        // Ordered offers and the original generation fences remain below.
        if(eagerBody&&response.status===200&&current(ticket)&&!closed&&!decoder.closed)void readBody(ticket,response);
        return {response};
      }catch(error){return {error};}
    })();
    return ticket;
  }
  function finish(ticket){
    ticket.request.finished_ns=nsNow();ticket.request.generation_current=current(ticket);active.delete(ticket);
    ticket.bodyResult=null; // Release owned response bytes after offer or drain.
    recordFrameRequest(ticket.request);
  }
  async function discard(ticket){
    if(!ticket)return;
    ticket.abort.abort();ticket.request.aborted=true;ticket.request.discarded=true;
    const {response,error}=await ticket.result;
    if(error)ticket.request.failed=true;
    try{await response?.body?.cancel();}catch{}
    if(ticket.bodyResult)await ticket.bodyResult;
    finish(ticket);
  }
  try{
    while(!closed){
      if(sessionTransition||decoder.closed||operatorInactive()){
        await discard(pending);pending=null;
        if(decoder.closed&&!sessionTransition)await recoverMedia('decoder_closed');
        await new Promise(r=>setTimeout(r,16));continue;
      }
      const ticket=pending??begin(etag,controlGeneration);pending=null;
      const {request,generation}=ticket;let next=null,offered=false;
      try{
        const {response,error}=await ticket.result;if(error)throw error;
        if(response.status===200){
          const tag=request.response_etag;
          const distinct=typeof tag==='string'&&/^[0-9a-f]{64}$/.test(tag)&&tag!==request.request_etag;
          // Reserve at most one future response, before awaiting this body.
          if(distinct&&current(ticket)&&!closed&&!decoder.closed)next=begin(tag,generation,true);
          const {body,error:bodyError}=await readBody(ticket,response);if(bodyError)throw bodyError;
          if(current(ticket)&&!closed&&!decoder.closed){
            etag=tag;decoder.offer(body);request.offered_ns=nsNow();offered=distinct;
          }
        }else if(![204,304].includes(response.status))throw Error('Frame delivery failed');
      }catch{
        request.failed=true;if(current(ticket)){view.disconnect();disarm();}
      }finally{finish(ticket);}
      if(offered&&current(ticket)&&!closed&&!decoder.closed){pending=next;continue;}
      await discard(next);
      let retryDelay=16;
      if(!request.failed&&request.status===304&&request.generation_current&&
          typeof request.request_etag==='string'&&/^[0-9a-f]{64}$/.test(request.request_etag)&&
          request.response_etag===request.request_etag&&
          [request.started_ns,request.response_ns,request.finished_ns].every(
            value=>typeof value==='string'&&/^(0|[1-9][0-9]{0,18})$/.test(value))){
        const start=BigInt(request.started_ns),response=BigInt(request.response_ns),finish=BigInt(request.finished_ns);
        if(start<=response&&response<=finish){
          const remaining=16000000n-(finish-start);
          retryDelay=remaining>0n?Number((remaining+999999n)/1000000n):0;
        }
      }
      if(retryDelay>0)await new Promise(resolve=>setTimeout(resolve,retryDelay));
    }
  }finally{await discard(pending);retireFrameTransport=()=>{};}
}
void clock();void pixels();void sessions();
view.renderer.setAnimationLoop((_time,xrFrame)=>{
  if(xrFrame&&!immersive)return;
  let draw=null,statusFailed=false;
  const failStatus=(where,error)=>{statusFailed=true;if(errors.length<128)errors.push(where+': '+String(error));
    control?.setPresentation(null);shown=null;shownFrame=null;};
  if(control){
    controlOwner?.checkAvailability(BigInt(nsNow()));
    try{
    const now=BigInt(nsNow()),label=control.status(now,view.proof),state=control.snapshot();let hint=null;
    const owner=control.ownerState(now,view.proof),recovery=control.recoveryHint(now,view.proof,lastInput?.y===true),alignment=control.initialCalibrationHint(now);
    if(session.bootstrap.fault_restart_y===true&&(label==='Fault'||
        (owner?.phase==='supported_hold'&&owner.reason.startsWith('collision_'))))
      hint='Hold Y 3s to restart the sim';
    else if(state.stopped&&['Stopped','Stopping','Disconnected'].includes(label)&&session.bootstrap.feedback_schema==='operator-feedback-v3')
      hint=resetHint(label==='Disconnected'?null:control.resetBlockers(now,view.proof),now);
    else if(state.stopped&&label==='Stopped')
      hint='Y cannot clear Stop. Release B/grips\nCenter sticks; hold B 2s, release to reset';
    else if(state.stopped&&label==='Stopping')
      hint='Stop: waiting for rest; Y cannot resume\nRelease B and grips; center sticks';
    else if(alignment&&label!=='Fault')hint=alignment;
    else if(['park_endpoint_floor_blocked','park_floor_height_unavailable','park_hand_surface_contact'].includes(owner?.reason)&&state.enabled&&label!=='Fault')
      hint='Park blocked: floor clearance\nCheck robot pose before retry';
    else if(owner?.reason==='park_torso_too_low'&&state.enabled&&label!=='Fault')
      hint='Park blocked: torso too low\nRaise torso; release Y and retry';
    else if(recovery)hint=recovery;
    else if(owner?.reason==='collision_recovery_held_y'&&state.enabled)
      hint=session.bootstrap.collision_recovery_policy==='held_y_grab_simulation_v2'?
        'RECOVERY: collisions NOT enforced\nRelease Y when clear to resume':
        'RECOVERY: collisions NOT enforced\nKeep Y held; release to Hold';
    else if(session.bootstrap.requires_enable===true&&!state.enabled&&!state.stopped&&['Disabled','Parked','Holding'].includes(label)&&
        (!['operator-feedback-v2','operator-feedback-v3'].includes(session.bootstrap.feedback_schema)||owner?.operator_enabled===false))
      hint=lastInput?.y===true?'Release Y, then press to enable':control.enableReady(now,view.proof)?'Press Y to enable':'Waiting for controllers and video';
    if(!hint&&session.bootstrap.body_controls==='direct-stick-robot-relative-v1'&&state.enabled&&control.calibrated&&!state.stopped&&['Ready','Active','Holding'].includes(label))
      hint='Center sticks; left drive, right lift';
    if(session.bootstrap.image_detail)hint='Image test; controls disabled';
    const display=controlTransportStatus(http.snapshot(),label,hint);
    view.setEnableHint(display.hint);if(view.label!==display.label)view.setLabel(display.label);
    }catch(error){failStatus('status presentation',error);}
  }
  const safeInteraction=()=>{
    try{if(statusFailed)view.setInteraction(null);else updateInteraction();}
    catch(error){failStatus('status interaction',error);
      try{view.setInteraction(null);}catch(fallbackError){if(errors.length<128)errors.push('interaction fallback: '+String(fallbackError));}}
  };
  if(xrFrame&&immersive) {
    let acquired=null;
    if(control||sessionTransition){
      try{acquired=acquireXR(xrFrame,immersive,view.renderer.xr.getReferenceSpace(),BigInt(nsNow()));acceptSample(acquired);}
      catch(error){if(errors.length<128)errors.push(String(error));disarm();}
    }
    // Pose queries for drawing must not run ahead of independently readable
    // B/buttons. Acquisition already reports bad tracking as original loss.
    if(acquired?.head===null){view.disconnect();disarm('viewer pose unavailable');view.renderTrackingUnavailable?.();return;}
    let head=null;
    try{head=xrFrame.getViewerPose(view.renderer.xr.getReferenceSpace());}
    catch{view.disconnect();disarm('viewer pose unavailable');view.renderTrackingUnavailable?.();return;}
    if(!head||head.emulatedPosition||immersive.visibilityState!=='visible'){
      view.disconnect();disarm('viewer tracking unavailable');view.renderTrackingUnavailable?.();return;
    }
    if(initialXr&&head.views.length===2) {
      const [l,r]=head.views.map(v=>v.transform.position),ipd=Math.hypot(r.x-l.x,r.y-l.y,r.z-l.z);
      const m=Array.from(head.transform.matrix),rows=Array.from({length:16},(_,i)=>m[(i%4)*4+Math.floor(i/4)]);
      view.beginView(rows,ipd);initialXr=false;
    }
    safeInteraction();
    try{draw=view.renderXR(nsNow(),head);}catch{displayUnavailable('render_failed');}
  } else {
    safeInteraction();
    try{draw=view.renderDesktop({width:innerWidth,height:innerHeight,translation:lastInput?.head?.position??[0,0,0],orientation:lastInput?.head?.orientation??null,nowNs:nsNow(),samplingPolicy:session.bootstrap?.desktop_sampling_policy??'source2x_v1'});}catch{displayUnavailable('render_failed');}
  }
  if(draw?.reason==='drawing_buffer_unavailable')displayUnavailable(draw.reason);
  if(!statusFailed)presentation(draw);
});
function updateInteraction(){
  const now=BigInt(nsNow()),eligible={},engaged={},goals={};
  const controllerMarkers=session.bootstrap?.wrist_position_policy==='registered-stereo-v1';
  const granted=new Set(control?.snapshot().granted);
  if(control)for(const side of ['left','right']){
    eligible[side]=(['Ready','Active'].includes(control.status(now,view.proof))||control.recoverySelectionReady(now))&&control.selectionReady(side,now);
    engaged[side]=granted.has(side);
    if(engaged[side]&&!controllerMarkers)goals[side]=control.goal(side,now)?.position??null;
  }
  view.setInteraction(lastInput,{eligible,engaged,goals,controllerMarkers,
    attachment:session.bootstrap?.attachment??[0,0,0]});
}
const button=document.querySelector('#vr');
if(navigator.xr&&await navigator.xr.isSessionSupported('immersive-vr'))button.hidden=false;
button.addEventListener('click',async()=>{
  if(closed||enteringXR||immersive)return;
  enteringXR=true;button.disabled=true;
  let requested=null,referenceSpace=null,ended=false;
  const onReset=()=>{
    if(immersive!==requested||closed)return;
    initialXr=true;pendingCalibration=null;view.disconnect();disarm();sessionEvent('xr_reference_reset');
  };
  try{
    requested=await navigator.xr.requestSession('immersive-vr',{requiredFeatures:['local-floor']});
    requested.addEventListener('end',()=>{
      ended=true;referenceSpace?.removeEventListener('reset',onReset);
      if(immersive!==requested)return;
      immersive=null;
      if(closed)return;
      button.disabled=enteringXR;initialXr=true;view.disconnect();disarm();
    },{once:true});
    if(closed)return;
    view.renderer.xr.setReferenceSpaceType('local-floor');
    await view.renderer.xr.setSession(requested);
    if(ended||closed)return;
    referenceSpace=view.renderer.xr.getReferenceSpace();
    if(!referenceSpace)throw Error('XR reference space unavailable');
    referenceSpace.addEventListener('reset',onReset);
    initialXr=true;immersive=requested;button.textContent='Enter VR';
  }catch(error){
    if(errors.length<128)errors.push('XR entry: '+String(error));
    if(!closed&&!ended){
      button.textContent='Retry Enter VR';view.disconnect();disarm('xr_entry_failed');
    }
  }finally{
    if(requested&&!ended&&immersive!==requested)try{await requested.end();}
    catch(error){if(errors.length<128)errors.push('XR entry cleanup: '+String(error));}
    enteringXR=false;button.disabled=immersive!==null;
  }
});
addEventListener('pagehide',()=>{retireFrameTransport();detailCapture?.retire();closed=true;control?.close();http?.close();decoder.close();view.close();});
window.teleopCamera={get imageDetail(){return detailCapture?.snapshot()??null;},imageDetailSample:id=>detailCapture.sample(id),get frames(){return frames;},get history(){return structuredClone(history);},
  drainFrameHistory(limit=256){if(!Number.isSafeInteger(limit)||limit<1||limit>4096)throw Error('Bounded frame diagnostic drain required');const start=frameHistoryDrained,rows=history.splice(0,limit);frameHistoryDrained+=rows.length;return {start,end:frameHistoryDrained,dropped:frameHistoryDropped,rows};},
  drainFrameRequestHistory(limit=256){if(!Number.isSafeInteger(limit)||limit<1||limit>4096)throw Error('Bounded request diagnostic drain required');const start=frameRequestDrained,rows=frameRequestHistory.splice(0,limit);frameRequestDrained+=rows.length;return {start,end:frameRequestDrained,dropped:frameRequestDropped,rows};},
  get errors(){return errors.slice();},get shown(){return shown?structuredClone(shown):null;},
  get clocks(){return {exchanges:clockHistory.snapshot(),dropped:clockHistory.dropped};},
  drainClockHistory(limit=256){return clockHistory.drain(limit);},
  drainSessionEvents(limit=64){return sessionEvents.drain(limit);},
  get media(){return {attempts:mediaAttempts,reopens:mediaReopens,faulted:mediaFaulted,recovering:mediaRecovery!==null,duplicates:decoder.duplicates,events:structuredClone(mediaEvents),eventsDropped:mediaEventsDropped};},
  get control(){return control;},get http(){return http;},
  get session(){return structuredClone(session);},
  get sessions(){return {generation:controlGeneration,transition:sessionTransition,events:sessionEvents.snapshot(),eventsDropped:sessionEvents.dropped,retiredEvidenceDropped,
    retired:retiredControls.map(x=>({session:structuredClone(x.session),before:x.before,generation:x.generation,retiredNs:x.retiredNs,control:x.owner.client.snapshot(),http:x.owner.http.snapshot(),httpHistory:structuredClone(x.owner.http.history),retirement:x.owner.http.retirement}))};},
  acceptSample,view,decoder,nsNow};
