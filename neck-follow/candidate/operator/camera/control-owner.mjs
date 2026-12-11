// One authenticated bootstrap owns its own callbacks, queues and local Stop.
import {ControlClient} from './control-client.mjs';
import {ControlHttp} from './control-http.mjs';
import {ClockProof} from './rgb-view.mjs';
import {CLIENT_BUNDLE,CLIENT_PROTOCOL} from './client-build.mjs';
import {latencyProfile} from './latency-profile.mjs';

export function sessionIdentity(session){
  if(!session||typeof session.viewOnly!=='boolean'||!session.expected||
      Object.keys(session.expected).sort().join(',')!=='model,mount,profile'||
      !Object.values(session.expected).every(x=>typeof x==='string'&&x.length>0)||
      session.client_bundle!==CLIENT_BUNDLE||session.client_protocol!==CLIENT_PROTOCOL)
    throw Error('Session build/schema mismatch');
  if(session.viewOnly)return null;
  latencyProfile(session.bootstrap?.latency_profile);
  const epoch=session.bootstrap?.stamp?.session_epoch;
  if(typeof epoch!=='string'||epoch.length<1||epoch.length>256||
      session.bootstrap.stamp.model_hash!==session.expected.model)
    throw Error('Explicit authenticated control bootstrap required');
  return epoch;
}

export function compatibleSession(next,previous){
  const identity=sessionIdentity(next);sessionIdentity(previous);
  if(next.viewOnly!==previous.viewOnly||
      ['model','mount','profile'].some(k=>next.expected[k]!==previous.expected[k]))
    throw Error('Fresh disarmed route required');
  if(!next.viewOnly){
    const a=next.bootstrap,b=previous.bootstrap;
    if(a.gripper_control!==b.gripper_control||a.translation_gain!==b.translation_gain||a.wrist_position_policy!==b.wrist_position_policy)throw Error('Fresh disarmed route required');
    if(a.latency_profile!==b.latency_profile||a.pending_body_bytes!==b.pending_body_bytes||a.intent_wire_policy!==b.intent_wire_policy||a.ack_return_policy!==b.ack_return_policy||a.ordinary_transport_policy!==b.ordinary_transport_policy||a.stream_startup_timeout_ms!==b.stream_startup_timeout_ms||a.frame_transport_policy!==b.frame_transport_policy||a.preview_read_recovery!==b.preview_read_recovery||a.collision_recovery_policy!==b.collision_recovery_policy)throw Error('Fresh disarmed route required');
    if((a.feedback_schema??'operator-feedback-v1')!==(b.feedback_schema??'operator-feedback-v1')||
        ['robot_id','participant_id','executor_participant_id','robot_clock_epoch'].some(k=>a[k]!==b[k])||
        ['config_hash','model_hash','scene_revision'].some(k=>a.stamp[k]!==b.stamp[k]))
      throw Error('Fresh disarmed route required');
  }
  return identity;
}

export function createControlOwner(session,{isCurrent,proof,onFailure,inheritStop=false,fetcher}={}){
  sessionIdentity(session);
  if(session.viewOnly)return null;
  if(typeof isCurrent!=='function'||typeof proof!=='function'||typeof onFailure!=='function'||typeof inheritStop!=='boolean')
    throw Error('Explicit control owner callbacks required');
  const transport=session.bootstrap.ordinary_transport_policy;
  if(transport!==undefined&&transport!=='ordered-websocket-v1')throw Error('Explicit ordinary transport policy');
  const recoverTransientPolls=session.bootstrap.browser_resume===true&&session.bootstrap.preview_read_recovery==='original_deadlines_v1';
  let client;
  const http=new ControlHttp({fetcher,recoverTransientPolls,latencyProfileName:session.bootstrap.latency_profile,pendingBodyBytes:session.bootstrap.pending_body_bytes,ackReturnPolicy:session.bootstrap.ack_return_policy,streamStartupTimeoutMs:session.bootstrap.stream_startup_timeout_ms??150,ordinaryLanes:1,streamFactory:transport===undefined?undefined:url=>new WebSocket(url,'teleop-control-v1'),intentWirePolicy:session.bootstrap.intent_wire_policy,intentWindowPolicy:session.bootstrap.intent_window_policy,sessionEpoch:session.bootstrap.stamp.session_epoch,
    onAck:(sender,bytes,received)=>isCurrent()?client.receiveAck(sender,bytes,received,proof()):false,
    onFeedback:(sender,bytes,received)=>isCurrent()?client.receiveFeedback(sender,bytes,received,proof()):false,
    onFailure:error=>{if(isCurrent())onFailure(error);}});
  client=new ControlClient(session.bootstrap,(data,priority)=>http.sendAction(data,priority),
    data=>http.sendIntent(data),data=>http.recordNumericalSample(data));
  if(inheritStop)client.inheritStop();
  return {client,http,session,checkAvailability(now){
    if(!isCurrent()||transport===undefined&&!recoverTransientPolls)return true;
    const state=client.snapshot(),accepted=state.feedback,p=proof();let fresh=false;
    if(accepted)try{
      const early=BigInt(accepted.early_ns),late=BigInt(accepted.late_ns),received=BigInt(accepted.received_ns);
      const bounds=p instanceof ClockProof&&p.epoch===session.bootstrap.robot_clock_epoch&&p.bounds(accepted.original_ns,String(now));
      fresh=Boolean(bounds&&now>=received&&now<=BigInt(accepted.proof_expires_ns)&&early>=0n&&late<=now&&
        now-early<=latencyProfile(session.bootstrap.latency_profile).status&&bounds[0]<=late&&bounds[1]>=early);
    }catch{}
    // Missing matching-revision feedback is distinct from an expired original.
    // A fresh Enable/calibration ACK can raise feedbackFloor while the prior
    // accepted original is still fresh; it grants no new feedback authority.
    if(state.enabled&&accepted&&(!fresh||['Disconnected','Fault'].includes(client.status(now,p)))){
      client.disconnect();onFailure(Error('Original feedback or clock unavailable'));return false;
    }
    return true;
  },start(){http.start();},close(){
    const before=client.snapshot();client.close();http.close();return before;
  }};
}


export function controlTransportStatus(snapshot,label,hint){
  return snapshot?.ordinaryTransport?.failed===true?
    {label:['Stopped','Stopping','Fault'].includes(label)?label:'Disconnected',hint:'Control link failed; restart operator session'}:{label,hint};
}
