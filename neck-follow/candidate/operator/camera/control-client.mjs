// Browser action/ACK authority core. Inputs are actual acquired samples;
// timers/network receipts never renew an old controller sample or frame.
import {encodeAction,decodeAck,encodeIntent,identity,decodeFeedback} from './control-wire.mjs';
import {GrabMapping,pose} from './controller-mapping.mjs';
import {ClockProof,CapturedStereo} from './rgb-view.mjs';
import {latencyProfile} from './latency-profile.mjs';
const NS=200000000n,KEYS=[['tracking','left'],['tracking','right'],['grip','left'],['grip','right'],['focus','global'],['neutral','global'],['b','global']];
const textKeys=['session_epoch','config_hash','model_hash'];
const stampKeys=[...textKeys,'grab_generation','stop_generation','scene_revision','calibration_revision'];
const nano=x=>{if(typeof x!=='bigint'||x<0n||x>(1n<<63n)-1n)throw Error('Original nanosecond integer required');return x;};
const integer=x=>{if(!Number.isSafeInteger(x)||x<0)throw Error('Safe counter required');return x;};
const sameRef=(a,b)=>a?.epoch===b?.epoch&&a?.frame_id===b?.frame_id&&a?.profile_hash===b?.profile_hash;
const freeze=(value,depth=0,seen=new WeakSet())=>{
  if(depth>12)throw Error('Control configuration depth');
  if(value&&typeof value==='object'&&!seen.has(value)){seen.add(value);for(const v of Object.values(value))freeze(v,depth+1,seen);Object.freeze(value);}return value;
};
const equalStamp=(a,b)=>stampKeys.every(k=>a[k]===b[k]);
const copyStamp=x=>Object.freeze(Object.fromEntries(stampKeys.map(k=>[k,textKeys.includes(k)?identity(x[k]):integer(x[k])])));
const stream=(kind,side)=>(kind==='release'?'grip':kind)+':'+side;

export class ControlClient {
  #latencyProfile;#stamp;#grabs;#states=new Map();#leases=new Map();#pending=new Map();#seq=new Map();#ackSeq=new Map();
  #grants=new Map();#urgent=new Map();#rev={left:0,right:0};#released={left:false,right:false};#poses={};#sample=-1n;
  #presentation=null;#frame=null;#frameProof=null;#presentAck=null;#closed=false;#stop=false;#bDelivered=-1;#bCritical=null;
  #feedback=null;#feedbackClock=null;#ownerClock=null;#feedbackFloor=0n;#rotationBx;#stateSent=new Map();#presentationSent=-1n;#heartbeat=0n;#recordNumericalSample=null;
  #initialAlignment=null;#initialCalibrationAttempt=null;#resetFloor=0n;#resetStopPending=null;#resetBPending=null;#resetOwnerAckFloor=0n;
  #localStopRevision=0;
  #headSent=-1n;#bodySent=-1n;#requiresEnable=false;#enabled=true;#alignmentRevision=0;#yReleaseRequired=false;
  constructor(bootstrap,sendAction,sendIntent,recordNumericalSample=null) {
    this.#latencyProfile=latencyProfile(bootstrap.latency_profile);
    for(const name of ['robot_id','participant_id','executor_participant_id','clock_epoch','robot_clock_epoch'])identity(bootstrap[name]);
    this.bootstrap=freeze(structuredClone(bootstrap));this.#stamp=copyStamp(bootstrap.stamp);
    if(bootstrap.feedback_schema!==undefined&&!['operator-feedback-v1','operator-feedback-v2','operator-feedback-v3'].includes(bootstrap.feedback_schema))
      throw Error('Explicit owner feedback schema required');
    if(bootstrap.collision_recovery_policy!==undefined&&(!['held_y_simulation_v1','held_y_grab_simulation_v2'].includes(bootstrap.collision_recovery_policy)||
        bootstrap.requires_enable!==true||!['operator-feedback-v2','operator-feedback-v3'].includes(bootstrap.feedback_schema)))throw Error('Explicit simulation recovery policy required');
    if(this.#stamp.grab_generation!==0||!Array.isArray(bootstrap.grab_generations)||bootstrap.grab_generations.length!==2)throw Error('Global bootstrap required');
    this.#grabs=bootstrap.grab_generations.map(integer);
    // Validate/freeze the mapping configuration before any action can leave.
    const zero={position:[0,0,0],orientation:[0,0,0,1]};
    new GrabMapping(zero,zero,bootstrap.rotation_bx,{attachment:bootstrap.attachment??[0,0,0],translationGain:bootstrap.translation_gain??2});
    this.#rotationBx=this.bootstrap.rotation_bx;
    if(bootstrap.input_authority_policy!==undefined&&bootstrap.input_authority_policy!=='acquired_input_frame_witness_v1')throw Error('Explicit streaming input authority policy required');
    if(bootstrap.presentation_publication_policy!==undefined&&!['changed_frame_immediate_v2','latest_presented_with_genuine_input_v1'].includes(bootstrap.presentation_publication_policy))throw Error('Explicit presentation publication policy required');
    if(bootstrap.state_witness_policy!==undefined&&(bootstrap.state_witness_policy!=='pose_true_edge_generations_v2'||
      bootstrap.input_authority_policy!=='acquired_input_frame_witness_v1'))throw Error('Explicit pose/state witness policy required');
    if(bootstrap.state_heartbeat_ns!==undefined){
      if(typeof bootstrap.state_heartbeat_ns!=='string'||!/^\d{1,9}$/.test(bootstrap.state_heartbeat_ns))throw Error('Declared state heartbeat');
      this.#heartbeat=BigInt(bootstrap.state_heartbeat_ns);
      if(this.#heartbeat>50_000_000n)throw Error('State heartbeat exceeds qualified50ms maximum');
    }
    if(typeof sendAction!=='function'||typeof sendIntent!=='function')throw Error('Bounded send callbacks required');
    if(bootstrap.pending_body_bytes!==undefined&&(bootstrap.pending_body_bytes!==131072||
        bootstrap.ordinary_transport_policy!=='ordered-websocket-v1'||bootstrap.frame_transport_policy!=='latest-packet-push-v1'))
      throw Error('Explicit cloud pending body budget required');
    if(bootstrap.intent_wire_policy!==undefined&&(bootstrap.intent_wire_policy!=='compact_original_history_v1'||
        bootstrap.intent_window_policy!=='original_browser_intent_window_v1'||bootstrap.ordinary_transport_policy!=='ordered-websocket-v1'||
        bootstrap.frame_transport_policy!=='latest-packet-push-v1'))throw Error('Explicit cloud compact intent wire policy required');
    if(bootstrap.numerical_history_policy!==undefined){
      if(bootstrap.numerical_history_policy!=='acquired_grab_pose_samples_v2'||
        bootstrap.intent_window_policy!=='original_browser_intent_window_v1'||typeof recordNumericalSample!=='function')
        throw Error('Explicit original numerical history policy and callback required');
      this.#recordNumericalSample=recordNumericalSample;
    }
    this.sendAction=sendAction;this.sendIntent=sendIntent;
    this.counts={sent:0,intents:0,accepted:0,rejected:0,sendRejected:0,expired:0,localRejected:0};
    if(bootstrap.stop_latched!==undefined&&typeof bootstrap.stop_latched!=='boolean')throw Error('Explicit bootstrap Stop state');
    this.#stop=bootstrap.stop_latched===true;
    if(bootstrap.requires_enable!==undefined&&typeof bootstrap.requires_enable!=='boolean')throw Error('Explicit Enable workflow policy');
    this.#requiresEnable=bootstrap.requires_enable===true;this.#enabled=!this.#requiresEnable;
    if(bootstrap.initial_alignment_policy!==undefined&&(bootstrap.initial_alignment_policy!=='enable_reserved_revision_exact500ms_v1'||!this.#requiresEnable))throw Error('Explicit initial alignment policy required');
    if(bootstrap.body_controls!==undefined&&
        (!['l3-r3-robot-relative-v1','direct-stick-r3-robot-relative-v1','direct-stick-robot-relative-v1'].includes(bootstrap.body_controls)||!this.#requiresEnable))throw Error('Explicit approved body controls require Enable');
    if(bootstrap.gripper_control!==undefined&&(bootstrap.gripper_control!=='i2rt-linear-4310-trigger-v1'||!bootstrap.body_controls))
      throw Error('Explicit Linear 4310 control requires body control authority');
    if(bootstrap.wrist_position_policy!==undefined&&(bootstrap.wrist_position_policy!=='registered-stereo-v1'||!bootstrap.gripper_control))
      throw Error('Registered stereo tracking requires Linear 4310 control');
    this.calibrated=false;this.lastResetSerial=null;this.resuming=false;
  }
  inheritStop(){
    if(this.#closed||this.#sample>=0n||this.#pending.size||this.#grants.size)throw Error('Stop inheritance requires an unused client');
    this.#stop=true;this.#revoke();
  }
  channelStamp(side){if(!['left','right'].includes(side))throw Error('Arm required');return Object.freeze({...this.#stamp,grab_generation:this.#grabs[side==='left'?0:1]});}
  #revoke(side=null) {
    for(const channel of side?[side]:['left','right']){this.#rev[channel]++;this.#grants.delete(channel);this.#released[channel]=false;}
  }
  #emit(kind,side,source,payload={},extra={}) {
    nano(source);if(this.#closed)return null;
    const key=stream(kind,side),sequence=(this.#seq.get(key)??0)+1;integer(sequence);this.#seq.set(key,sequence);
    const action={action_type:kind,action_id:crypto.randomUUID().replaceAll('-',''),robot_id:this.bootstrap.robot_id,
      participant_id:this.bootstrap.participant_id,channel:side,...(side==='global'?this.#stamp:this.channelStamp(side)),
      sequence,source_time_ns:source,clock_epoch:this.bootstrap.clock_epoch,payload};
    const bytes=encodeAction(action),priority=kind==='stop'||(kind==='b'&&payload.pressed===true&&source===payload.edge_source_ns);
    if(this.#pending.size>=256){
      // Retain the exact outstanding Stop and B edge needed for reconciliation.
      const isFence=a=>a.action_type==='stop'&&this.#resetStopPending?.kind==='stop'&&a.sequence===this.#resetStopPending.sequence||
        a.action_type==='b'&&(a.sequence===this.#resetBPending?.sequence||
          this.#resetStopPending?.kind==='b'&&a.payload.pressed===true&&
          a.payload.edge_generation===this.#resetStopPending.edge&&a.source_time_ns===a.payload.edge_source_ns);
      const discard=[...this.#pending].find(([,p])=>!isFence(p.action))?.[0]??this.#pending.keys().next().value;
      this.#pending.delete(discard);this.counts.expired++;
    }
    const resetRevision=kind==='b'&&payload.pressed===false?this.#localStopRevision:null;
    this.#pending.set(action.action_id,{action,rev:this.#rev[side],resetRevision,enableWitness:kind==='y'?['focus:global','tracking:left','tracking:right'].map(key=>this.#states.get(key)?.edge_generation):null,...extra});
    if(priority)this.#urgent.set(kind,{bytes,action});
    let offered=false;try{offered=this.sendAction(bytes,priority)===true;}catch{}
    if(!offered){if(!priority)this.#pending.delete(action.action_id);this.counts.sendRejected++;return null;}
    if(KEYS.some(([k,c])=>stream(k,c)===key)||kind==='y')this.#stateSent.set(key,{...payload,source,stamp:copyStamp(action)});
    if(kind==='presentation')this.#presentationSent=source;
    this.counts.sent++;return action.action_id;
  }
  setPresentation(shown,frame,now,proof) {
    if(shown===null){this.#presentation=null;this.#frame=null;this.#frameProof=null;this.#presentAck=null;return;}
    try{
    nano(now);
    if(!(frame instanceof CapturedStereo)||!frame.usable(String(now),proof,this.#latencyProfile.video)||
      !sameRef(frame.capture().reference,shown.reference)||frame.capture().model_hash!==this.bootstrap.stamp.model_hash)
      throw Error('Qualified exact presented RGB frame required');
    nano(shown.presented_ns);nano(shown.valid_until_ns);
    if(shown.valid_until_ns<shown.presented_ns||shown.presented_ns>now||shown.valid_until_ns<=now)throw Error('Presentation interval');
    if(this.#presentation&&shown.presented_ns<this.#presentation.presented_ns)return;
    const changed=!sameRef(this.#presentation?.reference,shown.reference);
    this.#presentation=freeze(structuredClone(shown));this.#frame=frame;this.#frameProof=proof;
    if(changed&&this.bootstrap.presentation_publication_policy==='changed_frame_immediate_v2')
      this.#emit('presentation','global',now,{presented_frame:this.#presentation});
    }catch(error){if(this.bootstrap.presentation_publication_policy==='latest_presented_with_genuine_input_v1')this.setPresentation(null);throw error;}
  }
  #set(kind,side,pressed,source) {
    if(typeof pressed!=='boolean')throw Error('Acquired boolean input required');
    const key=kind+':'+side,prior=this.#states.get(key);
    if(!prior||pressed!==prior.pressed){
      const value={pressed,edge_generation:prior?prior.edge_generation+1:0,edge_source_ns:source};
      this.#states.set(key,value);this.#leases.delete(key);
      if((kind==='grip'&&!pressed)||(kind==='tracking'&&!pressed)){this.#revoke(side);}
      if(kind==='focus'&&!pressed)this.#revoke();
      if(kind==='b'&&(this.#stop||pressed)){
        this.#resetBPending={sequence:(this.#seq.get('b:global')??0)+1,edge:value.edge_generation,pressed,edgeSource:value.edge_source_ns};
        this.#resetFloor=source>this.#resetFloor?source:this.#resetFloor;
      }
      if(kind==='b'&&pressed){
        this.#latchLocalStop({kind:'b',edge:value.edge_generation,generation:this.#stamp.stop_generation,source});
        this.#bCritical=value;
      }
    }
    if(kind==='grip'&&!pressed)this.#released[side]=true;
  }
  #expirePending(now){
    for(const [id,p] of this.#pending)if(now-p.action.source_time_ns>=this.#pendingLifetime(p.action,p)){this.#pending.delete(id);this.counts.expired++;}
  }
  #pendingLifetime(action,pending=null){
    if(action?.action_type==='b')return this.#latencyProfile.name!=='local-v1'?1_000_000_000n:NS;
    if(pending?.initialWitness)return 500_000_000n;
    if(this.bootstrap.input_authority_policy==='acquired_input_frame_witness_v1'&&action?.action_type==='begin_grab')return 500_000_000n;
    if(this.#requiresEnable&&action?.action_type==='y'&&action.channel==='global'&&action.payload?.pressed===true)return this.#latencyProfile.name!=='local-v1'?1_000_000_000n:500_000_000n;
    return this.#latencyProfile.input;
  }
  #ackLifetime(action,ack,pending){
    if(action?.action_type==='b'&&this.#latencyProfile.name!=='local-v1')return ack?.accepted===true?1_000_000_000n:this.#latencyProfile.input;
    if(pending?.initialWitness)return ack?.accepted===true&&ack.reason==='calibration_result'?500_000_000n:this.#latencyProfile.input;
    if(this.#requiresEnable&&action?.action_type==='y'&&action.channel==='global'&&action.payload?.pressed===true)
      return ack?.accepted===true&&ack.reason==='enable_acknowledged'?(this.#latencyProfile.name!=='local-v1'?1_000_000_000n:500_000_000n):this.#latencyProfile.input;
    return this.#pendingLifetime(action);
  }
  sample(input,registeredPositions={}) {
    const source=nano(input.source_ns);if(source<=this.#sample)throw Error('Controller acquisition must advance');
    if(this.#closed)return;
    const acquired={};
    for(const side of ['left','right']){
      const hand=input.controllers?.[side];
      if(!hand||typeof hand.tracked!=='boolean'||typeof hand.grip!=='boolean')throw Error('Both controller states required');
      const point=registeredPositions[side];
      const registered=Array.isArray(point)&&point.length===3&&point.every(Number.isFinite)?point.slice():null;
      acquired[side]=hand.tracked?{pose:pose(hand.pose),source,registered}:null;
    }
    if(['focus','neutral','b',...(this.#requiresEnable?['y']:[])].some(name=>typeof input[name]!=='boolean'))throw Error('Acquired boolean input required');
    if(this.bootstrap.body_controls){
      for(const side of ['left','right']){
        const hand=input.controllers[side];
        if(!hand.tracked)continue;
        if(!Array.isArray(hand.stick)||hand.stick.length!==2||!hand.stick.every(v=>Number.isFinite(v)&&Math.abs(v)<=1)||
            typeof hand.stick_pressed!=='boolean')throw Error('Actual body stick and press acquisition required');
      }
    }
    for(const side of ['left','right']){
      const hand=input.controllers[side];this.#poses[side]=acquired[side];
      this.#set('tracking',side,hand.tracked,source);this.#set('grip',side,hand.grip,source);
    }
    for(const name of ['focus','neutral','b'])this.#set(name,'global',input[name],source);
    if(this.#requiresEnable)this.#set('y','global',input.y,source);
    this.#sample=source;
    this.#expirePending(source);
    // Repeat identical priority bytes, retaining the original acquisition,
    // action ID and sequence. A receipt or200ms original expiry ends retries.
    for(const [kind,p] of this.#urgent){
      if(source-p.action.source_time_ns>=NS){this.#urgent.delete(kind);continue;}
      if(source<=p.action.source_time_ns)continue;
      let offered=false;try{offered=this.sendAction(p.bytes,true)===true;}catch{}
      if(offered)this.counts.sent++;else this.counts.sendRejected++;
    }
    let criticalSent=false;
    if(this.#bCritical&&this.#bCritical.edge_source_ns===source){
      this.#emit('b','global',source,this.#bCritical);criticalSent=true;
    }
    let ordinaryStateSent=false;
    for(const [kind,side] of this.#requiresEnable?[...KEYS,['y','global']]:KEYS){
      const state=this.#states.get(kind+':'+side);
      if(kind==='y'&&this.#yReleaseRequired){
        // Do not renew a pre-outage held press. Only an actual acquired
        // release reopens publication; keep its original edge/time intact.
        if(state.pressed)continue;
        this.#yReleaseRequired=false;
      }
      if(kind==='b'){
        if(criticalSent)continue;
        if(!state.pressed&&this.#bCritical&&this.#bCritical.edge_generation>this.#bDelivered&&source-this.#bCritical.edge_source_ns<NS)continue;
      }
      const sent=this.#stateSent.get(kind+':'+side);
      const currentStamp=side==='global'?this.#stamp:this.channelStamp(side);
      if(sent&&equalStamp(sent.stamp,currentStamp)&&sent.edge_generation===state.edge_generation&&source-sent.source<this.#heartbeat)continue;
      const emitted=this.#emit(kind==='grip'&&!state.pressed?'release':kind,side,source,state);
      if(emitted!==null&&!(kind==='b'&&state.pressed&&source===state.edge_source_ns))ordinaryStateSent=true;
    }
    let shown=this.#presentation;
    if(this.bootstrap.presentation_publication_policy==='latest_presented_with_genuine_input_v1'){
      // Select before creating an action: no accepted packet is replaced.
      // The latest actual draw retains its original source and validity.
      if(shown&&(source>=shown.valid_until_ns||!this.#frame?.usable(String(source),this.#frameProof,this.#latencyProfile.video))){
        this.setPresentation(null);shown=null;
      }
      if(ordinaryStateSent&&shown&&shown.presented_ns>this.#presentationSent&&shown.presented_ns<=source&&source-shown.presented_ns<this.#latencyProfile.input)
        this.#emit('presentation','global',shown.presented_ns,{presented_frame:shown});
    }else if(shown&&source-this.#presentationSent>=this.#heartbeat&&shown.presented_ns<=source&&source<shown.valid_until_ns&&this.#frame?.usable(String(source),this.#frameProof,this.#latencyProfile.video))
      this.#emit('presentation','global',source,{presented_frame:shown});
    if(this.bootstrap.neck_following===true&&this.#enabled&&this.calibrated&&!this.#stop&&input.focus&&input.head&&shown&&
        source-this.#headSent>=30_000_000n&&shown.presented_ns<=source&&source<shown.valid_until_ns&&this.#frame?.usable(String(source),this.#frameProof,this.#latencyProfile.video)){
      const q=pose(input.head).orientation;this.#emit('head','global',source,{presented_frame:shown,orientation:q});this.#headSent=source;
    }
    if(this.bootstrap.body_controls&&this.#enabled&&this.calibrated&&!this.#stop&&input.focus&&shown&&
        source-this.#bodySent>=30_000_000n&&shown.presented_ns<=source&&source<shown.valid_until_ns&&this.#frame?.usable(String(source),this.#frameProof,this.#latencyProfile.video)){
      const left=input.controllers.left,right=input.controllers.right;
      // An untracked side retracts its own intent. Tracking receipts retain
      // original loss/recovery edges; no aim/laser data enters body commands.
      this.#emit('body','global',source,{presented_frame:shown,controls:{
        left_stick:left.tracked?left.stick.slice():[0,0],right_stick:right.tracked?right.stick.slice():[0,0],
        l3:left.tracked&&left.stick_pressed,r3:right.tracked&&right.stick_pressed,
        ...(this.bootstrap.gripper_control?{triggers:[left,right].map(hand=>
          hand.tracked&&Number.isFinite(hand.trigger)&&hand.trigger>=0&&hand.trigger<=1?hand.trigger:null)}:{})}});this.#bodySent=source;
    }
    for(const side of ['left','right']){
      const authority=this.authority(side,source);
      const grant=authority??(this.#recordNumericalSample?this.#numericalBasis(side,source):null);if(!grant)continue;
      const goal=this.#goalFromGrant(side,grant);if(!goal)continue;
      const sequence=(this.#seq.get('intent:'+side)??0)+1;integer(sequence);this.#seq.set('intent:'+side,sequence);
      const bytes=encodeIntent({...this.channelStamp(side),robot_id:this.bootstrap.robot_id,participant_id:this.bootstrap.participant_id,
        channel:side,sequence,source_time_ns:source,clock_epoch:this.bootstrap.clock_epoch,goal,presented_frame:shown,
        ...(this.bootstrap.state_witness_policy?{state_binding:[this.#states.get('tracking:'+side).edge_generation,
          this.#states.get('grip:'+side).edge_generation,this.#states.get('focus:global').edge_generation]}:{})});
      // A stale ACK lease can remove movement permission while the original
      // grab basis and genuine acquisition still exist. Retain that numerical
      // sample only; never put it in the outgoing motion slot.
      if(!authority){this.#recordNumericalSample(bytes);continue;}
      if(this.sendIntent(bytes)!==true)this.counts.sendRejected++;else this.counts.intents++;
    }
  }
  #validGrabEvidence(action,side,received) {
    const grip=this.#states.get('grip:'+side),controller=this.#poses[side];
    return Boolean(grip?.pressed&&controller&&received>=controller.source&&received-controller.source<this.#latencyProfile.input&&
      action.payload.selection.grip_edge_generation===grip.edge_generation&&action.payload.selection.grip_edge_source_ns===grip.edge_source_ns);
  }
  #freshState(kind,side,pressed,now,lifetime=this.#latencyProfile.input) {
    if(kind==='b')lifetime=this.#latencyProfile.input;
    const current=this.#states.get(kind+':'+side),lease=this.#leases.get(kind+':'+side);
    return current&&lease&&current.pressed===pressed&&lease.pressed===pressed&&current.edge_generation===lease.edge_generation&&
      current.edge_source_ns===lease.edge_source_ns&&0n<=now-lease.source&&now-lease.source<lifetime;
  }
  #numericalBasis(side,source){
    const grant=this.#grants.get(side),current=this.#poses[side],shown=this.#presentation;
    if(this.#closed||this.#stop||!this.#enabled||!this.calibrated||!grant||!equalStamp(grant.stamp,this.channelStamp(side))||
      !current||current.source!==source||!shown||source<shown.presented_ns||source>=shown.valid_until_ns||
      !this.#frame?.usable(String(source),this.#frameProof,this.#latencyProfile.video))return null;
    for(const [kind,channel] of [['tracking',side],['grip',side],['focus','global']])
      if(this.#states.get(kind+':'+channel)?.pressed!==true)return null;
    return grant;
  }
  authority(side,now) {
    nano(now);const grant=this.#grants.get(side),shown=this.#presentation,ack=this.#presentAck,current=this.#poses[side];
    if(this.#closed||this.#stop||!this.#enabled||!this.calibrated||!grant||!equalStamp(grant.stamp,this.channelStamp(side))||!current||
      now<current.source||now-current.source>=this.#latencyProfile.input||!shown||now<shown.presented_ns||now>=shown.valid_until_ns||
      !this.#frame?.usable(String(now),this.#frameProof,this.#latencyProfile.video))return null;
    if(this.bootstrap.input_authority_policy==='acquired_input_frame_witness_v1'){
      const feedback=this.#feedbackClock;
      if(!feedback||now<feedback.received||now>feedback.expires||now-feedback.early>this.#latencyProfile.status||
          this.#feedback.original_ns<this.#feedbackFloor||['Fault','Disconnected','Stopped','Disabled','Parking','Parked'].includes(this.#feedback.label)||
          now<this.#sample||now-this.#sample>=this.#latencyProfile.input||current.source!==this.#sample)return null;
      for(const [kind,channel]of [['tracking',side],['grip',side],['focus','global']])
        if(this.#states.get(kind+':'+channel)?.pressed!==true)return null;
      return grant;
    }
    if(!ack||!equalStamp(ack.stamp,this.#stamp)||now<ack.source||now-ack.source>=this.#latencyProfile.input)return null;
    for(const [kind,channel] of [['tracking',side],['grip',side],['focus','global']])if(!this.#freshState(kind,channel,true,now))return null;
    return grant;
  }
  goal(side,now) {
    const grant=this.authority(side,now);
    return grant?this.#goalFromGrant(side,grant):null;
  }
  #goalFromGrant(side,grant){
    const current=this.#poses[side],relative=grant.mapping.goal(current.pose);
    if(this.bootstrap.wrist_position_policy!=='registered-stereo-v1')return relative;
    return current.registered?pose({position:current.registered,orientation:relative.orientation}):null;
  }
  recoverySelectionReady(now){
    nano(now);const owner=this.ownerState(now,this.#frameProof);
    return Boolean(this.bootstrap.collision_recovery_policy==='held_y_grab_simulation_v2'&&!this.#closed&&!this.#stop&&!this.#yReleaseRequired&&
      this.#freshState('y','global',true,now,NS)&&[['focus','global'],['tracking','left'],['tracking','right']].every(([kind,side])=>this.#freshState(kind,side,true,now,NS))&&owner?.support_enabled&&
      ['enabled','supported_hold'].includes(owner.phase)&&['Ready','Active','Holding','Stopping'].includes(this.#feedback?.label));
  }
  selectionReady(side,now) {
    nano(now);const shown=this.#presentation,ack=this.#presentAck,current=this.#poses[side];
    return Boolean(!this.#closed&&!this.#stop&&(this.#enabled?this.calibrated:this.recoverySelectionReady(now))&&this.#released[side]===true&&!!current&&
      now>=current.source&&now-current.source<this.#latencyProfile.input&&!!shown&&now>=shown.presented_ns&&now<shown.valid_until_ns&&
      this.#frame?.usable(String(now),this.#frameProof,this.#latencyProfile.video)===true&&!!ack&&equalStamp(ack.stamp,this.#stamp)&&
      now>=ack.source&&now-ack.source<this.#latencyProfile.input&&this.#freshState('tracking',side,true,now)&&this.#freshState('focus','global',true,now));
  }
  enableReady(now,proof){
    nano(now);const shown=this.#presentation,ack=this.#presentAck,f=this.#feedback,clock=this.#feedbackClock;
    if(!this.#requiresEnable||this.#closed||this.#stop||this.#enabled||!f||!clock||
        ['operator-feedback-v2','operator-feedback-v3'].includes(this.bootstrap.feedback_schema)&&this.ownerState(now,proof)?.operator_enabled!==false||
        !['Disabled','Parked','Holding'].includes(f.label)||!equalStamp(f.stamp,this.#stamp)||
        !(proof instanceof ClockProof)||proof.epoch!==this.bootstrap.robot_clock_epoch||
        now<clock.received||now>clock.expires||now-clock.early>this.#latencyProfile.status||
        now<this.#sample||now-this.#sample>=this.#latencyProfile.input||!shown||now<shown.presented_ns||now>=shown.valid_until_ns||
        !this.#frame?.usable(String(now),this.#frameProof,this.#latencyProfile.video)||!ack||!equalStamp(ack.stamp,this.#stamp)||
        now<ack.source||now-ack.source>=this.#latencyProfile.input)return false;
    try{proof.bounds(String(f.original_ns),String(now));}catch{return false;}
    return [['y','global',false],['focus','global',true],['neutral','global',true],
      ['tracking','left',true],['tracking','right',true],['grip','left',false],['grip','right',false]]
      .every(([kind,side,pressed])=>this.#freshState(kind,side,pressed,now));
  }
  #initialIntact(witness){
    return Boolean(witness&&!this.#closed&&this.#enabled&&!this.#stop&&equalStamp(witness.stamp,this.#stamp)&&
      witness.grabs.every((g,i)=>g===this.#grabs[i])&&witness.alignment===this.#alignmentRevision&&
      [['focus','global',true],['tracking','left',true],['tracking','right',true],['grip','left',false],['grip','right',false]].every(
        ([kind,side,pressed],i)=>{const state=this.#states.get(kind+':'+side);return state?.pressed===pressed&&state.edge_generation===witness.edges[i];}));
  }
  initialCalibrationReady(){return !this.calibrated&&this.#initialIntact(this.#initialAlignment);}
  initialCalibrationHint(now){
    nano(now);const attempt=this.#initialCalibrationAttempt;
    const failed=attempt?(now>=attempt.deadline||!this.#pending.has(attempt.id)||!this.#initialIntact(attempt.witness)):
      this.#initialAlignment&&!this.#initialIntact(this.#initialAlignment);
    return failed&&this.#enabled&&!this.#stop&&!this.calibrated?
      'Initial alignment failed\nB Stop, reset, then fresh Y':null;
  }
  pendingCalibrationDeadline(id){const p=this.#pending.get(id);return p?.action.action_type==='calibrate'?p.action.source_time_ns+this.#pendingLifetime(p.action,p):null;}
  requestCalibrate(source=this.#sample,{rotationBx=this.#rotationBx}={}) {
    nano(source);
    if(this.#closed||!this.#enabled||this.#stop||source!==this.#sample||['left','right'].some(side=>this.#states.get('grip:'+side)?.pressed!==false)){
      this.counts.localRejected++;return null;
    }
    const zero={position:[0,0,0],orientation:[0,0,0,1]};new GrabMapping(zero,zero,rotationBx);
    // Local recenter immediately removes authority. Only this revision's ACK
    // may restore the mapping; failed or delayed calibration cannot keep it.
    const initialWitness=this.initialCalibrationReady()?this.#initialAlignment:null;
    this.#initialAlignment=null;this.calibrated=false;this.#revoke();
    for(const [id,p] of this.#pending)if(['calibrate','begin_grab'].includes(p.action.action_type))this.#pending.delete(id);
    const id=this.#emit('calibrate','global',source,{}, {rotationBx:freeze(structuredClone(rotationBx)),initialWitness});
    if(initialWitness&&id)this.#initialCalibrationAttempt={id,deadline:source+500_000_000n,witness:initialWitness};
    return id;
  }
  requestRecenter(source=this.#sample,{rotationBx=this.#rotationBx}={}){
    nano(source);
    if(this.#closed||source!==this.#sample||this.#states.get('focus:global')?.pressed!==true){
      this.counts.localRejected++;return null;
    }
    const zero={position:[0,0,0],orientation:[0,0,0,1]};new GrabMapping(zero,zero,rotationBx);
    // Existing grants own their immutable mapping. Only future acquisition
    // uses this alignment; no robot stamp, head target or lease is renewed.
    this.#rotationBx=freeze(structuredClone(rotationBx));
    this.#alignmentRevision=integer(this.#alignmentRevision+1);return this.#alignmentRevision;
  }
  #latchLocalStop(request) {
    if(!this.#stop)this.#resetStopPending=request;
    this.#stop=true;
    this.#localStopRevision=integer(this.#localStopRevision+1);
    if(request.source>this.#resetFloor)this.#resetFloor=request.source;
    this.#revoke();
  }
  requestStop(source) {
    nano(source);
    this.#latchLocalStop({kind:'stop',sequence:(this.#seq.get('stop:global')??0)+1,generation:this.#stamp.stop_generation,source});
    return this.#emit('stop','global',source);
  }
  requestGrab(side,shown,rayOrigin,rayDirection,source=this.#sample) {
    if(this.bootstrap.selection_policy==='direct_proximity_v1'){this.counts.localRejected++;return null;}
    return this.#requestSelection(side,shown,{ray_origin:rayOrigin.slice(),ray_direction:rayDirection.slice()},source);
  }
  requestDirectGrab(side,shown,pointWorld,source=this.#sample,{rotationBx=this.#rotationBx}={}) {
    if(this.bootstrap.selection_policy!=='direct_proximity_v1'){this.counts.localRejected++;return null;}
    if(!Array.isArray(pointWorld)||pointWorld.length!==3||!pointWorld.every(Number.isFinite))throw Error('Finite grip point required');
    return this.#requestSelection(side,shown,{mode:'direct_proximity_v1',point_world:pointWorld.slice()},source,rotationBx);
  }
  #requestSelection(side,shown,selection,source,rotationBx=this.#rotationBx) {
    nano(source);const grip=this.#states.get('grip:'+side),current=this.#poses[side];
    if(this.#closed||this.#stop||!(this.#enabled?this.calibrated:this.recoverySelectionReady(source))||!this.#released[side]||!current||current.source!==source||
      !grip?.pressed||!this.#freshState('grip',side,true,source)||!this.#presentAck||!equalStamp(this.#presentAck.stamp,this.#stamp)||
      !sameRef(this.#presentation?.reference,shown.reference)||source<shown.presented_ns||source>=shown.valid_until_ns||
      !this.#frame?.usable(String(source),this.#frameProof,this.#latencyProfile.video)||source<this.#presentAck.source||source-this.#presentAck.source>=this.#latencyProfile.input){
      this.counts.localRejected++;return null;
    }
    const zero={position:[0,0,0],orientation:[0,0,0,1]};new GrabMapping(zero,zero,rotationBx);
    return this.#emit('begin_grab',side,source,freeze({presented_frame:structuredClone(shown),selection:{grip_edge_generation:grip.edge_generation,
      grip_edge_source_ns:grip.edge_source_ns,...selection,coordinate_frame:'world'}}),
      {rotationBx:freeze(structuredClone(rotationBx)),alignmentRevision:this.#alignmentRevision,recovery:this.recoverySelectionReady(source),recoveryY:structuredClone(this.#states.get('y:global'))});
  }
  receiveAck(sender,bytes,received,proof) {
    nano(received);this.#expirePending(received);let ack;
    try{ack=decodeAck(bytes);}catch{this.counts.rejected++;return false;}
    const p=this.#pending.get(ack.action_id),a=p?.action,b=this.bootstrap;
    if(this.#closed||sender!==b.executor_participant_id||!a||ack.robot_id!==b.robot_id||ack.participant_id!==b.participant_id||
      ack.session_epoch!==b.stamp.session_epoch||ack.config_hash!==b.stamp.config_hash||ack.model_hash!==b.stamp.model_hash||
      ack.scene_revision!==b.stamp.scene_revision||ack.action_type!==a.action_type||ack.channel!==a.channel||ack.sequence!==a.sequence||
      received<a.source_time_ns||received-a.source_time_ns>=this.#ackLifetime(a,ack,p)||!(proof instanceof ClockProof)||proof.epoch!==b.robot_clock_epoch){
      this.counts.rejected++;return false;
    }
    let bounds;
    try{bounds=proof.bounds(String(ack.ack_time_ns),String(received));}catch{this.counts.rejected++;return false;}
    // A matching authenticated ACK is causally after this original request
    // and before its local receipt. Intersect those known bounds with the
    // remote-clock interval; uncertainty need not fit wholly inside them.
    // Original request age and all identity/generation fences stay binding.
    if(bounds[0]>received||bounds[1]<a.source_time_ns){this.counts.rejected++;return false;}
    if(ack.action_type==='begin_grab'&&ack.accepted&&!sameRef(ack.reference,a.payload.presented_frame.reference)){
      this.counts.rejected++;return false;
    }
    // A causally valid newer Stop may only remove authority, even when this
    // ACK fails a later positive-authority witness check.
    if(ack.stop_generation>this.#stamp.stop_generation){
      this.#revoke();this.#stop=true;
      if(this.#requiresEnable){this.#enabled=false;this.calibrated=false;}
      this.#stamp=copyStamp({...this.#stamp,stop_generation:ack.stop_generation});
    }
    if(this.#requiresEnable&&a.action_type==='y'&&ack.accepted&&ack.reason==='enable_acknowledged'){
      const current=this.#states.get('y:global');
      const samePress=current?.pressed&&current.edge_generation===a.payload.edge_generation&&current.edge_source_ns===a.payload.edge_source_ns;
      const sameRelease=current?.pressed===false&&current.edge_generation===a.payload.edge_generation+1;
      const intact=p.enableWitness?.every((edge,i)=>edge===this.#states.get(['focus:global','tracking:left','tracking:right'][i])?.edge_generation);
      if(this.#stop||a.payload.pressed!==true||(!samePress&&!sameRelease)||!intact){this.counts.rejected++;return false;}
    }
    if(p.initialWitness&&ack.accepted&&
       (ack.reason!=='calibration_result'||!this.#initialIntact(p.initialWitness)||!equalStamp(ack,a)||ack.grab_generations.some((g,i)=>g!==p.initialWitness.grabs[i]))){this.counts.rejected++;return false;}
    // A recovery ACK cannot change local authority unless its original held-Y
    // and current acquired grip/controller are still intact at this receipt.
    if(a.action_type==='begin_grab'&&ack.accepted&&ack.reason==='recovery_grab_acknowledged'){
      if(p.recovery!==true||this.bootstrap.collision_recovery_policy!=='held_y_grab_simulation_v2'||this.#stop||
        !this.#freshState('y','global',true,received,NS)||this.#states.get('y:global')?.edge_generation!==p.recoveryY?.edge_generation||
        this.#states.get('y:global')?.edge_source_ns!==p.recoveryY?.edge_source_ns||
        ![['focus','global'],['tracking','left'],['tracking','right']].every(([kind,side])=>this.#freshState(kind,side,true,received,NS))||
        !this.#validGrabEvidence(a,ack.channel,received)){
        this.#pending.delete(ack.action_id);this.counts.rejected++;return false;
      }
    }
    this.#pending.delete(ack.action_id);
    for(const [kind,p] of this.#urgent)if(p.action.action_id===ack.action_id)this.#urgent.delete(kind);
    if(a.action_type==='b'&&a.payload.pressed){
      this.#bDelivered=Math.max(this.#bDelivered,a.payload.edge_generation);
      if((this.#urgent.get('b')?.action.payload.edge_generation??Infinity)<=this.#bDelivered)this.#urgent.delete('b');
    }
    const key=stream(ack.action_type,ack.channel);
    const superseded=ack.sequence<=(this.#ackSeq.get(key)??-1)||ack.stop_generation<this.#stamp.stop_generation||
      ack.calibration_revision<this.#stamp.calibration_revision||ack.grab_generations.some((g,i)=>g<this.#grabs[i])||
      (ack.action_type==='begin_grab'&&ack.accepted&&p.rev!==this.#rev[ack.channel]);
    if(superseded){this.counts.rejected++;return false;}
    const changed=ack.stop_generation!==this.#stamp.stop_generation||ack.calibration_revision!==this.#stamp.calibration_revision;
    if(changed)this.#revoke();
    this.#stamp=copyStamp({...ack,grab_generation:0});this.#grabs=ack.grab_generations.slice();this.#ackSeq.set(key,ack.sequence);
    for(const [side,grant] of this.#grants)if(!equalStamp(grant.stamp,this.channelStamp(side)))this.#grants.delete(side);
    if(a.action_type==='presentation')this.#presentAck=ack.accepted?{stamp:this.#stamp,source:a.source_time_ns,shown:a.payload.presented_frame}:null;
    const pendingB=this.#resetBPending;
    if(pendingB&&a.action_type==='b'&&a.sequence===pendingB.sequence&&a.payload.edge_generation===pendingB.edge&&
        a.payload.pressed===pendingB.pressed&&a.payload.edge_source_ns===pendingB.edgeSource){
      this.#resetBPending=null;this.#resetOwnerAckFloor=ack.ack_time_ns>this.#resetOwnerAckFloor?ack.ack_time_ns:this.#resetOwnerAckFloor;
    }
    if(!ack.accepted||this.#stop&&(a.action_type==='begin_grab'||a.action_type==='calibrate'||ack.reason==='enable_acknowledged')){this.counts.rejected++;return false;}
    this.counts.accepted++;
    const pendingStop=this.#resetStopPending;
    if(pendingStop&&ack.reason==='stopped'&&ack.stop_generation>a.stop_generation&&
        ((pendingStop.kind==='stop'&&a.action_type==='stop'&&a.sequence===pendingStop.sequence)||
         (pendingStop.kind==='b'&&a.action_type==='b'&&a.payload.pressed&&a.payload.edge_generation===pendingStop.edge))){
      this.#resetStopPending=null;this.#resetOwnerAckFloor=ack.ack_time_ns>this.#resetOwnerAckFloor?ack.ack_time_ns:this.#resetOwnerAckFloor;
    }
    if(['begin_grab','calibrate','stop'].includes(a.action_type)||['reset_acknowledged','stopped','enable_acknowledged','disable_requested'].includes(ack.reason))
      this.#feedbackFloor=this.#feedbackFloor>ack.ack_time_ns?this.#feedbackFloor:ack.ack_time_ns;
    if(a.action_type==='calibrate'){this.calibrated=true;this.#rotationBx=p.rotationBx;this.#initialCalibrationAttempt=null;}
    if(a.action_type==='y'&&this.#requiresEnable){
      // Ordinary owner status cannot replace a deliberate Enable ACK.
      if(ack.reason==='enable_acknowledged')this.#enabled=true;
      if(['disable_requested','y_disabled'].includes(ack.reason)){this.#enabled=false;this.calibrated=false;this.#revoke();}
      if(ack.reason==='enable_acknowledged'){this.calibrated=false;this.#revoke();this.#initialCalibrationAttempt=null;
        this.#initialAlignment=this.bootstrap.initial_alignment_policy?{stamp:copyStamp(this.#stamp),grabs:this.#grabs.slice(),alignment:this.#alignmentRevision,
          edges:['focus:global','tracking:left','tracking:right','grip:left','grip:right'].map(key=>this.#states.get(key)?.edge_generation)}:null;}
    }
    if(a.action_type==='stop'||(a.action_type==='b'&&a.payload.pressed&&ack.reason==='stopped'))this.#stop=true;
    // A matching owner receipt can advance the stamp. A local Stop acquired
    // after the reset request still dominates the browser's authority state.
    if(ack.reason==='reset_acknowledged'&&p.resetRevision===this.#localStopRevision){
      this.#stop=false;this.#resetStopPending=null;this.lastResetSerial=ack.reset_serial;this.resuming=true;
      if(this.#requiresEnable){
        this.#enabled=false;this.calibrated=false;this.#yReleaseRequired=true;this.#revoke();
      }
    }
    const desired=this.#states.get(key);
    if(desired&&a.payload.pressed===desired.pressed&&a.payload.edge_generation===desired.edge_generation&&a.payload.edge_source_ns===desired.edge_source_ns)
      this.#leases.set(key,{...a.payload,source:a.source_time_ns});
    if(a.action_type==='begin_grab'){
      const side=a.channel,controller=this.#poses[side];
      if(!this.#validGrabEvidence(a,side,received))return false;
      if(ack.reason==='recovery_grab_acknowledged'){this.#enabled=true;this.calibrated=true;}
      // This grip edge has acquired. Pending feedback may pause authority,
      // but cannot make the same held edge eligible for another grab.
      this.#released[side]=false;
      const mapping=new GrabMapping(ack.anchor,controller.pose,p.rotationBx??this.#rotationBx,{attachment:b.attachment??[0,0,0],translationGain:b.translation_gain??2});
      this.#grants.set(side,freeze({stamp:this.channelStamp(side),mapping,anchor:ack.anchor,controllerAnchor:controller.pose,
        actionId:ack.action_id,reference:ack.reference,observationSequence:ack.observation_sequence}));
    }
    return true;
  }
  receiveFeedback(sender,bytes,now,proof){
    nano(now);let value;try{value=decodeFeedback(bytes);}catch{return false;}
    const b=this.bootstrap;
    if(this.#closed||value.schema!==(b.feedback_schema??'operator-feedback-v1')||sender!==b.executor_participant_id||value.robot_id!==b.robot_id||value.participant_id!==b.participant_id||
      value.clock_epoch!==b.robot_clock_epoch||textKeys.some(k=>value.stamp[k]!==b.stamp[k])||
      value.stamp.scene_revision!==b.stamp.scene_revision||value.original_ns<this.#feedbackFloor||
      value.stamp.stop_generation<this.#stamp.stop_generation||value.stamp.calibration_revision<this.#stamp.calibration_revision||
      value.grab_generations.some((g,i)=>g<this.#grabs[i])||
      this.#feedback&&value.original_ns<=this.#feedback.original_ns)return false;
    let acceptedBounds,ownerBounds=null;
    try{
      if(!(proof instanceof ClockProof)||proof.epoch!==b.robot_clock_epoch)return false;
      const [early,late]=proof.boundsAtReceipt(String(value.original_ns),String(now));
      if(now-early>this.#latencyProfile.status)return false;
      acceptedBounds={early,late,received:now,established:proof.established,expires:proof.expires};
      if(['operator-feedback-v2','operator-feedback-v3'].includes(value.schema)){
        const prior=this.#feedback;
        if(prior&&(value.stamp.stop_generation<prior.stamp.stop_generation||
            value.stamp.calibration_revision<prior.stamp.calibration_revision||
            value.grab_generations.some((g,i)=>g<prior.grab_generations[i])||
            value.observation_sequence<=prior.observation_sequence||
            value.lifecycle.operation_generation<prior.lifecycle.operation_generation||
            value.lifecycle.observed_ns<=prior.lifecycle.observed_ns))return false;
        const [ownerEarly,ownerLate]=proof.boundsAtReceipt(String(value.lifecycle.observed_ns),String(now));
        if(now-ownerEarly>this.#latencyProfile.status)return false;
        ownerBounds={early:ownerEarly,late:ownerLate,received:now,established:proof.established,expires:proof.expires};
      }
    }catch{return false;}
    this.#feedback=freeze(value);this.#feedbackClock=Object.freeze(acceptedBounds);this.#ownerClock=ownerBounds?Object.freeze(ownerBounds):null;
    if(this.#requiresEnable&&(['Disabled','Parking','Parked','Stopped'].includes(value.label)||value.lifecycle?.operator_enabled===false)){
      // Fresh authenticated negative state can recover a lost Disable ACK.
      // This only retracts permission; positive Enable still needs its ACK.
      if(value.stamp.stop_generation>this.#stamp.stop_generation)this.#stop=true;
      const changed=this.#enabled||this.calibrated||!equalStamp(value.stamp,this.#stamp)||
        value.grab_generations.some((g,i)=>g!==this.#grabs[i]);
      this.#stamp=copyStamp(value.stamp);this.#grabs=value.grab_generations.slice();
      this.#enabled=false;this.calibrated=false;
      if(changed||this.#grants.size)this.#revoke();
    }
    if(value.stamp.stop_generation>this.#stamp.stop_generation||value.stamp.calibration_revision>this.#stamp.calibration_revision)this.#revoke();
    else for(const [side,grant] of this.#grants){
      if(value.stamp.stop_generation>=grant.stamp.stop_generation&&value.stamp.calibration_revision>=grant.stamp.calibration_revision&&
        value.grab_generations[side==='left'?0:1]>grant.stamp.grab_generation)this.#revoke(side);
    }
    return true;
  }
  ownerState(now,proof){
    // Read-only original owner evidence. It never grants Enable, calibration,
    // acquisition or reset, and a local outage retires its snapshot.
    nano(now);const f=this.#feedback,life=f?.lifecycle;
    if(this.#closed||!life||!this.#ownerClock||f.original_ns<this.#feedbackFloor||
        !(proof instanceof ClockProof)||proof.epoch!==this.bootstrap.robot_clock_epoch||
        now<proof.established||now>proof.expires)return null;
    for(const [source,accepted]of [[f.original_ns,this.#feedbackClock],[life.observed_ns,this.#ownerClock]]){
      try{
        const [early,late]=proof.bounds(String(source),String(now));
        if(!accepted||now<accepted.received||now>accepted.expires||early>accepted.late||late<accepted.early||
            accepted.early<0n||accepted.late>now||now-accepted.early>this.#latencyProfile.status)return null;
      }catch{return null;}
    }
    return {...life,stamp:{...f.stamp},observation_sequence:f.observation_sequence,observation_ns:f.original_ns,
      clock_epoch:f.clock_epoch};
  }
  resetBlockers(now,proof){
    const owner=this.ownerState(now,proof),f=this.#feedback;
    if(!this.#stop||this.#resetBPending||!owner||f?.schema!=='operator-feedback-v3'||f.lifecycle.observed_ns<=this.#resetOwnerAckFloor||this.#ownerClock.early<=this.#resetFloor||!equalStamp(f.stamp,this.#stamp)||
        f.grab_generations.some((g,i)=>g!==this.#grabs[i]))return null;
    const pending=this.#resetStopPending;
    if(pending&&(f.label!=='Stopped'||f.stamp.stop_generation<=pending.generation||this.#feedbackClock.early<=pending.source))return null;
    return f.reset_blockers.slice();
  }
  recoveryHint(now,proof,heldY){
    if(typeof heldY!=='boolean')throw Error('Actual Y state required');
    const owner=this.ownerState(now,proof);
    if(now<this.#sample||now-this.#sample>=this.#latencyProfile.input||this.#states.get('y:global')?.pressed!==heldY||
        [['focus','global'],['tracking','left'],['tracking','right']].some(([kind,side])=>this.#states.get(kind+':'+side)?.pressed!==true))return null;
    if(this.bootstrap.collision_recovery_policy==='held_y_grab_simulation_v2'&&!this.#stop&&owner?.support_enabled){
      if(owner.reason==='collision_recovery_held_y'&&this.#enabled)
        return 'RECOVERY: collisions NOT enforced\nRelease Y when clear to resume';
      if(owner.phase==='supported_hold'&&owner.operator_enabled===false&&
          ['collision_coverage_stale','collision_coverage_unavailable','collision_coverage_expired'].includes(owner.reason))
        return heldY?'Collision check delayed\nRelease Y and grips, then press Y':
          'Collision check delayed\nRelease grips, then press Y';
      if(owner.phase==='supported_hold'&&owner.operator_enabled===false&&owner.reason.startsWith('collision_'))
        return heldY?'Release Y; if clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green':
          'If clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green';
    }
    if(this.#enabled||this.#stop||!owner||!owner.support_enabled||
        this.status(now,proof)!=='Holding')return null;
    if(owner.phase==='supported_hold'&&owner.operator_enabled===false&&['collision_threshold','collision_recovery_ended'].includes(owner.reason)){
      if(this.bootstrap.collision_recovery_policy==='held_y_simulation_v1')
        return heldY?'Recovery needs a fresh Y press\nRelease Y, release grips; center sticks':
          'Collision Hold: release grips; center sticks\nPress and HOLD Y to recover';
      return heldY?'Release Y; clear measured overlap, then fresh Y\nIf overlap persists: end MuJoCo preview; restart in Disabled':
        'Clear measured overlap, then fresh Y\nIf overlap persists: end MuJoCo preview; restart in Disabled';
    }
    if(!owner.operator_enabled)return null;
    return heldY?'Release Y, then hold 3s to park':'Hold Y 3s to park; then enable';
  }
  status(now,proof){
    nano(now);const f=this.#feedback;if(this.#closed||!f)return 'Disconnected';
    if(f.original_ns<this.#feedbackFloor)return this.#stop?'Stopping':this.resuming?'Resuming':'Holding';
    try{
      if(!(proof instanceof ClockProof))return 'Disconnected';
      if(proof.epoch!==this.bootstrap.robot_clock_epoch||now<proof.established)return 'Fault';
      if(now>proof.expires)return 'Disconnected';
      const [early,late]=proof.bounds(String(f.original_ns),String(now));
      const accepted=this.#feedbackClock;
      // An accepted original acquisition is not redated by a later, wider
      // clock exchange. Both independent bounds must remain consistent, and
      // the original conservative 250 ms expiry can never be extended.
      if(!accepted||early>accepted.late||late<accepted.early||accepted.early<0n||
          accepted.late>now)return 'Fault';
      if(now-accepted.early>this.#latencyProfile.status)return 'Disconnected';
    }catch{return 'Fault';}
    if(['Ready','Active','Holding'].includes(f.label)&&!this.#enabled&&this.ownerState(now,proof)?.operator_enabled===true)return 'Holding';
    if(f.label==='Ready'&&(!this.#enabled||!this.calibrated||this.#stop))return 'Holding';
    return f.label;
  }
  grabPending(side){return [...this.#pending.values()].some(p=>p.action.action_type==='begin_grab'&&p.action.channel===side);}
  disconnect(){
    // Retire requests that could restore permission across a local outage.
    // Preserve original Stop/pressed-B delivery and ACKs: these only retract
    // permission. A pending B release/reset must never clear the Stop latch.
    for(const [id,{action}]of this.#pending)
      if(action.action_type!=='stop'&&!(action.action_type==='b'&&action.payload.pressed===true))
        this.#pending.delete(id);
    this.#initialAlignment=null;this.#initialCalibrationAttempt=null;this.resuming=false;this.#yReleaseRequired=this.#requiresEnable;this.#ownerClock=null;
    this.#enabled=!this.#requiresEnable;this.#revoke();this.#leases.clear();this.#stateSent.clear();this.#presentationSent=-1n;this.#presentation=null;this.#frame=null;this.#frameProof=null;this.#presentAck=null;this.calibrated=false;}
  close(){if(this.#closed)return;this.#closed=true;this.#revoke();this.#pending.clear();this.#urgent.clear();this.#leases.clear();this.#presentation=null;this.#frame=null;this.#frameProof=null;this.#presentAck=null;}
  snapshot(){return {stamp:{...this.#stamp},grabGenerations:this.#grabs.slice(),granted:[...this.#grants.keys()],
    enabled:this.#enabled,stopped:this.#stop,calibrated:this.calibrated,alignmentRevision:this.#alignmentRevision,pending:this.#pending.size,closed:this.#closed,counts:{...this.counts},
    feedback:this.#feedbackClock?{original_ns:String(this.#feedback.original_ns),label:this.#feedback.label,
      received_ns:String(this.#feedbackClock.received),early_ns:String(this.#feedbackClock.early),
      late_ns:String(this.#feedbackClock.late),proof_established_ns:String(this.#feedbackClock.established),
      proof_expires_ns:String(this.#feedbackClock.expires)}:null};}
}
