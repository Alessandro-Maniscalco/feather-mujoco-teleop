import {once} from 'node:events';

// The page's unchanged sourcePair folds arm time to [0,12), with the
// interpolation successor plus one adjacent rounding guard. Keep the full
// original course in Node/on disk; no stimulus/interpolation logic changes.
export function projectPageCourse(course) {
  return {motif: {samples: course.motif.samples.slice(0,722)}};
}

// Clutching pauses only the arm motif. Every timestamp remains the actual
// source acquisition; physical hand motion resumes at squeeze, before ACK.
export function armMotifPhase(state, source) {
  if (state.start === null) return 0n;
  state.armPausedNs ??= 0n;
  state.armPauseAt ??= null;
  if (!state.grip || !state.tracking) {
    state.armPauseAt ??= source;
  } else if (state.armPauseAt !== null) {
    state.armPausedNs += source - state.armPauseAt;
    state.armPauseAt = null;
  }
  return (state.armPauseAt ?? source) - state.start - state.armPausedNs;
}

// Released acquisition requires settled capture geometry; ordinary course
// sticks resume only after the fresh bilateral grant binding.
export function bodyControlsForPhase(controls, phase) {
  if (['paired_tracking_loss', 'paired_tracking_restored', 'paired_routine_release', 'acquire'].includes(phase))
    return {...controls, left_stick: [0, 0], right_stick: [0, 0]};
  return controls;
}

export class ReacquisitionSettling {
  constructor() { this.anchor = null; this.latest = null; }
  observe(capture) {
    if (!capture?.source || !capture.reference || !Array.isArray(capture.wrists_world) ||
        capture.wrists_world.length !== 2) { this.anchor = this.latest = null; return false; }
    const stamp = BigInt(capture.source.original_ns), ref = capture.reference;
    const key = JSON.stringify([capture.source.clock_epoch, ref.epoch, ref.profile_hash,
      capture.model_hash, capture.mount_hash]);
    const wrists = ['left', 'right'].map(side => capture.wrists_world.find(w => w[0] === side));
    if (wrists.some(w => !w || w[1].length !== 3 || w[2].length !== 9 ||
        ![...w[1], ...w[2]].every(Number.isFinite))) { this.anchor = this.latest = null; return false; }
    const current = {stamp, key, frame: BigInt(ref.frame_id), wrists};
    if (this.latest && key === this.latest.key && stamp === this.latest.stamp &&
        current.frame === this.latest.frame) return false;
    const ordered = this.latest && key === this.latest.key && stamp > this.latest.stamp &&
      current.frame > this.latest.frame && stamp - this.latest.stamp <= 250000000n;
    this.latest = current;
    if (!ordered) { this.anchor = current; return false; }
    const quiet = wrists.every((w, side) => {
      const before = this.anchor.wrists[side];
      const distance = Math.hypot(...w[1].map((x, i) => x - before[1][i]));
      const trace = w[2].reduce((sum, x, i) => sum + x * before[2][i], 0);
      const angle = Math.acos(Math.max(-1, Math.min(1, (trace - 1) / 2)));
      return distance <= .001 && angle <= Math.PI / 360;
    });
    if (!quiet) { this.anchor = current; return false; }
    return stamp - this.anchor.stamp >= 100000000n;
  }
}

export async function writeWithBackpressure(stream, raw) {
  if (!stream.write(raw)) await once(stream, 'drain');
}

// Serialized by Playwright into the page. Check and bind at one original time.
export function observeGrabRequestBases() {
  const app=teleopCamera,p=qualification,original=app.control.requestDirectGrab;
  if(p.requestBases!==undefined||typeof original!=='function')throw Error('grab_request_observer_state');
  p.requestBases={left:null,right:null};
  const wrapped=function(...args){
    const [side,shown,point,source,options]=args;
    const rotation=options?.rotationBx===undefined?null:structuredClone(options.rotationBx);
    const id=Reflect.apply(original,this,args);
    if(id!==null){
      if(!['left','right'].includes(side)||typeof id!=='string'||!id.length||id.length>128||
          !Array.isArray(rotation)||rotation.length!==3||rotation.some(row=>!Array.isArray(row)||row.length!==3||!row.every(Number.isFinite)))
        throw Error('grab_request_basis_unavailable');
      if(p.phase!=='acquire')throw Error('grab_request_basis_late');
      if(p.requestBases[side]?.action_id===id)throw Error('grab_request_basis_duplicate');
      p.requestBases[side]={action_id:id,source_ns:String(source),rotation_bx:rotation};
    }
    return id;
  };
  app.control.requestDirectGrab=wrapped;
  p.closeRequestBases=()=>{
    const intact=app.control.requestDirectGrab===wrapped;
    app.control.requestDirectGrab=original;p.requestBases={left:null,right:null};delete p.closeRequestBases;
    if(!intact)throw Error('grab_request_observer_replaced');
  };
}

export function bindFreshGrants() {
  const app = teleopCamera, p = qualification;
  const now = app.nsNow();
  const grants = ['left', 'right'].map(side => app.control.authority(side, BigInt(now)));
  if (grants.some(grant => !grant)) return false;
  const requests=['left','right'].map((side,index)=>{
    const request=p.requestBases?.[side];
    if(!request||request.action_id!==grants[index].actionId)throw Error('grab_request_basis_identity');
    return request;
  });
  p.bindings ??= [];
  for (const [index, side] of ['left', 'right'].entries()) {
    const grant = grants[index];
    const binding = {side, observed_ns: now, anchor: structuredClone(grant.anchor),
      controller_anchor: structuredClone(grant.controllerAnchor), rotation_bx: structuredClone(requests[index].rotation_bx),
      action_id: grant.actionId, reference: grant.reference,
      observation_sequence: grant.observationSequence, stimulus_basis: structuredClone(p.controllerBasis[side]),
      request_basis: structuredClone(requests[index])};
    p.grants[side] = structuredClone(grant.controllerAnchor);
    p.currentGrant[side] = binding;
    p.bindings.push(binding);
    p.requestBases[side]=null;
  }
  p.phase = 'course';
  return true;
}

// Pure physical stimulus mapping. A grant/ACK never starts or rebases this path.
export function controllerPoseAt(THREE, basis, target, gain, attachment) {
  const first = basis.source_goal, g = basis.controller_anchor;
  const B = new THREE.Matrix4().set(...[...basis.rotation_bx[0], 0,
    ...basis.rotation_bx[1], 0, ...basis.rotation_bx[2], 0, 0, 0, 0, 1]);
  const inverse = B.clone().transpose();
  const position = new THREE.Vector3(...target.position).sub(new THREE.Vector3(...first.position))
    .multiplyScalar(1 / gain).applyMatrix4(inverse).add(new THREE.Vector3(...g.position)).toArray();
  const targetR = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...target.orientation));
  const initialR = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...first.orientation)).transpose();
  const c0 = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...g.orientation));
  const orientation = new THREE.Quaternion().setFromRotationMatrix(inverse.clone().multiply(targetR)
    .multiply(initialR).multiply(B).multiply(c0)).toArray();
  const offset = new THREE.Vector3(...attachment);
  const old = offset.clone().applyQuaternion(new THREE.Quaternion(...g.orientation));
  const current = offset.applyQuaternion(new THREE.Quaternion(...orientation));
  return {position: position.map((x, k) => x + old.toArray()[k] - current.toArray()[k]), orientation};
}

// Pure test-stimulus geometry. This supplies no input or motion authority.
export function captureTorso(THREE, capture, geometry) {
  if (!capture || capture.mount_hash !== geometry.mount_hash || capture.source?.clock_epoch !== 'local-monotonic') throw Error('torso_capture_identity');
  const matrix = key => {
    const values = capture[key];
    if (!Array.isArray(values) || values.length !== 16 || !values.every(Number.isFinite) ||
        values.slice(12).some((x, i) => x !== [0,0,0,1][i])) throw Error('torso_capture_transform');
    const m = new THREE.Matrix4().set(...values), r = new THREE.Matrix3().setFromMatrix4(m);
    const gram = r.clone().transpose().multiply(r).elements;
    if (gram.some((x,i) => Math.abs(x - (i % 4 === 0 ? 1 : 0)) > 1e-8) || Math.abs(r.determinant()-1)>1e-8) throw Error('torso_capture_rigid_transform');
    return m;
  };
  const base=matrix('base_world'), left=matrix('left_world'), right=matrix('right_world');
  for (const i of [0,1,2,4,5,6,8,9,10]) if(Math.abs(left.elements[i]-right.elements[i])>1e-10) throw Error('torso_stereo_rotation');
  for (const i of [12,13,14]) left.elements[i]=(left.elements[i]+right.elements[i])/2;
  const head=base.invert().multiply(left).multiply(new THREE.Matrix4().set(...geometry.optical_in_head).invert());
  const value=head.elements[14]-geometry.head_origin_base_z_m;
  if (!Number.isFinite(value) || value < -.57515 || value > -.0252) throw Error('torso_capture_lift_range');
  return value;
}

// Canonical semantic identity shared by original draw strings and capture objects.
export function frameReferenceKey(reference) {
  if(typeof reference==='string')reference=JSON.parse(reference);
  const row=Array.isArray(reference)?reference:[reference?.epoch,reference?.frame_id,reference?.profile_hash];
  if(row.length!==3 || typeof row[0]!=='string' || !row[0] || !Number.isSafeInteger(row[1]) || row[1]<0 || typeof row[2]!=='string' || !row[2])throw Error('exact_frame_reference_required');
  return JSON.stringify(row);
}

// Serialized into the page. Allow only explicitly classified lifecycle epoch changes.
export function observeTorsoCapture(state,capture,source,proof,allowEpoch,key) {
  if(!proof || !capture || proof.epoch!==capture.source?.clock_epoch)throw Error('torso_original_clock_required');
  const [early,late]=proof.bounds(String(capture.source.original_ns),String(source));
  if(late>source || source-early>=500000000n)throw Error('torso_original_capture_freshness');
  const stamp=BigInt(capture.source.original_ns),identity=JSON.stringify([capture.model_hash,capture.mount_hash,capture.reference.profile_hash]);
  const epoch=capture.reference.epoch,frame=capture.reference.frame_id;
  if(state.torsoIdentity && (state.torsoIdentity!==identity || stamp<state.torsoLastNs ||
      (stamp===state.torsoLastNs && key!==state.torsoLastKey) ||
      (stamp>state.torsoLastNs && frame<=state.torsoLastFrame) ||
      (epoch!==state.torsoEpoch && (!allowEpoch || stamp<=state.torsoLastNs))))throw Error('torso_capture_order_or_identity');
  state.torsoIdentity=identity;state.torsoEpoch=epoch;state.torsoLastNs=stamp;state.torsoLastKey=key;state.torsoLastFrame=frame;
}

// Record each immutable capture once across draw/tick paths, without renewing age.
export function recordOriginalCapture(state,capture,received,key) {
  state.captureSeen ??= new Map();
  const payload=JSON.stringify(capture),old=state.captureSeen.get(key);
  if(old!==undefined){if(old!==payload)throw Error('capture_duplicate_payload_changed');return;}
  state.captureSeen.set(key,payload);
  while(state.captureSeen.size>512)state.captureSeen.delete(state.captureSeen.keys().next().value);
  state.captures.push({received_ns:received,capture});
}


// Qualification-only scalar diagnostics. Never drains histories, calls authority,
// reads app.history (which clones), or returns pixels/objects/JSHandles.
export function browserMemoryScalars() {
  const app=globalThis.teleopCamera,p=globalThis.qualification;
  const count=x=>Number.isSafeInteger(x)&&x>=0?x:null;
  const image=app?.view?.atlasTexture?.image,info=app?.view?.renderer?.info;
  const http=app?.http?.snapshot?.() ?? {};
  return {
    original_ns:app?.nsNow?.() ?? null,
    samples:count(p?.samples?.length),draws:count(p?.draws?.length),
    captures:count(p?.captures?.length),markers:count(p?.markers?.length),
    bindings:count(p?.bindings?.length),capture_seen:count(p?.captureSeen?.size),
    atlas_bytes:count(image?.data?.byteLength),atlas_width:count(image?.width),atlas_height:count(image?.height),
    geometries:count(info?.memory?.geometries),textures:count(info?.memory?.textures),programs:count(info?.programs?.length),
    decoder_offered:count(app?.decoder?.offered),decoder_decoded:count(app?.decoder?.decoded),
    decoder_replaced:count(app?.decoder?.replaced),decoder_rejected:count(app?.decoder?.rejected),
    http_pending_actions:count(http.pendingActions),http_pending_poses:count(http.pendingPoses),
    http_pending_offers:count(http.stream?.pendingOffers),http_pending_bytes:count(http.stream?.pendingBytes),
    http_history_dropped:count(http.historyDropped),http_history_drained:count(http.historyDrained),
    frame_drain_end:null,frame_request_drain_end:null,clock_drain_end:null,session_drain_end:null,
    frame_dropped:null,frame_request_dropped:null,clock_dropped:null,session_dropped:null
  };
}

const memoryText=x=>typeof x==='string'?x.slice(0,256):null;
const memoryNumber=x=>typeof x==='number'&&Number.isFinite(x)&&x>=0?x:null;

// One outstanding <=8KiB write, no queue/history. False means explicitly missing
// diagnostics; callbacks/errors cannot affect any original writer/control path.
export class BrowserMemoryJournal {
  constructor(stream,{maxRows=246,maxBytes=4*1024**2,maxRowBytes=8192}={}) {
    this.stream=stream;this.rows=0;this.bytes=0;this.busy=false;this.error=null;this.closed=false;
    this.maxRows=Math.min(246,maxRows);this.maxBytes=Math.min(4*1024**2,maxBytes);
    this.maxRowBytes=Math.min(8192,maxRowBytes);
    stream.on('error',error=>{this.error=memoryText(String(error));this.busy=false;});
  }
  write(row) {
    if(this.closed||this.error||this.busy){this.error ??= this.closed?'writer_closed':'writer_busy';return false;}
    let raw;
    try {raw=Buffer.from(JSON.stringify(row)+'\n');} catch(error){this.error=memoryText(String(error));return false;}
    if(this.rows>=this.maxRows||this.bytes+raw.length>this.maxBytes||raw.length>this.maxRowBytes){
      this.error='scalar_journal_quota';return false;
    }
    this.rows++;this.bytes+=raw.length;this.busy=true;
    try {this.stream.write(raw,error=>{this.busy=false;if(error)this.error=memoryText(String(error));});}
    catch(error){this.busy=false;this.error=memoryText(String(error));return false;}
    return true;
  }
  status(){return {rows:this.rows,bytes:this.bytes,busy:this.busy,error:this.error,closed:this.closed};}
  async close({setTimer=setTimeout,clearTimer=clearTimeout}={}) {
    if(this.closed)return this.status();this.closed=true;
    let timer;
    await new Promise(resolve=>{
      const done=()=>{clearTimer(timer);resolve();};
      timer=setTimer(()=>{this.error ??='writer_close_timeout';this.stream.destroy();resolve();},500);
      try {this.stream.end(done);}catch(error){this.error=memoryText(String(error));this.stream.destroy();done();}
    });
    return this.status();
  }
}

// Existing observation opportunities are the sole scheduler. A deadline never
// cancels/forgets an RPC: pending remains occupied until settlement/owned teardown.
export class BrowserMemoryObserver {
  constructor({browserSession,pageSession,journal,now=()=>process.hrtime.bigint(),
      setTimer=setTimeout,clearTimer=clearTimeout,bindings={},processIdentity=null}) {
    Object.assign(this,{browserSession,pageSession,journal,now,setTimer,clearTimer,bindings,processIdentity});
    this.browser=null;this.page=null;this.pending=null;this.running=false;this.disabled=null;
    this.closed=false;this.last=null;this.target=null;this.isolate=null;this.version=null;
    this.processRoles=null;this.endRoles=false;this.incomplete=0;this.attempts=0;this.activeRow=null;this.interrupted=null;
  }
  due(){
    if(this.closed||this.disabled||this.running||this.pending||
      (this.last!==null&&this.now()-this.last<30000000000n))return false;
    const state=this.journal.status();
    if(state.closed||state.error||state.busy||state.rows>=this.journal.maxRows||state.bytes>=this.journal.maxBytes){
      this.disabled='writer:'+(state.error??(state.busy?'writer_busy':'scalar_journal_capacity'));this.incomplete++;return false;
    }
    return true;
  }
  offer(snapshot,{terminal=false,request_ns=null,response_ns=null,original_snapshot_ns=null,phase=null}={}) {
    if(!this.due())return false;
    this.last=this.now();this.running=true;this.attempts++;
    // _collect owns its rejection. The caller never awaits CDP or this writer.
    const scalar={};
    for(const key of Object.keys(browserMemoryScalars())) {
      const value=snapshot?.[key];
      scalar[key]=key==='original_ns'?(typeof value==='string'&&/^\d{1,30}$/.test(value)?value:null):
        (Number.isSafeInteger(value)&&value>=0?value:null);
    }
    scalar.error=memoryText(snapshot?.error);
    void this._collect({request_host_ns:memoryText(request_ns),response_host_ns:memoryText(response_ns),
      browser_clock:'operator-monotonic',original_snapshot_ns:memoryText(original_snapshot_ns),phase:memoryText(phase),values:scalar},terminal).catch(()=>{this.disabled ??='observer_internal_error';this.incomplete++;});
    return true;
  }
  async _rpc(method,send,project,row) {
    if(this.closed||this.disabled)throw Error('observer_disabled');
    if(this.pending)throw Error('diagnostic_rpc_overlap');
    const bracket={method,request_ns:String(this.now()),response_ns:null,status:'pending'};
    row.requests.push(bracket);
    const slot={method,request_ns:bracket.request_ns};this.pending=slot;
    let late=false;
    const timer=this.setTimer(()=>{
      late=true;bracket.status='timeout_uncancelled';this.disabled='rpc_timeout:'+method;
      row.status='incomplete';this._emit(row);
    },500);
    try {
      const value=await send();
      bracket.response_ns=String(this.now());
      if(!late&&!this.closed&&this.now()-BigInt(bracket.request_ns)>=500000000n) {
        late=true;this.disabled='rpc_timeout:'+method;row.status='incomplete';
        bracket.status='late_after_deadline';this._emit(row);
      }
      if(late||this.closed){bracket.status=late?'late_after_timeout':'settled_after_close';throw Error('observer_late_or_closed');}
      bracket.status='ok';return project(value);
    }catch(error) {
      if(!late&&!this.closed){bracket.response_ns=String(this.now());bracket.status='error';bracket.error=memoryText(String(error));}
      throw error;
    }finally{
      this.clearTimer(timer);
      if(this.pending===slot)this.pending=null;
    }
  }
  _emit(row) {
    if(row.emitted||this.closed)return;row.emitted=true;
    if(row.status==='incomplete')this.incomplete++;
    row.finished_ns=String(this.now());
    const {emitted,...output}=row;
    if(!this.journal.write(output))this.disabled ??='writer:'+this.journal.status().error;
  }
  async _collect(snapshot,terminal) {
    const row={schema:'g4-browser-memory-scalars-v1',status:'complete',host_clock:'monotonic',
      opportunity_ns:String(this.last),bindings:this.bindings,snapshot,requests:[],scope:'owned_page_isolate_not_renderer_pid'};
    this.activeRow=row;
    if(snapshot.values.error){row.status='incomplete';row.error='scalar_snapshot_failed';}
    const rpc=(name,session,project)=>this._rpc(name,()=>session.send(name,{}),project,row);
    try {
      if(!this.browser)this.browser=await this._rpc('attach_browser_session',this.browserSession,x=>x,row);
      if(!this.page)this.page=await this._rpc('attach_page_session',this.pageSession,x=>x,row);
      const target=await rpc('Target.getTargetInfo',this.page,x=>({id:memoryText(x?.targetInfo?.targetId),type:memoryText(x?.targetInfo?.type)}));
      row.target=target;
      if(!target.id||target.type!=='page')throw Error('unsupported_owned_target');
      if(this.target&&this.target!==target.id){this.disabled='target_changed';throw Error('target_changed');}
      this.target=target.id;
      if(!this.version)this.version=await rpc('Browser.getVersion',this.browser,x=>
        Object.fromEntries(['protocolVersion','product','revision','userAgent','jsVersion'].map(k=>[k,memoryText(x?.[k])])));
      row.version=this.version;
      if(!this.processRoles||terminal) {
        row.process_roles=await rpc('SystemInfo.getProcessInfo',this.browser,x=>{
          if(!Array.isArray(x?.processInfo))return {status:'missing',rows:null};
          if(x.processInfo.length>64)throw Error('process_role_count_cap');
          return {status:'observed',rows:x.processInfo.map(p=>({id:memoryNumber(p.id),type:memoryText(p.type),cpuTime:memoryNumber(p.cpuTime),lifetime:this.processIdentity?this.processIdentity(p.id):{status:'unjoined',start_ticks:null}}))};
        });
        this.processRoles=row.process_roles;if(terminal)this.endRoles=true;
      }
      const isolate=await rpc('Runtime.getIsolateId',this.page,x=>memoryText(x?.id));
      row.isolate_id=isolate;
      if(!isolate)throw Error('missing_isolate_id');
      if(this.isolate&&isolate!==this.isolate){this.disabled='isolate_changed';throw Error('isolate_changed');}
      this.isolate=isolate;
      row.heap=await rpc('Runtime.getHeapUsage',this.page,x=>Object.fromEntries(
        ['usedSize','totalSize','embedderHeapUsedSize','backingStorageSize'].map(k=>
          [k,{status:memoryNumber(x?.[k])===null?'unavailable':'observed',value:memoryNumber(x?.[k])}])));
      row.dom=await rpc('Memory.getDOMCounters',this.page,x=>Object.fromEntries(
        ['documents','nodes','jsEventListeners'].map(k=>[k,memoryNumber(x?.[k])])));
    }catch(error) {
      row.status='incomplete';row.error=memoryText(String(error));
      this.disabled ??='command_failed';
    }finally {
      this._emit(row);this.running=false;this.activeRow=null;
    }
  }
  stop(){
    if(this.closed)return;
    if(this.running){
      if(!(this.activeRow?.emitted&&this.activeRow.status==='incomplete'))this.incomplete++;
      this.interrupted={reason:'owned_teardown_during_collection',opportunity_ns:String(this.last),
        pending_method:this.pending?.method??null};
      this.disabled ??='closed_during_collection';
    }
    this.closed=true;
  }
  status(){return {attempts:this.attempts,incomplete:this.incomplete,disabled:this.disabled,closed:this.closed,
    rpc_pending:this.pending?{...this.pending}:null,collection_pending:this.running,interrupted:this.interrupted,
    bindings:this.bindings,target_id:this.target,isolate_id:this.isolate,unique_owned_isolates:this.isolate?1:0,
    end_process_roles:this.endRoles?'observed':'unavailable_cadence_busy_or_failure',journal:this.journal.status()};}
}

// Only the already-reported owned browser PIDs are eligible. Preserve a local
// acquisition bracket; missing start ticks never join a reused PID by guess.
export function browserProcessIdentity(pid,readStat,now=()=>process.hrtime.bigint()) {
  const row={status:'unjoined',start_ticks:null,request_ns:String(now()),response_ns:null};
  try {
    if(!Number.isSafeInteger(pid)||pid<=0||pid>2147483647)throw Error('invalid_reported_pid');
    const raw=readStat(pid);
    if(typeof raw!=='string'||raw.length>8192)throw Error('proc_stat_bound');
    const end=raw.lastIndexOf(')'),first=raw.indexOf(' ');
    if(first<1||raw.slice(0,first)!==String(pid)||end<first)throw Error('proc_stat_identity');
    const ticks=raw.slice(end+1).trim().split(/\s+/)[19];
    if(!/^\d+$/.test(ticks??''))throw Error('proc_stat_start_ticks');
    row.start_ticks=ticks;row.status='observed';
  }catch(error){row.error=String(error).slice(0,256);}
  row.response_ns=String(now());return row;
}
