// Control protocol integers retain all64bits. No JSON.parse Number rounding
// may change an original acquisition time, ACK time, generation or frame ID.
const encoder=new TextEncoder(),decoder=new TextDecoder('utf-8',{fatal:true});
export const STAMP=['session_epoch','grab_generation','stop_generation','config_hash','model_hash','scene_revision','calibration_revision'];
export const ACTIONS=new Set(['release','grip','b','y','stop','tracking','focus','neutral','presentation','calibrate','begin_grab','head','body']);
const BOOLS=new Set(['release','grip','b','y','tracking','focus','neutral']);
const LIMIT=(1n<<63n)-1n;

export function readJson(bytes) {
  if(!(bytes instanceof Uint8Array)||bytes.length<1||bytes.length>1200)throw Error('Control packet size');
  const text=decoder.decode(bytes);let offset=0;
  function space(){while(/[\x20\t\r\n]/.test(text[offset]??'!'))offset++;}
  function string(){
    const start=offset++;while(offset<text.length){const c=text[offset++];if(c==='"')return JSON.parse(text.slice(start,offset));if(c==='\\')offset++;}
    throw Error('Unterminated string');
  }
  function value(depth=0) {
    if(depth>12)throw Error('Control JSON depth');space();const c=text[offset];
    if(c==='"')return string();
    if(c==='{'){
      offset++;const object=Object.create(null);space();if(text[offset]==='}'){offset++;return object;}
      while(true){space();if(text[offset]!=='"')throw Error('JSON object key');const key=string();
        if(Object.hasOwn(object,key))throw Error('Duplicate JSON key');space();if(text[offset++]!==':')throw Error('JSON colon');
        object[key]=value(depth+1);space();const sep=text[offset++];if(sep==='}')return object;if(sep!==',')throw Error('JSON separator');}
    }
    if(c==='['){offset++;const array=[];space();if(text[offset]===']'){offset++;return array;}
      while(true){if(array.length>=64)throw Error('JSON array bound');array.push(value(depth+1));space();const sep=text[offset++];if(sep===']')return array;if(sep!==',')throw Error('JSON separator');}}
    for(const [word,result] of [['true',true],['false',false],['null',null]])if(text.startsWith(word,offset)){offset+=word.length;return result;}
    const match=/-?(?:0|[1-9][0-9]*)(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?/.exec(text.slice(offset));
    if(!match||match.index!==0)throw Error('JSON value');offset+=match[0].length;
    if(!/[.eE]/.test(match[0])){if(match[0].replace('-','').length>19)throw Error('Integer bound');return BigInt(match[0]);}
    const number=Number(match[0]);if(!Number.isFinite(number))throw Error('Nonfinite number');return number;
  }
  const result=value();space();if(offset!==text.length)throw Error('Trailing JSON');return result;
}

export function writeJson(value) {
  function write(x,depth=0){
    if(depth>12)throw Error('Control JSON depth');
    if(x===null)return 'null';if(typeof x==='string'||typeof x==='boolean')return JSON.stringify(x);
    if(typeof x==='bigint'){if(x< -LIMIT||x>LIMIT)throw Error('Integer bound');return String(x);}
    if(typeof x==='number'){if(!Number.isFinite(x)||(Number.isInteger(x)&&!Number.isSafeInteger(x)))throw Error('Nonfinite or inexact number');return JSON.stringify(x);}
    if(Array.isArray(x))return '['+x.map(v=>write(v,depth+1)).join(',')+']';
    if(x&&typeof x==='object'&&[Object.prototype,null].includes(Object.getPrototypeOf(x)))
      return '{'+Object.keys(x).map(k=>JSON.stringify(k)+':'+write(x[k],depth+1)).join(',')+'}';
    throw Error('Control JSON type');
  }
  const bytes=encoder.encode(write(value));if(bytes.length>1200)throw Error('Control packet size');return bytes;
}
function exact(x,names){
  if(!x||typeof x!=='object'||Array.isArray(x)||Object.keys(x).sort().join(',')!==names.slice().sort().join(','))throw Error('Control fields');return x;
}
export function identity(x){if(typeof x!=='string'||x.length<1||x.length>128||!/^[\x21-\x7e]+$/.test(x))throw Error('Control identity');return x;}
export function time(x){if(typeof x!=='bigint'||x<0n||x>LIMIT)throw Error('Exact control integer required');return x;}
export function counter(x){const n=time(x);if(n>BigInt(Number.MAX_SAFE_INTEGER))throw Error('Counter requires new session');return Number(n);}
export function vector(x,size){if(!Array.isArray(x)||x.length!==size)throw Error('Control vector');return x.map(v=>{if(!['number','bigint'].includes(typeof v)||!Number.isFinite(Number(v)))throw Error('Control vector');return Number(v);});}
function pose(x){exact(x,['position','orientation']);const p=vector(x.position,3),q=vector(x.orientation,4);if(Math.abs(Math.hypot(...q)-1)>1e-6)throw Error('Control rotation');return {position:p,orientation:q};}
function stamp(x){
  const result={};for(const name of STAMP)result[name]=['session_epoch','config_hash','model_hash'].includes(name)?identity(x[name]):counter(x[name]);return result;
}
function reference(x){exact(x,['epoch','frame_id','profile_hash']);return {epoch:identity(x.epoch),frame_id:counter(x.frame_id),profile_hash:identity(x.profile_hash)};}
function presentation(x){exact(x,['reference','presented_ns','valid_until_ns']);const shown={reference:reference(x.reference),presented_ns:time(x.presented_ns),valid_until_ns:time(x.valid_until_ns)};if(shown.valid_until_ns<shown.presented_ns)throw Error('Presentation interval');return shown;}
function checkChannel(kind,channel){if(!(new Set(['release','grip','tracking','begin_grab']).has(kind)?['left','right']:['global']).includes(channel))throw Error('Control channel');}

export function decodeAction(bytes) {
  const x=readJson(bytes);exact(x,['version','kind','action_type','action_id','robot_id','participant_id','channel','sequence','source_time_ns','clock_epoch','payload',...STAMP]);
  if(x.version!==1n||x.kind!=='action'||!ACTIONS.has(x.action_type))throw Error('Control protocol');
  checkChannel(x.action_type,x.channel);const s=stamp(x);if(x.channel==='global'&&s.grab_generation!==0)throw Error('Global grab generation');
  for(const name of ['action_id','robot_id','participant_id','clock_epoch'])identity(x[name]);
  const sequence=counter(x.sequence),source=time(x.source_time_ns),p=x.payload;
  if(BOOLS.has(x.action_type)) {
    exact(p,['pressed','edge_generation','edge_source_ns']);if(typeof p.pressed!=='boolean'||(x.action_type==='release'&&p.pressed))throw Error('Control state');
    counter(p.edge_generation);if(time(p.edge_source_ns)>source)throw Error('Future input edge');
  }else if(['presentation','begin_grab','head','body'].includes(x.action_type)) {
    exact(p,['presented_frame',...(x.action_type==='begin_grab'?['selection']:x.action_type==='head'?['orientation']:x.action_type==='body'?['controls']:[])]);
    if(presentation(p.presented_frame).presented_ns>source)throw Error('Future presentation');
    if(x.action_type==='head'&&Math.abs(Math.hypot(...vector(p.orientation,4))-1)>1e-6)throw Error('Head orientation');
    if(x.action_type==='body'){
      const withTriggers=p.controls&&Object.hasOwn(p.controls,'triggers');
      const c=exact(p.controls,['left_stick','right_stick','l3','r3',...(withTriggers?['triggers']:[])]);
      if(withTriggers&&(!Array.isArray(c.triggers)||c.triggers.length!==2||
        c.triggers.some(v=>v!==null&&(!['number','bigint'].includes(typeof v)||!Number.isFinite(Number(v))||v<0||v>1))))
        throw Error('Normalized triggers required');
      for(const stick of [c.left_stick,c.right_stick])if(vector(stick,2).some(v=>Math.abs(v)>1))throw Error('Normalized stick required');
      if(typeof c.l3!=='boolean'||typeof c.r3!=='boolean')throw Error('Actual L3/R3 required');
    }
    if(x.action_type==='begin_grab'){
      const direct=p.selection?.mode==='direct_proximity_v1';
      const w=exact(p.selection,['grip_edge_generation','grip_edge_source_ns','coordinate_frame',...(direct?['mode','point_world']:['ray_origin','ray_direction'])]);
      if(w.coordinate_frame!=='world'||time(w.grip_edge_source_ns)>source)throw Error('Selection frame/time');
      counter(w.grip_edge_generation);
      if(direct)vector(w.point_world,3);
      else{vector(w.ray_origin,3);if(Math.abs(Math.hypot(...vector(w.ray_direction,3))-1)>1e-6)throw Error('Selection ray');}
    }
  }else exact(p,[]);
  return {...x,...s,sequence,source_time_ns:source};
}
export function encodeAction(x){const bytes=writeJson({...x,version:1,kind:'action'});decodeAction(bytes);return bytes;}

export function decodeAck(bytes) {
  const x=readJson(bytes);exact(x,['version','kind','action_type','action_id','sequence','robot_id','participant_id','channel','accepted','reason','ack_time_ns','grab_generations','anchor','observation_sequence','reference','reset_serial',...STAMP]);
  if(x.version!==1n||x.kind!=='action_ack'||!ACTIONS.has(x.action_type)||typeof x.accepted!=='boolean')throw Error('ACK protocol');identity(x.reason);
  checkChannel(x.action_type,x.channel);for(const key of ['action_id','robot_id','participant_id'])identity(x[key]);
  const s=stamp(x),grabs=vector(x.grab_generations,2);x.grab_generations.forEach(counter);
  if(s.grab_generation!==(x.channel==='global'?0:grabs[x.channel==='left'?0:1]))throw Error('ACK grab generation');
  const grant=x.action_type==='begin_grab'&&x.accepted;
  if(grant&&(x.anchor===null||x.reference===null||x.observation_sequence===null))throw Error('ACK acquisition evidence');
  if(!grant&&[x.anchor,x.reference,x.observation_sequence].some(v=>v!==null))throw Error('Unexpected acquisition evidence');
  const reset=['reset_acknowledged','reset_ack_rejected'].includes(x.reason);
  if((x.reset_serial!==null&&(x.action_type!=='b'||!reset))||
      (reset&&(x.action_type!=='b'||x.reset_serial===null||counter(x.reset_serial)===0||x.accepted!==(x.reason==='reset_acknowledged'))))throw Error('ACK reset evidence');
  return {...x,...s,sequence:counter(x.sequence),ack_time_ns:time(x.ack_time_ns),grab_generations:grabs,
    anchor:x.anchor===null?null:pose(x.anchor),reference:x.reference===null?null:reference(x.reference),
    observation_sequence:x.observation_sequence===null?null:counter(x.observation_sequence),reset_serial:x.reset_serial===null?null:counter(x.reset_serial)};
}

export function encodeIntent(x) {
  const bound=x.state_binding!==undefined;
  const bytes=writeJson({...x,version:bound?2:1,kind:'intent'}),p=readJson(bytes);
  exact(p,['version','kind','robot_id','session_epoch','participant_id','channel','grab_generation','stop_generation','sequence','source_time_ns','clock_epoch','config_hash','model_hash','scene_revision','calibration_revision','goal','presented_frame',...(bound?['state_binding']:[])]);
  if(bound){if(!Array.isArray(p.state_binding)||p.state_binding.length!==3)throw Error('Physical state binding');p.state_binding.forEach(counter);}
  if(!['left','right'].includes(p.channel))throw Error('Intent channel');stamp(p);
  identity(p.robot_id);identity(p.participant_id);identity(p.clock_epoch);counter(p.sequence);time(p.source_time_ns);pose(p.goal);presentation(p.presented_frame);
  return bytes;
}

export function decodeFeedback(bytes){
  const x=readJson(bytes),v3=x.schema==='operator-feedback-v3',v2=v3||x.schema==='operator-feedback-v2';exact(x,['schema','robot_id','participant_id','stamp','grab_generations','clock_epoch',
    'original_ns','label','observation_sequence','stationary',...(v2?['lifecycle']:[]),...(v3?['reset_blockers']:[])]);
  if(!['operator-feedback-v1','operator-feedback-v2','operator-feedback-v3'].includes(x.schema)||!['Ready','Active','Holding','Stopping','Stopped','Resuming','Disconnected','Fault','Disabled','Parking','Parked'].includes(x.label))throw Error('Feedback schema');
  for(const key of ['robot_id','participant_id','clock_epoch'])identity(x[key]);
  exact(x.stamp,STAMP);const s=stamp(x.stamp);if(s.grab_generation!==0)throw Error('Global feedback stamp');
  if(!Array.isArray(x.grab_generations)||x.grab_generations.length!==2||!Array.isArray(x.stationary)||
    x.stationary.length!==2||x.stationary.some(v=>typeof v!=='boolean')||['Stopped','Parked'].includes(x.label)&&!x.stationary.every(Boolean))throw Error('Measured feedback state');
  if(v3){
    const allowed=['b_release','clock','feedback_left','feedback_right','focus','grip_left','grip_right','health','neutral','rest','tracking_left','tracking_right','unknown','video'];
    const values=x.reset_blockers;
    if(!Array.isArray(values)||values.length>allowed.length||values.some(x=>typeof x!=='string'||!allowed.includes(x))||
       values.some((x,i)=>i>0&&values[i-1]>=x))throw Error('Reset blockers');
  }
  const original=time(x.original_ns);let lifecycle;
  if(v2){
    const l=x.lifecycle;exact(l,['observed_ns','support_enabled','operator_enabled','phase','operation_generation','reason']);
    lifecycle={...l,observed_ns:time(l.observed_ns),operation_generation:counter(l.operation_generation),reason:identity(l.reason)};
    if(lifecycle.observed_ns<original||typeof l.support_enabled!=='boolean'||typeof l.operator_enabled!=='boolean'||
        !['disabled','enabled','parking','supported_hold','parked_disabled'].includes(l.phase))throw Error('Owner lifecycle state');
    const {support_enabled:support,operator_enabled:enabled,phase}=l;
    if(['disabled','parked_disabled'].includes(phase)&&(support||enabled)||
        ['parking','supported_hold'].includes(phase)&&(!support||enabled)||phase==='enabled'&&!support||
        ['Ready','Active'].includes(x.label)&&!enabled||x.label==='Disabled'&&(support||enabled)||
        x.label==='Parking'&&phase!=='parking'||x.label==='Parked'&&phase!=='parked_disabled')throw Error('Owner lifecycle inconsistent');
  }
  return {...x,stamp:s,grab_generations:x.grab_generations.map(counter),original_ns:original,observation_sequence:counter(x.observation_sequence),
    ...(v2?{lifecycle}:{})};
}

// Owner-reported reset diagnostics are descriptive and never grant authority.
const RESET_MESSAGES=Object.freeze({b_release:'Release B',clock:'Check clock',feedback_left:'Check L feedback',feedback_right:'Check R feedback',focus:'Check focus',grip_left:'Check L grip',grip_right:'Check R grip',health:'Check health',neutral:'Check sticks',rest:'Wait for rest',tracking_left:'Check L tracking',tracking_right:'Check R tracking',unknown:'Reset status unknown',video:'Check video'});
const RESET_PREFIX='B: release, hold 2s, release\n';
export function resetHint(blockers,now){
 if(blockers===null)return RESET_PREFIX+'Reset status unavailable';
 if(!Array.isArray(blockers)||blockers.some(x=>!Object.hasOwn(RESET_MESSAGES,x)))throw Error('Invalid reset blockers');
 if(!blockers.length)return RESET_PREFIX+'No current blockers reported';
 const pages=Math.ceil(blockers.length/2),page=Number(now/800_000_000n%BigInt(pages));
 const displayed=blockers.slice(page*2,page*2+2),remaining=blockers.length-displayed.length;
 return RESET_PREFIX+`${page+1}/${pages}: ${displayed.map(x=>RESET_MESSAGES[x]).join(' | ')}${remaining?` (+${remaining} more)`:''}`;
}
export function validResetHint(value){
 if(typeof value!=='string'||!value.startsWith(RESET_PREFIX))return false;
 const tail=value.slice(RESET_PREFIX.length);
 if(['Reset status unavailable','No current blockers reported'].includes(tail))return true;
 const m=/^(\d+)\/(\d+): (.*?)(?: \(\+(\d+) more\))?$/.exec(tail);
 if(!m)return false;
 const page=Number(m[1]),pages=Number(m[2]),items=m[3].split(' | '),remaining=Number(m[4]??0),total=items.length+remaining;
 return total>=1&&total<=Object.keys(RESET_MESSAGES).length&&pages===Math.ceil(total/2)&&page>=1&&page<=pages&&
   items.length===(page===pages&&total%2===1?1:2)&&new Set(items).size===items.length&&items.every(x=>Object.values(RESET_MESSAGES).includes(x));
}
