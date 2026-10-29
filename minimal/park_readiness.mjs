import {decodeAction,decodeAck} from '../neck-follow/candidate/operator/camera/control-wire.mjs';
// Qualification-only join of original post-release health offers and owner ACKs.
export function createParkReadiness(releaseNs,session,profile='local-v1') {
 const limits={'local-v1':200000000n,'wan-mujoco-v1':400000000n,'wan-mujoco-v2':500000000n};
 if(!Object.hasOwn(limits,profile))throw Error('explicit qualification latency profile required');
 const release=BigInt(releaseNs),slots={
  'focus:global':{pending:new Map(),witness:null,fence:release},
  'tracking:left':{pending:new Map(),witness:null,fence:release},
  'tracking:right':{pending:new Map(),witness:null,fence:release},
 };
 const names=['session_epoch','config_hash','model_hash','stop_generation','scene_revision','calibration_revision'];
 const parse=(decoder,bytes)=>{try{return decoder(Buffer.from(bytes,'base64'));}catch{return null;}};
 const fence=(slot,source)=>{if(source>slot.fence)slot.fence=source;};
 const observe=row=>{
  // Acquisition is original evidence even when a closed/failed transport emits no packet.
  for(const sample of row.samples??[]){
   if(typeof sample?.source_ns!=='string'||!/^\d{1,19}$/.test(sample.source_ns))throw Error('invalid original sample time');
   const source=BigInt(sample.source_ns);if(source>9223372036854775807n)throw Error('invalid original sample time');
   if(source<=release)continue;
   if(sample.focus!==true)fence(slots['focus:global'],source);
   for(const side of ['left','right'])if(sample.controllers?.[side]?.tracked!==true)fence(slots[`tracking:${side}`],source);
  }
  for(const r of row.http?.rows??[]){
   if(!['offer-receipt','local-action-rejection'].includes(r.kind)||r.packet?.kind!=='action')continue;
   const a=parse(decodeAction,r.packet.bytes),slot=slots[`${a?.action_type}:${a?.channel}`];
   if(!slot||a.session_epoch!==session||a.source_time_ns<=release)continue;
   if(a.payload?.pressed===false){fence(slot,a.source_time_ns);continue;}
   if(a.payload?.pressed!==true||r.kind!=='offer-receipt'||r.accepted!==true||a.source_time_ns<=slot.fence)continue;
   slot.pending.set(a.action_id,a);
   // At 50 ms state publication this covers more than the original input lifetime.
   if(slot.pending.size>16)slot.pending.delete(slot.pending.keys().next().value);
  }
  for(const r of row.http?.rows??[]){
   if(r.kind!=='ack-receipt'||r.sender!=='simulator'||r.clientAdmitted!==true)continue;
   const ack=parse(decodeAck,r.bytes),slot=slots[`${ack?.action_type}:${ack?.channel}`],a=slot?.pending.get(ack?.action_id);
   if(!a||ack.accepted!==true||ack.reason!=='state_applied'||ack.sequence!==a.sequence||ack.robot_id!==a.robot_id||ack.participant_id!==a.participant_id||names.some(n=>ack[n]!==a[n])||ack.grab_generation!==a.grab_generation)continue;
   if(a.source_time_ns>slot.fence&&(!slot.witness||a.source_time_ns>slot.witness.action.source_time_ns))slot.witness={action:a,ack};
   slot.pending.delete(a.action_id);
  }
 };
 const ready=row=>{
  const state=row.state,now=BigInt(row.original_ns),stamp=state?.stamp,gens=state?.grabGenerations;
  if(state?.enabled!==true||state?.stopped!==false||state?.calibrated!==true||state?.granted?.length!==0||state?.feedback?.label!=='Ready'||!stamp||stamp.session_epoch!==session||!Array.isArray(gens)||gens.length!==2)return false;
  return Object.entries(slots).every(([key,slot],i)=>{
   if(!slot.witness)return false;const {action:a,ack}=slot.witness,source=a.source_time_ns;
   return source>slot.fence&&now>=source&&now-source<limits[profile]&&names.every(n=>a[n]===stamp[n])&&
    ack.grab_generations.every((v,j)=>v===gens[j])&&(key==='focus:global'?a.grab_generation===0:a.grab_generation===gens[i-1]);
  });
 };
 return {observe,ready};
}
