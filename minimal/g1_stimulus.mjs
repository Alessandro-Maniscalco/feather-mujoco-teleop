// Called within one page turn. A cached granted list grants no source authority.
export function bindFreshGrants(){
 const app=globalThis.teleopCamera,p=globalThis.qualification,now=BigInt(app.nsNow());
 const values=['left','right'].map(side=>({side,grant:app.control.authority(side,now)}));
 if(values.some(v=>v.grant===null))return false;
 const grants={},bindings=[];
 for(const {side,grant:g} of values){
  grants[side]=structuredClone(g.controllerAnchor);
  bindings.push({side,observed_ns:String(now),anchor:structuredClone(g.anchor),controller_anchor:structuredClone(g.controllerAnchor),rotation_bx:structuredClone(p.rotation),action_id:g.actionId,reference:structuredClone(g.reference),observation_sequence:g.observationSequence});
 }
 p.grants=grants;p.bindings=[...(p.bindings??[]),...bindings];
 if(p.acquisitionTransition){p.phase=p.acquisitionTransition.phase;p.stopStart=now;p.mark(p.acquisitionTransition.marker);p.acquisitionTransition=null;}
 return true;
}
