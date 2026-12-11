// Actual XR frame acquisition. gripSpace supplies direct acquisition and
// wrist motion. Optional targetRaySpace is diagnostic only.
import {pose} from './controller-mapping.mjs';
const transform=t=>pose({position:[t.position.x,t.position.y,t.position.z],
  orientation:[t.orientation.x,t.orientation.y,t.orientation.z,t.orientation.w]});
const button=(pad,index)=>pad?.buttons?.[index]?.pressed===true;
// A failed optional/tracked pose is absence, never an identity pose. Keep its
// original loss visible while independently readable buttons still reach Stop.
const trackedPose=read=>{
  try{const value=read();return value&&!value.emulatedPosition?transform(value.transform):null;}
  catch{return null;}
};
export function acquireXR(frame,session,space,sourceNs){
  if(typeof sourceNs!=='bigint'||sourceNs<0n)throw Error('Original XR acquisition time');
  const sources=Array.from(session.inputSources),seen=new Set();
  const result={source_ns:sourceNs,focus:false,neutral:true,b:false,x:false,y:false,a:false,
    head:null,controllers:{left:{tracked:false,grip:false},right:{tracked:false,grip:false}}};
  // Read buttons before querying any head, grip or optional aim pose.
  for(const source of sources){
    const pad=source.gamepad;if(!pad||pad.mapping!=='xr-standard')continue;
    if(source.handedness==='right'){result.b||=button(pad,5);result.a||=button(pad,4);}
    if(source.handedness==='left'){result.x||=button(pad,4);result.y||=button(pad,5);}
  }
  const head=trackedPose(()=>frame.getViewerPose(space));
  result.head=head;result.focus=head!==null&&session.visibilityState==='visible';
  for(const source of sources){
    const side=source.handedness;if(!['left','right'].includes(side))continue;
    if(seen.has(side)){
      result.controllers[side]={tracked:false,grip:false};result.neutral=false;
      if(side==='left'){result.x=false;result.y=false;}else result.a=false;
      continue;
    }
    seen.add(side);
    const pad=source.gamepad;
    if(!pad||pad.mapping!=='xr-standard')continue;
    if(!source.gripSpace)continue;
    const grip=trackedPose(()=>frame.getPose(source.gripSpace,space));
    const aim=source.targetRaySpace?trackedPose(()=>frame.getPose(source.targetRaySpace,space)):null;
    const tracked=grip!==null;
    const axes=pad.axes;
    if(!axes||axes.length<4||Array.from(axes).some(x=>!Number.isFinite(x)||Math.abs(x)>1)){result.neutral=false;continue;}
    result.neutral&&=Math.abs(axes[2])<=.15&&Math.abs(axes[3])<=.15;
    const trigger=pad.buttons?.[0]?.value;
    if(trigger!==undefined&&(!Number.isFinite(trigger)||trigger<0||trigger>1)){result.neutral=false;continue;}
    const touchPlus=source.profiles?.includes('meta-quest-touch-plus')||
      source.profiles?.includes('meta-quest-touch-plus-v2');
    result.controllers[side]={tracked,grip:button(pad,1),stick:[axes[2],axes[3]],stick_pressed:button(pad,3),...(trigger===undefined?{}:{trigger}),...(tracked?{pose:grip}:{}),
      ...(aim?{aim}:{}),...(touchPlus?{touchPlus:true}:{})};
  }
  return result;
}
