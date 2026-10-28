// WebXR grip/head poses use right/up/back axes; robot NwC is left-positive,
// NpC down-positive. Only the gaze vector supplies yaw/pitch, never roll.
const finite=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(Number.isFinite);
const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
export function gaze(orientation){
  if(!finite(orientation,4)||Math.abs(orientation.reduce((s,x)=>s+x*x,0)-1)>1e-6)throw Error('Unit original head quaternion required');
  const [x,y,z,w]=orientation;
  return [-2*(x*z+y*w),-2*(y*z-x*w),-(1-2*(x*x+y*y))];
}
export function anchor(head,measuredNeck){
  if(!finite(measuredNeck,2))throw Error('Two measured neck angles required');
  const f=gaze(head),horizontal=Math.hypot(f[0],f[2]);
  const [x,y,z,w]=head;
  const yaw=horizontal>=.05?Math.atan2(-f[0],-f[2]):Math.atan2(-2*(x*z-y*w),1-2*(y*y+z*z));
  return Object.freeze({yaw,elevation:0,policy:'gravity_pitch_yaw_reference_v2',neck:Object.freeze(measuredNeck.slice())});
}
export function target(originalOrientation,calibration,previousYaw,lower,upper){
  if(!calibration||calibration.policy!=='gravity_pitch_yaw_reference_v2'||!finite(calibration.neck,2)||!Number.isFinite(calibration.yaw)||!finite(lower,2)||!finite(upper,2)||lower.some((x,i)=>x>=upper[i])||!Number.isFinite(previousYaw))throw Error('Valid yaw reference, gravity pitch and bounds required');
  const f=gaze(originalOrientation),horizontal=Math.hypot(f[0],f[2]);
  const yaw=horizontal>=.05?calibration.neck[0]+wrap(Math.atan2(-f[0],-f[2])-calibration.yaw):previousYaw;
  const pitch=-Math.atan2(f[1],horizontal);
  return [yaw,pitch].map((x,i)=>Math.max(lower[i],Math.min(upper[i],x)));
}
