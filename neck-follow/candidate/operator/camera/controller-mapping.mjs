// Metres/radians, xyzw quaternions. Translation gain is independent of visual scale.
import {rigid} from './rgb-view.mjs';
const vec=(x,n)=>{if(!Array.isArray(x)||x.length!==n||!x.every(Number.isFinite))throw Error('Finite vector required');return x.slice();};
const transpose=m=>[m[0],m[3],m[6],m[1],m[4],m[7],m[2],m[5],m[8]];
const multiply=(a,b)=>Array.from({length:9},(_,i)=>{const row=Math.floor(i/3),col=i%3;return a[row*3]*b[col]+a[row*3+1]*b[3+col]+a[row*3+2]*b[6+col];});
const apply=(m,p)=>[0,1,2].map(i=>m[i*3]*p[0]+m[i*3+1]*p[1]+m[i*3+2]*p[2]);

export function quaternionMatrix(q) {
  let [x,y,z,w]=vec(q,4);const norm=Math.hypot(x,y,z,w);
  if(Math.abs(norm-1)>1e-6)throw Error('Unit quaternion required');x/=norm;y/=norm;z/=norm;w/=norm;
  return [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)];
}
function rotation(m) {
  m=vec(m,9);const product=multiply(m,transpose(m));
  if(product.some((x,i)=>Math.abs(x-(i%4===0?1:0))>1e-8))throw Error('Orthonormal rotation required');
  const det=m[0]*(m[4]*m[8]-m[5]*m[7])-m[1]*(m[3]*m[8]-m[5]*m[6])+m[2]*(m[3]*m[7]-m[4]*m[6]);
  if(Math.abs(det-1)>1e-8)throw Error('Proper rotation required');return m;
}
export function matrixQuaternion(m) {
  m=rotation(m);let q;const trace=m[0]+m[4]+m[8];
  if(trace>0){const s=Math.sqrt(trace+1)*2;q=[(m[7]-m[5])/s,(m[2]-m[6])/s,(m[3]-m[1])/s,s/4];}
  else if(m[0]>=m[4]&&m[0]>=m[8]){const s=Math.sqrt(1+m[0]-m[4]-m[8])*2;q=[s/4,(m[1]+m[3])/s,(m[2]+m[6])/s,(m[7]-m[5])/s];}
  else if(m[4]>=m[8]){const s=Math.sqrt(1+m[4]-m[0]-m[8])*2;q=[(m[1]+m[3])/s,s/4,(m[5]+m[7])/s,(m[2]-m[6])/s];}
  else {const s=Math.sqrt(1+m[8]-m[0]-m[4])*2;q=[(m[2]+m[6])/s,(m[5]+m[7])/s,s/4,(m[3]-m[1])/s];}
  const norm=Math.hypot(...q),sign=q[3]<0?-1:1;return q.map(x=>sign*x/norm);
}
export function pose(value) {
  if(!value||typeof value!=='object')throw Error('Pose required');
  const position=vec(value.position,3),orientation=vec(value.orientation,4);quaternionMatrix(orientation);
  return Object.freeze({position:Object.freeze(position),orientation:Object.freeze(orientation)});
}

export const DIRECT_RADIUS_M=.06;
export function gripPoint(controller,attachment=[0,0,0]){
  const p=pose(controller),offset=apply(quaternionMatrix(p.orientation),vec(attachment,3));
  return p.position.map((x,i)=>x+offset[i]);
}

// Nose of the registry's Touch Plus shell, in the left/right gripSpace.
// Unknown profiles retain the configured grip point.
export function tipAttachment(hand,side,attachment=[0,0,0]){
  if(!hand.touchPlus)return attachment;
  const nose=[side==='left'?.006:-.006,-.019,-.049];
  return attachment.map((x,i)=>x+nose[i]);
}

export function opposedControllerNoses(left,right){
  if(!left?.touchPlus||!right?.touchPlus||!left.pose||!right.pose)return false;
  const delta=right.pose.position.map((x,i)=>x-left.pose.position[i]);
  const distance=Math.hypot(...delta);
  if(distance<1e-6)return false;
  const facing=(hand,sign)=>{
    const r=quaternionMatrix(hand.pose.orientation);
    return -(r[2]*delta[0]+r[5]*delta[1]+r[8]*delta[2])*sign>.7*distance;
  };
  return facing(left,1)&&facing(right,-1);
}

const HANDOFF_MIN_LATERAL_M=.0525;
const HANDOFF_MAX_OFFSET_M=.0475;
const HANDOFF_SPEED_M_S=.10;
const taper=(value,full,end)=>{
  const t=Math.max(0,Math.min(1,(end-value)/(end-full)));
  return t*t*(3-2*t);
};
function horizontalRight(head){
  if(!head)return null;
  const r=quaternionMatrix(head.orientation);
  const forwardLength=Math.hypot(r[2],r[8]);
  if(forwardLength>=1e-6)return [r[8]/forwardLength,0,-r[2]/forwardLength];
  const rightLength=Math.hypot(r[0],r[6]);
  return [r[0]/rightLength,0,r[6]/rightLength];
}

// The controller shells leave space between grip origins even at contact.
// Compress lateral spacing near a handoff and preserve height and depth.
export class ControllerClearance {
  #offsets={};#previous=null;#right=null;
  apply(points,engaged,sourceNs,head,compress=true){
    const elapsed=this.#previous===null?0:Math.min(.04,Math.max(0,Number(sourceNs-this.#previous)/1e9));
    this.#previous=sourceNs;
    const pair=points.left&&points.right;
    const delta=pair?points.right.map((x,i)=>x-points.left[i]):[0,0,0];
    // Head motion should not move stationary hands during the same two grabs.
    if(pair&&engaged.left&&engaged.right)this.#right??=horizontalRight(head);
    else this.#right=null;
    const right=this.#right;
    const separation=right?delta[0]*right[0]+delta[2]*right[2]:0;
    const gap=Math.abs(separation);
    const depth=right?Math.abs(delta[2]*right[0]-delta[0]*right[2]):0;
    const limit=Math.max(0,(gap-HANDOFF_MIN_LATERAL_M)/2);
    const desired=right&&compress
      ?Math.min(HANDOFF_MAX_OFFSET_M,limit)*taper(gap,.14,.23)*
        taper(Math.abs(delta[1]),.04,.085)*taper(depth,.065,.13):0;
    const inward=right?right.map(x=>x*Math.sign(separation)):[0,0,0];
    const result={};
    for(const [side,sign] of [['left',1],['right',-1]]){
      if(!points[side]){delete this.#offsets[side];continue;}
      const stored=this.#offsets[side]??[0,0,0];
      const direction=inward.map(x=>sign*x);
      const distance=Math.max(0,direction.reduce((sum,x,i)=>sum+x*stored[i],0));
      const prior=right?direction.map(x=>x*distance):stored;
      const step=direction.map((x,i)=>x*desired-prior[i]);
      const fraction=Math.min(1,HANDOFF_SPEED_M_S*elapsed/(Math.hypot(...step)||1));
      let offset=prior.map((x,i)=>x+step[i]*fraction);
      const length=Math.hypot(...offset);
      // A sudden close approach must never drive the two points past each other.
      if(pair&&right&&length>limit)offset=offset.map(x=>x*limit/length);
      this.#offsets[side]=offset;
      result[side]=points[side].map((x,i)=>x+offset[i]);
    }
    return result;
  }
}
export function directWristProximity(capture,side,pointWorld,{radius=DIRECT_RADIUS_M}={}){
  if(!['left','right'].includes(side)||!Number.isFinite(radius)||radius<=0||radius>.1)throw Error('Direct selection policy required');
  const p=vec(pointWorld,3),row=capture.wrists_world?.find(x=>x[0]===side);
  if(!row)return false;
  return Math.hypot(...vec(row[1],3).map((x,i)=>x-p[i]))<=radius;
}

export function calibrationRotation(head,baseRotation){
  const r=quaternionMatrix(pose(head).orientation),x=-r[2],z=-r[8];
  // Downward gaze does not redefine pitch as forward. At vertical gaze the
  // horizontal right axis still supplies an initial heading.
  const yaw=Math.hypot(x,z)<1e-6?Math.atan2(-r[6],r[0]):Math.atan2(-x,-z),c=Math.cos(yaw),s=Math.sin(yaw);
  const result=multiply(rotation(baseRotation.flat()),[c,0,-s,0,1,0,s,0,c]);
  return [result.slice(0,3),result.slice(3,6),result.slice(6,9)];
}

export class GrabMapping {
  #anchor;#controller;#rotation;#attachment;#gain;
  constructor(anchor,controller,rotationBx,{attachment=[0,0,0],translationGain=2}={}) {
    if(!Array.isArray(rotationBx)||rotationBx.length!==3||rotationBx.some(r=>!Array.isArray(r)||r.length!==3))throw Error('Calibrated3x3 frame required');
    this.#anchor=pose(anchor);this.#controller=pose(controller);this.#rotation=rotation(rotationBx.flat());
    this.#attachment=vec(attachment,3);
    if(!Number.isFinite(translationGain)||translationGain<=0)throw Error('Finite positive translation gain required');
    this.#gain=translationGain;Object.freeze(this);
  }
  goal(value) {
    const current=pose(value),r0=quaternionMatrix(this.#controller.orientation),r=quaternionMatrix(current.orientation);
    const oldOffset=apply(r0,this.#attachment),newOffset=apply(r,this.#attachment);
    const delta=current.position.map((x,i)=>x+newOffset[i]-this.#controller.position[i]-oldOffset[i]);
    const translated=apply(this.#rotation,delta).map((x,i)=>this.#anchor.position[i]+this.#gain*x);
    const relative=multiply(multiply(multiply(this.#rotation,multiply(r,transpose(r0))),transpose(this.#rotation)),quaternionMatrix(this.#anchor.orientation));
    return pose({position:translated,orientation:matrixQuaternion(relative)});
  }
}

// The aim ray picks the displayed image surface. Its hit pixel becomes the
// corresponding capture-camera ray for server-side measured-wrist selection.
// This uses calibrated RGB/capture metadata, never a scene depth map.
export function imageSelectionRay(capture,eye,originWorld,directionWorld,{distance=1}={}) {
  if(!['left','right'].includes(eye)||!Number.isFinite(distance)||distance<.25||distance>4)throw Error('Qualified eye/surface required');
  const origin=vec(originWorld,3),direction=vec(directionWorld,3);if(Math.abs(Math.hypot(...direction)-1)>1e-6)throw Error('Unit aim ray required');
  const T=rigid(capture[eye+'_world']),intr=capture[eye];
  if(!intr||![intr.width,intr.height].every(Number.isSafeInteger)||Math.min(intr.width,intr.height)<1||
      ![intr.fx,intr.fy,intr.cx,intr.cy].every(Number.isFinite)||Math.min(intr.fx,intr.fy)<=0)throw Error('Qualified image intrinsics required');
  const inverse=v=>[0,1,2].map(i=>T[i]*v[0]+T[4+i]*v[1]+T[8+i]*v[2]);
  const p=inverse(origin.map((x,i)=>x-T[i*4+3])),d=inverse(direction);
  if(Math.abs(d[2])<1e-9)return null;const t=(distance-p[2])/d[2];if(t<=0)return null;
  const hit=p.map((x,i)=>x+t*d[i]),pixel=[intr.fx*hit[0]/distance+intr.cx,intr.fy*hit[1]/distance+intr.cy];
  if(!pixel.every(Number.isFinite)||pixel[0]<0||pixel[1]<0||pixel[0]>=intr.width||pixel[1]>=intr.height)return null;
  const ray=[0,1,2].map(i=>T[i*4]*hit[0]+T[i*4+1]*hit[1]+T[i*4+2]*distance),length=Math.hypot(...ray);
  if(!Number.isFinite(length)||length<=0)throw Error('Undefined capture ray');
  return {pixel,ray_origin:[T[3],T[7],T[11]],ray_direction:ray.map(x=>x/length),coordinate_frame:'world'};
}

// Closest intersected measured capture wrist. This is image-target feedback,
// never a grant; the robot also checks current measured drift and authority.
export function measuredWristHit(capture,ray,{radius=.025}={}) {
  if(!Number.isFinite(radius)||radius<=0||radius>.1)throw Error('Finite wrist selection radius required');
  if(!ray)return null;
  const origin=vec(ray.ray_origin,3),direction=vec(ray.ray_direction,3);
  if(Math.abs(Math.hypot(...direction)-1)>1e-6)throw Error('Unit capture selection ray required');
  const hits=[];
  for(const [side,position] of capture.wrists_world??[]){
    if(!['left','right'].includes(side))throw Error('Named measured capture wrist required');
    const delta=vec(position,3).map((x,i)=>x-origin[i]),along=delta.reduce((s,x,i)=>s+x*direction[i],0);
    const perpendicular=delta.reduce((s,x)=>s+x*x,0)-along*along;
    if(along>0&&perpendicular<=radius*radius)hits.push({side,distance:along-Math.sqrt(Math.max(0,radius*radius-perpendicular))});
  }
  hits.sort((a,b)=>a.distance-b.distance||a.side.localeCompare(b.side));
  return hits[0]?.side??null;
}
