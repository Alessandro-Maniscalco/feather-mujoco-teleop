// Calibrated RGB image surfaces. No scene depth, plant model, transport or motor authority.
// All matrices are row-major optical-to-world (right, down, forward), in metres.
export const VIDEO_LIFETIME_NS = 500_000_000n;
const SIDES = ['left', 'right'];
const I = [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];

function identity(value) {
  if (typeof value !== 'string' || value.length < 1 || new TextEncoder().encode(value).length > 256)
    throw Error('Invalid identity');
  return value;
}
export function ns(value) {
  if (typeof value !== 'string' || !/^(0|[1-9][0-9]{0,18})$/.test(value) || BigInt(value) > (1n<<63n)-1n)
    throw Error('Exact nonnegative nanosecond string required');
  return BigInt(value);
}
function integer(value) {
  if (!Number.isSafeInteger(value) || value < 0) throw Error('Invalid integer');
  return value;
}
export function rigid(matrix) {
  if (!Array.isArray(matrix) || matrix.length !== 16 || !matrix.every(Number.isFinite) ||
      matrix.slice(12).some((x,i) => x !== [0,0,0,1][i])) throw Error('Invalid rigid pose');
  for (let i=0;i<3;i++) for (let j=0;j<3;j++) {
    let dot=0; for (let k=0;k<3;k++) dot+=matrix[i*4+k]*matrix[j*4+k];
    if (Math.abs(dot-(i===j?1:0))>1e-6) throw Error('Invalid rotation');
  }
  const m=matrix, det=m[0]*(m[5]*m[10]-m[6]*m[9])-m[1]*(m[4]*m[10]-m[6]*m[8])+m[2]*(m[4]*m[9]-m[5]*m[8]);
  if (Math.abs(det-1)>1e-6) throw Error('Reflected rotation');
  return matrix.slice();
}
export function point(matrix,p) {
  if (!Array.isArray(p) || p.length!==3 || !p.every(Number.isFinite)) throw Error('Invalid point');
  return [0,1,2].map(i=>matrix[i*4]*p[0]+matrix[i*4+1]*p[1]+matrix[i*4+2]*p[2]+matrix[i*4+3]);
}
function inversePoint(matrix,p) {
  const d=p.map((v,i)=>v-matrix[i*4+3]);
  return [0,1,2].map(i=>matrix[i]*d[0]+matrix[4+i]*d[1]+matrix[8+i]*d[2]);
}
function sideName(side) { if (!SIDES.includes(side)) throw Error('Unknown eye'); return side; }
function calibration(eye) {
  if (!eye || !Number.isSafeInteger(eye.width) || !Number.isSafeInteger(eye.height) ||
      Math.min(eye.width,eye.height)<1 || Math.max(eye.width,eye.height)>2048 ||
      ![eye.fx,eye.fy,eye.cx,eye.cy].every(Number.isFinite) || Math.min(eye.fx,eye.fy)<=0)
    throw Error('Invalid intrinsics');
}
export function frameKey(reference) {
  return JSON.stringify([identity(reference?.epoch),integer(reference?.frame_id),identity(reference?.profile_hash)]);
}

// The caller must authenticate the four-timestamp exchange and retire its epoch.
// No symmetric latency or shared monotonic origin is assumed. Receipt is never capture time.
export class ClockProof {
  constructor({epoch, localSent, sourceReceived, sourceSent, localReceived, lifetime, driftPpm=100}) {
    this.epoch=identity(epoch);
    const a=ns(localSent),b=ns(sourceReceived),c=ns(sourceSent),d=ns(localReceived),life=ns(lifetime);
    integer(driftPpm);
    if (c<b || d<a || life===0n || driftPpm>10000 || d+life>(1n<<63n)-1n) throw Error('Invalid clock exchange');
    this.drift=BigInt(driftPpm);
    const widening=((d-a)*this.drift+999999n)/1000000n;
    this.lower=a-b-widening; this.upper=d-c+widening;
    if (this.lower>this.upper) throw Error('Inconsistent clock exchange');
    this.established=d; this.expires=d+life;
    Object.freeze(this);
  }
  refine(previous) {
    // Same law as the robot proof: retain still-valid knowledge after
    // propagating the declared drift. A slower new exchange cannot erase a
    // tighter causal interval, and a contradiction is a clock fault.
    if(previous===null||previous===undefined)return this;
    if(!(previous instanceof ClockProof)||this.epoch!==previous.epoch||
        this.drift!==previous.drift||this.established<=previous.established)
      throw Error('Clock refinement identity, rate or order');
    if(this.established>previous.expires)return this;
    const widening=((this.established-previous.established)*this.drift+999999n)/1000000n;
    const lower=this.lower>previous.lower-widening?this.lower:previous.lower-widening;
    const upper=this.upper<previous.upper+widening?this.upper:previous.upper+widening;
    if(lower>upper)throw Error('Clock refinement conflict');
    return Object.freeze(Object.assign(Object.create(ClockProof.prototype),{
      epoch:this.epoch,drift:this.drift,lower,upper,established:this.established,expires:this.expires}));
  }
  bounds(original, now) {
    const t=ns(original),n=ns(now);
    if (n<this.established || n>this.expires) throw Error('Clock proof expired or not yet valid');
    const abs=x=>x<0n?-x:x;
    const distance=[n-this.established,abs(t+this.lower-this.established),abs(t+this.upper-this.established)]
      .reduce((a,b)=>a>b?a:b);
    const denominator=1000000n-this.drift;
    const widening=(distance*this.drift+denominator-1n)/denominator;
    return [t+this.lower-widening,t+this.upper+widening];
  }
  boundsAtReceipt(original,received) {
    const now=ns(received),[early,late]=this.bounds(original,received);
    // Authenticated acquisition precedes this actual local packet receipt.
    // Intersect that causal fact with clock uncertainty; never redate source.
    if(early<0n||early>now)throw Error('Clock interval contradicts receipt');
    return [early,late<now?late:now];
  }
}

export class CapturedStereo {
  #capture; #received=null; #receiptBounds=null;
  constructor(metadata, decoded, expected) {
    // Only an exact decoder receipt qualifies pairing. A video element's submit
    // time or requestVideoFrameCallback counter is not such a receipt.
    const m=structuredClone(metadata),c=m?.capture;
    if (m?.schema!=='stereo-rgb-v1' || Object.keys(m).some(k=>!['schema','capture','raster'].includes(k)) ||
        !c || c.model_hash!==identity(expected?.model) || c.mount_hash!==identity(expected?.mount) ||
        c.reference?.profile_hash!==identity(expected?.profile)) throw Error('Capture identity mismatch');
    this.reference=frameKey(c.reference);
    this.originalNs=ns(c.source?.original_ns); identity(c.source.clock_epoch);
    if (Object.keys(c.source).some(k=>!['clock_epoch','original_ns'].includes(k)))
      throw Error('Remote timestamps must not contain receiver clock bounds');
    for (const side of SIDES) {calibration(c[side]); c[side+'_world']=rigid(c[side+'_world']);}
    if(c.base_world!==undefined&&c.base_world!==null)c.base_world=rigid(c.base_world);
    if (c.left.width!==c.right.width || c.left.height!==c.right.height ||
        m.raster?.width!==2*c.left.width || m.raster?.height!==c.left.height ||
        decoded?.width!==m.raster.width || decoded?.height!==m.raster.height ||
        frameKey(decoded?.reference)!==this.reference || ns(decoded.original_ns)!==this.originalNs ||
        decoded.clock_epoch!==c.source.clock_epoch) throw Error('Exact decoded identity/time/raster required');
    const left=c.left_world,right=c.right_world;
    if (left.some((x,i)=>i%4!==3 && Math.abs(x-right[i])>1e-8)) throw Error('Parallel stereo required');
    const delta=[right[3]-left[3],right[7]-left[7],right[11]-left[11]];
    this.baseline=Math.hypot(...delta);
    if (this.baseline<.03-1e-9 || this.baseline>.18+1e-9 || delta.some((x,i)=>Math.abs(x-this.baseline*left[i*4])>1e-8))
      throw Error('Invalid signed baseline');
    if (!Array.isArray(c.wrists_world) || ![0,2].includes(c.wrists_world.length)) throw Error('Invalid measured wrists');
    const seen=new Set();
    for (const [side,p,R] of c.wrists_world) {
      sideName(side); if (seen.has(side) || !Array.isArray(R) || R.length!==9) throw Error('Invalid wrist'); seen.add(side);
      point(I,p); rigid([R[0],R[1],R[2],0,R[3],R[4],R[5],0,R[6],R[7],R[8],0,0,0,0,1]);
    }
    this.#capture=c; Object.freeze(this);
  }
  capture() {return structuredClone(this.#capture);}
  noteReceipt(received) {
    if(this.#received!==null)throw Error('Original frame receipt is immutable');
    this.#received=ns(received);
  }
  visualScale(ipd) {
    if (!Number.isFinite(ipd) || ipd<.04 || ipd>.09) throw Error('Unqualified viewer IPD');
    return ipd/this.baseline;
  }
  usable(now, proof, lifetime=VIDEO_LIFETIME_NS) {
    if(lifetime!==VIDEO_LIFETIME_NS&&lifetime!==1_000_000_000n)throw Error('Explicit capture lifetime required');
    if (!(proof instanceof ClockProof) || proof.epoch!==this.#capture.source.clock_epoch) return false;
    try {
      const n=ns(now),[early,late]=proof.bounds(String(this.originalNs),now);
      if(this.#received===null)return early>=0n && late<=n && n-early<lifetime;
      if(this.#received>n||early<0n||early>this.#received)return false;
      if(this.#receiptBounds===null)this.#receiptBounds=Object.freeze([early,late<this.#received?late:this.#received]);
      const [originalEarly,originalLate]=this.#receiptBounds;
      return early<=originalLate&&late>=originalEarly&&n-originalEarly<lifetime;
    } catch {return false;}
  }
  validUntilNs(now,proof,lifetime=VIDEO_LIFETIME_NS) {
    if(!this.usable(now,proof,lifetime))throw Error('Fresh original frame required');
    return (this.#receiptBounds?.[0]??proof.bounds(String(this.originalNs),now)[0])+lifetime;
  }
  surfacePoint(side,u,v,distance=1) {
    sideName(side);
    if (![u,v,distance].every(Number.isFinite) || distance<.25 || distance>4) throw Error('Invalid image surface');
    const c=this.#capture,g=c[side];
    return point(c[side+'_world'],[(u-g.cx)*distance/g.fx,(v-g.cy)*distance/g.fy,distance]);
  }
  surface(side,distance=1) {
    const c=this.#capture,g=c[sideName(side)],left=side==='left'?0:.5,right=left+.5;
    const positions=new Float32Array([[0,0],[g.width,0],[0,g.height],[g.width,g.height]]
      .flatMap(([u,v])=>this.surfacePoint(side,u,v,distance)));
    if (!positions.every(Number.isFinite)) throw Error('Unrepresentable image surface');
    return {positions,
      uv:new Float32Array([left,1,right,1,left,0,right,0]),index:new Uint16Array([0,1,2,1,3,2]),
      side,reference:this.reference,originalNs:String(this.originalNs),distance,sceneDepth:false};
  }
  projectMeasuredWrist(eye,wrist,distance=1) {
    sideName(eye); sideName(wrist);
    const c=this.#capture,entry=c.wrists_world.find(row=>row[0]===wrist);
    if (!entry) return null;
    const p=inversePoint(c[eye+'_world'],entry[1]),g=c[eye];
    if (p[2]<=0) return null;
    const u=g.fx*p[0]/p[2]+g.cx,v=g.fy*p[1]/p[2]+g.cy;
    if (u<0 || v<0 || u>=g.width || v>=g.height) return null;
    return {pixel:[u,v],surface:this.surfacePoint(eye,u,v,distance),reference:this.reference,
      originalNs:String(this.originalNs),measured:true,sceneDepth:false};
  }
  projectGoalInBase(eye,goal,distance=1) {
    sideName(eye);
    const c=this.#capture;
    if(!c.base_world)return null;
    const world=point(c.base_world,goal.position),p=inversePoint(c[eye+'_world'],world),g=c[eye];
    if(p[2]<=0)return null;
    const u=g.fx*p[0]/p[2]+g.cx,v=g.fy*p[1]/p[2]+g.cy;
    if(u<0||v<0||u>=g.width||v>=g.height)return null;
    return {pixel:[u,v],surface:this.surfacePoint(eye,u,v,distance),reference:this.reference,
      originalNs:String(this.originalNs),measured:false,sceneDepth:false};
  }
}

// One immutable frame at a time. A new epoch retires the old one permanently
// for this session. Raster/profile/clock changes need a fresh disarmed route.
export class FrameSelection {
  #frame=null; #epochs=new Set(); #epoch=null; #lastId=-1; #lastTime=-1n; #format=null;
  select(frame) {
    if (!(frame instanceof CapturedStereo)) throw Error('Qualified frame object required');
    const c=frame.capture(),epoch=c.reference.epoch;
    const format=JSON.stringify([c.model_hash,c.mount_hash,c.reference.profile_hash,c.source.clock_epoch,c.left,c.right]);
    if (this.#format!==null && format!==this.#format) throw Error('New disarmed route required');
    if ((epoch===this.#epoch&&c.reference.frame_id<=this.#lastId) || frame.originalNs<=this.#lastTime) throw Error('Nonadvancing frame');
    if (epoch!==this.#epoch) {
      if (this.#epochs.has(epoch) || this.#epochs.size>=1024) throw Error('Retired or exhausted epoch');
      this.#epochs.add(epoch); this.#epoch=epoch;
    }
    this.#format=format; this.#lastId=c.reference.frame_id; this.#lastTime=frame.originalNs; this.#frame=frame;
  }
  current(now,proof,lifetime=VIDEO_LIFETIME_NS) {return this.#frame?.usable(now,proof,lifetime)?this.#frame:null;}
  disconnect() {this.#frame=null;}
}

// Display origin only. Raw XR samples and robot control stamps do not change.
export class ViewOrigin {
  #translation=[0,0,0]; #revision=0;
  recenter(headPosition) {
    point(I,headPosition);
    this.#translation=headPosition.map(x=>-x); this.#revision++;
  }
  view(headOpticalWorld) {
    const result=rigid(headOpticalWorld);
    for (let i=0;i<3;i++) result[i*4+3]+=this.#translation[i];
    return {matrix:result,revision:this.#revision};
  }
}
// A render function returning is not proof that its drawing buffer survived.
export function drawingBufferReady(gl,width,height) {
  try {
    if(!gl||gl.isContextLost()||!Number.isSafeInteger(gl.drawingBufferWidth)||!Number.isSafeInteger(gl.drawingBufferHeight)||
      gl.drawingBufferWidth<1||gl.drawingBufferHeight<1)return false;
    if(width!==undefined&&(!Number.isSafeInteger(width)||width<1||gl.drawingBufferWidth!==width))return false;
    if(height!==undefined&&(!Number.isSafeInteger(height)||height<1||gl.drawingBufferHeight!==height))return false;
    return gl.getError()===gl.NO_ERROR;
  }catch{return false;}
}

export function drawMatchesFrame(draw,frame) {
  return frame instanceof CapturedStereo&&draw?.displayed===true&&
    draw.reference===frame.reference&&draw.originalNs===String(frame.originalNs);
}
