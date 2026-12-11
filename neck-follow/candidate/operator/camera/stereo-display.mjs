import {latencyProfile} from './latency-profile.mjs';
import {validResetHint} from './control-wire.mjs';
import * as THREE from 'three';
import {FrameSelection,ViewOrigin,rigid,drawingBufferReady} from './rgb-view.mjs';
import {gripPoint,tipAttachment,opposedControllerNoses,directWristProximity,DIRECT_RADIUS_M,pose,ControllerClearance} from './controller-mapping.mjs';

const LABELS=['Ready','Active','Holding','Stopping','Stopped','Resuming','Disconnected','Fault','Disabled','Parking','Parked'];
const matrix=rows=>new THREE.Matrix4().set(...rows);
const MAX_FROZEN_VIDEO_NS=1_500_000_000n; // Display only.
const opticalToXr=new THREE.Matrix4().makeScale(1,-1,-1);
const cameraCenter=c=>{
  const result=matrix(c.left_world);
  return result.setPosition((c.left_world[3]+c.right_world[3])/2,
    (c.left_world[7]+c.right_world[7])/2,(c.left_world[11]+c.right_world[11])/2);
};

const atlasTexture=video=>{
  const texture=video?new THREE.Texture():new THREE.DataTexture(new Uint8Array(4),1,1,THREE.RGBAFormat);
  texture.flipY=true;texture.colorSpace=THREE.SRGBColorSpace;
  texture.minFilter=texture.magFilter=THREE.LinearFilter;texture.generateMipmaps=false;
  return texture;
};

// Consumes exact decoded RGB only. No robot model or scene geometry is loaded.
export class StereoDisplay {
  #latencyProfile=latencyProfile();
  setLatencyProfile(name){this.#latencyProfile=latencyProfile(name);}
  constructor(canvas,{ipd=.064}={}) {
    this.renderer=new THREE.WebGLRenderer({canvas,antialias:true,preserveDrawingBuffer:true});
    this.renderer.setPixelRatio(1);this.renderer.outputColorSpace=THREE.SRGBColorSpace;
    this.renderer.toneMapping=THREE.NoToneMapping;this.renderer.xr.enabled=true;
    this.scene=new THREE.Scene();this.scene.background=new THREE.Color(0);
    this.images=new THREE.Group();this.images.matrixAutoUpdate=false;this.scene.add(this.images);
    this.camera=new THREE.PerspectiveCamera();this.camera.matrixAutoUpdate=false;
    this.rig=new THREE.Group();this.rig.add(this.camera);this.rig.add(this.images);this.scene.add(this.rig);
    this.selection=new FrameSelection();this.origin=new ViewOrigin();this.ipd=ipd;
    this.previewReadRecovery=false;this.lastLiveDrawNs=null;this.displayNotice=null;
    this.frame=null;this.initialCenter=null;this.initialBase=null;this.calibrationHead=new THREE.Matrix4();
    this.placementPolicy='capture-calibrated-v1';
    this.eyes={};this.atlasTexture=atlasTexture(false);this.proof=null;this.label='Disconnected';this.localHead=new THREE.Matrix4();
    this.sampleTarget=null;this.sampleScene=null;this.sampleMaterial=null;this.closed=false;
    this.interaction={input:null,eligible:{},engaged:{},goals:{},attachment:[0,0,0]};this.interactionReceipt=null;this.gripMarkers={};
    this.controllerClearance=new ControllerClearance();
    for(const side of ['left','right']){
      const marker=new THREE.Mesh(new THREE.SphereGeometry(.008,12,8),new THREE.MeshBasicMaterial({color:0x8fd8ff,depthTest:false,toneMapped:false}));
      marker.visible=false;marker.renderOrder=3;this.rig.add(marker);this.gripMarkers[side]=marker;
    }
    for(const [side,layer] of [['left',1],['right',2]]) {
      const geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(12),3));
      geometry.setAttribute('uv',new THREE.BufferAttribute(new Float32Array([0,1,1,1,0,0,1,0]),2));geometry.setIndex([0,1,2,1,3,2]);
      const texture=this.atlasTexture;
      const mesh=new THREE.Mesh(geometry,new THREE.MeshBasicMaterial({map:texture,side:THREE.DoubleSide,toneMapped:false}));
      mesh.frustumCulled=false;mesh.layers.set(layer);this.images.add(mesh);
      const rings=[];
      for(const wrist of ['left','right']) {
        const ring=new THREE.Mesh(new THREE.SphereGeometry(DIRECT_RADIUS_M,16,12),
          new THREE.MeshBasicMaterial({color:0xffb347,transparent:true,opacity:.55,depthTest:false,toneMapped:false}));
        ring.layers.set(layer);ring.matrixAutoUpdate=false;ring.renderOrder=1;this.images.add(ring);rings.push({wrist,ring,projected:false});
      }
      this.eyes[side]={mesh,texture,rings};
    }
    const labelCanvas=document.createElement('canvas');labelCanvas.width=512;labelCanvas.height=96;
    this.labelCanvas=labelCanvas;this.labelTexture=new THREE.CanvasTexture(labelCanvas);this.labelTexture.colorSpace=THREE.SRGBColorSpace;
    this.labelMesh=new THREE.Mesh(new THREE.PlaneGeometry(.28,.0525),new THREE.MeshBasicMaterial({map:this.labelTexture,transparent:true,depthTest:false,toneMapped:false}));
    this.labelMesh.position.set(0,.24,-.8);this.labelMesh.renderOrder=2;this.camera.add(this.labelMesh);this.setLabel('Disconnected');
  }
  setPlacementPolicy(policy) {
    if(!['capture-calibrated-v1','gravity-centered-capture-v1'].includes(policy))throw Error('Explicit view placement policy required');
    if(this.frame&&policy!==this.placementPolicy)throw Error('New disarmed view required for placement policy');
    this.placementPolicy=policy;
  }
  #cameraAnchor(c) {
    const centre=cameraCenter(c);
    if(this.placementPolicy!=='gravity-centered-capture-v1')return centre;
    if(!c.base_world)throw Error('Measured base required for gravity view');
    const base=matrix(c.base_world),up=new THREE.Vector3().setFromMatrixColumn(base,2).normalize();
    const forward=new THREE.Vector3().setFromMatrixColumn(centre,2);
    forward.addScaledVector(up,-forward.dot(up));
    if(forward.lengthSq()<.0025)forward.setFromMatrixColumn(base,0);
    forward.normalize();const right=forward.clone().cross(up).normalize();
    return new THREE.Matrix4().makeBasis(right,up.clone().negate(),forward).setPosition(new THREE.Vector3().setFromMatrixPosition(centre));
  }
  #calibrateView(head) {
    if(this.placementPolicy!=='gravity-centered-capture-v1'){this.calibrationHead.copy(head);return;}
    const forward=new THREE.Vector3(0,0,-1).transformDirection(head);forward.y=0;
    if(forward.lengthSq()<.0025){forward.set(0,0,-1).transformDirection(this.calibrationHead);forward.y=0;}
    forward.normalize();const up=new THREE.Vector3(0,1,0),right=forward.clone().cross(up).normalize();
    this.calibrationHead.makeBasis(right,up,forward.clone().negate()).setPosition(new THREE.Vector3().setFromMatrixPosition(head));
  }
  setLabel(label) {
    if(!LABELS.includes(label))throw Error('Unknown status label');
    this.label=label;const hint=this.displayNotice??this.enableHint;
    const c=this.labelCanvas.getContext('2d');c.clearRect(0,0,512,96);
    c.fillStyle='#10212be6';c.fillRect(0,0,512,96);c.fillStyle='#ffffff';c.font=(hint?'43':'54')+'px sans-serif';c.textAlign='center';c.textBaseline='middle';
    const headline=this.displayNotice&&!['Fault','Stopped','Stopping'].includes(label)?'Hold':label;
    c.fillText(headline,256,hint?29:48);
    if(hint){
      const lines=hint.split('\n');
      if(lines.length===1){c.font='25px sans-serif';c.fillText(lines[0],256,75);}
      else{c.font='17px sans-serif';c.fillText(lines[0],256,64);c.fillText(lines[1],256,84);}
    }
    this.labelTexture.needsUpdate=true;
  }
  setEnableHint(hint){
    if(![null,'Initial alignment failed\nB Stop, reset, then fresh Y','Center sticks; left drive, right lift','Press Y to enable','Release Y, then press to enable','Waiting for controllers and video','Image test; controls disabled','Control link failed; restart operator session','Release Y, then hold 3s to park','Hold Y 3s to park; then enable',
      'Hold Y 3s to restart the sim',
      'Y cannot clear Stop. Release B/grips\nCenter sticks; hold B 2s, release to reset',
      'Stop: waiting for rest; Y cannot resume\nRelease B and grips; center sticks',
      'Park blocked: torso too low\nRaise torso; release Y and retry',
      'Park blocked: floor clearance\nCheck robot pose before retry',
      'Recovery needs a fresh Y press\nRelease Y, release grips; center sticks',
      'Release Y; clear measured overlap, then fresh Y\nIf overlap persists: end MuJoCo preview; restart in Disabled',
      'Clear measured overlap, then fresh Y\nIf overlap persists: end MuJoCo preview; restart in Disabled',
      'Collision check delayed\nRelease Y and grips, then press Y',
      'Collision check delayed\nRelease grips, then press Y',
      'Collision Hold: release grips; center sticks\nPress and HOLD Y to recover',
      'Release Y; if clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green',
      'If clear, press fresh Y to enable\nIf overlap persists, hold Y and grab at green',
      'RECOVERY: collisions NOT enforced\nKeep Y held; release to Hold',
      'RECOVERY: collisions NOT enforced\nRelease Y when clear to resume',
      'RECOVERY: hold Y and grab at green\nRelease Y when clear; collisions resume',
      'Collision recovery: hold Y, then grab\nPlace controller at the robot hand'].includes(hint)&&!validResetHint(hint))throw Error('Unknown Enable hint');
    if(this.enableHint!==hint){this.enableHint=hint;this.setLabel(this.label);}
  }
  accept(decoded) {
    const {frame,rgba}=decoded,c=frame.capture(),w=c.left.width,h=c.left.height;
    if(this.initialCenter&&Boolean(c.base_world)!==Boolean(this.initialBase))throw Error('Measured capture base availability changed');
    this.selection.select(frame);this.frame=frame;this.receipt=decoded.receipt;
    if(!this.initialCenter) {
      this.initialCenter=this.#cameraAnchor(c);this.initialBase=c.base_world?matrix(c.base_world):null;
    }
    this.pendingVideo?.close();this.pendingVideo=null;
    const video=decoded.videoFrame===true;
    if(video===Boolean(this.atlasTexture.isDataTexture)){
      const previous=this.atlasTexture;this.atlasTexture=atlasTexture(video);
      for(const eye of Object.values(this.eyes)){
        eye.texture=this.atlasTexture;eye.mesh.material.map=this.atlasTexture;eye.mesh.material.needsUpdate=true;
      }
      previous.dispose();
    }
    if(video){
      // One stereo atlas is uploaded once and sampled by both eye meshes.
      // The VideoFrame is retained until that upload, replacement or teardown.
      const image=decoded.image;let closed=false;
      const close=()=>{if(!closed){closed=true;image.close();}};
      this.pendingVideo={close};this.atlasTexture.image=image;this.atlasTexture.onUpdate=close;
    }else{
      if(!(rgba instanceof Uint8Array||rgba instanceof Uint8ClampedArray)||rgba.length!==2*w*h*4)
        throw Error('Exact owned RGBA atlas required');
      // Reuse view-owned storage; decoder buffers never alias the display.
      let image=this.atlasTexture.image;
      if(image.width!==2*w||image.height!==h||image.data.length!==rgba.length){
        image={data:new Uint8Array(rgba.length),width:2*w,height:h};this.atlasTexture.image=image;
      }
      image.data.set(rgba);this.atlasTexture.onUpdate=null;
    }
    this.atlasTexture.needsUpdate=true;
    for(const [side,eye]of Object.entries(this.eyes)){
      eye.mesh.geometry.attributes.uv.array.set(frame.surface(side).uv);eye.mesh.geometry.attributes.uv.needsUpdate=true;
      eye.mesh.geometry.attributes.position.array.set(frame.surface(side).positions);eye.mesh.geometry.attributes.position.needsUpdate=true;
      for(const entry of eye.rings) {
        const {wrist,ring}=entry;
        const mark=frame.projectMeasuredWrist(side,wrist);entry.projected=mark!==null;
        const measured=c.wrists_world.find(row=>row[0]===wrist);
        if(mark&&measured){ring.matrix.identity();ring.matrix.setPosition(...measured[1]);}
      }
    }
    this.#placeImages();
    if(decoded.videoFrame!==true)decoded.image?.close();
  }
  #placeImages() {
    if(!this.frame)return;
    const scale=this.frame.visualScale(this.ipd);
    const c=this.frame.capture(),anchor=this.initialCenter.clone();
    if(this.initialBase){
      // Carry the operator's camera origin with measured base/lift motion.
      // Keep measured neck rotation relative to the captured base, so local
      // head motion is immediate and delayed robot neck motion remains real.
      const base=matrix(c.base_world).setPosition(0,0,0);
      anchor.copy(base).multiply(this.initialBase.clone().setPosition(0,0,0).invert())
        .multiply(this.initialCenter.clone().setPosition(0,0,0));
      anchor.setPosition(new THREE.Vector3().setFromMatrixPosition(cameraCenter(c)));
    }
    this.images.matrix.copy(this.calibrationHead).multiply(opticalToXr)
      .multiply(new THREE.Matrix4().makeScale(scale,scale,scale)).multiply(anchor.invert());
  }
  beginView(headMatrix,ipd) {
    const pose=rigid(headMatrix);if(this.frame)this.frame.visualScale(ipd);
    this.#calibrateView(matrix(pose));this.ipd=ipd;this.#placeImages();
  }
  recenter(head,options={}) {
    const full=!Array.isArray(head),headPose=full?pose(head):null,headPosition=full?headPose.position:head;
    this.origin.recenter(headPosition);
    if(full){
      // Align this measured camera to the current viewer. This is a display
      // transform, never an XR reference-space reset or a robot head target.
      this.#calibrateView(new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...headPose.orientation)).setPosition(...headPosition));
      if(this.frame){
        const c=this.frame.capture();this.initialCenter=this.#cameraAnchor(c);
        this.initialBase=c.base_world?matrix(c.base_world):null;
      }
      this.#placeImages();
    }
    // Translate the measured camera centre onto the CURRENT eye origin.
    // Preserve the calibrated heading and the measured robot camera pose.
    // Moving both the image and rig alone was a relative no-op.
    if(!full&&this.frame){
      const c=this.frame.capture(),centre=new THREE.Vector3(
        (c.left_world[3]+c.right_world[3])/2,(c.left_world[7]+c.right_world[7])/2,(c.left_world[11]+c.right_world[11])/2);
      const old=centre.applyMatrix4(this.images.matrix),delta=new THREE.Vector3(...headPosition).sub(old);
      this.calibrationHead.elements[12]+=delta.x;this.calibrationHead.elements[13]+=delta.y;this.calibrationHead.elements[14]+=delta.z;
      this.#placeImages();
    }else if(!full)this.calibrationHead.setPosition(...headPosition);
    const translated=this.origin.view([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]).matrix;
    this.rig.position.set(translated[3],translated[7],translated[11]);
  }
  #setDisplayNotice(notice) {
    if(this.displayNotice===notice)return;
    this.displayNotice=notice;
    this.scene.background.setHex(notice===null?0:0x12202b);
    for(const eye of Object.values(this.eyes))eye.mesh.material.color.setHex(notice===null?0xffffff:0x666666);
    this.setLabel(this.label);
  }

  visible(nowNs) {
    const frame=this.selection.current(nowNs,this.proof,this.#latencyProfile.video);
    this.images.visible=frame!==null;
    if(this.previewReadRecovery){
      const now=BigInt(nowNs);
      if(frame)this.lastLiveDrawNs=now;
      else if(this.lastLiveDrawNs!==null&&now>=this.lastLiveDrawNs&&now-this.lastLiveDrawNs<MAX_FROZEN_VIDEO_NS)
        this.images.visible=true;
      this.#setDisplayNotice(frame?null:this.images.visible?'Video paused · last frame':'Waiting for live video');
    }
    // A dimmed frame is visual only. It never supplies wrist guides, presented
    // frame receipts or motion authorization.
    this.#updateInteraction(nowNs,frame);
    return frame;
  }

  renderTrackingUnavailable() {
    if(!this.previewReadRecovery)return;
    this.images.visible=false;
    this.#setDisplayNotice('Waiting for headset tracking');
    this.renderer.render(this.scene,this.camera);
  }
  setInteraction(input,{eligible={},engaged={},goals={},attachment=[0,0,0],controllerMarkers=false}={}){
    this.interaction=structuredClone({input,eligible,engaged,goals,attachment,controllerMarkers});
  }
  #updateInteraction(nowNs,frame){
    const {input,eligible,engaged,goals,attachment,controllerMarkers}=this.interaction,now=BigInt(nowNs);
    const fresh=input&&input.focus===true&&typeof input.source_ns==='bigint'&&
      input.source_ns<=now&&now-input.source_ns<this.#latencyProfile.input;
    const hovered=new Set(),receipt={mode:'direct_proximity_v1',reference:frame?.reference??null,source_ns:fresh?String(input.source_ns):null,grips:{},measured:{}};
    const capture=frame?.capture();
    this.scene.updateMatrixWorld(true);
    for(const side of ['left','right']){
      const hand=input?.controllers?.[side];
      const marker=this.gripMarkers[side],grabbed=engaged[side]===true;
      const target=!controllerMarkers&&grabbed&&fresh&&hand?.tracked===true?goals[side]:null;
      marker.visible=false;
      if(target&&capture?.base_world){
        const point=new THREE.Vector3(...target).applyMatrix4(matrix(capture.base_world));
        marker.position.copy(point).applyMatrix4(this.images.matrixWorld);
        this.rig.worldToLocal(marker.position);
        marker.visible=true;marker.material.color.setHex(0x59b8ff);
        receipt.grips[side]={point_world:point.toArray(),near:false,green:false,visible:true,engaged:grabbed};
      }
      if((!grabbed||controllerMarkers)&&fresh&&hand?.tracked===true&&hand.pose&&frame){
        const offset=controllerMarkers?tipAttachment(hand,side,attachment):attachment;
        const point=this.sourceGrip(hand.pose,offset);
        const visible=['left','right'].every(eye=>frame.projectMeasuredWrist(eye,side)!==null);
        const near=!grabbed&&visible&&directWristProximity(capture,side,point);
        if(eligible[side]===true&&near)hovered.add(side);
        if(marker.visible)continue;
        marker.position.set(...gripPoint(hand.pose,offset));marker.visible=true;
        marker.material.color.setHex(grabbed?0x59b8ff:hovered.has(side)?0x47ed88:0x8fd8ff);
        receipt.grips[side]={point_world:point,near,green:hovered.has(side),visible:true,engaged:grabbed};
      }
    }
    for(const [eye,objects] of Object.entries(this.eyes)){
      for(const {wrist,ring,projected} of objects.rings){
        ring.visible=frame!==null&&projected&&engaged[wrist]!==true;
        const green=ring.visible&&hovered.has(wrist);ring.material.color.setHex(green?0x47ed88:0xffb347);
        receipt.measured[eye+':'+wrist]={visible:ring.visible,green,measured:true};
      }
    }
    this.interactionReceipt=receipt;
  }
  renderDesktop({eye='left',translation=[0,0,0],orientation=null,yawDegrees=0,width=320,height=240,nowNs,samplingPolicy='source2x_v1'}={}) {
    if(!Array.isArray(translation)||translation.length!==3||!translation.every(Number.isFinite)||!Number.isFinite(yawDegrees)||
      !Number.isSafeInteger(width)||!Number.isSafeInteger(height)||Math.min(width,height)<1||Math.max(width,height)>4096)
      throw Error('Invalid local view');
    if(!['source2x_v1','native_v1'].includes(samplingPolicy))throw Error('Explicit desktop sampling policy required');
    if(orientation!==null&&(!Array.isArray(orientation)||orientation.length!==4||!orientation.every(Number.isFinite)||Math.abs(Math.hypot(...orientation)-1)>1e-6))throw Error('Invalid local head orientation');
    const current=this.visible(nowNs);if(!['left','right'].includes(eye))throw Error('Unknown eye');
    const intr=this.frame?.capture()[eye];if(!intr)return {displayed:false};
    // Three rewrites canvas dimensions even when unchanged. Preserve the
    // drawing buffer across ordinary head/view redraws; resize only the viewport.
    const size=this.renderer.getSize(new THREE.Vector2());
    if(size.x!==width||size.y!==height)this.renderer.setSize(width,height,false);
    const head=orientation===null?new THREE.Matrix4().makeRotationY(THREE.MathUtils.degToRad(yawDegrees)):
      new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...orientation));head.setPosition(...translation);
    const pose=head.clone().multiply(new THREE.Matrix4().makeTranslation((eye==='left'?-1:1)*this.ipd/2,0,0));
    this.localHead.copy(head);this.camera.matrix.copy(pose);this.camera.layers.set(eye==='left'?1:2);this.camera.layers.enable(0);
    this.camera.projectionMatrix.makePerspective(-intr.cx/intr.fx*.03,(intr.width-intr.cx)/intr.fx*.03,
      intr.cy/intr.fy*.03,-(intr.height-intr.cy)/intr.fy*.03,.03,30);
    this.camera.projectionMatrixInverse.copy(this.camera.projectionMatrix).invert();
    // At least two samples per source pixel when the desktop output is near
    // native video resolution. Larger outputs and XR use their native raster.
    const sampling=samplingPolicy==='native_v1'?1:Math.min(2,Math.max(1,Math.ceil(2*Math.max(intr.width/width,intr.height/height))));
    if(sampling===2)this.#renderFiltered(width,height);
    else this.renderer.render(this.scene,this.camera);
    // Observe accumulated GL errors once after drawing and before publishing
    // a presentation witness. Earlier errors remain pending until this read.
    if(!drawingBufferReady(this.renderer.getContext(),width,height)) {
      this.disconnect();return {displayed:false,reason:'drawing_buffer_unavailable'};
    }
    return {displayed:current!==null,reference:current?.reference??null,originalNs:current?String(current.originalNs):null,
      eye,translation,yawDegrees,ipd:this.ipd,label:this.label};
  }
  #renderFiltered(width,height) {
    if(!this.sampleTarget) {
      if(!this.renderer.extensions.has('EXT_color_buffer_float'))throw Error('Qualified image filtering unavailable');
      this.sampleTarget=new THREE.WebGLRenderTarget(width*2,height*2,{type:THREE.HalfFloatType,
        minFilter:THREE.NearestFilter,magFilter:THREE.NearestFilter});
      this.sampleScene=new THREE.Scene();this.sampleCamera=new THREE.OrthographicCamera(-1,1,1,-1,0,1);
      this.sampleMaterial=new THREE.ShaderMaterial({uniforms:{image:{value:this.sampleTarget.texture},step:{value:new THREE.Vector2()}},
        vertexShader:'varying vec2 uv0;void main(){uv0=uv;gl_Position=vec4(position.xy,0.,1.);}',
        fragmentShader:`uniform sampler2D image;uniform vec2 step;varying vec2 uv0;
        void main(){gl_FragColor=.25*(texture2D(image,uv0+vec2(-step.x,-step.y))+texture2D(image,uv0+vec2(step.x,-step.y))+texture2D(image,uv0+vec2(-step.x,step.y))+texture2D(image,uv0+vec2(step.x,step.y)));
        #include <colorspace_fragment>
        }`,depthTest:false,depthWrite:false});
      this.sampleScene.add(new THREE.Mesh(new THREE.PlaneGeometry(2,2),this.sampleMaterial));
    }
    this.sampleTarget.setSize(width*2,height*2);this.sampleMaterial.uniforms.step.value.set(.25/width,.25/height);
    this.renderer.setRenderTarget(this.sampleTarget);
    try {this.renderer.render(this.scene,this.camera);}
    finally {this.renderer.setRenderTarget(null);}
    this.renderer.render(this.sampleScene,this.sampleCamera);
  }
  renderXR(nowNs,viewerPose=null){
    if(this.placementPolicy==='gravity-centered-capture-v1'&&this.interaction.input?.head){
      const head=pose(this.interaction.input.head),position=new THREE.Vector3(...head.position);
      if(viewerPose?.views?.length===2&&this.frame){
        const offsets=viewerPose.views.map(v=>{const p=v.projectionMatrix;
          if(!p||p.length!==16||!Array.from(p).every(Number.isFinite)||p[5]<=0)throw Error('Actual XR projection required for centering');
          return p[9]/p[5];});
        // Native asymmetric eye frusta put the optical axis off viewport centre.
        // Place the intact measured stereo surface on their mean centre ray;
        // do not modify either calibrated projection or source intrinsic.
        const shift=(offsets[0]+offsets[1])*.5*this.frame.visualScale(this.ipd);
        position.addScaledVector(new THREE.Vector3(0,1,0).applyQuaternion(new THREE.Quaternion(...head.orientation)),shift);
      }
      this.calibrationHead.setPosition(position);this.#placeImages();
    }
    const current=this.visible(nowNs),gl=this.renderer.getContext();
    this.renderer.render(this.scene,this.camera);
    // Post-render validation also catches errors queued before this draw.
    if(!drawingBufferReady(gl)){this.disconnect();return {displayed:false,reason:'drawing_buffer_unavailable'};}
    return {displayed:current!==null,reference:current?.reference??null,originalNs:current?String(current.originalNs):null};
  }
  sourceGrip(controller,attachment=[0,0,0]){
    if(!this.frame)throw Error('Captured RGB required for direct selection');
    this.scene.updateMatrixWorld(true);
    return new THREE.Vector3(...gripPoint(controller,attachment)).applyMatrix4(this.rig.matrixWorld)
      .applyMatrix4(this.images.matrixWorld.clone().invert()).toArray();
  }
  captureGripTransform(){
    if(!this.frame?.capture().base_world)throw Error('Measured capture base transform required');
    this.scene.updateMatrixWorld(true);
    const sourceFromXr=this.images.matrixWorld.clone().invert().multiply(this.rig.matrixWorld);
    return matrix(this.frame.capture().base_world).invert().multiply(sourceFromXr);
  }
  registeredGrips(input,attachment,baseFromXr,engaged){
    const points={};
    for(const side of ['left','right']){
      const hand=input.controllers[side];
      if(hand.tracked&&hand.grip)points[side]=gripPoint(hand.pose,tipAttachment(hand,side,attachment));
    }
    const {left,right}=input.controllers;
    const adjusted=this.controllerClearance.apply(points,engaged,input.source_ns,input.head,
      !opposedControllerNoses(left,right));
    return Object.fromEntries(Object.entries(adjusted).map(([side,point])=>
      [side,new THREE.Vector3(...point).applyMatrix4(baseFromXr).toArray()]));
  }
  controlRotation(){
    const e=new THREE.Matrix4().extractRotation(this.captureGripTransform()).elements;
    return [[e[0],e[4],e[8]],[e[1],e[5],e[9]],[e[2],e[6],e[10]]];
  }
  disconnect(){this.selection.disconnect();this.lastLiveDrawNs=null;this.images.visible=false;this.interaction={input:null,eligible:{},engaged:{},goals:{},attachment:[0,0,0]};this.interactionReceipt=null;
    this.controllerClearance=new ControllerClearance();
    for(const marker of Object.values(this.gripMarkers))marker.visible=false;
    this.enableHint=null;this.setLabel('Disconnected');}
  close() {
    if(this.closed)return;this.closed=true;this.renderer.setAnimationLoop(null);this.disconnect();
    this.scene.traverse(object=>{object.geometry?.dispose();object.material?.dispose();});
    this.sampleScene?.traverse(object=>{object.geometry?.dispose();object.material?.dispose();});
    this.pendingVideo?.close();this.pendingVideo=null;
    this.atlasTexture.dispose();
    this.labelTexture.dispose();this.sampleTarget?.dispose();this.renderer.dispose();
  }
}
