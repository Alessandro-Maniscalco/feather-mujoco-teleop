import * as THREE from 'three';
import {STLLoader} from './vendor/STLLoader.js';
import {OrbitControls} from './vendor/OrbitControls.js';
import {makeJointTree,updateJointTree} from './kinematic.js';

const canvas=document.getElementById('view');
const renderer=new THREE.WebGLRenderer({canvas,antialias:true});
renderer.setPixelRatio(Math.min(devicePixelRatio,2));
const scene=new THREE.Scene();scene.background=new THREE.Color('#192739');
const camera=new THREE.PerspectiveCamera(43,900/500,.02,30);
camera.position.set(3.9,2.8,5.5);
const controls=new OrbitControls(camera,canvas);controls.target.set(0,.9,0);controls.update();
scene.add(new THREE.HemisphereLight(0xffffff,0x394c67,2.3));
for(let p of [[4,6,3],[-4,3,-3]]){let l=new THREE.DirectionalLight(0xffffff,2);l.position.set(...p);scene.add(l)}
const floor=new THREE.GridHelper(8,32,0x748ba1,0x34465a);scene.add(floor);
const loader=new STLLoader(),geometries=new Map();let robots=[],latest=null;
loader.setRequestHeader({'X-Check-Token':window.checkToken});
const qRPY=r=>new THREE.Quaternion().setFromEuler(new THREE.Euler(r[0],r[1],r[2],'ZYX'));

function build(model,x){
  let {root,links,joints}=makeJointTree(model);root.rotation.x=-Math.PI/2;root.position.x=x;scene.add(root);
  let allMeshes=[];
  for(let link of model.links){
    let group=links.get(link.name);
    for(let v of link.visuals){
      const material=new THREE.MeshStandardMaterial({color:0xadb6c1,metalness:.45,roughness:.48});
      let mesh=new THREE.Mesh(geometries.get(v.mesh),material);mesh.position.fromArray(v.xyz);mesh.quaternion.copy(qRPY(v.rpy));mesh.scale.fromArray(v.scale);
      group.add(mesh);allMeshes.push(mesh);
    }
  }
  return {root,joints,links,allMeshes};
}

function pose(robot,values,selected,color){
  for(let mesh of robot.allMeshes){mesh.material.color.setHex(0xadb6c1);mesh.material.emissive.setHex(0x000000)}
  updateJointTree(robot,values);
  if(selected){let joint=robot.joints.get(selected);robot.links.get(joint.child).traverse(o=>{if(o.isMesh){o.material.color.setHex(color);o.material.emissive.setHex(color);o.material.emissiveIntensity=.16}})}
}

window.robotPreview=s=>{
  latest=s;if(!robots.length||!s.visual_positions)return;
  const measured=s.visual_positions,expected={...measured,...s.target_rad};
  robots[1].root.visible=s.status!=='teleop_handoff';
  if(s.status==='teleop_handoff')document.getElementById('view-note').textContent='Teleop: measured robot at left. Joint-test endpoint view hidden. Freeze latches operator Stop.';
  pose(robots[0],measured,s.step?.joint,0x46e8ef);pose(robots[1],expected,s.step?.joint,0xffa849);
};
try{
  let r=await fetch('/model',{headers:{'X-Check-Token':window.checkToken}});
  if(!r.ok)throw Error('Actual robot model not bound');
  const model=await r.json();
  let meshes=[...new Set(model.links.flatMap(l=>l.visuals.map(v=>v.mesh)))];
  await Promise.all(meshes.map(async path=>{geometries.set(path,await loader.loadAsync(path))}));
  robots=[build(model,-1.45),build(model,1.45)];
  document.getElementById('view-note').textContent='Left: measured robot. Right: expected endpoint. Cyan/orange highlight the tested link. Drag to orbit; scroll to zoom. Actual URDF meshes, not collision clearance.';
  window.robotModelReady=true;if(latest)window.robotPreview(latest);
  const box=new THREE.Box3();for(let robot of robots)box.expandByObject(robot.root);
  const center=box.getCenter(new THREE.Vector3()),size=box.getSize(new THREE.Vector3());
  camera.aspect=canvas.clientWidth/canvas.clientHeight;camera.updateProjectionMatrix();
  const distance=Math.max(size.y,size.x/camera.aspect)/(2*Math.tan(THREE.MathUtils.degToRad(camera.fov/2)))*1.25;
  camera.position.copy(center).add(new THREE.Vector3(0,.16,1).normalize().multiplyScalar(distance));
  controls.target.copy(center);controls.update();
}catch(e){document.getElementById('view-note').textContent='MODEL PREVIEW FAILED: '+e.message;window.robotModelReady=false}

function render(){
  const width=canvas.clientWidth,height=canvas.clientHeight;
  if(canvas.width!==Math.round(width*renderer.getPixelRatio())||canvas.height!==Math.round(height*renderer.getPixelRatio())){
    renderer.setSize(width,height,false);camera.aspect=width/height;camera.updateProjectionMatrix();
  }
  controls.update();renderer.render(scene,camera);requestAnimationFrame(render);
}
render();
