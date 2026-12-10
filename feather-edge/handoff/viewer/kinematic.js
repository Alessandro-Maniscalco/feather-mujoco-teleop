// Shared viewer transforms. Tested against native Pinocchio link frames.
import * as THREE from './vendor/three.core.js';

export function makeJointTree(model){
  const root=new THREE.Group(),links=new Map(),joints=new Map();
  for(let link of model.links)links.set(link.name,new THREE.Group());
  const children=new Set(model.joints.map(j=>j.child));
  for(let [name,link]of links)if(!children.has(name))root.add(link);
  for(let j of model.joints){
    const placement=new THREE.Group();placement.position.fromArray(j.xyz);
    placement.quaternion.setFromEuler(new THREE.Euler(...j.rpy,'ZYX'));
    const motion=new THREE.Group();placement.add(motion);motion.add(links.get(j.child));links.get(j.parent).add(placement);
    joints.set(j.name,{...j,motion});
  }
  return {root,links,joints};
}

export function updateJointTree(robot,values){
  for(let [name,j]of robot.joints){
    if(j.type==='fixed')continue;
    const value=values[name];if(!Number.isFinite(value))throw Error('Missing model joint '+name);
    const axis=new THREE.Vector3(...j.axis).normalize();
    if(j.type==='prismatic')j.motion.position.copy(axis.multiplyScalar(value));
    else j.motion.quaternion.setFromAxisAngle(axis,value);
  }
  robot.root.updateMatrixWorld(true);
}
