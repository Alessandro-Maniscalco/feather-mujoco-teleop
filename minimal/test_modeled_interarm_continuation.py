import json,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np,pinocchio as pin
from runtime import configuration
from teleop_v2.ik_targets import ArmTargetCollision,ik_target_factory
from teleop_v2.model import ArmIK
from teleop_v2.mapping import Pose,quaternion_matrix
from test_runtime import rig

def test_interarm_candidate_refused_by_real_factory():
 row=json.loads(Path(__file__).with_name('modeled_interarm_scenario.json').read_text())['found']; c=configuration(Path('neck-follow/candidate').resolve());p=c.plant();m=p.model;q=np.array(row['origin']);side=row['side'];goal=Pose(tuple(row['goal_position']),tuple(row['goal_orientation']));v=ArmTargetCollision(m,allow_hand_floor_contact=True)
 assert v(q,q[m.qpos_ids]);observations=[]
 def check(origin,positions):
  clear=v(origin,positions)
  if not clear:
   failed,margin,_,bad=v.native.partition(m.mj,v.data,v.first,v.second,v.thresholds,v.thresholds);j=int(failed[0]);a,b=int(v.first[j]),int(v.second[j]);observations.append((a,b,margin,[m.mj.body(int(m.mj.geom_bodyid[x])).name for x in (a,b)]))
  return clear
 g=pin.SE3(quaternion_matrix(goal.orientation),np.array(goal.position));r=ArmIK(m,position_validator=check,posture_preference=True).solve(q,{side:g},(side,));assert r.reason=='modeled_collision_target';print('FULL_PAIRS',observations)
 assert any(set(n.split('_')[0] for n in item[3])=={'left','right'} for item in observations)
 compute=ik_target_factory(c,side);deadline=time.monotonic_ns()+40_000_000
 output=compute(dict(intent=SimpleNamespace(channel=side,goal=goal),configuration=c.identity,qpos=q,deadline_ns=deadline));print('FACTORY',output);assert output=={'accepted':False,'reason':'ik:modeled_collision_target'}


def test_interarm_refusal_then_valid_target_keeps_grab(rig):
 """Synthetic observation at saved clear posture; no physics or plant qpos writes."""
 from dataclasses import replace
 from test_runtime import target
 from teleop_v2.mapping import GrabMapping,matrix_quaternion
 from teleop_v2.workers import Result
 rt,f=rig;row=json.loads(Path(__file__).with_name('modeled_interarm_scenario.json').read_text())['found'];side=row['side'];peer='right' if side=='left' else 'left';q=np.array(row['origin'])
 compute=ik_target_factory(rt.configuration,side);v=ArmTargetCollision(rt.model,allow_hand_floor_contact=True)
 f.health();rt.step();f.health();f.acquire()
 original=rt.last_observation; poses=rt.model.wrist_poses(q)
 wrists={name:(original.base_position+original.base_rotation@pose.translation,original.base_rotation@pose.rotation) for name,pose in poses.items()}
 rt.last_observation=replace(original,qpos=q,wrists=wrists)
 assert v(q,q[rt.model.qpos_ids])
 anchor=Pose(tuple(poses[side].translation),matrix_quaternion(poses[side].rotation));f.mappings[side]=GrabMapping(anchor,anchor,tuple(map(tuple,np.eye(3))))
 f.health();target(rt,f,peer)
 class Worker:
  def __init__(self):self.result=None;self.payloads=[]
  def poll(self):result,self.result=self.result,None;return result
  def submit(self,job):
   started=time.monotonic_ns();payload=compute(job.payload);finished=time.monotonic_ns();self.payloads.append(payload)
   self.result=Result(job.identity,job.deadline_ns,started,finished,payload,None);return True
 worker=Worker();rt.workers={side:worker}
 try:
  f.arm(side,Pose(tuple(row['goal_position']),tuple(row['goal_orientation'])));rt._arms(time.monotonic_ns());rt._arms(time.monotonic_ns())
  assert worker.payloads==[{'accepted':False,'reason':'ik:modeled_collision_target'}],worker.payloads
  assert rt.body.mode(side)!='pursuit' and rt.body.mode(peer)=='pursuit'
  assert rt.supervisor.channels[side].grabbed and rt.supervisor.operator_enabled and not rt.faults
  time.sleep(.12);f.health();f.arm(side,anchor);rt._arms(time.monotonic_ns());rt._arms(time.monotonic_ns())
  assert worker.payloads[-1]['accepted'] and rt.body.mode(side)=='pursuit',worker.payloads
  assert rt.supervisor.channels[side].grabbed and rt.supervisor.operator_enabled and not rt.faults
 finally:rt.workers={};rt.last_observation=original
