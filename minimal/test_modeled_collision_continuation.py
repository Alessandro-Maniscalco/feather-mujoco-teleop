"""Actual geometry-driven candidate refusal and same-grab continuation."""
import json,time
from pathlib import Path
import pytest
from test_runtime import rig,target
from teleop_v2.mapping import Pose,matrix_quaternion
from teleop_v2.ik_targets import ik_target_factory,ArmTargetCollision
from teleop_v2.workers import Result

CASES=json.loads(Path(__file__).with_name('modeled_collision_scenarios.json').read_text())['results']

@pytest.mark.parametrize('case',CASES,ids=lambda c:c['side'])
def test_real_endpoint_collision_refusal_and_fresh_continuation(rig,case):
 rt,f=rig;side=case['side'];peer='right' if side=='left' else 'left'
 validator=ArmTargetCollision(rt.model,allow_hand_floor_contact=True)
 compute=ik_target_factory(rt.configuration,side)
 f.health();rt.step();f.health();f.acquire()
 assert validator(rt.last_observation.qpos,rt.last_observation.qpos[rt.model.qpos_ids])
 f.health();target(rt,f,peer)
 class Worker:
  def __init__(self):self.result=None;self.payloads=[]
  def poll(self):result,self.result=self.result,None;return result
  def submit(self,job):
   started=time.monotonic_ns();payload=compute(job.payload);finished=time.monotonic_ns()
   self.payloads.append(payload);self.result=Result(job.identity,job.deadline_ns,started,finished,payload,None);return True
 worker=Worker();rt.workers={side:worker}
 try:
  f.arm(side,Pose(tuple(case['goal_position']),tuple(case['goal_orientation'])))
  rt._arms(time.monotonic_ns());rt._arms(time.monotonic_ns())
  assert worker.payloads==[{'accepted':False,'reason':'ik:modeled_collision_target'}],worker.payloads
  assert rt.stats['ik_refusals']==1 and rt.body.mode(side)!='pursuit'
  assert rt.body.mode(peer)=='pursuit' and rt.supervisor.channels[side].grabbed
  assert rt.supervisor.operator_enabled and not rt.faults
  time.sleep(.12)  # Keep the new original sample under the 2 m/s target limit.
  f.health();p,r=rt.last_observation.wrist_in_base(side)
  f.arm(side,Pose(tuple(p),matrix_quaternion(r)))
  rt._arms(time.monotonic_ns());rt._arms(time.monotonic_ns())
  assert worker.payloads[-1]['accepted'] and rt.body.mode(side)=='pursuit',worker.payloads
  assert rt.stats['targets']==1 and rt.supervisor.channels[side].grabbed
  assert rt.supervisor.operator_enabled and not rt.faults
 finally:rt.workers={}
