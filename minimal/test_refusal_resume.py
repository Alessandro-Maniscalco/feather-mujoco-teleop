"""Fresh-goal continuation after a locally refused arm target."""
from pathlib import Path
import sys,time
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from test_runtime import rig,target
from teleop_v2.mapping import Pose,matrix_quaternion

@pytest.mark.parametrize('side',('left','right'))
def test_refused_ik_target_allows_new_goal_without_regrabbing(rig,side):
 """A refused candidate holds one arm; a later fresh goal can resume it."""
 from teleop_v2.workers import Result
 rt,f=rig;f.acquire();peer='right' if side=='left' else 'left'
 target(rt,f,peer)
 class Worker:
  def __init__(self):self.result=None;self.count=0
  def poll(self):result,self.result=self.result,None;return result
  def submit(self,job):
   self.count+=1;now=time.monotonic_ns()
   q=rt.body.state.position[:7] if side=='left' else rt.body.state.position[7:14]
   payload=dict(accepted=self.count>1,target=q.tolist(),configuration=rt.configuration.identity,model=rt.model.identity)
   self.result=Result(job.identity,job.deadline_ns,now,now,payload,None)
   return True
 worker=Worker();rt.workers={side:worker}
 try:
  p,r=rt.last_observation.wrist_in_base(side);goal=Pose(tuple(p),matrix_quaternion(r))
  f.arm(side,goal);rt._arms(time.monotonic_ns());rt._arms(time.monotonic_ns())
  assert rt.stats['ik_refusals']==1 and rt.body.mode(side)!='pursuit'
  assert rt.body.mode(peer)=='pursuit' and rt.supervisor.channels[side].grabbed
  assert rt.supervisor.operator_enabled and not rt.faults
  f.arm(side,goal);rt._arms(time.monotonic_ns());rt._arms(time.monotonic_ns())
  assert rt.body.mode(side)=='pursuit' and rt.stats['targets']==1
  assert rt.supervisor.channels[side].grabbed and rt.supervisor.operator_enabled
 finally:rt.workers={}


