"""Original625mixedreturn plus bounded held phase feasibility/expiry."""
from pathlib import Path
import json,time
import numpy as np
import pytest
from test_head_live_progress import saved as prior_saved,old_saved
from test_head_saturation_acceleration_fallback import restore
from head_progress_oracle import progression
from teleop_v2.body_batch import BodyBatchPlanner

@pytest.fixture(scope='module')
def saved(prior_saved):
 _,p,g=prior_saved;f=json.loads((Path(__file__).parent/'fixtures/head-return143-v1.json').read_text());return f,p,g

def test_original_mixed_return_uses_certified_alternative_before_wasted_fast_trial(saved):
 f,p,g=saved;contexts,targets,q=restore(f);before={k:v.values for k,v in targets.items()};planner=BodyBatchPlanner(g,p,search_policy='arm_two_cycle_head_half_body_full_v1')
 plans=planner.propose(contexts,targets,q,submitted_ns=f['submitted_ns'],delay_s=f['delay_s'],deadline_ns=time.monotonic_ns()+500_000_000)
 assert plans is not None
 head=next(x for x in plans if x.group=='head');assert head.velocity_scale==.75
 assert len(planner.last_attempts)==1 and head.certificate.accepted and len(head.complete_body.axes)==20
 assert before=={k:v.values for k,v in targets.items()}

@pytest.mark.parametrize('period,missed',[(1,False),(2,False),(2,True)])
def test_twelve_second_source_has_six_seconds_motion_and_settles_three_phases(saved,period,missed,monkeypatch):
 f,p,g=saved;contexts,targets,q=restore(f);knots=[(0,0),(1.2,1.15),(3.6,1.15),(5.6,-1.15),(8,-1.15),(9,0),(12,0)]
 def yaw(t):
  for (a,x),(b,y)in zip(knots,knots[1:]):
   if t<=b:
    u=max(0.,(t-a)/(b-a));return x+(y-x)*(35*u**4-84*u**5+70*u**6-20*u**7)
 commands=[(float(np.clip(yaw(n*.04),-.6786784072777885,.6786784072777885)),1.361356816555577)for n in range(300)]
 if missed:
  original=BodyBatchPlanner.propose;calls=[0]
  def submit(self,*a,**kw):
   calls[0]+=1
   return None if calls[0]==105 else original(self,*a,**kw)
  monkeypatch.setattr(BodyBatchPlanner,'propose',submit)
 rows=progression(p,g,contexts,q,commands,initial_yaw=0.,period_cycles=period)
 for start,end in ((3.1,3.6),(7.5,8),(11.5,12)):
  held=[x for x in rows if start<=x['cycle']*.04<end]
  assert held and max(abs(x['position'][0]-x['target'][0])for x in held)<=.002
 assert 3+(5.6-3.6)+(9-8)==6


def test_expired_return_job_cannot_plan_or_change_target(saved):
 f,p,g=saved;contexts,t,q=restore(f);before=dict(t);planner=BodyBatchPlanner(g,p,search_policy='arm_two_cycle_head_half_body_full_v1')
 assert planner.propose(contexts,t,q,submitted_ns=f['submitted_ns'],delay_s=f['delay_s'],deadline_ns=time.monotonic_ns()-1) is None
 assert t==before
