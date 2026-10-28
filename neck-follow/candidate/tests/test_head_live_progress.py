"""State progression must converge under full unchanged proof, not just one saved proposal."""
from pathlib import Path
import json,time
import numpy as np
import pytest
from test_head_saturation_acceleration_fallback import saved as old_saved,restore
from head_progress_oracle import progression
from teleop_v2.body_batch import BodyBatchPlanner

@pytest.fixture(scope='module')
def saved(old_saved):
 _,p,g=old_saved;f=json.loads((Path(__file__).parent/'fixtures/head-progress-body51-v1.json').read_text());return f,p,g

def run(saved,targets,**kwargs):
 f,p,g=saved;contexts,t,q=restore(f);return progression(p,g,contexts,q,targets,**kwargs)

@pytest.mark.parametrize('sign',[1.,-1.])
@pytest.mark.parametrize('gap',[.019,.001,.0001,1e-7])
def test_new_state_family_converges_without_proof_or_deadline_churn(saved,sign,gap):
 goal=sign*.6786784072777885;targets=[(goal,1.361356816555577)]*25
 rows=run(saved,targets,initial_yaw=goal-sign*gap)
 assert abs(rows[-1]['position'][0]-goal)<.0001
 assert sum(not x['accepted']for x in rows)<=2
 assert max(x['wall_ns']for x in rows)<40_000_000
 assert all(x['target']==list(targets[0])for x in rows)


def test_prospective_six_second_timing_preserves_both_numeric_holds(saved):
 knots=[(0,0),(1.,1.15),(1.8,1.15),(3.8,-1.15),(5.3,-1.15),(6.,0)]
 def yaw(t):
  for (a,x),(b,y)in zip(knots,knots[1:]):
   if t<=b:
    u=max(0.,(t-a)/(b-a));return x+(y-x)*(35*u**4-84*u**5+70*u**6-20*u**7)
 targets=[(float(np.clip(yaw(n*.04),-.6786784072777885,.6786784072777885)),1.361356816555577)for n in range(150)]
 rows=run(saved,targets,initial_yaw=0.)
 for start,end in ((1.3,1.8),(4.8,5.3)):
  held=[x for x in rows if start<=x['cycle']*.04<end]
  assert max(abs(x['position'][0]-x['target'][0])for x in held)<=.002

@pytest.mark.parametrize('sign',[1.,-1.])
def test_original_source_expiry_still_brakes_and_holds(saved,sign):
 goal=sign*.6786784072777885;rows=run(saved,[(goal,1.361356816555577)]*30,initial_yaw=goal-sign*.019,expire_after=2)
 assert all(not x['accepted']for x in rows[2:])
 assert rows[-1]['mode']=='hold'
 assert max(abs(x)for x in rows[-1]['velocity'])==0
 assert max(abs(x)for x in rows[-1]['acceleration'])==0


def test_expired_worker_budget_cannot_prepare_progress(saved):
 f,p,g=saved;contexts,t,q=restore(f);planner=BodyBatchPlanner(g,p,search_policy='arm_two_cycle_head_half_body_full_v1')
 assert planner.propose(contexts,t,q,submitted_ns=f['submitted_ns'],delay_s=f['delay_s'],deadline_ns=time.monotonic_ns()-1) is None
