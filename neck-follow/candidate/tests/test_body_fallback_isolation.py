"""A combined refusal cannot poison the independent arm fallback again."""
import json
from pathlib import Path
import pytest
from teleop_v2.model import PROJECT,SimulationProfile
from test_body_runtime import configuration,inputs
from test_body_worker_fairness import setup

@pytest.mark.parametrize('selected',[False,True])
@pytest.mark.parametrize('failure',['worker_refused','result_time_or_authority'])
def test_independent_fallback_keeps_original_arm_inputs_and_body_fairness(configuration,selected,failure):
 r,now=setup(configuration,True)
 try:
  if selected:r.profile.raw['body_fallback_coupling_policy']='independent_arms_v1'
  r._schedule(now);assert r.pending.channel=='bilateral'and set(r.pending.sources)=={'left','right','head'}
  r._retire(failure);r._schedule(now)
  assert r.pending.channel=='body'and set(r.pending.sources)=={'head'}
  r._retire('admitted');r._schedule(now)
  assert r.pending.channel=='left'
  assert set(r.pending.sources)==({'left'}if selected else{'left','head'})
  assert r.pending.deadlines['left']==now+200_000_000
  assert r.pending.sources['left'].original==1
  assert set(r.workers['left'].jobs[-1].payload['targets'])==(set()if selected else{'head'})
  # A refusal of this independent left job must still yield the healthy right
  # slot. The new mode cannot repeatedly insert another auxiliary failure.
  r._retire(failure);r._schedule(now)
  assert r.pending.channel==('right'if selected else'body')
  if selected:
   assert set(r.pending.sources)=={'right'}and not r.pending.deadlines.get('head')
   r._retire('admitted');r._schedule(now)
   assert r.pending.channel=='body';r._retire('admitted');r._schedule(now)
   assert r.pending.channel=='bilateral'and set(r.pending.sources)=={'left','right'}
   r._retire('admitted');r._schedule(now)
   assert r.pending.channel=='bilateral'and set(r.pending.sources)=={'left','right','head'}
 finally:r.close()

@pytest.mark.parametrize('mutation',[None,'unknown',True,40])
def test_fallback_coupling_selection_is_explicit(tmp_path,mutation):
 raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-continuity-v1-prospective.json').read_text())
 raw['body_fallback_coupling_policy']='independent_arms_v1'if mutation is None else mutation
 path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
 if mutation is None:assert SimulationProfile.load(path).raw['body_fallback_coupling_policy']=='independent_arms_v1'
 else:
  with pytest.raises(ValueError,match='fallback_coupling'):SimulationProfile.load(path)


@pytest.mark.parametrize('side',['left','right'])
def test_lone_arm_fallback_is_independent_without_a_bilateral_cooldown(configuration,side):
 r,now=setup(configuration,True)
 try:
  r.profile.raw['body_fallback_coupling_policy']='independent_arms_v1'
  original=r._offers
  r._offers=lambda t:{k:v for k,v in original(t).items()if k in(side,'body')}
  r._cursor=0 if side=='left'else 1
  r._schedule(now);assert r.pending.channel==side and set(r.pending.sources)=={side,'head'}
  r._retire('result_time_or_authority');assert r._bilateral_cooldown==0
  r._schedule(now);assert r.pending.channel=='body';r._retire('admitted')
  r._schedule(now)
  assert r.pending.channel==side and set(r.pending.sources)=={side}
  r._retire('admitted');r._cursor=0 if side=='left'else 1;r._schedule(now)
  assert r.pending.channel==side and set(r.pending.sources)=={side,'head'}
 finally:r.close()
