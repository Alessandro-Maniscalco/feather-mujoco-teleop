"""Arm reserve covers a missed update without extending head/source authority."""
from dataclasses import replace
import json,time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_references import BodyReferences
from teleop_v2.model import PROJECT,SimulationProfile
from test_body_groups import rig,inputs

POLICY='arm_two_cycle_head_half_body_full_v1'

def test_full_arm_reserve_keeps_head_short_and_exact_prefix_and_complete_brakes(rig):
 single,plant,profile,q,initial,_=rig;profile=replace(profile,executor_period_s=.04)
 refs=BodyReferences(initial,profile,plant.model.identity);now=1_000_000_000;snap=refs.snapshot(now,0.)
 targets={name:GroupTarget('position',tuple(float(x)for x in initial.position[ix]+delta),.12)
  for name,ix,delta in(('left',slice(0,7),np.array([.02,0,0,0,0,0,0])),('right',slice(7,14),np.array([.02,0,0,0,0,0,0])),('head',slice(14,16),np.array([.1,-.1])),('torso',slice(16,17),np.array([.005])),('steering',slice(17,20),np.array([.2,-.2,-.3])))}
 results={}
 for policy in ('arm_head_half_body_full_v1',POLICY):
  planner=BodyBatchPlanner(single.geometry,profile,search_policy=policy)
  plans=planner.propose(dict(snap.contexts),targets,q,submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000)
  assert plans is not None,planner.last_attempts
  results[policy]={p.group:p for p in plans}
 revised=results[POLICY]
 assert {n:p.ordinary.duration for n,p in revised.items()}==pytest.approx(dict(left=.08,right=.08,head=.06,torso=.12,steering=.12))
 for name,plan in revised.items():
  old=results['arm_head_half_body_full_v1'][name]
  for t in np.linspace(0,old.ordinary.duration,21):
   for field in ('position','velocity','acceleration'):
    assert np.array_equal(getattr(plan.ordinary.sample(t),field),getattr(old.ordinary.sample(t),field))
  assert plan.certificate.accepted and plan.complete_body is revised['head'].complete_body
  assert plan.certificate is revised['head'].certificate
  end=plan.complete_body.sample(plan.complete_body.duration)
  assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
 # Original200ms expiry may shorten even a .16s proved reserve.
 deadline=now+40_000_000
 assert refs.commit_many(tuple(revised.values()),snap,now,{n:deadline for n in revised})
 for i in range(21):refs.advance(now+(i+1)*2_000_000)
 assert all(refs.mode(n)!='pursuit'for n in revised)

def test_new_horizon_policy_is_explicit_and_only_for40ms_profile(tmp_path):
 raw=json.loads((PROJECT/'profiles/normal-teleop-owner40-continuity-v1-prospective.json').read_text());raw['body_curve_search_policy']=POLICY
 path=tmp_path/'profile.json';path.write_text(json.dumps(raw));profile=SimulationProfile.load(path)
 assert profile.raw['body_curve_search_policy']==POLICY
 raw['executor_period_s']=.03
 raw.pop('candidate_idle_poll_policy');raw.pop('candidate_idle_poll_interval_ns',None)
 path.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(path)

@pytest.mark.parametrize('policy',[POLICY])
def test_park_keeps_full_head_horizon_and_search_order(rig,policy):
 single,plant,profile,q,initial,_=rig;profile=replace(profile,executor_period_s=.04)
 refs=BodyReferences(initial,profile,plant.model.identity);now=1_000_000_000;snap=refs.snapshot(now,0.)
 target=tuple(float(x)for x in initial.position[14:16]+[.1,-.1]);planner=BodyBatchPlanner(single.geometry,profile,search_policy=policy)
 plans=planner.propose(dict(snap.contexts),{'head':GroupTarget('position',target,.16)},q,submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000,prefer_slow_head=True)
 assert plans is not None and plans[0].ordinary.duration==pytest.approx(.16)
 assert planner.last_attempts[0]['divisor']==1


def test_long_arm_attempt_leaves_original_budget_for_shorter_complete_proof(rig,monkeypatch):
 from types import SimpleNamespace
 single,plant,profile,q,initial,_=rig;profile=replace(profile,executor_period_s=.04)
 refs=BodyReferences(initial,profile,plant.model.identity);now=1_000_000_000;snap=refs.snapshot(now,0.)
 targets={'left':GroupTarget('position',tuple(float(x)for x in initial.position[:7]+[.02,0,0,0,0,0,0]),.12)}
 planner=BodyBatchPlanner(single.geometry,profile,search_policy=POLICY);real=planner.single.validator.validate_scheduled;calls=[]
 def refuse_first(whole,origin,*,deadline_ns):
  calls.append((whole,deadline_ns))
  if len(calls)==1:return SimpleNamespace(accepted=False,reason='collision_enclosure',queries=1)
  return real(whole,origin,deadline_ns=deadline_ns)
 monkeypatch.setattr(planner.single.validator,'validate_scheduled',refuse_first)
 absolute=time.monotonic_ns()+500_000_000
 plans=planner.propose(dict(snap.contexts),targets,q,submitted_ns=now,delay_s=0.,deadline_ns=absolute)
 assert plans is not None and plans[0].certificate.accepted
 assert [a['divisor']for a in planner.last_attempts]==[1,2]
 first,second=planner.last_attempts
 assert first['deadline_ns']==min(absolute,first['started_ns']+28_000_000)
 assert second['deadline_ns']<=absolute and plans[0].ordinary.duration==pytest.approx(.04)
 assert plans[0].complete_body is calls[1][0]and plans[0].complete_body is not calls[0][0]
 assert max(abs(plans[0].complete_body.sample(plans[0].complete_body.duration).velocity))<1e-9
