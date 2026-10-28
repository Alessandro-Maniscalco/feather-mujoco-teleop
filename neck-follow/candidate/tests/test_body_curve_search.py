"""Shorter search retains the path prefix, complete proof and original lease."""
from dataclasses import replace
from types import SimpleNamespace
import json,time
import numpy as np
import pytest
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.body_references import BodyReferences
from teleop_v2.model import PROJECT,SimulationProfile
from test_body_groups import rig,inputs

def propose(rig,policy,*,slow=False):
 single,plant,profile,q,initial,_=rig;p=replace(profile,executor_period_s=.04)
 refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000;snap=refs.snapshot(now,0.)
 planner=BodyBatchPlanner(single.geometry,p,search_policy=policy)
 target=tuple(float(x)for x in(initial.position[14:16]+[.1,-.1]))
 plans=planner.propose(dict(snap.contexts),{'head':GroupTarget('position',target,.16)},q,
  submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000,prefer_slow_head=slow)
 assert plans is not None,planner.last_attempts
 return refs,snap,plans,planner

@pytest.mark.parametrize('policy,divisor,duration',[('owner_period_first_v1',8,.04),('half_first_v1',2,.08)])
def test_owner_period_search_preserves_same_Ruckig_prefix_and_complete_braking_proof(rig,policy,divisor,duration):
 _,_,old,_=propose(rig,'long_first_v1');refs,snap,new,planner=propose(rig,policy)
 assert new[0].ordinary.duration==pytest.approx(duration)
 assert planner.last_attempts[0]['divisor']==divisor
 for t in np.linspace(0,.04,21):
  for key in('position','velocity','acceleration'):
   assert np.array_equal(getattr(new[0].ordinary.sample(t),key),getattr(old[0].ordinary.sample(t),key))
 assert new[0].certificate.accepted
 end=new[0].complete_body.sample(new[0].complete_body.duration)
 assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
 now=snap.submitted_ns;deadline=now+40_000_000
 assert refs.commit_many(new,snap,now,{'head':deadline})
 for i in range(21):refs.advance(now+(i+1)*2_000_000)
 assert refs.mode('head')!='pursuit'

@pytest.mark.parametrize('policy',['owner_period_first_v1','half_first_v1','arm_head_half_body_full_v1'])
def test_park_slow_search_keeps_original_long_horizon_order(rig,policy):
 _,_,_,planner=propose(rig,policy,slow=True)
 assert planner.last_attempts[0]['divisor']==1


def test_group_horizons_preserve_the_same_prefix_and_complete_coupled_brake(rig):
 single,plant,profile,q,initial,_=rig;p=replace(profile,executor_period_s=.04)
 refs=BodyReferences(initial,p,plant.model.identity);now=1_000_000_000;snap=refs.snapshot(now,0.)
 targets={name:GroupTarget('position',tuple(float(x)for x in initial.position[ix]+delta),.16)
  for name,ix,delta in(('left',slice(0,7),np.array([.02,0,0,0,0,0,0])),('right',slice(7,14),np.array([.02,0,0,0,0,0,0])),('head',slice(14,16),np.array([.1,-.1])),('torso',slice(16,17),np.array([.005])),('steering',slice(17,20),np.array([.2,-.2,-.3])))}
 results={}
 for policy in('long_first_v1','arm_head_half_body_full_v1'):
  planner=BodyBatchPlanner(single.geometry,p,search_policy=policy)
  plans=planner.propose(dict(snap.contexts),targets,q,submitted_ns=now,delay_s=0.,deadline_ns=time.monotonic_ns()+500_000_000)
  assert plans is not None,planner.last_attempts
  results[policy]={plan.group:plan for plan in plans}
 revised=results['arm_head_half_body_full_v1']
 assert {n:plan.ordinary.duration for n,plan in revised.items()}==pytest.approx({'left':.08,'right':.08,'head':.08,'torso':.16,'steering':.16})
 for name,plan in revised.items():
  old=results['long_first_v1'][name]
  for t in np.linspace(0,plan.ordinary.duration,21):
   for field in('position','velocity','acceleration'):
    assert np.array_equal(getattr(plan.ordinary.sample(t),field),getattr(old.ordinary.sample(t),field))
  assert plan.certificate.accepted
  final=plan.complete_body.sample(plan.complete_body.duration)
  assert max(abs(final.velocity))<1e-9 and max(abs(final.acceleration))<1e-9
 assert refs.commit_many(tuple(revised.values()),snap,now,{n:now+40_000_000 for n in revised})
 for i in range(21):refs.advance(now+(i+1)*2_000_000)
 assert all(refs.mode(name)!='pursuit'for name in revised)

@pytest.mark.parametrize('policy',['unknown',None,True])
def test_search_policy_rejects_undeclared_values(rig,policy):
 single,_,p,_,_,_=rig
 with pytest.raises(ValueError,match='curve_search'):BodyBatchPlanner(single.geometry,replace(p,executor_period_s=.04),search_policy=policy)

def test_short_search_cannot_silently_apply_to_30ms_profile(rig):
 single,_,p,_,_,_=rig
 with pytest.raises(ValueError,match='curve_search'):BodyBatchPlanner(single.geometry,p,search_policy='owner_period_first_v1')

@pytest.mark.parametrize('mutation',[{'body_curve_search_policy':'unknown'},{'executor_period_s':.03}])
def test_short_search_has_one_declared_profile(tmp_path,mutation):
 raw=json.loads((PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-idle1-rest02-v070-head60-prospective.json').read_text())
 # Isolate the search rule from the independently strict40ms idle policy.
 raw.pop('candidate_idle_poll_policy');raw.pop('candidate_idle_poll_interval_ns')
 raw['body_curve_search_policy']='owner_period_first_v1';p=tmp_path/'profile.json';p.write_text(json.dumps(raw));SimulationProfile.load(p)
 raw.update(mutation);p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='curve_search'):SimulationProfile.load(p)
