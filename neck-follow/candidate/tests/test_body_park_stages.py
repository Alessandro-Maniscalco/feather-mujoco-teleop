"""Pure phase selection and complete-path proof; no actuation/timing claim."""
from types import SimpleNamespace
from dataclasses import replace
import numpy as np
import pytest,time
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_batch import BodyBatchPlanner
from teleop_v2.body_groups import BodyReferenceContext,GROUPS,INDICES
from teleop_v2.model import SimulationProfile,PROJECT
from teleop_v2.motion import JointState
from test_body_plant import PARK
from test_body_runtime import configuration,inputs
from test_body_owner40 import selected

def phase_owner():
    r=BodyRuntime.__new__(BodyRuntime);r.supervisor=object();r.period_ns=40_000_000;r._park_stage=None
    r.operations=SimpleNamespace(parking=True,operation=SimpleNamespace(deadline_ns=20_000_000_000))
    r.plant=SimpleNamespace(park_position=np.array(PARK));r.profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-staged-park-prospective.json')
    r.body_profile=BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-prospective.json')
    p=np.array(PARK);p[15]=0.;p[16]+=.02
    r.body=SimpleNamespace(state=JointState.create(p));r.last_observation=SimpleNamespace(arm_position=p[:14].copy(),arm_velocity=np.zeros(14),arm_acceleration=np.zeros(14))
    return r

@pytest.mark.parametrize('fault',['none','reference_position','reference_velocity','reference_acceleration','measured_position','measured_velocity','measured_acceleration'])
def test_head_torso_phase_requires_original_measured_and_reference_arm_settle(fault):
    r=phase_owner();s=r.body.state
    p,v,a=[getattr(s,n).copy()for n in('position','velocity','acceleration')]
    if fault=='reference_position':p[0]+=.003
    if fault=='reference_velocity':v[0]=.0001
    if fault=='reference_acceleration':a[0]=.0001
    if fault=='measured_position':r.last_observation.arm_position[0]+=.003
    if fault=='measured_velocity':r.last_observation.arm_velocity[0]=.003
    if fault=='measured_acceleration':r.last_observation.arm_acceleration[0]=.06
    r.body.state=JointState.create(p,v,a);offer=r._offers(0)['park']
    assert set(offer['targets'])==({'head','torso'}if fault=='none'else{'left','right'})
    assert offer['sources']=={}and set(offer['deadlines'].values())=={20_000_000_000}

def test_second_phase_does_not_restart_from_coupling_and_old_default_remains_concurrent():
    r=phase_owner();r._park_stage='head_torso';r.last_observation.arm_velocity[0]=.003
    assert set(r._offers(0)['park']['targets'])=={'head','torso'}
    r.profile=SimpleNamespace(raw={k:v for k,v in r.profile.raw.items()if k!='operator_park_policy'})
    assert set(r._offers(0)['park']['targets'])=={'left','right','head','torso'}

@pytest.mark.parametrize('stage',['arms','head_torso'])
def test_each_phase_still_proves_all20_coordinates_and_independent_brakes(configuration,stage):
    cfg=selected(configuration);cfg=replace(cfg,root_pose_error_policy='fixed_world_floor_v1',root_errors=(.0002,.0006))
    plant=cfg.plant();geometry=cfg.geometry(plant.model);profile=cfg.load()[1];r=phase_owner()
    p=r.body.state.position.copy()
    if stage=='arms':p[3]-=.3;p[10]+=.3
    r.body.state=JointState.create(p);r.last_observation.arm_position=p[:14].copy();offer=r._offers(0)['park']
    assert offer['park_stage']==stage
    contexts={n:BodyReferenceContext('hold',JointState.create(p[INDICES[n]]),0.,0,None,None)for n in GROUPS}
    q=plant.data.qpos.copy();q[geometry.qids]=p
    planner=BodyBatchPlanner(geometry,profile);now=time.monotonic_ns()
    plans=planner.propose(contexts,offer['targets'],q,submitted_ns=now,delay_s=.16,
        deadline_ns=now+500_000_000,prefer_slow_head=True,proof_budget_after_generation=True)
    assert plans is not None,planner.last_attempts
    assert {x.group for x in plans}==set(offer['targets'])
    assert all(x.certificate.accepted and len(x.complete_body.axes)==20 for x in plans)
    assert all(x.complete_body is plans[0].complete_body and x.certificate is plans[0].certificate for x in plans)
