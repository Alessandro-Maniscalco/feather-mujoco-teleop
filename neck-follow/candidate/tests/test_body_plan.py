"""Complete actual-source20-axis ordinary/independent-brake proposals."""
import json,time
import numpy as np
import pytest
from teleop_v2.body_plan import BodyPlanner
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT,RobotModel,SimulationProfile
from teleop_v2.motion import JointState


@pytest.fixture(scope='module')
def rig():
    p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-limits-prospective.json')
    model=RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json'))
    g=BodyGeometry(model);planner=BodyPlanner(g,p)
    q=np.array(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])
    return planner,g,p,q


def test_full_source_torso_segment_and_all_abort_paths_end_at_rest(rig):
    planner,g,p,q=rig;state=JointState.create(q[g.qids]);goal=state.position.copy();goal[16]+=.05
    result=planner.propose(state,goal,q,.12,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None
    assert result.ordinary.duration==pytest.approx(.12) and result.profile_identity==p.identity
    assert result.certificate.accepted and result.certificate.proof_kind=='scheduled'
    end=result.scheduled.sample(result.scheduled.duration)
    assert np.max(abs(end.velocity))<1e-9 and np.max(abs(end.acceleration))<1e-9
    assert np.max(abs(result.ordinary.sample(0).position-state.position))<1e-12
    assert result.ordinary.sample(.12).position[16]>state.position[16]


def test_expired_worker_drift_or_bad_target_cannot_create_a_plan(rig):
    planner,g,p,q=rig;state=JointState.create(q[g.qids]);goal=state.position.copy();goal[16]+=.05
    assert planner.propose(state,goal,q,.12,deadline_ns=time.monotonic_ns()) is None
    moved=q.copy();moved[g.qids[16]]+=.00051
    assert planner.propose(state,goal,moved,.12,deadline_ns=time.monotonic_ns()+200_000_000) is None
    goal[16]=p.upper[16]+.0001
    assert planner.propose(state,goal,q,.12,deadline_ns=time.monotonic_ns()+200_000_000) is None


def test_already_reached_and_substep_terminal_paths_have_a_fully_proved_finite_hold(rig):
    planner,g,p,q=rig;state=JointState.create(q[g.qids])
    for offset in (0.,1e-13):
        goal=state.position.copy();goal[0]+=offset
        result=planner.propose(state,goal,q,.03,deadline_ns=time.monotonic_ns()+200_000_000)
        assert result is not None and result.certificate.accepted
        assert result.ordinary.duration==pytest.approx(.03)
        first=result.ordinary.sample(0);end=result.ordinary.sample(.03)
        assert np.allclose(first.position,state.position,rtol=0,atol=1e-14)
        assert np.allclose(end.position,goal,rtol=0,atol=1e-14)
        assert np.max(abs(end.velocity))==0 and np.max(abs(end.acceleration))==0
        for t in np.arange(0.,.0301,.002):
            sample=result.ordinary.sample(t)
            assert np.max(abs(sample.position-state.position))<2e-13
        # Complete hold and independent-brake proof, not an owner-side wait
        # or an unproved post-terminal qpos/reference overwrite.
        assert result.scheduled.duration>=result.ordinary.duration


@pytest.mark.parametrize('duration',[0,-.1,.200001,True,float('nan')])
def test_unbounded_or_malformed_horizon_rejected(rig,duration):
    planner,g,p,q=rig;state=JointState.create(q[g.qids])
    with pytest.raises(ValueError):planner.propose(state,state.position,q,duration,deadline_ns=time.monotonic_ns()+200_000_000)


@pytest.mark.parametrize('tag',['gravity-head','park-direct','park-outward'])
def test_original_twenty_axis_refinement_rejections_are_requalified(rig,tag):
    # Original actual-actuator failure states, not manufactured near-zero
    # fixtures. Their unchanged v/a require the signed brake fallback.
    from pathlib import Path
    from teleop_v2.body_plant import BodyPlant
    root=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019'
    replay=json.loads((root/'body-swept-replay-v1.json').read_text())
    row=next(r for r in replay['results']if r['tag']==tag)
    old=json.loads((root/'body-swept-components-v1.json').read_text())
    record=next(r for r in old['results']if r['tag']==tag)
    _,_,p,_=rig
    plant=BodyPlant(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json'),
        p,row['origin'],record['actuation']['park_position'])
    planner=BodyPlanner(BodyGeometry(plant.model),p)
    state=JointState.create(**row['state'])
    result=planner.propose(state,row['target'],row['origin'],.12,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None
    assert result.certificate.accepted
    assert result.certificate.backend.endswith('/signed-interval-cartesian-v2')


@pytest.mark.parametrize('tag,maximum',[('gravity-head',.03),('park-direct',.06),('park-outward',.06)])
def test_original_long_failed_forecasts_now_prove_without_relaxing_any_brake_bound(rig,tag,maximum):
    from teleop_v2.body_plant import BodyPlant
    root=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019'
    row=next(r for r in json.loads((root/'body-swept-replay-v2.json').read_text())['results']if r['tag']==tag)
    record=next(r for r in json.loads((root/'body-swept-components-v2.json').read_text())['results']if r['tag']==tag)
    _,_,p,_=rig
    plant=BodyPlant(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json'),
        p,row['origin'],record['actuation']['park_position'])
    planner=BodyPlanner(BodyGeometry(plant.model),p);state=JointState.create(**row['state'])
    result=planner.propose(state,row['target'],row['origin'],.12,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and .03<=result.ordinary.duration<=.12
    assert result.certificate.accepted and result.certificate.proof_kind=='scheduled'
    assert np.array_equal(result.ordinary.sample(0).position,state.position)
    end=result.scheduled.sample(result.scheduled.duration)
    assert np.max(abs(end.velocity))<1e-9 and np.max(abs(end.acceleration))<1e-9


def test_recorded_downward_approach_decelerates_from_same_state_with_full_brake_proof(rig):
    from teleop_v2.body_plant import BodyPlant
    root=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019'
    row=json.loads((root/'body-swept-replay-v5.json').read_text())['results'][0]
    record=json.loads((root/'body-swept-components-v5.json').read_text())['results'][0]
    _,_,p,_=rig
    plant=BodyPlant(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json'),
        p,row['origin'],record['actuation']['park_position'])
    planner=BodyPlanner(BodyGeometry(plant.model),p);state=JointState.create(**row['state'])
    result=planner.propose(state,row['target'],row['origin'],.12,deadline_ns=time.monotonic_ns()+200_000_000)
    assert result is not None and result.neck_velocity_scale==.75
    for field in ('position','velocity','acceleration'):
        assert np.allclose(getattr(result.ordinary.sample(0),field),getattr(state,field),rtol=0,atol=1e-12)
    assert result.certificate.accepted and result.profile_identity==p.identity
    assert result.ordinary.sample(result.ordinary.duration).position[15]>state.position[15]
