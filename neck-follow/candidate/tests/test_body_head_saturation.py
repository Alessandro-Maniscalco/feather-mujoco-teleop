"""Quest yaw saturation must retain strict full-brake reversal proof."""
from pathlib import Path
from types import SimpleNamespace
import json,time
import numpy as np
import pytest
from teleop_v2.body_head import BodyHead,HEAD_TARGET_NUMERICAL_RESERVE_RAD
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_geometry import BodyGeometry
from teleop_v2.body_groups import BodyReferenceContext,GroupProfile
from teleop_v2.body_batch import BodyBatchPlanner,GroupTarget
from teleop_v2.model import PROJECT,SimulationProfile,RobotModel
from teleop_v2.motion import JointState,MotionGenerator
from test_domain import Rig
from test_body_head import qx,qy


def mapped(limits,rotation):
    r=Rig();head=BodyHead(r.s,limits,lambda:np.zeros(2))
    for orientation in ((0.,0.,0.,1.),rotation):
        r.refresh()
        assert head.accept(SimpleNamespace(stamp=head.stamp(),head_orientation=orientation),
            r.time(epoch='xr'),r.frame,r.now)
    return np.asarray(head.latest.target)


@pytest.mark.parametrize('rotation',[qy(1.5),qy(-1.5),qx(1.5),qx(-1.5)])
def test_saturated_target_remains_strictly_inside_existing_reserve_and_tracking(rotation):
    p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-v070-prospective.json')
    target=mapped(p,rotation)
    assert np.all(target-p.tracking_error[14:16]>p.lower[14:16])
    assert np.all(target+p.tracking_error[14:16]<p.upper[14:16])
    margin=np.minimum(target-p.tracking_error[14:16]-p.lower[14:16],
        p.upper[14:16]-target-p.tracking_error[14:16])
    assert min(margin)==pytest.approx(HEAD_TARGET_NUMERICAL_RESERVE_RAD,rel=1e-6,abs=1e-15)


@pytest.fixture(scope='module')
def saved():
    f=json.loads((Path(__file__).parent/'fixtures/quest-head-saturation-reversal-v1.json').read_text())
    arm=SimulationProfile.load(PROJECT/'profiles/normal-teleop-owner40-continuity-v1-prospective.json')
    p=BodyMotionProfile.load(PROJECT/'profiles/body-motion-owner40-v070-prospective.json')
    geometry=BodyGeometry(RobotModel(profile=arm),root_pose_error_policy=f['root_pose_error_policy'],
        root_translation_error_m=f['root_errors'][0],root_rotation_error_rad=f['root_errors'][1])
    return f,p,geometry


@pytest.mark.parametrize('fresh_saturation',[False,True])
def test_original_boundary_trap_stays_rejected_and_fresh_saturation_can_reverse(saved,fresh_saturation):
    f,p,geometry=saved
    positions={n:np.asarray(q)for n,q in f['positions'].items()}
    q=np.asarray(f['qpos'])
    if fresh_saturation:
        # Arrive at the NEW clipped goal through the actual finite generator;
        # do not weaken the certificate or rewrite the historical failed state.
        goal=positions['head'].copy();goal[0]=mapped(p,qy(1.5))[0]
        assert goal[0]>0
        start=goal.copy();start[0]-=.02
        arrival=MotionGenerator(GroupProfile(p,'head')).propose(JointState.create(start),goal)
        end=arrival.sample(arrival.duration)
        assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
        positions['head']=end.position
        q[geometry.qids[14:16]]=end.position
    contexts={n:BodyReferenceContext('hold',JointState.create(v),0.,0,None,None)for n,v in positions.items()}
    planner=BodyBatchPlanner(geometry,p,search_policy='arm_head_half_body_full_v1')
    now=1_000_000_000
    plans=planner.propose(contexts,{'head':GroupTarget('position',tuple(f['target']),f['ordinary_s'])},q,
        submitted_ns=now,delay_s=.04,deadline_ns=time.monotonic_ns()+500_000_000)
    if not fresh_saturation:
        assert plans is None
        assert all(a['reason']=='joint_or_brake_envelope'for a in planner.last_attempts)
    else:
        assert plans is not None,planner.last_attempts
        assert plans[0].certificate.accepted
        assert plans[0].ordinary.sample(plans[0].ordinary.duration).position[0]<positions['head'][0]
        end=plans[0].complete_body.sample(plans[0].complete_body.duration)
        assert max(abs(end.velocity))<1e-9 and max(abs(end.acceleration))<1e-9
        assert len(plans[0].complete_body.axes)==20
