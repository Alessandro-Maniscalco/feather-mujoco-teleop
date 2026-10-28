"""Actual source geometry, typed lift leverage and whole-scene obligations."""
import json
import mujoco
import numpy as np
import pytest
from teleop_v2.model import SimulationProfile, RobotModel, PROJECT
from teleop_v2.body_geometry import BodyGeometry


@pytest.fixture(scope='module')
def body():
    profile = SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')
    model = RobotModel(profile=profile)
    geometry = BodyGeometry(model)
    q = np.array(json.loads((PROJECT.parents[1]/'qualification/evidence/numerics-20261016-equilibrium-diagnostic/equilibrium-initial-condition.json').read_text())['qpos'])
    return geometry,q


def test_every_original_pair_and_all_twenty_named_coordinates_remain(body):
    geometry,q = body
    assert len(geometry.first) == 67896
    assert len(geometry.names) == 20
    assert geometry.names[16] == 'TwC' and geometry.units[16] == 'metres'
    assert geometry.units.count('radians') == 19
    assert set(geometry.levers[:,16]) == {0.,1.}
    assert geometry.box(q,q[geometry.qids],np.zeros(20))['accepted']


def test_a_larger_root_uncertainty_cannot_reuse_a_narrower_certificate_identity(body):
    from teleop_v2.body_limits import BodyMotionProfile
    geometry,q=body
    limits=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    wider=BodyGeometry(geometry.model,root_rotation_error_rad=.0004)
    assert np.all(wider.required>=geometry.required)
    assert wider.validator(limits).model.identity!=geometry.validator(limits).model.identity


def test_finite_torso_box_and_small_joint_tracking_uncertainty_are_proved(body):
    geometry,q = body
    radius = np.full(20,.002)
    radius[16] = .0255  # 25mm travel enclosure plus0.5mm tracking, not radians
    report = geometry.box(q,q[geometry.qids],radius)
    assert report['accepted'], report


def test_common_torso_ancestor_cancels_for_upper_body_pairs(body):
    geometry,_ = body
    m = geometry.model.mj
    torso = m.joint('TwC').bodyid[0]
    def above(geom):
        body = int(m.geom_bodyid[geom])
        while body and body != torso:
            body = int(m.body_parentid[body])
        return body == torso
    shared = np.array([above(a) and above(b) for a,b in zip(geometry.first,geometry.second)])
    assert shared.any() and np.all(geometry.levers[shared,16] == 0)


def test_lift_moves_measured_camera_and_both_wrists_by_same_linear_displacement(body):
    geometry,q = body
    m = geometry.model.mj
    data = mujoco.MjData(m)
    data.qpos[:] = q
    mujoco.mj_kinematics(m,data)
    bodies = [m.body(name).id for name in ('head_link_1','left_wrist_pitch_link_1','right_wrist_pitch_link_1')]
    before = data.xpos[bodies].copy()
    axis = data.xaxis[m.joint('TwC').id].copy()
    data.qpos[geometry.qids[16]] += .05
    mujoco.mj_kinematics(m,data)
    assert data.xpos[bodies]-before == pytest.approx(np.tile(.05*axis,(3,1)),abs=1e-12)


def test_invalid_body_origin_or_radius_never_certifies(body):
    geometry,q = body
    for failure in ('quaternion','nan','negative'):
        origin = q.copy()
        radius = np.zeros(20)
        if failure == 'quaternion': origin[3:7]=0
        elif failure == 'nan': origin[geometry.qids[16]]=np.nan
        else: radius[16]=-.001
        with pytest.raises(ValueError):
            geometry.box(origin,q[geometry.qids],radius)


def test_a_larger_root_uncertainty_is_conservative_and_a_smaller_one_rejects(body):
    geometry,_ = body
    with pytest.raises(ValueError,match='cannot_silently_narrow'):
        BodyGeometry(geometry.model,root_rotation_error_rad=.0001)
    expanded = BodyGeometry(geometry.model,root_rotation_error_rad=.0004)
    assert np.all(expanded.required >= geometry.required)
