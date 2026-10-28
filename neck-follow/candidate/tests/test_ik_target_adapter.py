"""Real private-model IK produces only joint targets, no actuation/path proof."""
from types import SimpleNamespace
import time
import numpy as np
import pytest
from test_simple_body_runtime import configuration
from teleop_v2.ik_targets import ik_target_factory
from teleop_v2.mapping import Pose,matrix_quaternion
from teleop_v2.body_groups import INDICES

@pytest.mark.parametrize("side",("left","right"))
@pytest.mark.parametrize("displacement",(0.,.03))
def test_actual_ik_has_bounded_same_arm_target_and_preserves_origin(configuration,side,displacement):
    p=configuration.plant();before=p.data.qpos.copy();reached=before.copy()
    reached[p.body_qids[0 if side=="left"else 7]]+=displacement
    goal=p.model.wrist_poses(reached)[side]
    xyz=goal.translation.copy()
    intent=SimpleNamespace(channel=side,goal=Pose(tuple(xyz),matrix_quaternion(goal.rotation)))
    compute=ik_target_factory(configuration,side)
    result=compute(dict(intent=intent,configuration=configuration.identity,qpos=before.copy(),deadline_ns=time.monotonic_ns()+40000000))
    assert result["accepted"],result
    q=np.asarray(result["target"]);assert q.shape==(7,)and np.isfinite(q).all()
    assert np.all(q>=p.limits.lower[INDICES[side]])and np.all(q<=p.limits.upper[INDICES[side]])
    assert set(result)=={"accepted","target","configuration","model"}
    assert result["configuration"]==configuration.identity and result["model"]==p.model.identity
    np.testing.assert_array_equal(p.data.qpos,before)
def test_expired_ik_does_not_return_a_target(configuration):
    p=configuration.plant();g=p.model.wrist_poses(p.data.qpos)["left"]
    intent=SimpleNamespace(channel="left",goal=Pose(tuple(g.translation),matrix_quaternion(g.rotation)))
    result=ik_target_factory(configuration,"left")(dict(intent=intent,configuration=configuration.identity,qpos=p.data.qpos.copy(),deadline_ns=time.monotonic_ns()-1))
    assert not result["accepted"]and"target"not in result
@pytest.mark.parametrize("fault",("channel","configuration"))
def test_wrong_ik_identity_never_returns_target(configuration,fault):
    result=ik_target_factory(configuration,"left")(dict(intent=SimpleNamespace(channel="right"if fault=="channel"else"left"),configuration="wrong"if fault=="configuration"else configuration.identity))
    assert not result["accepted"]and"target"not in result


@pytest.mark.parametrize("side",("left","right"))
def test_original_arbitrary_outward_goal_is_honestly_refused(configuration,side):
    p=configuration.plant();q=p.data.qpos.copy();g=p.model.wrist_poses(q)[side]
    xyz=g.translation.copy();xyz[0]+=.005
    intent=SimpleNamespace(channel=side,goal=Pose(tuple(xyz),matrix_quaternion(g.rotation)))
    result=ik_target_factory(configuration,side)(dict(intent=intent,configuration=configuration.identity,qpos=q,deadline_ns=time.monotonic_ns()+40000000))
    assert not result["accepted"]and"target"not in result
