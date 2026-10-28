"""Original outward goals, CAD-aware mirrored targets and retained refusals."""
from pathlib import Path
import json,time
import numpy as np
import pinocchio as pin
import pytest
from test_arm_mirroring import model,mirrored,placements,H
from teleop_v2.model import ArmIK
from teleop_v2.ik_targets import ArmTargetCollision
from teleop_v2.mapping import quaternion_matrix

@pytest.fixture(scope="module")
def cases():
 return json.loads((Path(__file__).parent/"fixtures/outward_ik_cases_v1.json").read_text())

def reflected_goal(model,q,goal):
 zero=q.copy();zero[model.qpos_ids]=0.;frames=placements(model,zero)
 left,right=(frames[model.frames[s]]for s in("left","right"))
 correction=right.rotation.T@(H@left.translation-right.translation)
 local=left.rotation.T@H@right.rotation
 return pin.SE3(H@goal.rotation@local.T,H@(goal.translation+goal.rotation@correction))

@pytest.mark.parametrize("index",range(5))
@pytest.mark.parametrize("side",("left","right"))
def test_recorded_boundary_stall_solves_fixed_rigid_goal_both_sides(model,cases,index,side):
 row=cases["rows"][index];q=np.array(row["qpos"])
 goal=pin.SE3(quaternion_matrix(row["goal"]["orientation"]),np.array(row["goal"]["position"]))
 if side=="left":goal=reflected_goal(model,q,goal);q=mirrored(model,q)
 original=q.copy();unchanged=goal.homogeneous.copy()
 solver=ArmIK(model,position_validator=ArmTargetCollision(model,allow_hand_floor_contact=True),posture_preference=True)
 result=solver.solve(q,{side:goal},(side,),deadline_ns=time.monotonic_ns()+40_000_000)
 assert result.converged,(row["event_serial"],side,result.reason,result.errors)
 assert result.errors[side][0]<solver.position_tolerance
 assert result.errors[side][1]<solver.rotation_tolerance
 assert np.all(result.positions>=model.profile.lower)and np.all(result.positions<=model.profile.upper)
 peer=slice(7,14)if side=="left"else slice(0,7)
 np.testing.assert_array_equal(result.positions[peer],q[model.qpos_ids[peer]])
 np.testing.assert_array_equal(q,original)
 np.testing.assert_array_equal(goal.homogeneous,unchanged)

@pytest.mark.parametrize("index",range(2))
def test_unresolved_extreme_original_goal_is_not_silently_projected(model,cases,index):
 row=cases["unresolved"][index];side=row["side"];q=np.array(row["qpos"])
 goal=pin.SE3(quaternion_matrix(row["goal"]["orientation"]),np.array(row["goal"]["position"]))
 unchanged=goal.homogeneous.copy()
 result=ArmIK(model,posture_preference=True).solve(q,{side:goal},(side,),deadline_ns=time.monotonic_ns()+40_000_000)
 assert not result.converged and result.positions is None
 assert result.reason=="unreachable_or_iteration_limit"
 np.testing.assert_array_equal(goal.homogeneous,unchanged)
