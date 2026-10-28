"""Selected posture preserves fixed goals, deadlines and inactive arms."""
from pathlib import Path
import json,time
import numpy as np,pinocchio as pin,pytest
from teleop_v2.model import ArmIK,RobotModel,SimulationProfile,PROJECT
from teleop_v2.ik_targets import ArmTargetCollision
from teleop_v2.mapping import quaternion_matrix
from teleop_v2.wheel_geometry import POLICY
@pytest.fixture(scope='module')
def model():
 return RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-owner40-owned-geometry-lookahead1-v1-prospective.json'),wheel_geometry_policy=POLICY)
@pytest.fixture(scope='module')
def cases():return json.loads((Path(__file__).parent/'fixtures/crossbody_posture_v2.json').read_text())
@pytest.mark.parametrize('value',[None,0,1,'true'])
def test_preference_requires_explicit_bool(model,value):
 with pytest.raises(ValueError,match='explicit_ik_posture_preference'):ArmIK(model,posture_preference=value)
@pytest.mark.parametrize('case_index',[0,1,2])
def test_fixed_original_orientation_crossbody_goal_and_inactive_arm(model,cases,case_index):
 row=cases[case_index];side=row['side'];q=np.array(row['initial_qpos']);q[model.qpos_ids]=row['previous_positions'];goal=pin.SE3(quaternion_matrix(row['goal_orientation']),np.array(row['goal_position']));before=goal.copy();r=ArmIK(model,position_validator=ArmTargetCollision(model),posture_preference=True).solve(q,{side:goal},(side,))
 assert r.converged
 np.testing.assert_array_equal(goal.homogeneous,before.homogeneous)
 inactive=slice(7,14)if side=='left'else slice(0,7)
 np.testing.assert_array_equal(r.positions[inactive],q[model.qpos_ids[inactive]])
 assert r.errors[side][0]<model.profile.raw['ik_position_tolerance_m']and r.errors[side][1]<model.profile.raw['ik_rotation_tolerance_rad']
 assert np.all(r.positions>=model.profile.lower)and np.all(r.positions<=model.profile.upper)
def test_reached_preference_does_not_move_or_evaluate_derivative(model,cases,monkeypatch):
 q=np.array(cases[0]['initial_qpos']);q[model.qpos_ids]=cases[0]['previous_positions'];goals=model.wrist_poses(q);monkeypatch.setattr(pin,'Jlog6',lambda _:pytest.fail('reached derivative'));r=ArmIK(model,posture_preference=True).solve(q,goals)
 assert r.converged and r.iterations==0
 np.testing.assert_array_equal(r.positions,q[model.qpos_ids])
def test_preference_never_extends_expired_deadline(model,cases):
 row=cases[0];q=np.array(row['initial_qpos']);goal=pin.SE3(quaternion_matrix(row['goal_orientation']),np.array(row['goal_position']));r=ArmIK(model,posture_preference=True).solve(q,{'left':goal},('left',),deadline_ns=time.monotonic_ns()-1)
 assert not r.converged and r.reason=='deadline'and r.positions is None
def test_low_park_goal_keeps_original_solver_result(model,cases):
 q=np.array(cases[0]['initial_qpos']);goal=model.wrist_poses(q)['left'];goal.translation[0]+=.003
 original=ArmIK(model).solve(q,{'left':goal},('left',));selected=ArmIK(model,posture_preference=True).solve(q,{'left':goal},('left',))
 assert original.converged==selected.converged
 np.testing.assert_array_equal(original.positions,selected.positions)
