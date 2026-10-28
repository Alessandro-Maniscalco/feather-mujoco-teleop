"""Original attended IK failures, preserved current branch and reached-arm isolation."""
from pathlib import Path
import json,time
import numpy as np,pinocchio as pin,pytest
from teleop_v2.model import ArmIK,RobotModel,SimulationProfile,PROJECT
from teleop_v2.mapping import quaternion_matrix
from teleop_v2.wheel_geometry import POLICY

@pytest.fixture(scope='module')
def model():
    return RobotModel(profile=SimulationProfile.load(PROJECT/'profiles/normal-teleop-owner40-owned-geometry-lookahead1-v1-prospective.json'),wheel_geometry_policy=POLICY)

@pytest.fixture(scope='module')
def cases():return {r['identity']:r for r in json.loads((Path(__file__).parent/'fixtures/attended_ik_cases_v1.json').read_text())['rows']}

def target(row):return pin.SE3(quaternion_matrix(row['goal_orientation']),np.array(row['goal_position']))

@pytest.mark.parametrize('identity',['right:309','right:345'])
def test_actual_reverse_branch_and_iteration_refusal_choose_reachable_preferred_branch(model,cases,identity):
    row=cases[identity];q=np.array(row['origin_qpos']);r=ArmIK(model).solve(q,{'right':target(row)},('right',))
    assert r.converged and r.positions[10]>0
    assert r.errors['right'][0]<model.profile.raw['ik_position_tolerance_m']
    assert r.errors['right'][1]<model.profile.raw['ik_rotation_tolerance_rad']
    np.testing.assert_array_equal(r.positions[:7],q[model.qpos_ids[:7]])
    assert np.all(r.positions>=model.profile.lower)and np.all(r.positions<=model.profile.upper)

def test_reachable_current_branch_retained_when_preferred_seed_cannot_solve(model,cases):
    row=cases['right:429'];r=ArmIK(model).solve(np.array(row['origin_qpos']),{'right':target(row)},('right',))
    assert r.converged
    np.testing.assert_array_equal(r.positions,np.array(row['positions']))

def test_bilateral_reached_member_stays_exact_even_when_other_arm_needs_seed(model,cases,monkeypatch):
    row=cases['right:345'];q=np.array(row['origin_qpos']);goals={'left':model.wrist_poses(q)['left'],'right':target(row)}
    original=pin.Jlog6;calls=[]
    def guarded(transform):
        residual=np.linalg.norm(pin.log6(transform).vector);assert residual>1e-10;calls.append(residual);return original(transform)
    monkeypatch.setattr(pin,'Jlog6',guarded)
    r=ArmIK(model).solve(q,goals)
    assert r.converged and calls
    np.testing.assert_array_equal(r.positions[:7],q[model.qpos_ids[:7]])

def test_already_reached_pose_never_reseeds_or_evaluates_derivative(model,cases,monkeypatch):
    q=np.array(cases['right:345']['origin_qpos']);goals=model.wrist_poses(q)
    monkeypatch.setattr(pin,'Jlog6',lambda _:pytest.fail('reached arm derivative'))
    r=ArmIK(model).solve(q,goals);assert r.converged and r.iterations==0
    np.testing.assert_array_equal(r.positions,q[model.qpos_ids])

def test_expired_deadline_cannot_enter_fallback(model,cases):
    row=cases['right:345'];r=ArmIK(model).solve(np.array(row['origin_qpos']),{'right':target(row)},('right',),deadline_ns=time.monotonic_ns()-1)
    assert not r.converged and r.positions is None and r.reason=='deadline'

def test_deadline_expiring_during_seed_cannot_return_earlier_valid_fallback(model,cases,monkeypatch):
    row=cases['right:429'];ik=ArmIK(model);original=ik._solve;calls=[];deadline=time.monotonic_ns()+100_000_000
    def solve(*args,**kwargs):
        r=original(*args,**kwargs);calls.append(r)
        if len(calls)==2:monkeypatch.setattr('teleop_v2.model.time.monotonic_ns',lambda:deadline)
        return r
    monkeypatch.setattr(ik,'_solve',solve)
    r=ik.solve(np.array(row['origin_qpos']),{'right':target(row)},('right',),deadline_ns=deadline)
    assert len(calls)==2 and not r.converged and r.reason=='deadline'

@pytest.mark.parametrize('branch,iterations,clock_values',[('wrong',1,[1,20,21]),('preferred',1,[1,20]),('reached',0,[1,20])])
def test_known_late_success_after_current_solve_is_always_deadline(model,cases,monkeypatch,branch,iterations,clock_values):
    from teleop_v2.model import IKResult
    row=cases['right:345'];positions=np.array(row['origin_qpos'])[model.qpos_ids].copy();positions[10]=.1 if branch=='preferred'else-.1
    ik=ArmIK(model);monkeypatch.setattr(ik,'_solve',lambda *args,**kwargs:IKResult(True,positions,iterations,{},'converged',0))
    ticks=iter(clock_values);monkeypatch.setattr('teleop_v2.model.time.monotonic_ns',lambda:next(ticks))
    r=ik.solve(np.array(row['origin_qpos']),{'right':target(row)},('right',),deadline_ns=10)
    assert not r.converged and r.positions is None and r.reason=='deadline'
    assert r.elapsed_ns>=19
