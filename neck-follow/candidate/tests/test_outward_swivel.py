"""Rigid-goal alternate upper-arm branch from real outward refusals."""
from pathlib import Path
import json,time
import numpy as np
import pinocchio as pin
import pytest
from test_arm_mirroring import model,mirrored,placements,chain_errors,H,SIGNS
from teleop_v2.model import ArmIK
from teleop_v2.ik_targets import ArmTargetCollision
from teleop_v2.mapping import quaternion_matrix

def outward_case(model,index,side):
    row=json.loads((Path(__file__).parent/'fixtures/outward_swivel_cases_v1.json').read_text())['rows'][index]
    q=np.array(row['qpos']);goal=pin.SE3(quaternion_matrix(row['goal']['orientation']),np.array(row['goal']['position']))
    if side=='left':
        q=mirrored(model,q)
        # reflected_goal maps left -> right; reflection with a swapped model
        # is avoided by deriving the homologous target with the exact FK offset.
        zero=q.copy();zero[model.qpos_ids]=0.
        z=placements(model,zero);left,right=(z[model.frames[s]]for s in('left','right'))
        correction=left.rotation.T@(H@right.translation-left.translation)
        local=right.rotation.T@H@left.rotation
        goal=pin.SE3(H@goal.rotation@local.T,H@(goal.translation+goal.rotation@correction))
    return row,q,goal


class TracedArmIK(ArmIK):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.attempts=[]

    def _solve(self,qpos,goals,active_sides,deadline_ns=None):
        result=super()._solve(qpos,goals,active_sides,deadline_ns)
        self.attempts.append((qpos.copy(),result))
        return result


@pytest.mark.parametrize('index',range(5))
@pytest.mark.parametrize('side',('right','left'))
def test_outward_upper_arm_fallback_solves_both_rigid_goals(model,index,side):
    row,q,goal=outward_case(model,index,side)
    before=q.copy();rigid=goal.homogeneous.copy()
    solver=TracedArmIK(model,position_validator=ArmTargetCollision(model,allow_hand_floor_contact=True),posture_preference=True)
    result=solver.solve(q,{side:goal},(side,),deadline_ns=time.monotonic_ns()+40_000_000)
    assert result.converged,(side,row['event_serial'],result.reason,result.errors)
    # These original refusals must exercise the new alternate upper-arm guess,
    # rather than pass solely through the unchanged first solve.
    assert len(solver.attempts)==2
    assert solver.attempts[0][1].reason=='unreachable_or_iteration_limit'
    assert solver.attempts[1][1].converged
    swivel=2 if side=='left'else 9
    np.testing.assert_array_equal(solver.attempts[0][0],before)
    assert solver.attempts[1][0][model.qpos_ids[swivel]]==0.
    assert result.errors[side][0]<solver.position_tolerance
    assert result.errors[side][1]<solver.rotation_tolerance
    np.testing.assert_array_equal(q,before);np.testing.assert_array_equal(goal.homogeneous,rigid)
    peer=slice(0,7)if side=='right'else slice(7,14)
    np.testing.assert_array_equal(result.positions[peer],q[model.qpos_ids[peer]])

@pytest.mark.parametrize('index',range(5))
def test_outward_fallback_full_chain_and_joints_remain_mirrored(model,index):
    configurations={};results={}
    for side in ('left','right'):
        row,q,goal=outward_case(model,index,side)
        solver=ArmIK(model,position_validator=ArmTargetCollision(model,allow_hand_floor_contact=True),posture_preference=True)
        result=solver.solve(q,{side:goal},(side,),deadline_ns=time.monotonic_ns()+40_000_000)
        assert result.converged,(side,row['event_serial'],result.reason,result.errors)
        q[model.qpos_ids]=result.positions
        configurations[side]=q;results[side]=result
    # Reuse the established material-point/CAD offset oracle and tolerances;
    # redundant solutions need not have identical floating-point joint values.
    errors=chain_errors(model,configurations['left'],configurations['right'])
    assert max(e[1]for e in errors)<.005,errors
    assert max(e[2]for e in errors)<np.deg2rad(1.),errors
    assert np.max(abs(results['right'].positions[7:]-SIGNS*results['left'].positions[:7]))<np.deg2rad(1.)


@pytest.mark.parametrize('index',range(5))
@pytest.mark.parametrize('side',('right','left'))
def test_outward_fallback_does_not_change_plain_recovery(model,index,side):
    row,q,goal=outward_case(model,index,side)
    before=q.copy();rigid=goal.homogeneous.copy()
    # The worker uses plain ArmIK for held-Y recovery. These hard goals retain
    # their original bounded refusal; the normal-posture repair is not a new
    # recovery policy or a claim that all outward goals are reachable.
    solver=TracedArmIK(model)
    result=solver.solve(q,{side:goal},(side,),deadline_ns=time.monotonic_ns()+40_000_000)
    assert not result.converged and result.positions is None
    assert result.reason=='unreachable_or_iteration_limit',(side,row['event_serial'],result.reason)
    assert len(solver.attempts)==2
    swivel=2 if side=='left'else 9
    for seed,attempt in solver.attempts:
        assert seed[model.qpos_ids[swivel]]==before[model.qpos_ids[swivel]]
        assert attempt.reason=='unreachable_or_iteration_limit'
    np.testing.assert_array_equal(q,before)
    np.testing.assert_array_equal(goal.homogeneous,rigid)
