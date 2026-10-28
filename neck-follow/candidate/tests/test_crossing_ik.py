"""Closed Quest forearm/column target, endpoint failures and original deadline."""
from pathlib import Path
from types import SimpleNamespace
import json,time
import numpy as np,pinocchio as pin,pytest
from test_attended_elbow_seed import model
from test_simple_body_runtime import configuration
from teleop_v2.model import ArmIK,IKResult
from teleop_v2.ik_targets import ArmTargetCollision
from teleop_v2.mapping import quaternion_matrix

@pytest.fixture(scope="module")
def crossing():
    return json.loads((Path(__file__).parent/"fixtures/quest_crossing_20261025.json").read_text())

@pytest.fixture(scope="module")
def validator(model):return ArmTargetCollision(model)

def case(crossing):
    return np.array(crossing["origin_qpos"]),pin.SE3(quaternion_matrix(crossing["goal"]["orientation"]),np.array(crossing["goal"]["position"]))

def test_recorded_reachable_column_collision_gets_clear_same_pose(model,crossing,validator):
    q,g=case(crossing);original=q.copy()
    baseline=ArmIK(model).solve(q,{"left":g},("left",))
    assert baseline.converged and not validator(q,baseline.positions)
    result=ArmIK(model,position_validator=validator).solve(q,{"left":g},("left",),deadline_ns=time.monotonic_ns()+40_000_000)
    assert result.converged and validator(q,result.positions)
    assert result.errors["left"][0]<model.profile.raw["ik_position_tolerance_m"]
    assert result.errors["left"][1]<model.profile.raw["ik_rotation_tolerance_rad"]
    assert np.all(result.positions>=model.profile.lower)and np.all(result.positions<=model.profile.upper)
    np.testing.assert_array_equal(q,original)
    np.testing.assert_array_equal(result.positions[7:],q[model.qpos_ids[7:]])

def test_bilateral_reached_peer_keeps_exact_measured_posture(model,crossing,validator):
    q,g=case(crossing);goals={"left":g,"right":model.wrist_poses(q)["right"]}
    result=ArmIK(model,position_validator=validator).solve(q,goals)
    assert result.converged and validator(q,result.positions)
    np.testing.assert_array_equal(result.positions[7:],q[model.qpos_ids[7:]])

def test_clear_endpoint_keeps_existing_solution_without_posture_drift(model,crossing,validator):
    q,g=case(crossing);g=model.wrist_poses(q)["left"];g.translation[2]+=.002
    baseline=ArmIK(model).solve(q,{"left":g},("left",))
    assert baseline.converged and validator(q,baseline.positions)
    result=ArmIK(model,position_validator=validator).solve(q,{"left":g},("left",))
    np.testing.assert_array_equal(result.positions,baseline.positions)

def test_unavoidable_endpoint_is_rejected_after_only_two_swivel_retries(model,crossing,monkeypatch):
    q,g=case(crossing);ik=ArmIK(model,position_validator=lambda *_:False);original=ik._solve;calls=[]
    def solve(*a,**kw):calls.append(a);return original(*a,**kw)
    monkeypatch.setattr(ik,"_solve",solve)
    result=ik.solve(q,{"left":g},("left",))
    assert not result.converged and result.positions is None and result.reason=="modeled_collision_target"
    assert len(calls)==3

def test_already_reached_colliding_pose_cannot_start_posture_motion(model,crossing,monkeypatch):
    q,_=case(crossing);g=model.wrist_poses(q)["left"];ik=ArmIK(model,position_validator=lambda *_:False)
    original=ik._solve;calls=[]
    def solve(*a,**kw):calls.append(a);return original(*a,**kw)
    monkeypatch.setattr(ik,"_solve",solve);r=ik.solve(q,{"left":g},("left",))
    assert len(calls)==1 and not r.converged and r.reason=="modeled_collision_target"

def test_endpoint_checker_exception_never_returns_target(model,crossing):
    q,g=case(crossing)
    def broken(*_):raise ValueError("declared checker failure")
    result=ArmIK(model,position_validator=broken).solve(q,{"left":g},("left",))
    assert not result.converged and result.positions is None and result.reason=="modeled_collision_checker_invalid:ValueError"

def test_endpoint_check_cannot_extend_original_solve_deadline(model,crossing,monkeypatch):
    q,g=case(crossing);clock=[1]
    def late(*_):clock[0]=20;return True
    ik=ArmIK(model,position_validator=late)
    monkeypatch.setattr(ik,"_solve",lambda *_:IKResult(True,q[model.qpos_ids].copy(),1,{},"converged",0))
    monkeypatch.setattr("teleop_v2.model.time.monotonic_ns",lambda:clock[0])
    r=ik.solve(q,{"left":g},("left",),deadline_ns=10)
    assert not r.converged and r.positions is None and r.reason=="deadline"

def test_late_second_retry_cannot_return_earlier_clear_candidate(model,crossing,monkeypatch):
    q,g=case(crossing);clock=[1];calls=[];checks=[]
    def check(*_):checks.append(1);return len(checks)>1
    ik=ArmIK(model,position_validator=check)
    def solve(*_):
        calls.append(1)
        if len(calls)==3:
            clock[0]=20;return IKResult(False,None,1,{},"deadline",0)
        return IKResult(True,q[model.qpos_ids].copy(),1,{},"converged",0)
    monkeypatch.setattr(ik,"_solve",solve);monkeypatch.setattr("teleop_v2.model.time.monotonic_ns",lambda:clock[0])
    r=ik.solve(q,{"left":g},("left",),deadline_ns=10)
    assert len(calls)==3 and len(checks)==2 and not r.converged and r.reason=="deadline"

@pytest.mark.parametrize("fault",("unavailable","nan","bad_pair","bad_boolean","bad_queries"))
def test_endpoint_backend_failures_are_explicit(model,crossing,validator,monkeypatch,fault):
    import teleop_v2.ik_targets as module
    q,_=case(crossing)
    if fault=="unavailable":
        monkeypatch.setattr(module,"CollisionValidator",lambda _:SimpleNamespace(native=None,neck_geometry=None))
        with pytest.raises(ValueError,match="modeled_arm_target_backend_unavailable"):module.ArmTargetCollision(model)
    else:
        result={"nan":(np.array([],dtype=int),float("nan"),0,False),"bad_pair":(np.array([len(validator.first)]),-.001,1,True),"bad_boolean":(np.array([],dtype=int),.1,1,1),"bad_queries":(np.array([],dtype=int),.1,-1,False)}[fault]
        monkeypatch.setattr(validator,"native",SimpleNamespace(partition=lambda *_:result))
        with pytest.raises(ValueError,match="invalid_arm_endpoint_collision_result"):validator(q,q[model.qpos_ids])


@pytest.fixture(scope="module")
def compute(configuration):
    from teleop_v2.ik_targets import ik_target_factory
    return ik_target_factory(configuration,"left")

@pytest.mark.parametrize("flag",("absent",False,True))
def test_owner_recovery_flag_selects_original_bounded_ik(configuration,crossing,validator,model,compute,flag):
    from teleop_v2.mapping import Pose
    q,g=case(crossing)
    intent=SimpleNamespace(channel="left",goal=Pose(tuple(crossing["goal"]["position"]),tuple(crossing["goal"]["orientation"])))
    payload=dict(intent=intent,configuration=configuration.identity,qpos=q.copy(),deadline_ns=time.monotonic_ns()+40_000_000)
    if flag!="absent":payload["collision_recovery"]=flag
    result=compute(payload)
    assert result["accepted"],result
    full=q[model.qpos_ids].copy();full[:7]=result["target"]
    assert validator(q,full) is (flag is not True)
    assert np.all(full>=model.profile.lower)and np.all(full<=model.profile.upper)
    np.testing.assert_array_equal(payload["qpos"],q)

@pytest.mark.parametrize("flag",(None,0,1,"true",[],{}))
def test_malformed_recovery_flag_cannot_return_target(configuration,compute,flag):
    result=compute(dict(intent=SimpleNamespace(channel="left"),configuration=configuration.identity,collision_recovery=flag))
    assert result==dict(accepted=False,reason="ik_target_recovery_policy")


def test_recovery_flag_keeps_original_expired_deadline(configuration,crossing,compute):
    from teleop_v2.mapping import Pose
    q,_=case(crossing)
    intent=SimpleNamespace(channel="left",goal=Pose(tuple(crossing["goal"]["position"]),tuple(crossing["goal"]["orientation"])))
    result=compute(dict(intent=intent,configuration=configuration.identity,qpos=q,collision_recovery=True,deadline_ns=time.monotonic_ns()-1))
    assert not result["accepted"]and result["reason"]=="ik:deadline"and"target"not in result
