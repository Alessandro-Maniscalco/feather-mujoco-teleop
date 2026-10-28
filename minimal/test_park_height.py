"""Low park rejection is geometry-backed and leaves supported control intact."""
from dataclasses import replace
from pathlib import Path
import json,time
import numpy as np
import pytest
from test_runtime import rig
from teleop_v2.y_gesture import EnableDisableRequest

def low_pose():
    return np.array(json.loads((Path(__file__).parent/"fixtures/low-torso-prepark.json").read_text())["qpos"])

def request(rt):
    now=time.monotonic_ns()
    return EnableDisableRequest("disable",0,now,now,now,rt.operations.context()),now

def test_low_park_rejects_before_disabling_or_folding(rig):
    rt,f=rig
    rt.last_observation=replace(rt.last_observation,qpos=low_pose())
    before=(rt.body.state,rt.operations.phase,rt.operations.generation,rt.supervisor.calibration_revision,
        rt.supervisor.operator_enabled,rt.plant.support_enabled,rt.native)
    req,now=request(rt)
    assert not rt.request_operation(req,now)
    assert rt.operations.reason=="park_torso_too_low"
    assert before==(rt.body.state,rt.operations.phase,rt.operations.generation,rt.supervisor.calibration_revision,
        rt.supervisor.operator_enabled,rt.plant.support_enabled,rt.native)
    assert rt.operations.operation is None and rt.collision_hold is None
    assert rt.park_height_admission["minimum_torso_m"]>rt.park_height_admission["measured_torso_m"]
    assert rt.events[-1]["kind"]=="park_rejected"

def test_floor_boundary_and_measured_root_are_used(rig):
    rt,_=rig;c=rt.collision;p=rt.plant;q=low_pose();saved=p.data.qpos.copy()
    original=c.park_floor_height(q,p.park_position)
    assert not original["accepted"] and original["pair"]==(0,653)
    assert original["threshold_m"]==.004
    minimum=original["minimum_torso_m"]
    for offset,accepted in ((-.001,False),(.001,True)):
        candidate=q.copy();candidate[p.body_qids[16]]=minimum+offset
        assert c.park_floor_height(candidate,p.park_position)["accepted"] is accepted
    elevated=q.copy();elevated[2]+=.05
    raised=c.park_floor_height(elevated,p.park_position)
    assert raised["minimum_torso_m"]==pytest.approx(minimum-.05/original["lift_vertical_scale"],abs=1e-9)
    tilted=q.copy();tilted[3:7]=[np.cos(.04),0.,np.sin(.04),0.]
    actual=c.park_floor_height(tilted,p.park_position)
    assert actual["minimum_torso_m"]!=pytest.approx(minimum,abs=.001)
    for offset,accepted in ((-.001,False),(.001,True)):
        tilted[p.body_qids[16]]=actual["minimum_torso_m"]+offset
        assert c.park_floor_height(tilted,p.park_position)["accepted"] is accepted
    depressed=q.copy();depressed[2]-=.2;depressed[p.body_qids[16]]=p.limits.upper[16]
    blocked=c.park_floor_height(depressed,p.park_position)
    assert not blocked["accepted"] and blocked["reason"]=="park_endpoint_floor_blocked"
    assert np.array_equal(saved,p.data.qpos)

def test_invalid_geometry_rejects_without_losing_support(rig,monkeypatch):
    rt,_=rig
    original=rt.collision.park_floor_height
    invalidq=rt.last_observation.qpos.copy();invalidq[3]=2.
    with pytest.raises(ValueError):original(invalidq,rt.plant.park_position)
    def invalid(*args):raise ValueError("bad fixture geometry")
    monkeypatch.setattr(rt.collision,"park_floor_height",invalid)
    req,now=request(rt);assert not rt.request_operation(req,now)
    assert rt.operations.reason=="park_floor_height_unavailable"
    assert rt.supervisor.operator_enabled and rt.plant.support_enabled and rt.operations.phase=="enabled"

def test_high_torso_retains_existing_finite_park_executor(rig):
    rt,_=rig;req,now=request(rt)
    assert rt.request_operation(req,now)
    assert rt.operations.parking and rt.plant.support_enabled and not rt.supervisor.operator_enabled
    assert rt.park_height_admission["accepted"]
    assert rt.operations.operation.deadline_ns-now==20_000_000_000


def test_finished_torso_reference_stays_exactly_inside_both_endpoints(rig):
    from teleop_v2.motion import JointState
    from teleop_v2.target_references import TargetBodyReferences
    rt,_=rig;p=rt.plant
    q=p.data.qpos[p.body_qids].copy();q[16]=-.5701499999557627
    refs=TargetBodyReferences(JointState.create(q),p.limits,enforce_brake_envelope=False)
    step=0
    for target in (p.limits.upper[16],p.limits.lower[16]):
        refs.replace("torso",[float(target)],step*2_000_000+200_000_000,step*2_000_000,max_velocity=[.02])
        for _ in range(14000):
            now=step*2_000_000
            if step%10==0:refs.replace("torso",[float(target)],now+200_000_000,now,max_velocity=[.02])
            state=refs.preview(now+2_000_000)
            assert p.limits.lower[16]<=state.position[16]<=p.limits.upper[16]
            refs.adopt(now+2_000_000);step+=1
            if refs.mode("torso")=="hold":break
        assert refs.state.position[16]==target
        assert refs.state.velocity[16]==refs.state.acceleration[16]==0.


def test_active_nonterminal_reference_matches_generator_output(rig):
    from teleop_v2.motion import JointState
    from teleop_v2.target_references import TargetExecutor
    from teleop_v2.body_groups import GroupProfile
    from ruckig import Result
    rt,_=rig
    executor=TargetExecutor(JointState.create([0.,1.]),GroupProfile(rt.body_profile,"head"))
    executor.replace([.3,1.],20_000_000_000,0)
    seen=0
    for step in range(500):
        state=executor.preview((step+1)*2_000_000)
        if executor._candidate[0]==Result.Finished:break
        for name,expected in (("position",executor.output.new_position),("velocity",executor.output.new_velocity),
                ("acceleration",executor.output.new_acceleration)):
            np.testing.assert_array_equal(getattr(state,name),expected)
        seen+=1;executor.adopt()
    assert seen>10
