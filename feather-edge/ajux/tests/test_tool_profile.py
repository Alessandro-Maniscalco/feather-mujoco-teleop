"""Two tool geometries, one native IK; no SDK or actuator sink."""
import copy
import dataclasses
import hashlib
import json
import math
import numpy as np
import pytest
from test_arm_kinematics import kin
from feather_teleop_ajux.arm_kinematics import transform
from feather_teleop_ajux.tool_profile import ToolProfile,load_tool_profile


def values(model,bindings,kind):
    return dict(schema='teleop-tool-v1',id=kind,configuration=kind,
        model_sha256=model.profile.model_sha256,site_approved=False,
        sides={s:dict(tcp=dict(link=b['link'],position_m=[0,0,0] if kind=='bare_wrists' else [.08,0,0],
            quaternion_xyzw=[0,0,0,1]),added_mass_kg=0 if kind=='bare_wrists' else .25,
            added_com_m=[0,0,0] if kind=='bare_wrists' else [.04,0,0],
            collision_geometry_sha256=hashlib.sha256((s+kind+'synthetic').encode()).hexdigest()) for s,b in bindings.items()})


@pytest.mark.parametrize('kind',['bare_wrists','grippers'])
@pytest.mark.parametrize('active',[('left',),('right',),('left','right')])
@pytest.mark.parametrize('sign',[-1,1])
def test_each_tool_full_pose_reachable_goals_and_source_limits(kin,kind,active,sign):
    original,measured,urdf,bindings=kin
    profile=ToolProfile(values(original,bindings,kind));model=profile.kinematics(original.profile,urdf)
    changed=dict(measured)
    for joint in original.profile.joints:
        if joint.side in active:changed[joint.name]+=sign*.015
    goals=model.pose_values(changed);answer=model.solve(measured,goals,active)
    assert answer['converged']
    for side,current in model.poses(answer['positions']).items():
        if side in active:
            goal=transform(goals[side]);assert np.linalg.norm(goal.translation-current.translation)<.001
            from pinocchio import log3
            assert np.linalg.norm(log3(current.rotation.T@goal.rotation))<math.radians(.5)
    for joint in original.profile.joints:
        assert joint.lower<=answer['positions'][joint.name]<=joint.upper
        if joint.side not in active:assert answer['positions'][joint.name]==measured[joint.name]
    assert model.tool_profile['gripper_control_qualified'] is False


def test_tcp_shift_is_rotated_by_actual_wrist_not_world_axes(kin):
    original,measured,urdf,bindings=kin
    bare=ToolProfile(values(original,bindings,'bare_wrists')).kinematics(original.profile,urdf)
    tool=ToolProfile(values(original,bindings,'grippers')).kinematics(original.profile,urdf)
    a=bare.poses(measured);b=tool.poses(measured)
    for side in a:
        assert np.allclose(b[side].translation-a[side].translation,a[side].rotation@np.array([.08,0,0]))


def test_profile_approval_model_and_value_copy(kin,tmp_path):
    model,_,urdf,bindings=kin;raw=values(model,bindings,'bare_wrists')
    path=tmp_path/'bare.json';path.write_text(json.dumps(raw));tool=load_tool_profile(path)
    with pytest.raises(ValueError,match='site approval'):tool.kinematics(model.profile,urdf,require_site_approval=True)
    with pytest.raises(ValueError,match='fingerprint'):tool.kinematics(dataclasses.replace(model.profile,model_sha256='a'*64),urdf)
    raw['sides']['left']['tcp']['position_m'][0]=100
    assert tool.bindings['left']['position_m']==(0,0,0)


@pytest.mark.parametrize('bad',['payload','tcp','collision','side'])
def test_unknown_geometry_or_mass_is_not_guessed(kin,bad):
    model,_,_,bindings=kin;raw=values(model,bindings,'grippers')
    if bad=='payload':raw['sides']['left']['added_mass_kg']=None
    elif bad=='tcp':raw['sides']['left']['tcp']['position_m']=None
    elif bad=='collision':raw['sides']['left']['collision_geometry_sha256']=None
    else:raw['sides'].pop('right')
    with pytest.raises(ValueError):ToolProfile(raw)


def test_unapproved_tool_rejected_before_any_robot_access(kin):
    import importlib.util
    from pathlib import Path
    module_path=Path(__file__).parents[2]/'handoff/attach_sdk_owner.py'
    spec=importlib.util.spec_from_file_location('tool_attach_fixture',module_path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    model,_,urdf,bindings=kin;tool=ToolProfile(values(model,bindings,'bare_wrists'))
    class UntouchedRobot:
        @property
        def actuators_by_name(self):raise AssertionError('Unapproved tool reached robot')
    with pytest.raises(ValueError,match='site approval'):
        module.attach_cartesian(UntouchedRobot(),model.profile,urdf=urdf,tool_profile=tool,
            parameters={},source_clock=None,writer_shared_lock=object(),sdk_version='0.2.0',
            sdk_source_sha256='a'*64,execution_limits=None,observed_status=lambda:{},
            prepare_exact_path_and_expiry=lambda:None,bounded_stop=lambda:None,
            non_arm_observer=lambda:{},owner_capabilities=lambda:{},execution_requested=True)
