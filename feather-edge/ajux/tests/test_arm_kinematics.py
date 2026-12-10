"""Native Pinocchio tests. Synthetic URDF fixtures never open hardware."""
import hashlib
import math
import numpy as np
import pytest
pin = pytest.importorskip('pinocchio')
from feather_teleop_ajux.arm_kinematics import ArmKinematics, transform
from feather_teleop_ajux.site_contract import JointMap,SiteProfile


@pytest.fixture
def kin(tmp_path):
    names=['Sp','Sr','Sw','Ep','Ww','Wr','Wp']
    parts=['<robot name="two_arm_fixture"><link name="base"/>']
    axes=['0 0 1','0 1 0','1 0 0','0 1 0','1 0 0','0 1 0','0 0 1']
    joints=[]
    measured={}
    bindings={}
    for side,letter,offset in [('left','L',.3),('right','R',-.3)]:
        parent='base'
        for i,name in enumerate(names):
            joint=name+letter;link=side+str(i)
            xyz=f'0 {offset} 0' if i==0 else '.12 0 0'
            parts.append(f'<link name="{link}"/><joint name="{joint}" type="revolute"><parent link="{parent}"/><child link="{link}"/><origin xyz="{xyz}"/><axis xyz="{axes[i]}"/><limit lower="-2" upper="2" effort="20" velocity="1"/></joint>')
            joints.append(JointMap(joint,'fake_'+joint,side,1,0.,-1.,1.,.5,2.,20.,10.))
            measured[joint]=[.1,-.2,.1,-.4,.1,.2,.15][i]
            parent=link
        bindings[side]=dict(link=parent,position_m=[.08,0.,0.],quaternion_xyzw=[0.,0.,0.,1.])
    parts.append('</robot>')
    urdf=tmp_path/'fixture.urdf';urdf.write_text(''.join(parts))
    profile=SiteProfile('0.2.0',hashlib.sha256(urdf.read_bytes()).hexdigest(),tuple(joints),.25,.002,
                        maximum_field_skew_s=.005,maximum_joint_skew_s=.01)
    return ArmKinematics(profile,urdf,bindings),measured,urdf,bindings


def pose(value):
    q=pin.Quaternion(value.rotation).coeffs()
    return dict(position_m=value.translation.tolist(),quaternion_xyzw=q.tolist())


@pytest.mark.parametrize('side',['left','right','both'])
@pytest.mark.parametrize('sign',[-1,1])
def test_signed_full_pose_goals(kin,side,sign):
    model,measured,_,_=kin
    targets=dict(measured)
    for name in targets:
        if side=='both' or name.endswith('L' if side=='left' else 'R'):
            targets[name]+=sign*.015
    goals={s:pose(p) for s,p in model.poses(targets).items()}
    active=('left','right') if side=='both' else (side,)
    result=model.solve(measured,goals,active)
    assert result['converged'],result
    actual=model.poses(result['positions'])
    for s in active:
        goal=transform(goals[s])
        error=pin.log6(actual[s].actInv(goal)).vector
        assert np.linalg.norm(error[:3])<.001
        assert np.linalg.norm(error[3:])<math.radians(.5)
    for j in model.profile.joints:
        assert j.lower<=result['positions'][j.name]<=j.upper
        if j.side not in active:assert result['positions'][j.name]==measured[j.name]


@pytest.mark.parametrize('axis',[0,1,2])
@pytest.mark.parametrize('sign',[-1,1])
def test_independent_translation_axes(kin,axis,sign):
    model,measured,_,_=kin
    goals={s:pose(p) for s,p in model.poses(measured).items()}
    goals['left']['position_m'][axis]+=sign*.003
    result=model.solve(measured,goals,('left',))
    assert result['converged'],result


@pytest.mark.parametrize('axis',[0,1,2])
@pytest.mark.parametrize('sign',[-1,1])
def test_independent_rotation_axes_including_roll(kin,axis,sign):
    model,measured,_,_=kin
    current=model.poses(measured)
    goals={s:pose(p) for s,p in current.items()}
    delta=np.zeros(3);delta[axis]=sign*.03
    goals['left']=pose(pin.SE3(pin.exp3(delta)@current['left'].rotation,current['left'].translation))
    result=model.solve(measured,goals,('left',))
    assert result['converged'],result


def test_unreachable_goal_never_returns_actuator_targets(kin):
    model,measured,_,_=kin
    goals={s:pose(p) for s,p in model.poses(measured).items()}
    goals['left']['position_m']=[10.,0.,0.]
    result=model.solve(measured,goals)
    assert not result['converged'] and result['positions'] is None


def test_missing_state_is_not_replaced_by_neutral_pose(kin):
    model,measured,_,_=kin
    measured.pop('SpL')
    with pytest.raises(ValueError,match='Complete'):model.poses(measured)


def test_wrong_model_hash_rejected(kin):
    model,_,urdf,bindings=kin
    import dataclasses
    with pytest.raises(ValueError,match='fingerprint'):
        ArmKinematics(dataclasses.replace(model.profile,model_sha256='f'*64),urdf,bindings)


def test_wrong_frame_and_nonunit_quaternion_rejected(kin):
    model,_,urdf,bindings=kin
    bindings['left']['link']='missing_link'
    with pytest.raises(ValueError,match='Unknown TCP'):ArmKinematics(model.profile,urdf,bindings)
    with pytest.raises(ValueError,match='unit'):transform(dict(position_m=[0,0,0],quaternion_xyzw=[0,0,0,2]))


def test_serialised_measured_fk_preserves_position_and_all_rotations(kin):
    model,measured,_,_=kin
    frames=model.poses(measured);values=model.pose_values(measured)
    for side,pose in values.items():
        serialised=transform(pose)
        assert np.linalg.norm(serialised.translation-frames[side].translation)<1e-12
        assert np.linalg.norm(pin.log3(serialised.rotation.T@frames[side].rotation))<1e-12


def test_already_reached_goals_do_not_evaluate_rotation_derivative(kin,monkeypatch):
    model,measured,_,_=kin
    goals=model.pose_values(measured)
    def unexpected_derivative(_):
        raise AssertionError('A reached goal must not be refined')
    monkeypatch.setattr(pin,'Jlog6',unexpected_derivative)
    result=model.solve(measured,goals)
    assert result['converged'] and result['iterations']==0
    assert result['positions']=={j.name:measured[j.name] for j in model.profile.joints}


@pytest.mark.parametrize('held_side',['left','right'])
def test_converged_arm_holds_while_other_arm_solves(kin,monkeypatch,held_side):
    model,measured,_,_=kin
    moving_side='right' if held_side=='left' else 'left'
    target=dict(measured)
    for joint in model.profile.joints:
        if joint.side==moving_side:target[joint.name]+=.04
    goals=model.pose_values(target)
    original=pin.Jlog6;calls=[]
    def derivative(relative):
        error=pin.log6(relative).vector
        # A near-identity derivative is unnecessary and can be non-finite in
        # the installed Pinocchio, even with finite source joint angles.
        assert np.linalg.norm(error[:3])>=.001 or np.linalg.norm(error[3:])>=math.radians(.5)
        calls.append(1)
        return original(relative)
    monkeypatch.setattr(pin,'Jlog6',derivative)
    result=model.solve(measured,goals)
    assert result['converged'] and calls
    for joint in model.profile.joints:
        if joint.side==held_side:assert result['positions'][joint.name]==measured[joint.name]
    for side,current in model.poses(result['positions']).items():
        goal=transform(goals[side])
        assert np.linalg.norm(goal.translation-current.translation)<.001
        assert np.linalg.norm(pin.log3(current.rotation.T@goal.rotation))<math.radians(.5)
