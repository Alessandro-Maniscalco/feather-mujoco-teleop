"""Offline end-to-end Cartesian owner replay. No SDK or device modules."""
import dataclasses
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import pytest

from feather_teleop_ajux.sdk020_runtime import SDK020CartesianRuntime,ModelJointObservation,QUALIFICATIONS

spec=importlib.util.spec_from_file_location('cartesian_fake_owner',Path(__file__).parents[2]/'handoff/sdk020_rehearsal.py')
fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)


class FakeKinematics:
    """Wiring fixture, not a Pinocchio replacement or physical IK proof."""
    def __init__(self,profile,extra=False):
        self.profile=profile;self.joints=dict.fromkeys(j.name for j in profile.joints)
        if extra:self.joints['head_fixture']=None
        self.solved=[]

    def configuration(self,measured):
        if set(measured)!=set(self.joints):raise ValueError('Incomplete model')
        return dict(measured)

    def pose_values(self,measured):
        self.configuration(measured)
        return {s:dict(position_m=[measured[next(j.name for j in self.profile.joints if j.side==s)],0.,0.],
                       quaternion_xyzw=[0.,0.,0.,1.]) for s in ('left','right')}

    def solve(self,measured,goals,active):
        self.solved.append((dict(measured),goals,active))
        reachable=all(abs(goals[s]['position_m'][0])<1. for s in active)
        positions={j.name:(goals[j.side]['position_m'][0] if j.side in active else measured[j.name]) for j in self.profile.joints}
        return dict(converged=reachable,positions=positions if reachable else None,solve_ns=1,errors={})


class FakeRegistration:
    """Explicit synthetic receipt fixture, never actual camera evidence."""
    def __init__(self,epoch,model_sha256):
        self.binding=dict(version=1,runtime_epoch=epoch,registration_epoch='synthetic-camera-only',
                          model_sha256=model_sha256,mount_sha256='f'*64)
    def latest(self,*,now):return self.cached(1,now=now)
    def cached(self,frame_id,*,now):
        if frame_id!=1 or now-99.999>.5 or now<100.001:return None
        return dict(self.binding,frame=dict(frame_id=1,capture_time_s=100.),
                    capture_pose_interval_s=[99.999,100.001],source='synthetic_fixture_only',
                    execution_authorized=False)


def qualified():return dict(version=1,**dict.fromkeys(QUALIFICATIONS,True))


def packet(sequence=1,left=True,right=True):
    pose=lambda x:SimpleNamespace(x_m=x,y_m=0.,z_m=0.,qx=0.,qy=0.,qz=0.,qw=1.)
    return SimpleNamespace(seq=sequence,protocol_version=2,wrist_targets_base_frame=True,wrist_targets_robot_frame=True,
        action='',displayed_frame_id=1,displayed_capture_time_s=100.,camera_yaw_axis=0.,camera_pitch_axis=0.,base_forward_axis=0.,base_turn_axis=0.,torso_lift_axis=0.,
        hand_control_enabled=False,control_enabled=True,feedback_speed_scale=1.,left_clutch=left,right_clutch=right,
        left_tracked=True,right_tracked=True,left_wrist_target=pose(.01),right_wrist_target=pose(.02),
        head_tracked=True,head=pose(0.),motion_scale=1.)


@pytest.fixture
def rig():
    owner=fixture.FakeOwner();bridge=owner.bridge();kin=FakeKinematics(owner.profile)
    runtime=SDK020CartesianRuntime(bridge,kin,lambda frame:{},execution_requested=True,
                                  owner_capabilities=qualified,clock=lambda:owner.now,
                                  registration_factory=lambda epoch:FakeRegistration(epoch,owner.profile.model_sha256))
    runtime.begin_session('operator')
    calibration=packet();calibration.action='calibrate_grip';calibration.action_id=1
    runtime.accept_control(calibration,owner.now+.1,'operator')
    yield owner,runtime,kin
    runtime.close()


def test_default_shadow_resolves_but_never_submits_or_starts_watchdog():
    owner=fixture.FakeOwner();bridge=owner.bridge();kin=FakeKinematics(owner.profile)
    runtime=SDK020CartesianRuntime(bridge,kin,lambda frame:{},owner_capabilities=qualified,clock=lambda:owner.now,
                                  registration_factory=lambda epoch:FakeRegistration(epoch,owner.profile.model_sha256))
    runtime.begin_session('operator')
    assert runtime.accept_control(packet(),owner.now+.1,'operator')
    state=runtime.snapshot()
    assert state['mode']=='shadow_no_actuation' and not state['physical_control_eligible']
    assert not owner.writes and not owner.stops and bridge._thread is None
    runtime.close()


@pytest.mark.parametrize('sides',[(True,False),(False,True),(True,True)])
def test_both_and_individual_arms_go_through_ik_and_exact_owner_admission(rig,sides):
    owner,runtime,kin=rig
    assert runtime.accept_control(packet(left=sides[0],right=sides[1]),owner.now+.1,'operator')
    assert len(owner.writes)==1 and len(owner.writes[0]['positions'])==14
    assert kin.solved[0][2]==tuple(s for s,active in zip(('left','right'),sides) if active)
    assert owner.armed_expiry is not None


@pytest.mark.parametrize('capability',QUALIFICATIONS)
def test_execution_request_does_not_bypass_a_missing_owner_hook(rig,capability):
    owner,runtime,_=rig
    runtime.owner_capabilities=lambda:dict(qualified(),**{capability:False})
    with pytest.raises(ValueError,match='qualification missing'):
        runtime.accept_control(packet(),owner.now+.1,'operator')
    assert not owner.writes and not runtime.snapshot()['physical_control_eligible']


@pytest.mark.parametrize('field',['camera_yaw_axis','camera_pitch_axis','base_forward_axis','base_turn_axis','torso_lift_axis','hand_control_enabled'])
def test_unbound_channels_cannot_reach_motor_targets(rig,field):
    owner,runtime,_=rig;msg=packet();setattr(msg,field,True if field=='hand_control_enabled' else .1)
    with pytest.raises(ValueError,match='not bound'):runtime.accept_control(msg,owner.now+.1,'operator')
    assert not owner.writes


def test_tracking_loss_stops_previous_motion(rig):
    owner,runtime,_=rig
    runtime.accept_control(packet(),owner.now+.1,'operator')
    msg=packet(2);msg.left_tracked=False
    with pytest.raises(ValueError,match='tracking lost'):runtime.accept_control(msg,owner.now+.1,'operator')
    assert len(owner.writes)==1 and owner.stops==['cartesian_input_or_observation_rejected']


def test_unreachable_goal_requests_hold_without_replaying_old_target(rig):
    owner,runtime,_=rig
    runtime.accept_control(packet(),owner.now+.1,'operator')
    msg=packet(2);msg.left_wrist_target.x_m=10.
    assert not runtime.accept_control(msg,owner.now+.1,'operator')
    assert len(owner.writes)==1 and owner.stops==['unresolved_ik']


def test_latest_recovery_goal_not_intermediate_or_rebased_goal(rig):
    owner,runtime,kin=rig
    runtime.accept_control(packet(),owner.now+.1,'operator');runtime.stop('feedback_hold')
    msg=packet(2);msg.left_wrist_target.x_m=.05
    runtime.accept_control(msg,owner.now+.1,'operator')
    assert kin.solved[-1][1]['left']['position_m'][0]==.05
    assert owner.writes[-1]['positions']['fake_left_1']==.05
    assert len(owner.writes)==2


def test_feedback_restriction_uses_only_sdk_velocity_caps_not_second_smoother(rig):
    owner,runtime,_=rig;msg=packet();msg.feedback_speed_scale=.25
    runtime.accept_control(msg,owner.now+.1,'operator')
    assert all(v==.125 for v in owner.writes[-1]['max_velocities'].values())
    assert all(v==2. for v in owner.writes[-1]['max_accelerations'].values())
    assert all(v==20. for v in owner.writes[-1]['max_jerks'].values())


def test_source_expiry_and_session_change_keep_joint_watchdog(rig):
    owner,runtime,_=rig
    runtime.accept_control(packet(),owner.now+.1,'operator');owner.advance(.051)
    assert owner.stops==['owner_source_expiry']
    runtime.begin_session('next')
    with pytest.raises(ValueError,match='participant epoch'):runtime.accept_control(packet(2),owner.now+.1,'operator')


def test_logical_calibration_and_prepare_do_not_send_motor_targets(rig):
    owner,runtime,_=rig
    assert runtime.snapshot()['calibrated'] and runtime.snapshot()['grip_mode']
    assert not owner.writes and not owner.stops
    calibration=packet(0);calibration.action='calibrate';calibration.action_id=2
    assert runtime.accept_control(calibration,owner.now+.1,'operator')
    assert runtime.snapshot()['calibrated'] and not runtime.snapshot()['grip_mode']
    prepare=packet(0);prepare.action='grip_prepare';prepare.action_id=3
    assert runtime.accept_control(prepare,owner.now+.1,'operator')
    assert runtime.snapshot()['grip_mode'] and not owner.writes
    state=runtime.snapshot()
    assert state['alignment']['head_origin']==[0.,0.,0.]
    assert state['alignment']['head_rotation_xyzw']==[0.,0.,0.,1.]
    assert state['alignment']['motion_scale']==1.
    assert state['observation_time_s']==100.
    assert state['motion_mode']=='live'
    assert not state['capabilities']['head_control'] and not state['capabilities']['gripper_control']


def test_snapshot_uses_original_feedback_times_and_measured_fk(rig):
    owner,runtime,_=rig;state=runtime.snapshot()
    assert state['source_kind']=='physical_robot' and state['simulation_only'] is False
    assert state['protocol_version']==2 and len(state['model_sha256'])==64
    assert state['hands']['left']['observed_s']==100.
    assert state['hands']['left']['age_upper_s']==pytest.approx(.011)
    assert state['hands']['right']['position']==[0.,0.,0.]
    owner.advance(.3,refresh=False)
    stale=runtime.snapshot()
    assert stale['hands']=={} and not stale['physical_control_eligible']


def test_complete_non_arm_state_is_captured_under_actual_shared_lock(rig):
    owner,runtime,_=rig;runtime.kinematics=FakeKinematics(owner.profile,extra=True)
    def observer(frame):
        assert owner.lock.locked()
        return {'head_fixture':ModelJointObservation(.1,100.)}
    runtime.non_arm_observer=observer
    assert runtime.accept_control(packet(),owner.now+.1,'operator')
    runtime.non_arm_observer=lambda frame:{}
    with pytest.raises(ValueError,match='Complete explicit'):runtime.accept_control(packet(2),owner.now+.1,'operator')
    assert owner.stops==['feedback_rejected']


@pytest.mark.parametrize('fault',['stale','future','cached_change','skew'])
def test_bad_non_arm_observations_cannot_authorize_ik(rig,fault):
    owner,runtime,kin=rig;runtime.kinematics=FakeKinematics(owner.profile,extra=True)
    runtime.non_arm_observer=lambda frame:{'head_fixture':ModelJointObservation(.1,100.)}
    runtime.snapshot()
    value=.2 if fault=='cached_change' else .1
    stamp={'stale':99.5,'future':101.,'cached_change':100.,'skew':99.98}[fault]
    runtime.non_arm_observer=lambda frame:{'head_fixture':ModelJointObservation(value,stamp)}
    with pytest.raises(ValueError):runtime.accept_control(packet(),owner.now+.1,'operator')
    assert not owner.writes


def test_no_sdk_import_or_lifecycle_for_runtime_construction(monkeypatch):
    import builtins
    original=builtins.__import__
    def guard(name,*args,**kwargs):
        if name.startswith('feathersdk'):raise AssertionError('Hardware SDK import')
        return original(name,*args,**kwargs)
    monkeypatch.setattr(builtins,'__import__',guard)
    owner=fixture.FakeOwner();runtime=SDK020CartesianRuntime(owner.bridge(),FakeKinematics(owner.profile),lambda frame:{},clock=lambda:owner.now)
    runtime.begin_session('operator');runtime.snapshot();runtime.close()
    assert not owner.writes and not owner.stops


def test_execution_startup_reports_real_missing_hooks_without_any_command():
    owner=fixture.FakeOwner();bridge=owner.bridge()
    with pytest.raises(RuntimeError,match='Physical owner binding unavailable'):
        SDK020CartesianRuntime(bridge,FakeKinematics(owner.profile),lambda frame:{},
                               execution_requested=True,clock=lambda:owner.now)
    assert not owner.writes and not owner.stops and bridge._thread is None


def test_shadow_model_replay_does_not_require_enabling_disabled_motors():
    owner=fixture.FakeOwner();owner.observed.update(enabled=False,gravity_enabled=False)
    runtime=SDK020CartesianRuntime(owner.bridge(),FakeKinematics(owner.profile),lambda frame:{},clock=lambda:owner.now)
    runtime.begin_session('operator')
    assert runtime.accept_control(packet(),owner.now+.1,'operator')
    assert runtime.snapshot()['actuator_enabled'] is False
    assert not owner.writes and not owner.stops


@pytest.mark.parametrize('fault',['missing','stale','mismatched_capture','retired_binding'])
def test_server_camera_guard_does_not_trust_feedback_scale_or_cached_client_frame(rig,fault):
    owner,runtime,_=rig
    msg=packet();msg.feedback_speed_scale=1.
    if fault=='missing':msg.displayed_frame_id=2
    elif fault=='stale':owner.advance(.501)
    elif fault=='mismatched_capture':msg.displayed_capture_time_s+=.01
    else:
        original=runtime.registration_source.cached
        runtime.registration_source.cached=lambda frame_id,now:dict(original(frame_id,now=now),registration_epoch='retired')
    with pytest.raises(ValueError,match='camera|Displayed|registration'):
        runtime.accept_control(msg,owner.now+.1,'operator')
    assert not owner.writes


def test_registration_binding_is_immutable_and_restart_needs_new_runtime(rig):
    owner,runtime,_=rig
    state=runtime.snapshot();state['registration_binding']['mount_sha256']='bad'
    assert runtime.snapshot()['registration_binding']['mount_sha256']=='f'*64
    with pytest.raises(ValueError,match='new runtime'):
        runtime.bind_registration(FakeRegistration(runtime.runtime_epoch,owner.profile.model_sha256))
    with pytest.raises(ValueError,match='uncertainties'):
        runtime.measured_registration_snapshot({})
    exported=runtime.measured_registration_snapshot(dict.fromkeys(runtime.kinematics.joints,.001))
    assert exported.source=='measured_joint_feedback'
    assert exported.observed.lower==pytest.approx(99.999)
