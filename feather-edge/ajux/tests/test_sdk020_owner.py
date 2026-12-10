"""Attachment mechanics/faults only; never hardware or a safety certificate."""
import hashlib
from pathlib import Path
from types import SimpleNamespace
import threading
import pytest

from feather_teleop_ajux.sdk020_owner import SDK020OwnerTransactions,native_braking_proposal,verify_sources,SOURCE_HASHES


class Input:
    def __init__(self,n):
        self.current_position=[.1]*n;self.current_velocity=[.05]*n;self.current_acceleration=[0.]*n
        self.target_position=[.2]*n;self.target_velocity=[0.]*n;self.target_acceleration=[0.]*n
        self.max_velocity=[.7]*n;self.max_acceleration=[30.]*n;self.max_jerk=[100.]*n
        self.control_interface='position';self.per_dof_control_interface=None;self.intermediate_positions=[]


class Trajectory:
    """Scripted duration fixture, not simulated braking physics."""
    def __init__(self,n):self.duration=.06
    def at_time(self,t):return ([.101]*7,[0.]*7,[0.]*7)


class Ruckig:
    def __init__(self,*args):pass
    def calculate(self,ip,path):return 0


API=SimpleNamespace(InputParameter=Input,Trajectory=Trajectory,Ruckig=Ruckig,
                    ControlInterface=SimpleNamespace(Velocity='velocity',Position='position'))


def types():
    class Telemetry:
        def update_telemetry(self,*args):self.updated=True
    class Arm:
        def __init__(self):
            self._ruckig_input=Input(7)
            self._ruckig_max_velocity=[.7]*7;self._ruckig_max_acceleration=[30.]*7;self._ruckig_max_jerk=[100.]*7
            self._ruckig_target_velocities=[0.]*7;self._ruckig_target_accelerations=[0.]*7
            self._gravity=[.2]*7;self._manual_targets=[[8.,2.,0.]]*7;self._control_mode='targets'
            self.config=SimpleNamespace(operating_frequency=50.)
            self.steps=0;self.targets=[]
        def _thread_step(self):self._control_ruckig()
        def _control_ruckig(self):self.steps+=1
        def set_targets(self,positions=None,**kwargs):self.targets.append(positions)
        def _initialize(self):self.clean_parameters()
        def clean_parameters(self):self.set_targets(max_velocities={'fake':.7})
        def freeze(self):self.set_targets(positions={'fake':.1})
        def enable(self):self.freeze()
        def home(self,block=True):
            self.set_targets(positions={'fake':0.})
            if hasattr(self,'await_feedback'):self.await_feedback()
        def disable(self):self.home()
    class Group:
        def __init__(self):self.left_arm=Arm();self.right_arm=Arm()
        def set_targets(self,positions=None,**kwargs):
            self.right_arm.set_targets(positions=positions,**kwargs)
            self.left_arm.set_targets(positions=positions,**kwargs)
        def _initialize(self):self.left_arm._initialize();self.right_arm._initialize()
        def home(self):self.left_arm.home();self.right_arm.home()
        def disable(self):self.left_arm.disable();self.right_arm.disable()
        def enable(self):self.left_arm.enable();self.right_arm.enable()
    return Telemetry,Arm,Group


def rig(admission=lambda proposals,reason:None):
    now=[100.]
    owner=SDK020OwnerTransactions(clock=lambda:now[0],braking_api=API,admit_braking=admission,
                                  maximum_stopping_s=.175,guard_latency_s=.02,command_delivery_bound_s=.005,admit_targets=lambda parameters,deadline:None)
    kinds=types();owner._attach_types(*kinds);group=kinds[2]();owner.register_group(group)
    return owner,group,now,kinds


def test_source_pin_rejects_changed_or_missing_vendor_files(tmp_path):
    paths={name:tmp_path/(name+'.py') for name in SOURCE_HASHES}
    for path in paths.values():path.write_text('changed SDK')
    with pytest.raises(ValueError,match='differs'):verify_sources(paths)
    with pytest.raises(ValueError,match='Exact reviewed'):verify_sources({})


def test_attachment_has_no_execution_qualification_or_lifecycle():
    owner,group,_,_=rig()
    assert owner.state()['execution_qualified'] is False
    assert owner.state()['registered_arms']==2 and not group.left_arm.steps and not group.left_arm.targets


def test_original_telemetry_writer_and_arm_execution_share_real_lock():
    owner,group,_,kinds=rig();started=threading.Event();done=threading.Event();telemetry=kinds[0]()
    def writer():started.set();telemetry.update_telemetry();done.set()
    with owner.lock:
        thread=threading.Thread(target=writer);thread.start();assert started.wait(.2)
        assert not done.wait(.02)
        group._marker=True
        owner.install_source_expiry(100.2,validated_brake_start_s=100.1)
        group.set_targets(positions={'fake':.2})
        group.left_arm._thread_step()
        assert group.left_arm.steps==1
    thread.join(.2)
    assert done.is_set() and telemetry.updated


def test_expiry_runs_in_native_sdk_callback_without_app_tick():
    owner,group,now,_=rig()
    before=(list(group.left_arm._ruckig_input.current_position),list(group.left_arm._gravity),group.left_arm._manual_targets.copy())
    owner.install_source_expiry(100.2,validated_brake_start_s=100.1);now[0]=100.101
    group.left_arm._control_ruckig()
    assert owner.state()['braking'] and owner.deadline is None
    assert group.left_arm._ruckig_input.control_interface=='velocity'
    assert group.right_arm._ruckig_input.control_interface=='velocity'
    assert group.left_arm._ruckig_input.current_position==before[0]
    assert group.left_arm._gravity==before[1] and group.left_arm._manual_targets==before[2]


def test_fresh_admitted_goal_after_braking_keeps_current_pva():
    owner,group,now,_=rig();owner.install_source_expiry(100.2,validated_brake_start_s=100.1);now[0]=100.101;owner.poll_expiry()
    with pytest.raises(RuntimeError,match='admission'):group.set_targets(positions={'fake':.3})
    owner.install_source_expiry(100.301,validated_brake_start_s=100.201)
    pva=list(group.left_arm._ruckig_input.current_position)
    group.set_targets(positions={'fake':.3})
    assert group.left_arm._ruckig_input.control_interface=='position'
    assert group.left_arm._ruckig_input.current_position==pva


@pytest.mark.parametrize('admission',[lambda p,r:False,lambda p,r:True,lambda p,r:'receipt'])
def test_receipt_flags_cannot_be_mistaken_for_actual_braking_validation(admission):
    owner,_,now,_=rig(admission);owner.install_source_expiry(100.2,validated_brake_start_s=100.1);now[0]=100.101
    with pytest.raises(TypeError,match='never return a receipt flag'):owner.poll_expiry()
    assert owner.state()['fault'] and not owner.state()['braking']


def test_mutating_executing_state_during_admission_is_rejected():
    def mutate(proposals,reason):proposals[0].arm._gravity[0]+=.1
    owner,_,now,_=rig(mutate);owner.install_source_expiry(100.2,validated_brake_start_s=100.1);now[0]=100.101
    with pytest.raises(ValueError,match='planner changed'):owner.poll_expiry()
    assert owner.state()['fault']


def test_missing_native_braking_hooks_block_expiry_installation():
    owner=SDK020OwnerTransactions(clock=lambda:100.)
    with pytest.raises(RuntimeError,match='missing'):owner.install_source_expiry(100.1,validated_brake_start_s=100.02)


@pytest.mark.parametrize('expiry',[99.,100.,100.251,float('nan')])
def test_source_expiry_cannot_be_extended(expiry):
    owner,_,_,_=rig()
    with pytest.raises(ValueError):owner.install_source_expiry(expiry,validated_brake_start_s=100.02)


def test_unknown_native_mode_and_waypoints_cannot_create_braking_proposals():
    _,group,_,_=rig();arm=group.left_arm;arm._control_mode='impedance'
    with pytest.raises(ValueError,match='target mode'):native_braking_proposal(arm,API)
    arm._control_mode='targets';arm._ruckig_input.intermediate_positions=[[0.]*7]
    with pytest.raises(ValueError,match='waypoint'):native_braking_proposal(arm,API)


def test_original_callbacks_cannot_be_restored_while_owner_objects_exist():
    owner,_,_,_=rig()
    with pytest.raises(RuntimeError,match='SDK objects exist'):owner.restore_before_start()


def test_native_ruckig_stop_duration_must_include_existing_50hz_quantisation():
    native=pytest.importorskip('ruckig')
    _,group,_,_=rig();arm=group.left_arm;arm._ruckig_input=native.InputParameter(7)
    arm._ruckig_input.current_position=[0.]*7;arm._ruckig_input.current_velocity=[.7]+[0.]*6;arm._ruckig_input.current_acceleration=[0.]*7
    proposal=native_braking_proposal(arm,native)
    assert proposal.continuous_stop_s==pytest.approx(.1673320053)
    assert proposal.nominal_command_stop_s==pytest.approx(.18)
    assert proposal.nominal_command_stop_s>.175


def test_native_startup_and_cleanup_do_not_require_fabricated_teleop_expiry():
    owner,group,_,_=rig()
    group._initialize();group.enable();group.home();group.disable()
    assert owner.deadline is None and owner.state()['execution_qualified'] is False
    assert group.left_arm.targets[-1]=={'fake':0.}
    group.left_arm._control_ruckig()
    assert group.left_arm.steps==1
    with pytest.raises(RuntimeError,match='admission'):group.set_targets(positions={'fake':.5})


def test_native_home_wait_can_receive_telemetry_without_deadlock():
    owner,group,_,kinds=rig();telemetry=kinds[0]();home_waiting=threading.Event();feedback=threading.Event()
    def await_feedback():home_waiting.set();assert feedback.wait(.5)
    group.left_arm.await_feedback=await_feedback
    thread=threading.Thread(target=group.home);thread.start();assert home_waiting.wait(.2)
    telemetry.update_telemetry();feedback.set();thread.join(.5)
    assert not thread.is_alive() and telemetry.updated


def test_native_cleanup_remains_callable_while_teleop_fault_stays_latched():
    owner,group,_,_=rig();owner.fault='synthetic_teleop_fault'
    group.disable()
    assert owner.fault=='synthetic_teleop_fault' and group.left_arm.targets[-1]=={'fake':0.}
    group.left_arm._control_ruckig()
    with pytest.raises(RuntimeError,match='fault latched'):group.set_targets(positions={'fake':.5})


def test_single_arm_lifecycle_cannot_take_over_an_active_coupled_teleop():
    owner,group,_,_=rig();owner.install_source_expiry(100.2,validated_brake_start_s=100.1)
    with pytest.raises(RuntimeError,match='overlap'):group.left_arm.home()
    assert not group.left_arm.targets


def test_actual_target_validator_is_required_even_with_source_expiry():
    owner,group,_,_=rig();owner.admit_targets=None;owner.install_source_expiry(100.2,validated_brake_start_s=100.1)
    with pytest.raises(RuntimeError,match='target admission'):group.set_targets(positions={'fake':.5})
    assert not group.left_arm.targets


def test_braking_starts_before_source_completion_deadline():
    owner,group,now,_=rig()
    owner.install_source_expiry(100.2,validated_brake_start_s=100.1)
    now[0]=100.101
    assert now[0]<owner.deadline and owner.poll_expiry()
    assert owner.state()['braking'] and owner.state()['fault'] is None


def test_short_completion_deadline_cannot_start_unstoppable_segment():
    owner,group,_,_=rig()
    with pytest.raises(ValueError,match='complete before'):
        owner.install_source_expiry(100.05,validated_brake_start_s=100.)
    assert owner.deadline is None and not group.left_arm.targets


def test_guard_cadence_and_delivery_bounds_are_required_not_assumed_zero():
    owner,_,_,_=rig();owner.guard_latency_s=.019
    with pytest.raises(ValueError,match='cadence'):
        owner.install_source_expiry(100.2,validated_brake_start_s=100.1)
    owner.guard_latency_s=.02;owner.command_delivery_bound_s=None
    with pytest.raises(RuntimeError,match='missing'):
        owner.install_source_expiry(100.2,validated_brake_start_s=100.1)


def test_missed_guard_deadline_latches_failure_and_keeps_admitted_brake_running():
    owner,group,now,_=rig();owner.install_source_expiry(100.2,validated_brake_start_s=100.1)
    now[0]=100.19
    group.left_arm._control_ruckig()
    assert owner.fault=='source_completion_budget_exhausted' and owner._braking
    assert group.left_arm.steps==1
    group.left_arm._control_ruckig()
    assert group.left_arm.steps==2
    with pytest.raises(RuntimeError,match='fault latched'):group.set_targets(positions={'fake':.5})


def test_native_accelerating_state_can_exhaust_budget_at_same_velocity():
    native=pytest.importorskip('ruckig')
    owner,group,_,_=rig();owner.braking_api=native
    for arm in owner.arms:
        arm._ruckig_input=native.InputParameter(7)
        arm._ruckig_input.current_position=[0.]*7;arm._ruckig_input.current_velocity=[.2]+[0.]*6
        arm._ruckig_input.current_acceleration=[0.]*7
    calm=owner._braking_completion_lead()
    assert calm<=.175
    group.left_arm._ruckig_input.current_acceleration=[5.]+[0.]*6
    with pytest.raises(ValueError,match='stopping budget'):owner._braking_completion_lead()
