import dataclasses,math
import pytest
from feather_teleop_ajux.site_contract import FeedbackGate,JointSample,measured_sample
import importlib.util
from pathlib import Path
spec=importlib.util.spec_from_file_location('handoff_dry_run',Path(__file__).parents[2]/'handoff/dry_run.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_mapping_and_nonexecuting_rehearsal():assert all(x['passed'] for x in m.run()['checks'])

@pytest.mark.parametrize('fault',['missing','clock','uncertainty','frame-order','joint-order','forged-cache','future','nan','effort','velocity','position','mode','fault-schema'])
def test_bad_feedback_cannot_partially_refresh_state(fault):
    profile,frame=m.fixture();gate=FeedbackGate(profile);gate.observe(frame,100.01)
    original=dict(gate.samples);new=dataclasses.replace(frame,sequence=2,samples=dict(frame.samples));key=profile.joints[0].motor
    if fault=='missing':new.samples.pop(key)
    elif fault=='clock':new=dataclasses.replace(new,clock_domain='sdk-wall-clock')
    elif fault=='uncertainty':new=dataclasses.replace(new,uncertainty_s=.02)
    elif fault=='frame-order':new=dataclasses.replace(new,sequence=1)
    elif fault=='joint-order':new.samples[key]=dataclasses.replace(new.samples[key],sequence=0)
    elif fault=='forged-cache':new.samples[key]=dataclasses.replace(new.samples[key],observed_s=100.005)
    elif fault=='future':new.samples[key]=dataclasses.replace(new.samples[key],sequence=2,observed_s=101.)
    elif fault=='nan':new.samples[key]=dataclasses.replace(new.samples[key],position=float('nan'))
    elif fault=='effort':new.samples[key]=dataclasses.replace(new.samples[key],sequence=2,effort=11.)
    elif fault=='velocity':new.samples[key]=dataclasses.replace(new.samples[key],sequence=2,velocity=1.)
    elif fault=='position':new.samples[key]=dataclasses.replace(new.samples[key],sequence=2,position=10.)
    elif fault=='mode':new=dataclasses.replace(new,enabled=None)
    else:new=dataclasses.replace(new,faults=None)
    with pytest.raises(ValueError):gate.observe(new,100.01)
    assert gate.samples==original and gate.last_sequence==1
    assert gate.motion_ready(100.01)==(fault=="frame-order")

@pytest.mark.parametrize('change',[{'enabled':False},{'gravity_enabled':False},{'physical_stop':True},{'faults':('motor_overtemp',)}])
def test_valid_measured_state_still_blocks_motion_in_wrong_mode(change):
    profile,frame=m.fixture();gate=FeedbackGate(profile);gate.observe(dataclasses.replace(frame,**change),100.01)
    assert not gate.motion_ready(100.01)
    with pytest.raises(ValueError):gate.sdk_target_plan({j.name:0. for j in profile.joints},100.01)

@pytest.mark.parametrize('change',[{'sdk_version':'0.1.7'},{'gravity_owner':'sdk-plus-local'},{'maximum_observation_age_s':1.},{'maximum_clock_uncertainty_s':1.}])
def test_unknown_profile_or_relaxed_feedback_bound_is_rejected(change):
    profile,_=m.fixture()
    with pytest.raises(ValueError):dataclasses.replace(profile,**change)


def test_fresh_motor_updates_restore_readiness_without_auto_enabling():
    profile,frame=m.fixture();gate=FeedbackGate(profile);gate.observe(frame,100.01)
    assert not gate.motion_ready(100.26)
    fresh=dataclasses.replace(frame,sequence=2,samples={k:dataclasses.replace(v,sequence=2,observed_s=100.26) for k,v in frame.samples.items()})
    gate.observe(fresh,100.27);assert gate.motion_ready(100.27)
    assert gate.sdk_target_plan({j.name:0. for j in profile.joints},100.27)['execution_authorized'] is False


def test_boolean_sign_is_not_a_joint_calibration():
    profile,_=m.fixture()
    with pytest.raises(ValueError):dataclasses.replace(profile.joints[0],sign=True)


def test_fresh_position_cannot_hide_stale_velocity_or_effort():
    profile,frame=m.fixture();gate=FeedbackGate(profile);samples=dict(frame.samples)
    joint=profile.joints[0]
    samples[joint.motor]=measured_sample(joint.to_motor(0.),0.,0.,dict(position=100.1,velocity=99.5,effort=100.1),2)
    with pytest.raises(ValueError,match='Stale'):gate.observe(dataclasses.replace(frame,samples=samples),100.1)
    assert not gate.motion_ready(100.1)


def test_missing_field_timestamp_cannot_use_receipt_time():
    with pytest.raises(ValueError):measured_sample(0.,0.,0.,dict(position=100.),1)


def test_future_position_cannot_hide_behind_older_field_time():
    profile,frame=m.fixture();gate=FeedbackGate(profile);samples=dict(frame.samples)
    joint=profile.joints[0]
    samples[joint.motor]=measured_sample(joint.to_motor(0.),0.,0.,dict(position=101.,velocity=100.,effort=100.),2)
    with pytest.raises(ValueError,match='future'):gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    assert not gate.motion_ready(100.01)


@pytest.mark.parametrize('modes',[None,{},dict(left='targets'),dict(left='targets',right='unknown')])
def test_unknown_or_missing_arm_mode_cannot_admit_positions(modes):
    profile,frame=m.fixture();gate=FeedbackGate(profile)
    with pytest.raises(ValueError,match='control mode'):
        gate.observe(dataclasses.replace(frame,control_modes=modes),100.01)
    assert not gate.motion_ready(100.01)


@pytest.mark.parametrize('side',['left','right'])
def test_either_impedance_arm_blocks_both_arm_position_plan(side):
    profile,frame=m.fixture();gate=FeedbackGate(profile);modes=dict(frame.control_modes);modes[side]='impedance'
    gate.observe(dataclasses.replace(frame,control_modes=modes),100.01)
    with pytest.raises(ValueError):gate.sdk_target_plan({j.name:0. for j in profile.joints},100.01)


def test_mutating_callers_mode_dictionary_cannot_authorize_a_plan():
    profile,frame=m.fixture();gate=FeedbackGate(profile);modes=dict(left='targets',right='impedance')
    gate.observe(dataclasses.replace(frame,control_modes=modes),100.01)
    modes['right']='targets'
    assert not gate.motion_ready(100.01)
    with pytest.raises(TypeError):gate.frame.control_modes['right']='targets'


@pytest.mark.parametrize('source',[None,'independent_reads','timestamp_sandwich'])
def test_unqualified_value_time_acquisition_blocks_plans(source):
    profile,frame=m.fixture();gate=FeedbackGate(profile)
    with pytest.raises(ValueError,match='coherent'):
        gate.observe(dataclasses.replace(frame,coherence_source=source),100.01)
    assert not gate.motion_ready(100.01)


@pytest.mark.parametrize('change',[dict(maximum_field_skew_s=None),dict(maximum_joint_skew_s=None),
    dict(maximum_field_skew_s=.251),dict(maximum_joint_skew_s=-.001)])
def test_skew_limits_must_be_explicit_and_within_freshness_bound(change):
    profile,_=m.fixture()
    with pytest.raises(ValueError):dataclasses.replace(profile,**change)


def test_new_sequence_cannot_change_values_at_cached_source_times():
    profile,frame=m.fixture();gate=FeedbackGate(profile);gate.observe(frame,100.01)
    samples=dict(frame.samples);key=profile.joints[0].motor
    samples[key]=dataclasses.replace(samples[key],sequence=2,position=samples[key].position+.001)
    with pytest.raises(ValueError,match='cached values'):
        gate.observe(dataclasses.replace(frame,sequence=2,samples=samples),100.01)
    assert not gate.motion_ready(100.01)


def test_fresh_fields_can_still_be_too_far_apart_for_a_motor_tuple():
    profile,frame=m.fixture();gate=FeedbackGate(profile);samples=dict(frame.samples)
    key=profile.joints[0].motor
    samples[key]=measured_sample(.1,0.,0.,dict(position=100.,velocity=100.008,effort=100.008),2)
    with pytest.raises(ValueError,match='skew'):
        gate.observe(dataclasses.replace(frame,samples=samples),100.02)


def test_individually_valid_motors_can_make_an_incoherent_joint_pose():
    profile,frame=m.fixture();gate=FeedbackGate(profile);samples=dict(frame.samples)
    key=profile.joints[0].motor
    samples[key]=dataclasses.replace(samples[key],observed_s=99.98,sequence=2)
    with pytest.raises(ValueError,match='time coherent'):
        gate.observe(dataclasses.replace(frame,samples=samples),100.02)


def test_admitted_values_and_frame_are_immune_to_callers_mutation():
    profile,frame=m.fixture();gate=FeedbackGate(profile);samples=dict(frame.samples)
    gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    samples.clear()
    assert len(gate.samples)==14 and len(gate.frame.samples)==14 and gate.motion_ready(100.01)
    with pytest.raises(TypeError):gate.frame.samples[profile.joints[0].motor]=None


@pytest.mark.parametrize('field',['position','velocity','effort'])
def test_other_field_timestamps_cannot_hide_a_changed_cached_measurement(field):
    profile,frame=m.fixture();gate=FeedbackGate(profile);key=profile.joints[0].motor
    old=frame.samples[key];samples=dict(frame.samples)
    samples[key]=measured_sample(old.position,old.velocity,old.effort,dict.fromkeys(('position','velocity','effort'),100.),1)
    gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    values={name:getattr(old,name) for name in ('position','velocity','effort')};values[field]+=.001
    times={name:100. if name==field else 100.001 for name in values}
    samples[key]=measured_sample(**values,field_times=times,sequence=2)
    with pytest.raises(ValueError,match='Cached '+field):
        gate.observe(dataclasses.replace(frame,sequence=2,samples=samples),100.01)
    assert not gate.motion_ready(100.01)


def test_individual_field_regression_is_rejected_when_tuple_bounds_advance():
    profile,frame=m.fixture();gate=FeedbackGate(profile);key=profile.joints[0].motor
    old=frame.samples[key];samples=dict(frame.samples)
    samples[key]=measured_sample(old.position,old.velocity,old.effort,dict(position=100.,velocity=100.004,effort=100.002),1)
    gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    samples[key]=measured_sample(old.position,old.velocity,old.effort,dict(position=100.001,velocity=100.003,effort=100.005),2)
    with pytest.raises(ValueError,match='Reordered velocity'):
        gate.observe(dataclasses.replace(frame,sequence=2,samples=samples),100.01)


def test_legitimate_partial_field_update_keeps_unchanged_measurement_times():
    profile,frame=m.fixture();gate=FeedbackGate(profile);key=profile.joints[0].motor
    old=frame.samples[key];samples=dict(frame.samples)
    samples[key]=measured_sample(old.position,old.velocity,old.effort,dict.fromkeys(('position','velocity','effort'),100.),1)
    gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    samples[key]=measured_sample(old.position+.001,old.velocity,old.effort,dict(position=100.001,velocity=100.,effort=100.),2)
    gate.observe(dataclasses.replace(frame,sequence=2,samples=samples),100.01)
    assert gate.motion_ready(100.01)
    assert gate.samples[key].field_times['velocity']==100.


def test_per_field_proof_cannot_be_dropped_after_admission():
    profile,frame=m.fixture();gate=FeedbackGate(profile);key=profile.joints[0].motor
    old=frame.samples[key];samples=dict(frame.samples)
    samples[key]=measured_sample(old.position,old.velocity,old.effort,dict.fromkeys(('position','velocity','effort'),100.),1)
    gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    samples[key]=dataclasses.replace(samples[key],sequence=2,field_times=None)
    with pytest.raises(ValueError,match='cannot be dropped'):
        gate.observe(dataclasses.replace(frame,sequence=2,samples=samples),100.01)


def test_per_field_times_are_immutable_and_must_match_tuple_interval():
    profile,frame=m.fixture();gate=FeedbackGate(profile);key=profile.joints[0].motor
    old=frame.samples[key];samples=dict(frame.samples);times=dict.fromkeys(('position','velocity','effort'),100.)
    samples[key]=dataclasses.replace(old,field_times=times)
    gate.observe(dataclasses.replace(frame,samples=samples),100.01)
    times['velocity']=999.
    assert gate.samples[key].field_times['velocity']==100.
    with pytest.raises(TypeError):gate.samples[key].field_times['position']=101.
    samples[key]=dataclasses.replace(old,field_times=dict(position=100.,velocity=100.001,effort=100.),latest_observed_s=100.)
    with pytest.raises(ValueError,match='disagree'):
        gate.observe(dataclasses.replace(frame,sequence=2,samples=samples),100.01)
