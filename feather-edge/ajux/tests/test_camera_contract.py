"""Faults at the offline camera boundary, no device or SDK discovery."""
from dataclasses import replace
import importlib.util
from pathlib import Path

import pytest
from feather_teleop_ajux.camera_contract import CameraGate, PoseObservation, TimeInterval

spec = importlib.util.spec_from_file_location('camera_dry_run', Path(__file__).parents[2]/'handoff/camera_dry_run.py')
dry_run = importlib.util.module_from_spec(spec); spec.loader.exec_module(dry_run)


@pytest.fixture
def scene(): return dry_run.fixture()


def test_clock_interval_and_uncertain_age(scene):
    profile, clock, frame, before, after = scene
    receipt = CameraGate(profile).observe(frame, clock, before, after, 100.04)
    assert receipt['capture_interval'].lower == pytest.approx(100.019)
    assert receipt['capture_interval'].upper == pytest.approx(100.021)
    assert receipt['age_interval'].lower == pytest.approx(.019)
    assert receipt['age_interval'].upper == pytest.approx(.021)
    assert not receipt['physical_calibration_verified'] and not receipt['execution_authorized']


@pytest.mark.parametrize('change',[
    dict(generation='new'), dict(calibration_sha256='1'*64), dict(eye='right'),
    dict(projection='raw_distorted'), dict(timestamp_meaning='publication'),
    dict(clock_domain='unix'), dict(clock_epoch='restarted'),
    dict(exposure_shift_s=None), dict(source_time_s=10.5)])
def test_incompatible_source_rejected(scene, change):
    profile, clock, frame, before, after = scene
    with pytest.raises(ValueError):
        CameraGate(profile).observe(replace(frame, **change), clock, before, after, 100.04)


def test_real_sdk_image_needs_explicit_exposure_reference(scene):
    profile, clock, frame, before, after = scene
    profile = replace(profile, source='hardware_observation')
    # Synthetic assumption for this test only: SDK reference is 10ms later
    # than midpoint; neither offset nor its uncertainty is a ZED rating.
    frame = replace(frame, source_time_s=10.03, timestamp_meaning='sdk_image',
                    exposure_shift_s=TimeInterval(-.010, -.010))
    result = CameraGate(profile).observe(frame, clock, before, after, 100.04)
    assert result['capture_interval'].lower == pytest.approx(100.019)
    assert not result['physical_calibration_verified']
    with pytest.raises(ValueError):
        CameraGate(profile).observe(replace(frame, exposure_shift_s=None), clock, before, after, 100.04)


def test_synthetic_scene_cannot_be_relabelled_as_hardware(scene):
    profile, clock, frame, before, after = scene
    with pytest.raises(ValueError):
        CameraGate(replace(profile, source='hardware_observation')).observe(frame, clock, before, after, 100.04)


@pytest.mark.parametrize('now', [99.999, 101.001])
def test_clock_proof_expiry(scene, now):
    profile, clock, frame, before, after = scene
    with pytest.raises(ValueError): CameraGate(profile).observe(frame, clock, before, after, now)


def test_clock_proof_cannot_cover_unqualified_past(scene):
    profile, clock, frame, before, after = scene
    clock = replace(clock, valid_robot_time=TimeInterval(100.025, 101))
    with pytest.raises(ValueError): CameraGate(profile).observe(frame, clock, before, after, 100.04)


def test_age_uses_oldest_possible_capture(scene):
    profile, clock, frame, before, after = scene
    with pytest.raises(ValueError, match='Stale'):
        CameraGate(profile).observe(frame, clock, before, after, 100.520)


@pytest.mark.parametrize('which', ['before', 'after', 'wide', 'future', 'session'])
def test_missing_exposure_pose_bracket_rejected(scene, which):
    profile, clock, frame, before, after = scene
    if which=='before': before=replace(before, observed=TimeInterval(100.019,100.020))
    if which=='after': after=replace(after, observed=TimeInterval(100.020,100.021))
    if which=='wide': before=replace(before, observed=TimeInterval(99.970,99.971))
    if which=='future': after=replace(after, observed=TimeInterval(100.05,100.051))
    if which=='session': after=replace(after, robot_generation='other-robot')
    with pytest.raises(ValueError): CameraGate(profile).observe(frame, clock, before, after, 100.04)


def test_reordered_frame_does_not_replace_last_valid_receipt(scene):
    profile, clock, frame, before, after = scene
    gate=CameraGate(profile); gate.observe(frame, clock, before, after, 100.04)
    with pytest.raises(ValueError): gate.observe(replace(frame, frame_id=0), clock, before, after, 100.04)
    assert gate.last_frame == 1 and gate.last_source_time_s == frame.source_time_s
    gate.observe(replace(frame, frame_id=2, source_time_s=10.021), clock, before, after, 100.04)
    assert gate.last_frame == 2


def test_new_counter_does_not_make_cached_frame_fresh(scene):
    profile, clock, frame, before, after = scene
    gate=CameraGate(profile); gate.observe(frame, clock, before, after, 100.04)
    with pytest.raises(ValueError, match='cached'):
        gate.observe(replace(frame, frame_id=2), clock, before, after, 100.04)


def test_joint_clock_restart_even_with_a_new_mapping_requires_new_gate(scene):
    profile, clock, frame, before, after=scene
    gate=CameraGate(profile); gate.observe(frame, clock, before, after, 100.04)
    with pytest.raises(ValueError, match='restart'):
        gate.observe(replace(frame,frame_id=2,source_time_s=10.021,clock_epoch='new'),
                     replace(clock,source_epoch='new'),before,after,100.04)


def test_clock_step_cannot_reorder_capture_time(scene):
    profile, clock, frame, before, after=scene
    gate=CameraGate(profile); gate.observe(frame,clock,before,after,100.04)
    with pytest.raises(ValueError,match='backwards'):
        gate.observe(replace(frame,frame_id=2,source_time_s=10.021),
                     replace(clock,offset_s=89.998),before,after,100.04)


def test_sdk_buffer_mutation_cannot_change_accepted_frame(scene):
    profile, clock, frame, before, after = scene
    buffer=bytearray(frame.pixels)
    owned=replace(frame, pixels=memoryview(buffer))
    buffer[:]=b'\0'*len(buffer)
    assert owned.pixels == frame.pixels and isinstance(owned.pixels, bytes)


def test_padded_rows_are_explicit(scene):
    _,_,frame,_,_=scene
    padded=replace(frame, stride_bytes=8, pixels=frame.pixels+b'\0\0')
    assert len(padded.pixels)==8
    with pytest.raises(ValueError): replace(frame, stride_bytes=8)
    with pytest.raises(ValueError): replace(frame, stride_bytes=5)


def test_side_by_side_width_cannot_use_single_eye_calibration(scene):
    profile, clock, frame, before, after=scene
    double=replace(frame, width=4, stride_bytes=12, pixels=frame.pixels*2)
    with pytest.raises(ValueError): CameraGate(profile).observe(double, clock, before, after, 100.04)


@pytest.mark.parametrize('change', [dict(source='desired'), dict(parent_frame='world'),
    dict(rotation_xyzw=(0,0,0,0)), dict(position_m=(0,float('nan'),0))])
def test_pose_units_convention_and_origin_are_explicit(scene, change):
    with pytest.raises(ValueError): replace(scene[3], **change)


@pytest.mark.parametrize('change', [dict(maximum_image_age_s=.501), dict(maximum_pose_span_s=.251),
    dict(eye='both'), dict(source='physical_verified'), dict(calibration_sha256='')])
def test_profile_cannot_relax_existing_bounds(scene, change):
    with pytest.raises(ValueError): replace(scene[0], **change)


def test_portable_rehearsal():
    report=dry_run.run()
    assert len(report['checks'])==5 and all(c['passed'] for c in report['checks'])
