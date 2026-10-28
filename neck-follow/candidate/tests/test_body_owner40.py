"""Separately declared40ms owner, unchanged2ms physics and50ms Stop ceiling."""
from dataclasses import replace
import pytest
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.model import PROJECT,SimulationProfile
from teleop_v2.timing_policy import timing_limits
from teleop_v2.loopback import control_poll_limit,XR_CONTROL_POLICY
from test_body_runtime import configuration,inputs,OwnerRig

def selected(cfg):
    return BodyConfiguration.create(PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-prospective.json',
        PROJECT/'profiles/body-motion-owner40-prospective.json',cfg.files[2][0],cfg.initial_qpos,cfg.park_position,
        BodyInputPolicy(.25,.4,.02),arm_control_policy='ik_position_v1',park_activation_cycles=4,
        scheduling_policy='end_cycle_bilateral_v1',enable_proof_policy='stationary_16ms_20ms_v1')

def test_explicit_period_revision_keeps_original_age_lag_motion_and_stop_limits(configuration):
    cfg=selected(configuration);arm,body,_,_=cfg.load()
    assert cfg.identity!=configuration.identity and body.executor_period_s==.04
    old=BodyMotionProfile.load(configuration.files[1][0]);assert body.axes==old.axes
    assert timing_limits(arm.raw)==dict(period_ns=40_000_000,work_ns=50_000_000,p99_ns=40_000_000,
        start_gap_ns=50_000_000,separate_ceiling=True)
    assert (arm.raw['max_pursuit_s'],arm.raw['max_feedback_age_s'],arm.raw['max_video_age_s'])==(.2,.25,.5)
    assert control_poll_limit(40_000_000,XR_CONTROL_POLICY)==control_poll_limit(30_000_000,XR_CONTROL_POLICY)==32
    with pytest.raises(ValueError,match='periods_must_match'):
        replace(cfg,files=(configuration.files[0],cfg.files[1],cfg.files[2])).load()

def test_all20_physics_steps_and_80step_park_forecast_have_exact_binding(configuration):
    with BodyRuntime(selected(configuration),workers=False)as r:
        now=r.last_observation.sample_ns;s=r.plant.data.time
        body=r.body.snapshot(now,.16);wheels=r.wheels.snapshot(now,.16)
        assert body.activation_step==wheels.activation_step==80
        r.step(now)
        assert r.stats['substeps']==20 and r.body._step_index==r.wheels.step==20
        assert r.last_observation.simulation_time_s==pytest.approx(s+.04,abs=1e-12)
        assert not r._guard_latched

def test_Enable_reconstruction_preserves_declared_wheel_forecast_and_boundary(configuration):
    rig=OwnerRig(selected(configuration))
    try:
        rig.enable();r=rig.runtime
        assert r.wheels.max_activation_s==.16 and r.wheels.owner_boundary_ns==40_000_000
        snapshot=r.wheels.snapshot(rig.now,.16)
        assert snapshot.activation_step==r.wheels.step+80
    finally:rig.close()

@pytest.mark.parametrize('field,value',[('owner_period_approval_sha256','0'*64),('owner_work_revision_sha256','0'*64),
    ('owner_work_p99_s',.05),('owner_start_gap_s',.06),('max_pursuit_s',.3)])
def test_missing_revision_or_silently_wider_gates_refuse(tmp_path,field,value):
    import json
    raw=json.loads((PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-prospective.json').read_text());raw[field]=value
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)
