"""Qualification-only source history; no authority or plant acceptance claim."""
from dataclasses import replace
import importlib.util
import sys

import numpy as np
import pinocchio as pin
import pytest

from teleop_v2.domain import FrameReference,GenerationStamp,Intent,PresentedFrame,SourceTime
from teleop_v2.mapping import Pose,matrix_quaternion
from teleop_v2.model import PROJECT

spec=importlib.util.spec_from_file_location("history_prototype",PROJECT/"qualification/rate_history.py")
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
base_history=module.RateHistory
sys.modules.setdefault("rate_history",module)
regression_spec=importlib.util.spec_from_file_location("regression_prototype",PROJECT/"qualification/rate_history_regression.py")
regression_module=importlib.util.module_from_spec(regression_spec);regression_spec.loader.exec_module(regression_module)


@pytest.fixture(autouse=True,params=(base_history,regression_module.RegressionRateHistory))
def both_explicit_history_policies(monkeypatch,request):
    monkeypatch.setattr(module,"RateHistory",request.param)


def sample(sequence,t,*,width=0,position=None,rotation=None):
    return Intent("left","operator",GenerationStamp("session",1,1,"config","model",1,1),sequence,
                  SourceTime("clock",t-width,t+width,t+1_000_000_000,t),
                  Pose((0.,0.,.004*t/1e9) if position is None else position,
                       (0.,0.,0.,1.) if rotation is None else matrix_quaternion(rotation)),
                  PresentedFrame(FrameReference("camera",sequence,"profile"),t+width,t+1_000_000_000),"robot")


def test_exact_si_units_bounded_memory_original_expiry_and_stationary_history():
    h=module.RateHistory()
    for i in range(1,101):
        s=sample(i,round(i*1e9/60));r=h.observe(s,s.source.latest_ns)
        assert r.admitted and r.expiry_ns==s.source.earliest_ns+200_000_000
        assert r.samples<=8 and r.secant_max_dt_ns<=100_000_000
        if i>1:np.testing.assert_allclose(r.linear,[0.,0.,.004],atol=1e-14,rtol=0)
    for i in range(101,111):
        s=sample(i,round(i*1e9/60),position=(0.,0.,.004*100/60));r=h.observe(s,s.source.latest_ns)
    assert r.linear==(0.,0.,0.)


def test_uncertainty_intervals_use_original_conservative_expiry():
    h=module.RateHistory()
    h.observe(sample(1,20_000_000,width=1_000_000),21_000_000)
    r=h.observe(sample(2,40_000_000,width=1_000_000),41_000_000)
    assert r.admitted and (r.secant_min_dt_ns,r.secant_max_dt_ns)==(18_000_000,22_000_000)
    assert r.expiry_ns==239_000_000
    np.testing.assert_allclose(r.linear,[0,0,.004],atol=1e-14,rtol=0)


@pytest.mark.parametrize("field,value",[("channel","right"),("participant_id","other"),("robot_id","other")])
def test_identity_switch_resets_without_cross_channel_derivative(field,value):
    h=module.RateHistory();h.observe(sample(1,20_000_000),20_000_000)
    r=h.observe(replace(sample(2,40_000_000),**{field:value}),40_000_000)
    assert r.admitted and r.reason=="identity_reset" and r.linear==(0.,0.,0.) and r.samples==1


@pytest.mark.parametrize("field,value",[("session_epoch","new"),("grab_generation",2),("stop_generation",2),
                                       ("config_hash","new"),("model_hash","new"),("scene_revision",2),("calibration_revision",2)])
def test_every_generation_switch_resets_history(field,value):
    h=module.RateHistory();h.observe(sample(1,20_000_000),20_000_000);s=sample(2,40_000_000)
    r=h.observe(replace(s,stamp=replace(s.stamp,**{field:value})),40_000_000)
    assert r.reason=="identity_reset" and r.linear==(0.,0.,0.)


def test_clock_epoch_reset_and_explicit_reset_drop_history():
    h=module.RateHistory();h.observe(sample(1,20_000_000),20_000_000);s=sample(2,40_000_000)
    r=h.observe(replace(s,source=replace(s.source,clock_epoch="new")),40_000_000)
    assert r.reason=="identity_reset" and r.linear==(0.,0.,0.)
    h.reset();assert not h.samples


def test_duplicate_does_not_extend_deadline_and_mutation_clears_history():
    h=module.RateHistory();s=sample(1,20_000_000);h.observe(s,20_000_000)
    r=h.observe(s,219_999_999)
    assert not r.admitted and r.reason=="duplicate" and r.expiry_ns==220_000_000
    r=h.observe(replace(s,goal=Pose((0.,0.,1.),s.goal.orientation)),219_999_999)
    assert r.reason=="duplicate_mutation" and not h.samples


@pytest.mark.parametrize("kind",["sequence","original","overlap","wide","expired","future","proof"])
def test_invalid_history_is_rejected_without_retaining_velocity(kind):
    h=module.RateHistory();h.observe(sample(10,100_000_000,width=1_000_000),101_000_000)
    s=sample(11,120_000_000,width=1_000_000);now=121_000_000
    if kind=="sequence":s=replace(s,sequence=9)
    elif kind=="original":s=replace(s,source=replace(s.source,original_ns=99_000_000))
    elif kind=="overlap":s=sample(11,102_000_000,width=1_000_000)
    elif kind=="wide":s=sample(11,120_000_000,width=1_000_001);now=122_000_000
    elif kind=="expired":now=319_000_000
    elif kind=="future":now=120_000_000
    elif kind=="proof":s=replace(s,source=replace(s.source,proof_expires_ns=120_000_000))
    r=h.observe(s,now)
    assert not r.admitted and r.linear==(0.,0.,0.) and not h.samples


def test_gap_resets_and_large_secant_is_explicitly_capped():
    h=module.RateHistory();h.observe(sample(1,20_000_000),20_000_000)
    r=h.observe(sample(2,100_000_000),100_000_000)
    assert r.reason=="history_gap_reset" and r.linear==(0.,0.,0.)
    r=h.observe(sample(3,120_000_000,position=(1.,2.,3.),rotation=pin.exp3(np.array([.5,.1,.2]))),120_000_000)
    assert r.saturated
    assert np.linalg.norm(r.linear)<=.020+1e-15 and np.linalg.norm(r.angular)<=.1+1e-15


@pytest.mark.parametrize("axis",range(3))
@pytest.mark.parametrize("sign",[-1,1])
def test_angular_velocity_is_spatial_base_frame_not_tcp_body_frame(axis,sign):
    h=module.RateHistory();base=pin.exp3(np.array([.3,-.2,.1]));omega=np.zeros(3);omega[axis]=sign*.02
    h.observe(sample(1,20_000_000,rotation=base),20_000_000)
    r=h.observe(sample(2,40_000_000,rotation=pin.exp3(omega*.02)@base),40_000_000)
    np.testing.assert_allclose(r.angular,omega,atol=1e-12,rtol=0)


def test_large_clock_origin_does_not_lose_subinterval_precision():
    h=module.RateHistory();origin=4_000_000_000_000_000_000
    for i in range(1,15):
        t=round(i*1e9/60);s=sample(i,origin+t,width=500_000,position=(0.,0.,.004*t/1e9))
        r=h.observe(s,origin+t+500_000)
        if i>1:np.testing.assert_allclose(r.linear,[0,0,.004],atol=1e-14,rtol=0)


def test_regression_attenuates_declared_alternating_noise_without_larger_history():
    peak={}
    for name,cls in (("secant",base_history),("regression",regression_module.RegressionRateHistory)):
        h=cls();errors=[]
        for i in range(1,61):
            t=round(i*1e9/60);s=sample(i,t,width=500_000,position=(0.,0.,.004*t/1e9+(-1)**i*.0001))
            r=h.observe(s,t+500_000)
            assert r.samples<=8 and r.secant_max_dt_ns<=100_000_000
            assert r.expiry_ns==t-500_000+200_000_000
            if i>10:errors.append(abs(r.linear[2]-.004))
        peak[name]=max(errors)
    assert peak["regression"]<peak["secant"]/2
