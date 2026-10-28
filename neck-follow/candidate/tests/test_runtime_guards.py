"""Exact predicate boundaries for all measured joints; no plant substitution."""
from dataclasses import replace
import math

import numpy as np
import pytest

from teleop_v2.runtime import measured_summary
from test_candidate_runtime import rig, START


def old_summary(values,position,limits,lower,upper):
    magnitudes={name:np.abs(value) for name,value in values.items()}
    peaks={name:float(np.max(value)) for name,value in magnitudes.items()}
    failures=[name for name,value in magnitudes.items()
              if not np.isfinite(value).all() or np.any(value>limits[name]+1e-8)]
    if not np.isfinite(position).all() or np.any(position<lower) or np.any(position>upper):
        failures.append("joint_reserve")
    return peaks,failures


def test_all_joint_exact_caps_nextafter_and_nonfinite_guard_results_match():
    r,_=rig()
    values={name:np.zeros(14) for name in r._limits}
    position=(r._lower+r._upper)/2
    for field in values:
        for joint in range(14):
            cap=r._guard_thresholds[field][joint]
            for value in (cap,-cap,np.nextafter(cap,math.inf),np.nextafter(-cap,-math.inf),math.nan,math.inf,-math.inf):
                values[field][joint]=value
                expected=old_summary(values,position,r._limits,r._lower,r._upper)
                actual=measured_summary(values,position,r._guard_thresholds,r._guard_lower,r._guard_upper)
                assert actual[1]==expected[1]
                assert all(a==b or math.isnan(a) and math.isnan(b) for a,b in zip(actual[0].values(),expected[0].values()))
                values[field][joint]=0.


def test_all_joint_reserve_faces_are_inclusive_and_nextafter_outside_rejects():
    r,_=rig();values={name:np.zeros(14) for name in r._limits}
    for joint in range(14):
        for bound,outward in ((r._lower[joint],-math.inf),(r._upper[joint],math.inf)):
            for value,rejected in ((bound,False),(np.nextafter(bound,outward),True),(math.nan,True),(math.inf,True)):
                position=(r._lower+r._upper)/2;position[joint]=value
                _,failures=measured_summary(values,position,r._guard_thresholds,r._guard_lower,r._guard_upper)
                assert ("joint_reserve" in failures)==rejected


@pytest.mark.parametrize("shape",((13,),(14,1),(2,7),()))
def test_wrong_measured_vector_dimension_retracts_permission(shape):
    r,_=rig();values={name:np.zeros(14) for name in r._limits}
    values["velocity"]=np.zeros(shape)
    _,failures=measured_summary(values,np.zeros(shape),r._guard_thresholds,r._guard_lower,r._guard_upper)
    assert failures==["velocity","joint_reserve"]


@pytest.mark.parametrize("field,value",(("session_epoch","other"),("grab_generation",100),
    ("stop_generation",100),("config_hash","other"),("model_hash","other"),
    ("scene_revision",100),("calibration_revision",100)))
def test_direct_stamp_comparison_retains_every_authority_dimension(field,value):
    r,intent=rig();s=r.supervisor
    assert s._matches_stamp(intent.stamp,"left")
    changed=replace(intent,stamp=replace(intent.stamp,**{field:value}))
    assert not s._matches_stamp(changed.stamp,"left")
    assert s._intent_reason(changed,START) in ("authority","generation")


def test_measured_constraint_peak_and_pre_guard_evidence_remain_exact():
    r,_=rig()
    observed=r.plant.observe(START)
    observed.arm_effort[8]=np.nextafter(r._guard_thresholds["joint_effort"][8],math.inf)
    r._measured_guard(observed,START)
    assert not r.supervisor.healthy and r.stats["guard_faults"]==1
    event=next(x for x in r.trace.events if x.get("reason")=="measured_constraints")
    assert event["failures"]==["joint_effort"]
    assert event["observed"]["effort_nm"][8]==observed.arm_effort[8]
    assert r.measured_peak["effort"]==observed.arm_effort[8]
