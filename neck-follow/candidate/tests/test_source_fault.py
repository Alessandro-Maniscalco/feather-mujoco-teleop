"""Synthetic oracle attacks; these are not actual moving-fault results."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from source_fault import SourcePause, SourcePauseSchedule, source_fault_oracle


def fixture(side="left", duration=500):
    fault=SourcePause(SourcePauseSchedule(side,duration))
    start=1_300_000_000;end=start+duration*1_000_000
    fault.window=(start,end);fault.arm={"scheduled_ns":start-60_000_000}
    now=np.arange(1_000_000_000,end+600_000_001,2_000_000,dtype=np.int64);n=len(now)
    trace=SimpleNamespace(count=n,drops=0,times=np.stack((now,now),axis=1),
        authority=np.zeros((n,2,5),dtype=np.int64),measured=np.zeros((n,5,14)),reference=np.zeros((n,3,14)))
    trace.authority[:,:,0]=1;trace.authority[:,:,2]=now[:,None]-10_000_000
    trace.authority[:,:,3]=trace.authority[:,:,2]
    trace.authority[:,:,4]=(10+np.arange(n)//10)[:,None]
    trace.measured[:,0]=np.arange(n)[:,None]*.00002
    trace.measured[:,1]=.01
    target=(0 if side=="left" else 1);sl=slice(target*7,(target+1)*7)
    source=np.arange(1_000_000_000,int(now[-1])+1,10_000_000,dtype=np.int64)
    selected=source[(source<start)|(source>=end)];last=selected[selected<start][-1]
    no_source=(now>=start)&(now<end)
    trace.authority[no_source,target,2:4]=last
    brake=(now>=last+200_000_000)&(now<end)
    trace.authority[brake,target,0]=2
    rest=(now>=last+250_000_000)&(now<end)
    trace.authority[rest,target,0]=0;trace.measured[rest,1,sl]=0
    trace.reference[:]=trace.measured[:,:3]
    source_receipt={"sample_times_ns":{"left":source.tolist(),"right":source.tolist()},
        "suppressed_sampling_ticks_ns":{"left":[],"right":[]},
        "timestamps_truncated":0,"suppressed_ticks_truncated":0}
    source_receipt["sample_times_ns"][side]=selected.tolist()
    source_receipt["suppressed_sampling_ticks_ns"][side]=source[(source>=start)&(source<end)].tolist()
    profile={"physics_period_s":.002,"tracking_error_rad":.002,"joint_reserve_rad":.02,
        "stationary_velocity_rad_s":.002,"stationary_acceleration_rad_s2":.05,"max_brake_s":.8,
        "joints":[{"lower_rad":-1.,"upper_rad":1.,"velocity_rad_s":1.,
                   "acceleration_rad_s2":5.,"jerk_rad_s3":100.,"effort_nm":10.} for _ in range(14)]}
    return fault,trace,profile,source_receipt


def evaluate(args):
    return source_fault_oracle(*args,period_ns=20_000_000)[0]


@pytest.mark.parametrize("side",["left","right"])
@pytest.mark.parametrize("duration",[50,100,200,500,1000])
def test_declared_bilateral_durations_with_original_time_evidence(side,duration):
    checks=evaluate(fixture(side,duration))
    assert all(checks.values()),checks


@pytest.mark.parametrize("attack,failed",[
    ("cached_sample","source_pause_no_selected_samples_inside_window"),
    ("missing_suppression","source_pause_exact_suppressed_ticks"),
    ("peer_paused","source_pause_exact_suppressed_ticks"),
    ("source_truncated","source_pause_source_evidence_complete"),
    ("trace_truncated","source_pause_trace_complete"),
    ("not_moving","source_pause_both_arms_moving_at_start"),
    ("peer_no_commit","source_pause_unaffected_arm_continues"),
    ("never_resume","source_pause_current_original_input_resumes"),
    ("late_old_pursuit","source_pause_no_pursuit_after_last_original_expiry"),
    ("no_rest","source_pause_measured_rest_within_declared_bound"),
    ("reaccelerate","source_pause_no_reacceleration_before_fresh_input"),
    ("duplicate_source","source_pause_original_source_evidence_valid"),
    ("wrong_duration","source_pause_declared_duration"),
])
def test_stale_or_incomplete_fault_evidence_cannot_pass(attack,failed):
    args=fixture();fault,trace,_,source=args;start,end=fault.window
    now=trace.times[:,0];inside=(now>=start)&(now<end)
    if attack=="cached_sample":
        source["sample_times_ns"]["left"].append(start+10_000_000)
        source["sample_times_ns"]["left"].sort()
    elif attack=="missing_suppression":source["suppressed_sampling_ticks_ns"]["left"].pop()
    elif attack=="peer_paused":source["sample_times_ns"]["right"]=[t for t in source["sample_times_ns"]["right"] if not start<=t<end]
    elif attack=="source_truncated":source["suppressed_ticks_truncated"]=1
    elif attack=="trace_truncated":trace.drops=1
    elif attack=="not_moving":trace.measured[now<=start,1,:7]=0
    elif attack=="peer_no_commit":trace.authority[:,1,4]=0
    elif attack=="never_resume":trace.authority[now>=end,0,3]=end-1
    elif attack=="late_old_pursuit":trace.authority[(now>=start+200_000_000)&inside,0,0]=1
    elif attack=="no_rest":trace.authority[inside,0,0]=2
    elif attack=="reaccelerate":trace.measured[np.flatnonzero(inside)[-1],1,0]=.003
    elif attack=="duplicate_source":source["sample_times_ns"]["left"].insert(0,source["sample_times_ns"]["left"][0])
    elif attack=="wrong_duration":fault.window=(start,end+1)
    checks=evaluate(args)
    assert not checks[failed],checks
    assert not all(checks.values())


@pytest.mark.parametrize("side,duration",[("global",500),("left",5),("right",True),("left",1001)])
def test_undeclared_faults_refused(side,duration):
    with pytest.raises(ValueError):SourcePauseSchedule(side,duration)


def test_missing_schedule_and_empty_trace_cannot_pass():
    args=fixture();args[0].arm=None;args[0].window=None;args[1].count=0
    assert not evaluate(args)["source_pause_nonvacuous"]


def test_pause_arms_once_only_after_both_arms_are_actually_moving():
    runtime=SimpleNamespace(last_observation=SimpleNamespace(arm_velocity=np.full(14,.01),sample_ns=900),
        references={s:SimpleNamespace(mode="pursuit") for s in ("left","right")},
        stats={"arm_commits":{"left":3,"right":2}})
    fault=SourcePause(SourcePauseSchedule("right",1000))
    fault.advance(1_000_000_000,1.,runtime);assert fault.window is None
    runtime.stats["arm_commits"]["right"]=3
    fault.advance(1_000_000_000,1.,runtime)
    assert fault.window==(1_060_000_000,2_060_000_000)
    assert fault.window_for("left") is None
    assert fault.window_for("right")==fault.window
    fault.advance(2_000_000_000,2.,runtime)
    assert fault.window==(1_060_000_000,2_060_000_000)
    assert fault.close()["owned_processes"]==0
