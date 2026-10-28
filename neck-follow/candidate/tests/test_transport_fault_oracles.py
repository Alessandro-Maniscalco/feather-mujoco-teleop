"""Synthetic oracle adversaries, not native moving-fault qualification."""
from dataclasses import dataclass
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from transport_fault_oracles import transport_fault_oracle


@dataclass(frozen=True)
class Schedule:
    kind:str="transport-stall"
    duration_ms:int=500


def fixture():
    n=700;now=1_000_000_000+np.arange(n,dtype=np.int64)*2_000_000
    trace=SimpleNamespace(count=n,drops=0,times=np.stack((now,now),axis=1),
        authority=np.zeros((n,2,5),dtype=np.int64),measured=np.zeros((n,5,14)),reference=np.zeros((n,3,14)))
    trace.authority[:,:,0]=1;trace.authority[:,:,2]=now[:,None]-10_000_000
    trace.measured[:,1]=.01
    fault_at=1_100_000_000;health_at=fault_at+200_000_000;rest_at=health_at+100_000_000
    trace.authority[now>=health_at,:,0]=2
    trace.authority[now>=rest_at,:,0]=0;trace.measured[now>=rest_at,1]=0
    fault=SimpleNamespace(schedule=Schedule(),arm={"moving":{"left":True,"right":True}},
        cleanup={"alive":False,"forced":False,"exit_code":0},receipt={"phase":"complete","kind":"transport-stall",
            "signal_before_ns":fault_at-1,"signal_after_ns":fault_at,
            "resume_before_ns":fault_at+500_000_000,"resume_after_ns":fault_at+500_100_000,
            "duration_lower_bound_ns":500_000_000,"duration_upper_bound_ns":500_200_000,"released_for_close":False})
    profile={"tracking_error_rad":.002,"stationary_velocity_rad_s":.002,"stationary_acceleration_rad_s2":.05}
    health={"source":"transport","at_ns":health_at,"reason":"owned_native_heartbeat_expired_200ms"}
    rows=[{"time_ns":int(t),"healthy":bool(t<health_at)} for t in now[::5]]
    return fault,trace,profile,health,rows


def test_active_transport_loss_rest_and_resumed_held_stream_are_required():
    args=fixture();checks,_=transport_fault_oracle(*args)
    assert all(checks.values()),checks
    args[1].authority[400,1,0]=1
    checks,_=transport_fault_oracle(*args)
    assert not checks["transport_no_pursuit_after_health_loss"]
    assert not checks["right_no_reacceleration_after_transport_loss"]


def test_only_one_moving_arm_or_recovered_health_does_not_pass():
    args=fixture();args[1].measured[:60,1,7:]=0
    checks,_=transport_fault_oracle(*args)
    assert not checks["both_arms_actually_moving_at_transport_loss"]
    args[4][-1]["healthy"]=True
    checks,_=transport_fault_oracle(*args)
    assert not checks["transport_health_latch_persists"]


def test_transient_rest_and_stale_substep_are_rejected():
    args=fixture();args[1].measured[400,1,0]=.003
    args[1].authority[49,0,2]=args[1].times[49,0]-200_000_000
    checks,_=transport_fault_oracle(*args)
    assert not checks["left_no_reacceleration_after_transport_loss"]
    assert not checks["transport_all_pursuit_sources_fresh"]


def test_missing_fault_or_too_short_post_resume_window_fails_nonvacuously():
    args=fixture();args[1].count=310
    checks,_=transport_fault_oracle(*args)
    assert not checks["transport_observed_after_resume"]
    args[0].arm=None
    checks,_=transport_fault_oracle(*args)
    assert not checks["transport_fault_nonvacuous"]


def test_death_requires_health_and_rest_without_claiming_resume():
    args=fixture();args[0].schedule=Schedule("transport-death")
    args[0].receipt["kind"]="transport-death"
    checks,_=transport_fault_oracle(*args)
    assert all(checks.values()),checks
    assert "transport_observed_after_resume" not in checks
    args[3]["at_ns"]+=20_000_000
    checks,_=transport_fault_oracle(*args)
    assert not checks["transport_health_loss_detected_within_bound"]
