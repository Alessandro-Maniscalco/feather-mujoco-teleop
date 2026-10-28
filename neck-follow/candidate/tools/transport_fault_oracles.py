"""Offline oracles for declared local native-process loss, not WAN behavior.

The injection keeps the executor and MuJoCo plant alive. Each2ms plant result
comes from fault_policy.SubstepTrace; decoded media is only a virtual display.
"""
from dataclasses import asdict

import numpy as np

SIDES=("left","right")


def transport_fault_oracle(fault,trace,profile,health_fault,owner_records,*,period_ns=10_000_000):
    """Require active loss, actual rest, and a latch surviving transport resume.

    Delivery counters remain separate evidence: a killed/stopped route cannot
    satisfy nominal offer/ACK-completion gates during its declared outage.
    """
    receipt=fault.receipt or {}
    n=trace.count
    times=trace.times[:n]
    authority=trace.authority[:n]
    measured=trace.measured[:n]
    reference=trace.reference[:n]
    checks={"transport_fault_injected":fault.arm is not None and receipt.get("phase")=="complete"
            and fault.schedule.kind in ("transport-stall","transport-death") and receipt.get("kind")==fault.schedule.kind,
        "transport_fault_timer_clean":not fault.cleanup["alive"] and not fault.cleanup["forced"] and fault.cleanup["exit_code"]==0,
        "transport_substep_trace_complete":n>0 and trace.drops==0,
        "transport_simulation_continues_at2ms":n>1 and bool(np.all(np.diff(times[:,1])==2_000_000)),
        "transport_original_sample_times_advance":n>1 and bool(np.all(np.diff(times[:,0])>0))}
    evidence={"schedule":asdict(fault.schedule),"arm":fault.arm,"receipt":receipt,
        "health_fault":health_fault,"cleanup":fault.cleanup,"samples":n,
        "scope":"Local owned native process interruption with live MuJoCo executor; not WAN, robot or headset evidence"}
    if not checks["transport_fault_injected"] or not n:
        checks["transport_fault_nonvacuous"]=False
        return checks,evidence
    before_ns=receipt["signal_before_ns"]
    after_ns=receipt["signal_after_ns"]
    prior=[r for r in owner_records if r["time_ns"]<before_ns]
    checks["transport_no_prior_health_fault"]=bool(prior) and all(r["healthy"] is True for r in prior)
    sample_ns=times[:,0]
    before=np.flatnonzero(sample_ns<=before_ns)
    checks["both_arms_actually_moving_at_transport_loss"]=bool(len(before)
        and before_ns-sample_ns[before[-1]]<=15_000_000
        and all(authority[before[-1],side,0]==1
            and np.max(np.abs(measured[before[-1],1,side*7:(side+1)*7]))>=.001 for side in range(2)))
    pursuing=authority[:,:,0]==1
    ages=sample_ns[:,None]-authority[:,:,2]
    checks["transport_all_pursuit_sources_fresh"]=bool(np.any(pursuing)
        and np.all((ages[pursuing]>=0)&(ages[pursuing]<200_000_000)))
    checks["transport_all_substep_values_finite"]=bool(np.isfinite(measured).all() and np.isfinite(reference).all())
    checks["transport_all_substep_tracking_bounded"]=bool(np.max(np.abs(measured[:,0]-reference[:,0]))<=profile["tracking_error_rad"])
    evidence["max_pursuit_source_age_ns"]=int(np.max(ages[pursuing])) if np.any(pursuing) else None
    fault_ns=None if type(health_fault) is not dict else health_fault.get("at_ns")
    valid_fault=type(fault_ns) is int and health_fault.get("source")=="transport" and fault_ns>=before_ns
    checks["owned_transport_health_fault_observed"]=valid_fault
    # The heartbeat threshold is200ms, detected by the next10ms owner poll.
    # Original motion-source expiry is checked independently on every sample.
    checks["transport_health_loss_detected_within_bound"]=bool(valid_fault and fault_ns-after_ns<=200_000_000+period_ns)
    if fault.schedule.kind=="transport-stall":
        requested=fault.schedule.duration_ms*1_000_000
        checks["transport_requested_stall_observed"]=(receipt.get("duration_lower_bound_ns",-1)>=requested
            and receipt.get("duration_upper_bound_ns",2**63)<=requested+max(2_000_000,requested//5)
            and not receipt.get("released_for_close",True))
        resume=receipt.get("resume_after_ns")
        checks["transport_observed_after_resume"]=type(resume) is int and sample_ns[-1]-resume>=200_000_000
    if not valid_fault:
        checks["transport_health_latch_persists"]=False
        checks["transport_both_arms_reach_rest"]=False
        return checks,evidence
    after_fault=sample_ns>=fault_ns
    rows=[r for r in owner_records if r["time_ns"]>=fault_ns]
    checks["transport_health_latch_persists"]=bool(rows) and all(r["healthy"] is False for r in rows)
    checks["transport_no_pursuit_after_health_loss"]=bool(np.any(after_fault)) and not bool(np.any(pursuing[after_fault]))
    evidence["first_rest_ns"]={}
    all_rest=True
    for side,name in enumerate(SIDES):
        joints=slice(side*7,(side+1)*7)
        resting=(after_fault & (authority[:,side,0]==0)
            & (np.max(np.abs(measured[:,1,joints]),axis=1)<=profile["stationary_velocity_rad_s"])
            & (np.max(np.abs(measured[:,2,joints]),axis=1)<=profile["stationary_acceleration_rad_s2"]))
        rest=np.flatnonzero(resting)
        sustained=bool(len(rest)) and sample_ns[-1]-sample_ns[rest[0]]>=200_000_000
        checks[name+"_measured_rest_after_transport_loss"]=sustained
        checks[name+"_no_reacceleration_after_transport_loss"]=sustained and bool(np.all(resting[rest[0]:]))
        evidence["first_rest_ns"][name]=None if not len(rest) else int(sample_ns[rest[0]])
        all_rest &= sustained
    checks["transport_both_arms_reach_rest"]=all_rest
    evidence["limitations"]=["A held controller and resumed native process cannot clear the permanent route health latch.",
        "This oracle does not qualify a new-session recovery or Stop-loss/ACK-loss policy.",
        "Injected delivery loss must remain visible separately from nominal delivery gates."]
    return checks,evidence
