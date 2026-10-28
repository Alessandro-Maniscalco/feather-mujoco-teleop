"""Qualification injector boundaries; these fixtures are not MuJoCo acceptance."""
from dataclasses import replace
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from fault_policy import (FaultSchedule, OwnedFault, SubstepTrace, _process_state, worker_fault_oracle,
                          WORKER_DEATH_BOUND_NS, WORKER_DEATH_POLICY, worker_death_receipt_valid)
from teleop_v2.workers import Job, LatestWorker
from teleop_v2.shared_slot import SharedFlag
from fault_completion import account_death_archive, complete_fault_result
from test_candidate_runtime import rig


def echo_factory():
    return lambda value: value


def blocked_factory(entered):
    def compute(value):
        entered.set()
        time.sleep(2)
        return value
    return compute


def until(predicate, timeout=3):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(.001)
    raise AssertionError("fixture_timeout")


def moving_runtime(worker):
    return SimpleNamespace(workers={"left":worker},
        references={c:SimpleNamespace(mode="pursuit", deadline_ns=time.monotonic_ns()+150_000_000) for c in ("left","right")},
        last_observation=SimpleNamespace(sample_ns=time.monotonic_ns(), arm_position=np.zeros(14),
            arm_velocity=np.full(14,.01), arm_acceleration=np.zeros(14)),
        stats={"arm_commits":{"left":3,"right":3}},
        committed_sources={c:SimpleNamespace(original=time.monotonic_ns()) for c in ("left","right")}, pending={})


@pytest.mark.parametrize("duration", (5,20,100,500))
def test_actual_owned_stall_has_independent_timer_and_original_worker_survives(duration, record_property):
    worker = LatestWorker(echo_factory)
    fault = None
    try:
        assert worker.ready.wait(5)
        runtime = moving_runtime(worker)
        fault = OwnedFault(FaultSchedule("worker-stall", duration_ms=duration), runtime)
        fault.advance(time.monotonic_ns(),1.,runtime)
        def complete():
            fault.advance(time.monotonic_ns(),1.1,runtime)
            return fault.receipt and fault.receipt["phase"] == "complete"
        until(complete)
        receipt = fault.receipt
        record_property("timer_receipt", json.dumps(receipt,sort_keys=True))
        assert receipt["duration_lower_bound_ns"] >= duration*1_000_000, receipt
        assert receipt["duration_upper_bound_ns"] <= duration*1_000_000+max(2_000_000,duration*200_000), receipt
        assert receipt["stopped_observed_ns"] >= receipt["signal_before_ns"]
        assert not receipt["released_for_close"]
        assert worker.submit(Job("after",time.monotonic_ns()+1_000_000_000,23))
        assert until(worker.poll).payload == 23
        assert fault.close()["exit_code"] == 0
    finally:
        if fault is not None: fault.close()
        worker.close()


def test_timer_death_cannot_leave_owned_worker_stopped():
    worker = LatestWorker(echo_factory)
    fault = None
    try:
        assert worker.ready.wait(5)
        runtime = moving_runtime(worker)
        fault = OwnedFault(FaultSchedule("worker-stall"),runtime)
        fault.advance(time.monotonic_ns(),1.,runtime)
        until(lambda:_process_state(worker.process.pid) == "T")
        fault.process.kill(); fault.process.join(1)
        receipt = fault.close()
        assert receipt["exit_code"] == -signal.SIGKILL
        until(lambda:_process_state(worker.process.pid) not in ("T","t"))
        assert worker.submit(Job("released",time.monotonic_ns()+1_000_000_000,47))
        assert until(worker.poll).payload == 47
    finally:
        if fault is not None: fault.close()
        worker.close()


def test_actual_worker_death_only_kills_selected_pidfd():
    worker, other = LatestWorker(echo_factory), LatestWorker(echo_factory)
    fault = None
    try:
        assert worker.ready.wait(5) and other.ready.wait(5)
        runtime = moving_runtime(worker)
        fault = OwnedFault(FaultSchedule("worker-death"),runtime)
        fault.advance(time.monotonic_ns(),1.,runtime)
        until(lambda:not worker.process.is_alive())
        assert worker.process.exitcode == -signal.SIGKILL
        assert other.submit(Job("independent",time.monotonic_ns()+1_000_000_000,61))
        assert until(other.poll).payload == 61
        fault.close()
        assert fault.receipt["phase"] == "complete"
        assert worker_death_receipt_valid(fault.receipt)
    finally:
        if fault is not None: fault.close()
        worker.close(); other.close()


def test_worker_death_exact_progress_accounts_one_computation_and_rejects_publication_ambiguity(tmp_path):
    entered = SharedFlag()
    archive_dir = tmp_path/"worker-archive"/"left"
    worker = LatestWorker(blocked_factory,entered,archive_dir=archive_dir,progress_witness=True)
    fault = None
    closed = False
    try:
        assert worker.ready.wait(5)
        runtime = moving_runtime(worker)
        fault = OwnedFault(FaultSchedule("worker-death"),runtime)
        assert worker.submit(Job("left:1",time.monotonic_ns()+3_000_000_000,73))
        assert entered.wait(3)
        fault.advance(time.monotonic_ns(),1.,runtime)
        until(lambda:not worker.process.is_alive())
        def observed():
            fault.advance(time.monotonic_ns(),1.1,runtime)
            return fault.receipt
        until(observed)
        fault.close()
        assert worker_death_receipt_valid(fault.receipt)
        assert fault.receipt["progress_complete"]
        assert fault.receipt["death_observed_ns"] >= fault.receipt["signal_after_ns"]
        cleanup = worker.close()
        closed = True
        events = [{"kind":"plan_submitted","channel":"left","identity":"left:1"}]
        checks,evidence = account_death_archive(archive_dir,fault.receipt,cleanup["archive"],events,"left")
        assert all(checks.values()), (checks,evidence)
        assert not cleanup["archive"]["complete"] and cleanup["archive"]["pending_jobs"] == 1
        (tmp_path/"diagnostics").mkdir()
        (tmp_path/"diagnostics/events.jsonl").write_text(json.dumps(events[0])+"\n")
        result = {"verdict":"Fail","checks":{"owned_planners_clean_shutdown":False,
            "worker_job_evidence_complete":False,"diagnostics_complete":True},
            "cleanup":{"left":cleanup,"right":{"exit_code":0,"forced":False,"archive":{"complete":True}}},
            "fault_qualification":{"checks":{"nonvacuous":True},"evidence":{
                "schedule":{"kind":"worker-death","channel":"left"},"receipt":fault.receipt,"cleanup":fault.cleanup}}}
        complete_fault_result(result,tmp_path,runtime)
        assert result["verdict"] == "Fail" and result["fault_qualification"]["verdict"] == "Pass", result
        assert result["fault_qualification"]["checks"]["worker_physical_cleanup_within_100ms"]
        policy_name=fault.receipt.pop("death_bound_policy")
        complete_fault_result(result,tmp_path,runtime)
        assert not result["fault_qualification"]["checks"]["worker_physical_cleanup_within_100ms"]
        assert result["fault_qualification"]["verdict"]=="Fail"
        fault.receipt["death_bound_policy"]=policy_name
        assert result["checks"]["worker_job_evidence_complete"] is False
        result["cleanup"]["right"]["forced"] = True
        complete_fault_result(result,tmp_path,runtime)
        assert result["fault_qualification"]["verdict"] == "Fail"
        witness = fault.receipt.get("progress_after_death") or fault.receipt["progress_before_signal"]
        witness["stage"] = "publication_started"
        checks,_ = account_death_archive(archive_dir,fault.receipt,cleanup["archive"],events,"left")
        assert not checks["death_boundary_explains_exact_last_started_job"]
        fault.receipt["progress_complete"] = False
        checks,_ = account_death_archive(archive_dir,fault.receipt,cleanup["archive"],events,"left")
        assert not checks["death_progress_atomic_and_complete"]
        events.append({"kind":"plan_submitted","channel":"left","identity":"left:2"})
        checks,_ = account_death_archive(archive_dir,fault.receipt,cleanup["archive"],events,"left")
        assert not checks["death_every_submitted_job_journalled"]
    finally:
        if fault is not None:fault.close()
        if not closed:worker.close()


def test_transport_completion_retains_raw_failure_and_rejects_unrelated_faults(tmp_path):
    (tmp_path/"diagnostics").mkdir()
    event = {"kind":"guard","reason":"external_health","cause":"native_route:transport","now_ns":37}
    (tmp_path/"diagnostics/events.jsonl").write_text(json.dumps(event)+"\n")
    result = {"verdict":"Fail","checks":{"healthy_throughout":False,"no_nominal_guard_faults":False,
        "native_clean_shutdown":False,"diagnostics_complete":True,"no_nominal_owner_cycle_overruns":True},
        "cleanup":{},"stats":{"guard_faults":3},"startup_stats":{"guard_faults":2},
        "native_route":{"transport":{"native_pid":71,"native_exit_code":-signal.SIGKILL,"native_forced":False,
            "server_exit_code":0,"server_forced":False,"owned_ports_closed":True},"render":{"exit_code":0,"forced":False,"alive":False}},
        "fault_qualification":{"checks":{"nonvacuous":True},"evidence":{"schedule":{"kind":"transport-death"},
            "receipt":{"phase":"complete","pid":71},"cleanup":{"target_pid":71},"health_fault":{"at_ns":37}}}}
    complete_fault_result(result,tmp_path,None)
    assert result["fault_qualification"]["verdict"] == "Fail" and result["verdict"] == "Fail"
    assert not result["fault_qualification"]["checks"]["terminal_counter_policy_declared"]
    assert result["fault_qualification"]["checks"]["only_declared_native_child_was_killed"]
    assert result["checks"]["native_clean_shutdown"] is False
    result["native_route"]["transport"]["native_pid"] = 73
    complete_fault_result(result,tmp_path,None)
    assert not result["fault_qualification"]["checks"]["only_declared_native_child_was_killed"]
    result["stats"]["guard_faults"] += 1
    result["checks"]["no_nominal_owner_cycle_overruns"] = False
    complete_fault_result(result,tmp_path,None)
    assert not result["fault_qualification"]["checks"]["only_declared_transport_health_guard_added"]
    assert not result["fault_qualification"]["checks"]["no_nominal_owner_cycle_overruns"]
    assert result["fault_qualification"]["verdict"] == "Fail"


@pytest.mark.parametrize("kind", ("transport-stall","transport-death"))
def test_transport_fault_targets_exact_owned_route_process_and_releases_stalls(kind):
    target, planner = LatestWorker(echo_factory),LatestWorker(echo_factory)
    fault = None
    try:
        assert target.ready.wait(5) and planner.ready.wait(5)
        runtime = moving_runtime(planner)
        route = SimpleNamespace(transport=SimpleNamespace(process=target.process),health_fault=None)
        fault = OwnedFault(FaultSchedule(kind),runtime,route)
        fault.advance(time.monotonic_ns(),1.,runtime,route)
        def completed():
            fault.advance(time.monotonic_ns(),1.1,runtime,route)
            return fault.receipt and fault.receipt["phase"] == "complete"
        until(completed)
        assert fault.receipt["pid"] == target.process.pid != planner.process.pid
        if kind == "transport-stall":
            assert fault.receipt["duration_lower_bound_ns"] >= 500_000_000
            assert target.submit(Job("resumed",time.monotonic_ns()+1_000_000_000,31))
            assert until(target.poll).payload == 31
        else:
            until(lambda:not target.process.is_alive())
            assert target.process.exitcode == -signal.SIGKILL
        assert planner.submit(Job("unaffected",time.monotonic_ns()+1_000_000_000,37))
        assert until(planner.poll).payload == 37
    finally:
        if fault is not None:fault.close()
        target.close();planner.close()


def test_transport_fault_rejects_missing_or_foreign_owned_route_before_signalling():
    runtime = SimpleNamespace()
    with pytest.raises(ValueError,match="owned_native_route_required"):
        OwnedFault(FaultSchedule("transport-death"),runtime)
    route = SimpleNamespace(transport=SimpleNamespace(process=SimpleNamespace(_parent_pid=-1)))
    with pytest.raises(ValueError,match="not_live_owned_child"):
        OwnedFault(FaultSchedule("transport-death"),runtime,route)
    with pytest.raises(ValueError,match="requires_declared_500ms"):
        FaultSchedule("transport-stall",duration_ms=100)


def test_unmoving_target_is_never_signalled_and_eligibility_expires():
    worker = LatestWorker(echo_factory)
    fault = None
    try:
        assert worker.ready.wait(5)
        runtime = moving_runtime(worker)
        runtime.last_observation.arm_velocity[:] = 0
        fault = OwnedFault(FaultSchedule("worker-death"),runtime)
        for elapsed in (1.,2.,2.6):fault.advance(time.monotonic_ns(),elapsed,runtime)
        assert fault.eligibility_expired and fault.arm is None
        runtime.last_observation.arm_velocity[:] = .1
        fault.advance(time.monotonic_ns(),2.7,runtime)
        assert fault.arm is None and worker.process.is_alive()
    finally:
        if fault is not None: fault.close()
        worker.close()


@pytest.mark.parametrize("active", (False,True))
def test_timer_parent_death_exits_and_releases_only_its_owned_stopped_target(tmp_path, active):
    root=Path(__file__).resolve().parents[1]
    output=tmp_path/"parent-loss"
    command=[sys.executable,str(root/"qualification/probe_fault_parent_loss.py"),"--output",str(output)]
    if active:command.append("--active")
    completed=subprocess.run(command,cwd=root,capture_output=True,text=True,timeout=12)
    assert completed.returncode == 0, completed.stderr
    result=json.loads((output/"result.json").read_text())
    assert result["owner_exit_code"] == -signal.SIGKILL
    assert result["after_owner_death"]["timer"] in (None,"Z")
    assert result["after_owner_death"]["worker"] not in ("T","t")


def test_fixed_substep_trace_never_changes_observation_or_unboundedly_allocates():
    runtime,_ = rig()
    trace = SubstepTrace(runtime,2)
    trace.enabled = True
    result = runtime.plant.step(np.zeros(14))
    assert result.revision == 1
    runtime.plant.step(np.zeros(14)); runtime.plant.step(np.zeros(14))
    assert trace.count == 2 and trace.drops == 1 and runtime.plant.revision == 3
    np.testing.assert_array_equal(trace.measured[0,1],result.arm_velocity)
    np.testing.assert_array_equal(trace.reference[0,0],np.zeros(14))


def oracle_fixture():
    n=500; time_ns=1_000_000_000+np.arange(n,dtype=np.int64)*2_000_000
    trace=SimpleNamespace(count=n,drops=0,times=np.stack((time_ns,time_ns),axis=1),
        authority=np.zeros((n,2,5),dtype=np.int64), measured=np.zeros((n,5,14)),reference=np.zeros((n,3,14)))
    trace.authority[:,:,0]=1
    trace.authority[:,:,2]=time_ns[:,None]-10_000_000
    trace.authority[:,:,4]=np.arange(n)[:,None]
    trace.measured[:,1]=.01
    trace.measured[:,0]=np.arange(n)[:,None]*.00002
    trace.reference[:,0]=trace.measured[:,0]
    start=1_100_000_000
    rest=time_ns>=start+300_000_000
    trace.authority[rest,0,0]=0
    trace.measured[rest,1,:7]=0
    fault=SimpleNamespace(schedule=FaultSchedule("worker-stall"),arm={"moving":True},events=[],
        cleanup={"alive":False,"forced":False,"exit_code":0},receipt={"phase":"complete",
            "signal_before_ns":start-1,"signal_after_ns":start,"resume_before_ns":start+500_000_000,
            "duration_lower_bound_ns":500_000_000,"duration_upper_bound_ns":500_100_000,"released_for_close":False})
    trace.authority[(time_ns>=start+180_000_000)&~rest,0,0]=2
    return fault,trace,{"tracking_error_rad":.002,"stationary_velocity_rad_s":.002,"stationary_acceleration_rad_s2":.05,
        "joint_reserve_rad":.017,"physics_period_s":.002,"joints":[{"lower_rad":-1.,"upper_rad":1.,
            "velocity_rad_s":.15,"acceleration_rad_s2":.75,"jerk_rad_s3":6.,"effort_nm":100.} for _ in range(14)]}


def test_oracle_requires_active_fault_original_expiry_and_rest_without_resume():
    fault,trace,profile=oracle_fixture()
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert all(checks.values()), checks
    trace.authority[220,0,0]=1
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert not checks["target_no_reacceleration_while_unavailable"]
    assert not checks["no_target_pursuit_after_original_expiry"]


def test_worker_oracle_requires_current_cleanup_policy_even_for_complete_receipt():
    fault,trace,profile=oracle_fixture()
    fault.schedule=FaultSchedule("worker-death")
    before=fault.receipt["signal_before_ns"]
    fault.receipt.update(kind="worker-death",death_bound_policy=WORKER_DEATH_POLICY,
        death_bound_ns=WORKER_DEATH_BOUND_NS,death_observed_within_bound=True,
        death_observation_cancelled=False,death_pidfd_poll_invalid=False,
        death_observed_ns=before+WORKER_DEATH_BOUND_NS,death_poll_return_ns=before+WORKER_DEATH_BOUND_NS)
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert checks["worker_physical_cleanup_within_100ms"] and checks["fault_injected_while_moving"]
    del fault.receipt["death_bound_policy"]
    fault.receipt["death_observed_within_20ms"]=True
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert not checks["worker_physical_cleanup_within_100ms"] and not checks["fault_injected_while_moving"]
    assert not checks["nonvacuous_fault_coverage"]


def test_oracle_detects_stale_substep_even_when_100hz_endpoints_are_fresh():
    fault,trace,profile=oracle_fixture()
    trace.authority[121,1,2]=trace.times[121,0]-200_000_000
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert not checks["all_substep_pursuit_sources_fresh"]


def test_oracle_catches_acceleration_effort_and_jerk_spikes_between_owner_samples():
    fault,trace,profile=oracle_fixture()
    trace.measured[121,2,5]=1.
    trace.measured[121,3,9]=101.
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert not checks["all_substep_acceleration_bounded"]
    assert not checks["all_substep_joint_effort_bounded"]
    assert not checks["all_substep_jerk_bounded"]


def test_oracle_rejects_no_motion_no_trace_and_shortened_injection():
    fault,trace,profile=oracle_fixture()
    trace.measured[:60,1]=0
    fault.receipt["duration_lower_bound_ns"]-=1
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert not checks["actual_sample_moving_at_fault"]
    assert not checks["requested_stall_duration_observed"]
    trace.count=0
    checks,_=worker_fault_oracle(fault,trace,profile)
    assert not checks["nonvacuous_fault_coverage"]
