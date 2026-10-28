"""Executor boundaries with a deterministic plant; no MuJoCo acceptance claim."""
from types import SimpleNamespace
import pickle

import numpy as np
import pytest

from teleop_v2.domain import FrameReference, Intent, PresentedFrame, SourceTime, Supervisor
from teleop_v2.mapping import Pose
from teleop_v2.model import SimulationProfile
from teleop_v2.motion import JointState, MotionGenerator, ReferenceExecutor
from teleop_v2.planner import PathCertificate
from teleop_v2.runtime import CHANNELS, SLICES, Pending, SimulationRuntime, stationary_path
from teleop_v2.workers import Job, _snapshot

START = 1_000_000_000
POSE = Pose((.4, 0., .8), (0., 0., 0., 1.))


class Plant:
    def __init__(self):
        self.revision = 0
        self.acceleration = np.zeros(14)
        self.velocity = np.zeros(14)
        self.effort = np.zeros(14)
    def observe(self, now_ns=None):
        return SimpleNamespace(sample_ns=START if now_ns is None else now_ns, revision=self.revision,
            simulation_time_s=self.revision*.002, model_identity="model", qpos=np.zeros(14),
            arm_position=np.zeros(14), arm_velocity=self.velocity.copy(), arm_acceleration=self.acceleration.copy(),
            actuator_force=np.zeros(14), arm_effort=self.effort.copy())
    def step(self, reference):
        self.revision += 1
        return self.observe()


class Sink:
    def __init__(self): self.events = []
    def record(self, event): self.events.append(event); return True


def rig(*, candidate_admission_policy="strict_latest"):
    r = SimulationRuntime.__new__(SimulationRuntime)
    r.history_clock_rate_bound_ppm = None
    r.candidate_commit_phase = 'next_cycle_v1'
    r.candidate_commit_offset_ns = 0
    from teleop_v2.owner_polynomial import load
    r._decode_owner_polynomial = load().decode
    r.controller_mode = "position_only"
    r.motion_policy, r.planning_policy = "position_target", "independent_latest"
    r.profile = SimulationProfile.load()
    r._cache_profile_limits()
    r.model = SimpleNamespace(identity="model", actuator_ids=np.arange(14))
    r.plant = Plant()
    r.references = {c: ReferenceExecutor(np.zeros(7), r.profile.for_side(c)) for c in CHANNELS}
    r._reference_paths = {}
    r.validator = SimpleNamespace(drift_valid=lambda *_: True)
    r.trace = Sink()
    r.period_ns, r.physics_dt, r.physics_steps, r.lead = 10_000_000, .002, 5, 1
    from teleop_v2.timing_policy import timing_limits
    r.timing_limits=timing_limits(r.profile.raw);r.owner_budget_ns=r.timing_limits['work_ns'];r._last_owner_start_ns=None
    r.tick_index = r.serial = r.observation_sequence = 0
    r.workers, r.pending = {}, {}
    r.last_submitted = {c: None for c in CHANNELS}
    r.certificate = None
    r.closed = False
    r.stats = dict.fromkeys(("commits", "expired_results", "rejected_results", "missed_activation", "state_drift", "jobs", "max_step_ns", "period_overruns","work_budget_overruns", "trace_failures", "guard_faults"), 0)
    r._guard_latched = set()
    r._last_physics_acceleration = None
    r._commit_preferred = "left"
    r.committed_sources = {c:None for c in CHANNELS}
    r.measured_peak = {name:0. for name in ("velocity","acceleration","jerk","effort")}
    r._last_step_start_ns = None
    r._ever_authority = False
    r._startup_timing_blocked = False
    r._timing_healthy_since_ns = None
    r._non_timing_fault = False
    r.timing_ready = r.profile_admitted = True
    r.stats.update(missed_ticks=0,max_substep_ns=0,stage_max_wall_ns={},stage_max_thread_cpu_ns={})
    r._request_wait_started = {c:None for c in CHANNELS}
    r.stats["arm_commits"] = {c:0 for c in CHANNELS}
    r.stats["max_request_wait_ns"] = {c:0 for c in CHANNELS}
    r.last_observation = None
    ref = FrameReference("capture", 1, "profile")
    source = SourceTime("local-monotonic", START, START, START+1_000_000_000)
    r.supervisor = Supervisor(robot_id="sim", config_hash="config", model_hash="model", source_clock_epoch="local-monotonic", plant_clock_epoch="local-monotonic", resolve_capture={ref:source}.get,
        candidate_admission_policy=candidate_admission_policy)
    s = r.supervisor
    assert s.connect("operator", "session", START, authenticated=True)
    for c in CHANNELS: s.set_tracking(c, True, START)
    r._observe(START)
    for c in CHANNELS: assert s.mark_rest(c, s.channels[c].observation.sequence, START, braking_reference_complete=True)
    frame = PresentedFrame(ref, START, START+1_000_000_000)
    assert s.present(frame, "operator", "session", START)
    assert s.calibrate("operator", "session", START)
    for c in CHANNELS: assert s.grip(c, False, "operator", "session", START)
    assert s.grip("left", True, "operator", "session", START)
    assert s.begin_grab("left", "grab", "operator", s.stamp("left"), POSE, s.channels["left"].observation.sequence, START, geometry_qualified=True)
    intent = Intent("left", "operator", s.stamp("left"), 0, source, POSE, frame, "sim")
    assert s.submit_intent(intent, START)
    return r, intent


def test_fresh_observation_of_unchanged_physics_does_not_cancel_grab():
    r, _ = rig()
    r._observe(START+1)
    assert r.supervisor.channels["left"].grabbed
    assert r.supervisor.channels["left"].observation.field_times[0].original == START+1


def test_external_failure_latches_across_startup_timing_recovery_and_brakes():
    r,intent=rig();due(r,intent,.15);r._commit_due(START)
    r._startup_timing_blocked=True
    r._timing_healthy_since_ns=START
    r.external_fault("native_heartbeat_expired",START,{"last_heartbeat_ns":START-200_000_000})
    assert not r.supervisor.healthy and r._non_timing_fault
    assert r.references["left"].mode!="pursuit"
    for t in (START+1,START+100_000_000,START+200_000_000):r._timing_success(t)
    assert not r.supervisor.healthy
    assert r.stats["guard_faults"]==1
    event=next(e for e in r.trace.events if e.get("reason")=="external_health")
    assert event["reference"]["left"]["mode"]=="pursuit"
    assert event["cause"]=="native_heartbeat_expired"


def test_external_failure_capture_is_bounded_and_logger_failure_cannot_stop_physics():
    r,_=rig()
    class BrokenSink:
        def fault(self,*args,**kwargs):raise OSError("unavailable")
        def record(self,*args,**kwargs):raise OSError("unavailable")
    r.trace=BrokenSink()
    for n in range(100):r.external_fault("native_failure_"+str(n),START)
    assert r.stats["guard_faults"]==1 and r._guard_latched=={"external_health"}
    before=r.plant.revision
    r.step(START+1)
    assert r.plant.revision==before+5 and not r.supervisor.healthy
    assert r.stats["trace_failures"]>=2


def test_schedule_origin_is_taken_before_tick_physics():
    r, _ = rig()
    revisions = []
    r._schedule = lambda now: revisions.append(r.plant.revision)
    r.step(START+1)
    assert revisions == [0]
    assert r.supervisor.channels["left"].grabbed


def due(r, intent, horizon=.015):
    path = MotionGenerator(r.profile.for_side("left")).propose(JointState(np.zeros(7), np.zeros(7), np.zeros(7)), np.full(7, .01)).export()
    cert = PathCertificate(True, "validated", 1, 1, .1, horizon, "model", np.zeros(14), 123)
    result = SimpleNamespace(payload={"accepted":True,"path":path,"certificate":cert}, error=None, started_ns=START-100, finished_ns=START-1)
    r.pending["left"] = Pending("job", "left", intent, 0, START, r.supervisor.coupled_revision, path.sample(0.), result, other_origin=r.references["right"].state)
    return path


def test_certificate_horizon_limits_pursuit_even_with_fresh_input():
    r, intent = rig()
    due(r, intent)
    r._commit_due(START)
    assert r.stats["commits"] == 1
    assert r.references["left"].deadline_ns == START+15_000_000


def test_worker_snapshot_supports_runtime_typed_payload_and_owns_arrays():
    r, _ = rig()
    q = np.zeros(14)
    origin = JointState(np.zeros(7), np.zeros(7), np.zeros(7))
    cert = PathCertificate(True,"validated",1,1,.1,.1,"model",q,4)
    job = Job("a", START, {"qpos":q,"goal":POSE,"origin":origin,"other_path":stationary_path(np.zeros(7)),"certificate":cert})
    frozen = _snapshot(job)
    q[:] = 10
    assert np.all(pickle.loads(frozen).payload["qpos"] == 0)


def test_moving_reference_forecast_survives_production_snapshot():
    from teleop_v2.runtime import future_path
    r, _ = rig()
    reference = r.references["right"]
    path = MotionGenerator(reference.profile).propose(reference.state, np.full(7, .01)).export()
    reference.commit(path, START+80_000_000)
    reference.advance(.01, START+10_000_000)
    forecast = future_path(reference, .01, START+10_000_000)
    frozen = _snapshot(Job("moving-other", START+20_000_000, {"other_path":forecast}))
    restored = pickle.loads(frozen).payload["other_path"]
    for t in np.linspace(0.,forecast.duration,51):
        expected,actual=forecast.sample(t),restored.sample(t)
        np.testing.assert_array_equal(actual.position,expected.position)
        np.testing.assert_array_equal(actual.velocity,expected.velocity)
        np.testing.assert_array_equal(actual.acceleration,expected.acceleration)


@pytest.mark.parametrize("value", (np.float64(float("nan")),np.float64(float("inf")),np.float64(-float("inf"))))
def test_numpy_brake_scalar_nonfinite_is_rejected(value):
    with pytest.raises(ValueError, match="worker_nonfinite_scalar"):
        _snapshot(Job("bad-brake", START, {"coefficient":value}))


@pytest.mark.parametrize("deadline_offset", (0,5_000_000,80_000_000,900_000_000))
@pytest.mark.parametrize("mode", ("pursuit","braking","hold"))
def test_origin_only_prediction_matches_full_authorized_forecast(deadline_offset,mode):
    from teleop_v2.runtime import future_path,future_state
    r,_=rig()
    reference=r.references["left"]
    path=MotionGenerator(reference.profile).propose(reference.state,np.full(7,.01)).export()
    reference.commit(path,START+deadline_offset)
    # A moving sample with nonzero velocity and acceleration exercises the
    # expiry brake, not just a stationary endpoint.
    reference.elapsed=.013
    reference.state=path.sample(.013)
    if mode=="braking":reference.brake()
    if mode=="hold":reference.path=None;reference.mode="hold";reference.state=JointState.create(reference.state.position)
    for delay in (0.,.001,.005,.01,.079,.08,.2,1.):
        expected=future_path(reference,delay,START).sample(0.)
        actual=future_state(reference,delay,START)
        for a,b in zip((actual.position,actual.velocity,actual.acceleration),(expected.position,expected.velocity,expected.acceleration)):
            np.testing.assert_allclose(a,b,atol=1e-12,rtol=0)


def test_two_arm_submission_builds_no_forecast_in_executor(monkeypatch):
    from dataclasses import replace
    import teleop_v2.runtime as module
    r,intent=rig()
    s=r.supervisor
    assert s.grip("right",True,"operator","session",START)
    assert s.begin_grab("right","right-grab","operator",s.stamp("right"),POSE,s.channels["right"].observation.sequence,START,geometry_qualified=True)
    assert s.submit_intent(replace(intent,channel="right",stamp=s.stamp("right")),START)
    calls=[]
    original=module.future_path
    def counted(reference,*args):calls.append(reference);return original(reference,*args)
    monkeypatch.setattr(module,"future_path",counted)
    class Worker:
        def submit(self,job):_snapshot(job);return True
    r.workers={c:Worker() for c in CHANNELS}
    r._schedule(START)
    assert len(r.pending)==2 and not calls


def test_numpy_scalar_subclass_with_custom_serializer_is_rejected():
    class UnsafeScalar(np.float64):
        def __reduce__(self):raise AssertionError("untrusted reducer executed")
    with pytest.raises(ValueError,match="unsupported_worker_payload"):
        _snapshot(Job("bad",START,UnsafeScalar(1.)))


@pytest.mark.parametrize("value",(True,-1,1.2,2**63))
def test_owner_cycle_start_rejects_invalid_or_future_clock(value):
    r,_=rig()
    with pytest.raises(ValueError,match="invalid_local_owner_cycle_start"):
        r.step(owner_started_ns=value)


def test_owner_prelude_overrun_brakes_before_first_physics(monkeypatch):
    import teleop_v2.runtime as module
    r,intent=rig();due(r,intent,.15);r._commit_due(START)
    now=[START+15_000_000]
    monkeypatch.setattr(module.time,"monotonic_ns",lambda:now[0])
    old=r.plant.step;states=[]
    def observed_step(reference):
        states.append((r.supervisor.healthy,r.references["left"].mode))
        old(reference);now[0]+=1
        return r.plant.observe(now[0])
    r.plant.step=observed_step
    r.step(owner_started_ns=START)
    assert states and all(not healthy and mode!="pursuit" for healthy,mode in states)
    assert r.stats["period_overruns"]==1
    assert r.stats["max_owner_ns"]>=15_000_000
    assert r.stats["max_step_ns"]<r.period_ns


def test_owner_prelude_fault_retires_due_candidate_without_clock_regression(monkeypatch):
    import teleop_v2.runtime as module
    r,intent=rig();due(r,intent,.15)
    clock=[START+11_000_000]
    def now():clock[0]+=1;return clock[0]
    monkeypatch.setattr(module.time,"monotonic_ns",now)
    def step(reference):
        r.plant.revision+=1
        return r.plant.observe(now())
    r.plant.step=step
    r.step(owner_started_ns=START)
    assert not r.stats["commits"] and not r.supervisor.healthy


@pytest.mark.parametrize("mode",("hold","pursuit","braking"))
@pytest.mark.parametrize("remaining_ns",(0,5_000_000,80_000_000,900_000_000))
def test_worker_context_reconstructs_complete_finite_forecast(mode,remaining_ns):
    from teleop_v2.runtime import context_forecast,future_path
    r,_=rig();ref=r.references["left"]
    path=MotionGenerator(ref.profile).propose(ref.state,np.full(7,.01)).export()
    ref.commit(path,START+remaining_ns);r._reference_paths["left"]=(path,_snapshot(path))
    ref.elapsed=.013;ref.state=path.sample(ref.elapsed)
    if mode=="braking":ref.brake()
    if mode=="hold":ref.mode="hold";ref.path=None;ref.state=JointState.create(ref.state.position)
    context=r._reference_context("left")
    restored=pickle.loads(_snapshot(Job("context",START+10_000_000,context))).payload
    for delay in (0.,.005,.01,.08,1.):
        expected=future_path(ref,delay,START)
        actual=context_forecast(restored,delay,START,ref.profile)
        assert actual.duration==pytest.approx(expected.duration,abs=1e-12)
        for t in np.linspace(0.,expected.duration,13):
            a,b=actual.sample(t),expected.sample(t)
            for av,bv in zip((a.position,a.velocity,a.acceleration),(b.position,b.velocity,b.acceleration)):
                np.testing.assert_allclose(av,bv,atol=1e-12,rtol=0)


def test_submission_never_samples_exports_or_predicts_even_moving_brake(monkeypatch):
    import teleop_v2.runtime as module
    r,intent=rig();due(r,intent,.15);r._commit_due(START)
    r.references["right"].state=JointState.create(np.zeros(7),np.full(7,.001))
    r.references["right"].brake()
    def forbidden(*_):raise AssertionError("forecast entered executor")
    monkeypatch.setattr(module,"future_path",forbidden)
    monkeypatch.setattr(module,"future_state",forbidden)
    monkeypatch.setattr(type(r.references["left"].path),"sample",forbidden)
    monkeypatch.setattr(type(r.references["right"].path),"export",forbidden)
    class Worker:
        def submit(self,job):_snapshot(job);return True
    r.workers={"left":Worker()}
    r._schedule(START)
    assert r.stats["jobs"]==1


def test_context_cache_mismatch_fails_closed_without_forecast_or_exception():
    r,intent=rig();due(r,intent,.15);r._commit_due(START)
    r._reference_paths.clear()
    r.workers={"left":SimpleNamespace(submit=lambda _:pytest.fail("missing context submitted"))}
    r._schedule(START)
    assert not r.supervisor.healthy and not r.pending
    assert r.references["left"].mode=="braking"


@pytest.mark.parametrize("mutation",("token","own_origin","other_origin"))
def test_context_result_cannot_change_bound_origins_or_identity(mutation):
    r,intent=rig();path=due(r,intent,.15)
    pending=r.pending["left"];pending.context_token="unique-submission"
    payload=pending.result.payload
    payload.update(context_token=pending.context_token,origin=path.sample(0.),other_origin=r.references["right"].state)
    if mutation=="token":payload["context_token"]="older-submission"
    else:payload["origin" if mutation=="own_origin" else "other_origin"]=JointState.create(np.full(7,.001))
    r._commit_due(START)
    assert not r.stats["commits"]


def context_worker_factory(profile_path):
    from teleop_v2.runtime import context_forecast
    profile=SimulationProfile.load(profile_path).for_side("left")
    def compute(payload):
        path=context_forecast(payload["reference"],payload["delay_s"],payload["submitted_ns"],profile)
        return path.sample(0.)
    return compute


def test_spawned_worker_receives_owned_context_and_original_submission_clock():
    import time
    from teleop_v2.workers import LatestWorker
    from teleop_v2.model import PROJECT
    from teleop_v2.runtime import context_forecast
    r,_=rig();ref=r.references["left"]
    path=MotionGenerator(ref.profile).propose(ref.state,np.full(7,.01)).export()
    ref.commit(path,START+5_000_000);r._reference_paths["left"]=(path,_snapshot(path))
    ref.elapsed=.013;ref.state=path.sample(.013)
    context=r._reference_context("left")
    expected=context_forecast(context,.01,START,ref.profile).sample(0.)
    worker=LatestWorker(context_worker_factory,str(PROJECT/"profiles/simulation.json"))
    try:
        assert worker.ready.wait(5)
        assert worker.submit(Job("old-clock",time.monotonic_ns()+1_000_000_000,{"reference":context,"delay_s":.01,"submitted_ns":START}))
        ref.state.position[:]=123.
        result=None;deadline=time.monotonic()+2
        while result is None and time.monotonic()<deadline:
            result=worker.poll();time.sleep(.001)
        assert result is not None and result.error is None
        np.testing.assert_array_equal(result.payload.position,expected.position)
        np.testing.assert_array_equal(result.payload.velocity,expected.velocity)
    finally:
        cleanup=worker.close()
    assert cleanup["exit_code"]==0 and not cleanup["forced"]


def test_trace_failure_does_not_throw_into_executor():
    r, _ = rig()
    class Broken:
        def record(self, event): raise OSError("disk")
    r.trace = Broken()
    r._record({"kind":"x"})
    assert r.stats["trace_failures"] == 1


def test_measured_joint_effort_guard_brakes_and_records_original_values():
    r, _ = rig()
    r.plant.effort[0] = 101
    r.step(START+1)
    assert not r.supervisor.healthy
    guards = [x for x in r.trace.events if x["kind"] == "guard"]
    assert guards and guards[0]["observed"]["effort_nm"][0] == 101

@pytest.mark.parametrize("horizon", (0., -.1, float("nan"), float("inf"), .201))
def test_invalid_certificate_horizon_cannot_authorize_pursuit(horizon):
    r, intent = rig()
    due(r, intent, horizon)
    r._commit_due(START)
    assert r.stats["commits"] == 0
    assert r.references["left"].mode == "hold"


def test_newer_intent_fences_result_even_if_older_source_is_fresh():
    from dataclasses import replace
    r, intent = rig()
    due(r, intent)
    fresh = replace(intent, sequence=1, source=SourceTime("local-monotonic", START+1, START+1, START+1_000_000_000))
    assert r.supervisor.submit_intent(fresh, START+1)
    r._commit_due(START+1)
    assert r.stats["commits"] == 0
    assert r.references["left"].mode == "hold"


def test_stop_after_planning_fences_result():
    r, intent = rig()
    due(r, intent)
    assert r.supervisor.stop("stop-1", "operator", "session", START)
    r._commit_due(START)
    assert r.stats["commits"] == 0


def test_certificate_expiry_brake_fences_pending_shared_proofs():
    r, intent = rig()
    due(r, intent, .001)
    r._commit_due(START)
    revision = r.supervisor.coupled_revision
    r.step(START)
    assert r.supervisor.coupled_revision > revision
    assert r.references["left"].mode != "pursuit"
    assert any(e.reason == "pursuit_authority_boundary" for e in r.supervisor.events)


def test_fault_capture_occurs_before_health_change_and_is_bounded():
    r, _ = rig()
    class IncidentSink(Sink):
        def __init__(self): super().__init__(); self.faults = []
        def fault(self, reason, event, **identity):
            self.faults.append((r.supervisor.healthy, reason, event, identity))
            return True
    r.trace = IncidentSink()
    r.plant.effort[0] = 101
    r.step(START+1)
    r.step(START+10_000_001)
    assert len(r.trace.faults) == 1
    before, reason, event, identity = r.trace.faults[0]
    assert before and reason == "measured_constraints"
    assert event["reference"]["left"]["mode"] == "hold"
    assert event["source"]["left"]["original_ns"] == START
    assert identity == {"epoch":"session", "material_identity":"model"}


def test_measured_jerk_uses_simulation_interval_and_preserves_raw_peak():
    r, _ = rig()
    old_step = r.plant.step
    def step(reference):
        r.plant.acceleration[0] += .02
        return old_step(reference)
    r.plant.step = step
    r.step(START+1)
    events = [e for e in r.trace.events if e["kind"] == "guard"]
    assert "jerk" in events[0]["failures"]
    assert events[0]["observed"]["jerk_rad_s3"][0] == pytest.approx(10.)
    assert not r.supervisor.healthy


def test_activation_prediction_matches_exact_number_of_physics_steps():
    r, intent = rig()
    path = due(r, intent, .15)
    r._commit_due(START)
    class Worker:
        def __init__(self): self.jobs = []
        def submit(self, job): self.jobs.append(job); return True
    worker = Worker()
    r.workers = {"left":worker}
    r._schedule(START)
    from teleop_v2.runtime import context_forecast
    payload=worker.jobs[0].payload
    predicted=context_forecast(payload["references"]["left"],payload["delay_s"],payload["submitted_ns"],r.references["left"].profile).sample(0.)
    for n in range(5): r.references["left"].advance(.002, START+(n+1)*2_000_000)
    actual = r.references["left"].state
    for a, b in ((predicted.position,actual.position),(predicted.velocity,actual.velocity),(predicted.acceleration,actual.acceleration)):
        np.testing.assert_allclose(a, b, atol=1e-12, rtol=0)


def test_impostor_dataclass_with_allowed_name_is_not_serializable():
    from dataclasses import make_dataclass
    Impostor = make_dataclass("Pose", [("value",object)])
    Impostor.__module__ = "teleop_v2.mapping"
    with pytest.raises(ValueError, match="unsupported_worker_payload"):
        _snapshot(Job("a", START, Impostor(object())))


def test_shorter_ordinary_shared_proof_cannot_leave_other_arm_longer_authority():
    r, intent = rig()
    other = MotionGenerator(r.profile.for_side("right")).propose(JointState(np.zeros(7),np.zeros(7),np.zeros(7)),np.full(7,.01)).export()
    r.references["right"].commit(other, START+150_000_000)
    due(r, intent, .015)
    r._commit_due(START)
    assert r.references["right"].deadline_ns <= START+15_000_000


def test_scheduled_geometric_horizon_never_extends_own_pursuit():
    from dataclasses import replace
    r, intent = rig()
    due(r, intent, .5)
    pending = r.pending["left"]
    pending.result.payload["certificate"] = replace(pending.result.payload["certificate"], proof_kind="scheduled")
    pending.pursuit_horizons = {"left":.02, "right":.15}
    r._commit_due(START)
    assert r.stats["commits"] == 1
    assert r.references["left"].deadline_ns == START+20_000_000


def test_complete_scheduled_proof_preserves_other_arm_later_authority():
    from dataclasses import replace
    r, intent = rig()
    other = MotionGenerator(r.profile.for_side("right")).propose(JointState(np.zeros(7),np.zeros(7),np.zeros(7)),np.full(7,.01)).export()
    r.references["right"].commit(other, START+150_000_000)
    due(r, intent, .5)
    pending = r.pending["left"]
    pending.result.payload["certificate"] = replace(pending.result.payload["certificate"], proof_kind="scheduled")
    pending.pursuit_horizons = {"left":.02, "right":.15}
    r._commit_due(START)
    assert r.references["left"].deadline_ns == START+20_000_000
    assert r.references["right"].deadline_ns == START+150_000_000


def test_scheduled_proof_without_original_pursuit_bounds_cannot_commit():
    from dataclasses import replace
    r, intent = rig()
    due(r, intent, .5)
    pending = r.pending["left"]
    pending.result.payload["certificate"] = replace(pending.result.payload["certificate"], proof_kind="scheduled")
    r._commit_due(START)
    assert r.stats["commits"] == 0


def test_tracking_guard_is_checked_after_each_physics_step():
    r, intent = rig()
    due(r, intent)
    r._commit_due(START)
    r.validator.drift_valid = lambda *_: r.plant.revision < 1
    r.step(START)
    events = [e for e in r.trace.events if e["kind"] == "guard"]
    assert events[0]["now_ns"] == START+2_000_000
    assert r.stats["guard_faults"] == 1
    assert r.references["left"].mode != "pursuit"


def test_new_acceleration_retracts_previously_latched_stationarity():
    r, _ = rig()
    assert r.supervisor.channels["right"].stationary
    r.plant.acceleration[7] = .06  # Below maximum .75; above stationary .05.
    r._observe(START+1)
    assert not r.supervisor.channels["right"].stationary


def add_right_intent(r):
    s = r.supervisor
    assert s.grip("right", True, "operator", "session", START)
    assert s.begin_grab("right", "grab-right", "operator", s.stamp("right"), POSE, s.channels["right"].observation.sequence, START, geometry_qualified=True)
    left = s.channels["left"].latest
    right = Intent("right", "operator", s.stamp("right"), 0, left.source, POSE, left.presented_frame, "sim")
    assert s.submit_intent(right, START)
    return right


def paired_results(r, left, right):
    from dataclasses import replace
    due(r, left, .15)
    p = r.pending["left"]
    r.pending["right"] = replace(p, identity="right-job", channel="right", intent=right)


def test_two_ready_arms_alternate_success_without_tick_parity_assumption():
    r, left = rig()
    right = add_right_intent(r)
    winners = []
    for _ in range(4):
        paired_results(r, left, right)
        r._commit_due(START)
        winners.append([e for e in r.trace.events if e["kind"] == "commit"][-1]["channel"])
    assert winners == ["left", "right", "left", "right"]
    assert r.stats["arm_commits"] == {"left":2, "right":2}


def test_commit_preference_does_not_rotate_after_rejection():
    r, intent = rig()
    due(r, intent, .0)
    r._commit_due(START)
    assert r._commit_preferred == "left"
    assert r.stats["arm_commits"] == {"left":0, "right":0}


def test_preferred_idle_arm_does_not_block_only_ready_arm():
    r, intent = rig()
    r._commit_preferred = "right"
    due(r, intent)
    r._commit_due(START)
    assert r.stats["arm_commits"] == {"left":1, "right":0}


def test_wait_measurement_accumulates_across_latest_input_updates():
    from dataclasses import replace
    r, intent = rig()
    r._track_request_wait(START)
    fresh = replace(intent, sequence=1, source=SourceTime("local-monotonic",START+1,START+1,START+1_000_000_000))
    assert r.supervisor.submit_intent(fresh, START+1)
    r._track_request_wait(START+5_000_000)
    assert r.stats["max_request_wait_ns"]["left"] == 5_000_000


def test_other_arm_origin_change_without_own_motion_rejects_shared_candidate():
    r, intent = rig()
    due(r, intent)
    r.references["right"].state = JointState(np.full(7,.001),np.zeros(7),np.zeros(7))
    r._commit_due(START)
    assert r.stats["commits"] == 0


def test_committed_source_is_not_renewed_by_newer_latest_intent():
    from dataclasses import replace
    r, intent = rig()
    due(r, intent, .015)
    r._commit_due(START)
    fresh = replace(intent, sequence=1, source=SourceTime("local-monotonic",START+1,START+1,START+1_000_000_000))
    assert r.supervisor.submit_intent(fresh,START+1)
    assert r.committed_sources["left"] == intent.source
    assert r.references["left"].deadline_ns != r.committed_sources["left"].earliest_ns+200_000_000


def test_missed_tick_with_authority_latches_timing_failure():
    r, _ = rig()
    r.step(START)
    r.step(START+20_000_000)
    assert r.stats["missed_ticks"] == 1
    assert not r.supervisor.healthy and not r.timing_ready
    assert not r._startup_timing_blocked


def test_disarmed_startup_overrun_needs_fresh_100ms_timing_window():
    r, _ = rig()
    for c in r.supervisor.channels.values():
        c.grabbed = c.grip_pressed = False
        c.latest = None
    r._timing_fault("executor_overrun",START,{"elapsed_ns":11_000_000})
    assert not r.supervisor.healthy and r._startup_timing_blocked
    r._timing_success(START+1)
    r._timing_success(START+100_000_000)
    assert not r.supervisor.healthy
    r._timing_success(START+100_000_001)
    assert r.supervisor.healthy and r.timing_ready


def test_numerical_failure_cannot_be_cleared_by_startup_timing_recovery():
    r, _ = rig()
    for c in r.supervisor.channels.values():
        c.grabbed = False; c.latest = None
    r._timing_fault("executor_overrun",START,{})
    r._non_timing_fault = True
    r._timing_success(START+1)
    r._timing_success(START+200_000_000)
    assert not r.supervisor.healthy


def test_midcycle_delay_is_detected_before_next_physics_actuation(monkeypatch):
    import teleop_v2.runtime as module
    r, intent = rig()
    due(r,intent,.15)
    r._commit_due(START)
    class Clock:
        value = START
        def now(self):
            self.value += 1000
            return self.value
    clock = Clock()
    monkeypatch.setattr(module.time,"monotonic_ns",clock.now)
    def stalled_poll(): clock.value += 11_000_000
    r._poll = stalled_poll
    seen_modes = []
    def step(reference):
        seen_modes.append(r.references["left"].mode)
        r.plant.revision += 1
        return r.plant.observe(clock.now())
    r.plant.step = step
    r.step()
    assert seen_modes[0] != "pursuit"
    assert not r.supervisor.healthy
    assert r.stats["period_overruns"] == 1
    assert r.stats["stage_max_wall_ns"]["worker_poll"] >= 11_000_000
    assert r.stats["stage_max_thread_cpu_ns"]["worker_poll"] < 11_000_000
    assert any(e["kind"] == "guard" and e["reason"] == "executor_overrun" for e in r.trace.events)


def test_cached_profile_limits_are_exact_and_read_only():
    r, _ = rig()
    for name,field in (("velocity","velocity_rad_s"),("acceleration","acceleration_rad_s2"),("jerk","jerk_rad_s3"),("joint_effort","effort_nm")):
        np.testing.assert_array_equal(r._limits[name],r.profile.values(field))
        assert not r._limits[name].flags.writeable
    np.testing.assert_array_equal(r._lower,r.profile.lower)
    np.testing.assert_array_equal(r._upper,r.profile.upper)


def test_fast_origin_predicate_matches_finite_absolute_tolerance():
    from teleop_v2.runtime import same_state
    rng = np.random.default_rng(71)
    for _ in range(100):
        a = rng.normal(size=(3,7))
        b = a+rng.uniform(-1.2e-9,1.2e-9,size=(3,7))
        expected = all(np.allclose(x,y,atol=1e-9,rtol=0) for x,y in zip(a,b))
        assert same_state(JointState(*a),JointState(*b)) == expected
    bad = JointState(np.full(7,np.nan),np.zeros(7),np.zeros(7))
    assert not same_state(bad,bad)
