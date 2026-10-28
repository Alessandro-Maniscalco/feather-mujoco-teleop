"""Owner admission/fairness boundaries, without a process timing claim."""
from dataclasses import replace
import pickle

import pytest

from teleop_v2.domain import MotionMode, SourceTime
from teleop_v2.runtime import CHANNELS, SimulationRuntime
from teleop_v2.source_history import SourceHistory, estimate_rate
from teleop_v2.history_codec import encode_history,estimate_packed
from teleop_v2.workers import _snapshot
from test_candidate_runtime import START, rig, add_right_intent


class Worker:
    def __init__(self): self.jobs = []
    def submit(self, job): self.jobs.append(pickle.loads(_snapshot(job))); return True


def rate_rig():
    runtime, intent = rig()
    runtime.motion_policy = "resolved_rate_regression_v1"
    runtime.planning_policy = "serialized_fair_v1"
    runtime._source_histories = {side:SourceHistory() for side in CHANNELS}
    runtime._history_brake_markers = {side:None for side in CHANNELS}
    runtime._planning_preferred, runtime._planning_preference_until_ns = "left", 0
    runtime.workers = {side:Worker() for side in CHANNELS}
    return runtime, intent


def fresh(runtime, intent, sequence, when):
    intent = replace(intent, sequence=sequence,
        source=SourceTime("local-monotonic", when, when, when+1_000_000_000),
        goal=replace(intent.goal, position=(.4, 0., .8+.004*(when-START)/1e9)))
    assert runtime.supervisor.submit_intent(intent, when)
    return intent


def test_global_pending_never_waits_for_blocked_worker_completion():
    runtime, _ = rate_rig()
    add_right_intent(runtime)
    runtime._schedule(START)
    assert set(runtime.pending) == {"left"}
    runtime._schedule(START+1)
    assert len(runtime.workers["left"].jobs) == 1 and not runtime.workers["right"].jobs
    runtime.tick_index = 1
    runtime._commit_due(START+10_000_000)
    assert not runtime.pending and runtime.stats["missed_activation"] == 1
    runtime._schedule(START+10_000_000)
    assert set(runtime.pending) == {"right"}
    assert runtime.workers["right"].jobs[0].deadline_ns == START+20_000_000


@pytest.mark.parametrize("unavailable", CHANNELS)
def test_refused_preferred_offer_does_not_starve_other_eligible_arm(unavailable):
    runtime, _ = rate_rig()
    add_right_intent(runtime)
    runtime._planning_preferred = unavailable
    offers = []
    class RefusingWorker:
        def submit(self, job): offers.append(job); return False
    runtime.workers[unavailable] = RefusingWorker()
    available = "right" if unavailable == "left" else "left"
    runtime._schedule(START)
    assert len(offers) == 1
    assert set(runtime.pending) == {available}
    accepted = runtime.workers[available].jobs
    assert len(accepted) == 1 and accepted[0].deadline_ns == START+10_000_000
    assert set(accepted[0].payload["references"]) == set(CHANNELS)
    assert runtime.last_submitted[unavailable] is None
    assert runtime.stats["jobs"] == 1
    runtime._schedule(START+1)
    assert len(offers) == len(accepted) == 1


def test_both_refused_offers_are_bounded_and_do_not_consume_or_rotate_slot():
    runtime, _ = rate_rig()
    add_right_intent(runtime)
    offers = []
    class RefusingWorker:
        def submit(self, job): offers.append(job.identity); return False
    runtime.workers = {side: RefusingWorker() for side in CHANNELS}
    for tick in range(20):
        runtime._schedule(START+tick*5_000_000)
        assert len(offers) == 2*(tick+1)
        assert not runtime.pending and runtime.stats["jobs"] == 0
        assert runtime._planning_preferred == "left"
        assert all(value is None for value in runtime.last_submitted.values())


def test_temporary_refusal_keeps_original_input_eligible_after_other_arm_service():
    runtime, _ = rate_rig()
    add_right_intent(runtime)
    class RecoveringWorker(Worker):
        def __init__(self): super().__init__(); self.offers = 0
        def submit(self, job):
            self.offers += 1
            return False if self.offers == 1 else super().submit(job)
    left = runtime.workers["left"] = RecoveringWorker()
    runtime._schedule(START)
    assert set(runtime.pending) == {"right"}
    runtime.tick_index = 1
    runtime._commit_due(START+10_000_000)
    runtime._schedule(START+10_000_000)
    assert set(runtime.pending) == {"left"} and left.offers == 2
    assert left.jobs[0].payload["intent"].source.original == START
    assert left.jobs[0].deadline_ns == START+20_000_000


def test_preferred_wait_is_bounded_and_does_not_block_released_arm():
    runtime, left = rate_rig()
    right = add_right_intent(runtime)
    runtime._planning_preferred = "right"
    runtime._planning_preference_until_ns = START+20_000_000
    runtime.last_submitted["right"] = (right.stamp, right.sequence)
    runtime._schedule(START+19_999_999)
    assert not runtime.pending
    runtime._schedule(START+20_000_000)
    assert set(runtime.pending) == {"left"}
    runtime.pending.clear()
    left = fresh(runtime, left, 1, START+21_000_000)
    assert runtime.supervisor.grip("right", False, "operator", "session", START+21_000_000)
    runtime._planning_preference_until_ns = START+1_000_000_000
    runtime._schedule(START+21_000_000)
    assert set(runtime.pending) == {"left"}


def test_history_collects_original_inputs_while_job_pending_without_fitting_in_owner(monkeypatch):
    runtime, intent = rate_rig()
    monkeypatch.setattr("teleop_v2.runtime.estimate_rate", lambda *_:pytest.fail("Owner ran fitting"))
    runtime._schedule(START)
    for sequence in range(1, 6):
        when = START+sequence*16_666_667
        intent = fresh(runtime, intent, sequence, when)
        runtime._schedule(when)
    snapshot = runtime._source_histories["left"].snapshot()
    assert len(snapshot) == 6 and snapshot[-1][0] == intent
    rate = estimate_rate(snapshot, intent, when)
    assert rate.admitted and rate.linear[2] == pytest.approx(.004)
    assert rate.expiry_ns == intent.source.earliest_ns+200_000_000
    assert len(runtime.workers["left"].jobs) == 1


@pytest.mark.parametrize("loss", ["stop", "release", "tracking", "expiry", "health"])
def test_authority_loss_clears_history_before_new_motion(loss):
    runtime, intent = rate_rig()
    runtime._schedule(START)
    assert runtime._source_histories["left"].snapshot()
    when = START+1
    supervisor = runtime.supervisor
    if loss == "stop": supervisor.stop("stop", "operator", "session", when)
    elif loss == "release": supervisor.grip("left", False, "operator", "session", when)
    elif loss == "tracking": supervisor.set_tracking("left", False, when)
    elif loss == "health": supervisor.set_health(when, healthy=False)
    elif loss == "expiry":
        when = START+200_000_000
        supervisor.tick(when)
    runtime._synchronize_brakes()
    runtime._schedule(when)
    assert not runtime._source_histories["left"].snapshot()
    if loss == "expiry":
        assert supervisor.channels["left"].grabbed
        renewed = fresh(runtime, intent, 1, when+1)
        runtime.pending.clear()
        runtime._schedule(when+1)
        history = runtime._source_histories["left"].snapshot()
        assert len(history) == 1 and history[0][0] == renewed
        assert estimate_rate(history, renewed, when+1).linear == (0, 0, 0)


def test_clock_proof_shortens_rate_horizon_without_changing_source_or_candidate_contract():
    runtime, intent = rate_rig()
    intent = replace(intent, source=replace(intent.source, proof_expires_ns=START+80_000_000))
    runtime.supervisor.channels["left"].latest = intent
    runtime._schedule(START)
    pending = runtime.pending["left"]
    payload = runtime.workers["left"].jobs[0].payload
    assert payload["intent"] == intent and payload["horizon_s"] == .07
    assert pending.intent.source.earliest_ns+200_000_000 == START+200_000_000
    assert pending.pursuit_horizons["left"] == .07


def test_unsafe_history_retains_exact_newest_pose_with_zero_feedforward():
    runtime, intent = rate_rig()
    intent = replace(intent, source=replace(intent.source, earliest_ns=START-2_000_001))
    runtime.supervisor.channels["left"].latest = intent
    runtime._schedule(START)
    payload = runtime.workers["left"].jobs[0].payload
    assert payload["intent"] == intent and payload["goal"] == intent.goal
    assert payload["source_history"] == encode_history(())
    rate = estimate_packed(payload["source_history"], intent, START)
    assert not rate.admitted and rate.linear == rate.angular == (0, 0, 0)


@pytest.mark.parametrize("kwargs", [{"motion_policy":"unknown"}, {"planning_policy":"unknown"}])
def test_unknown_policy_fails_before_model_or_plant_initialization(kwargs):
    with pytest.raises(ValueError, match="motion/planning policy"):
        SimulationRuntime(**kwargs)


def test_trace_counts_actual_packed_records_and_encoder_failure_clears_history():
    runtime,intent=rate_rig()
    intent=replace(intent,goal=replace(intent.goal))
    runtime.supervisor.channels["left"].latest=intent
    runtime._schedule(START)
    event=next(e for e in runtime.trace.events if e.get('kind')=='plan_submitted')
    assert event['history_samples']==1
    # A Python frozen dataclass is not a deep immutability proof. This actual
    # prior-record mutation must not enter the packed derivative history.
    intent.goal.__dict__['position']=(float('nan'),0.,0.)
    when=START+20_000_000
    newest=fresh(runtime,intent,1,when)
    runtime.pending.clear();runtime._planning_preferred='left'
    runtime._schedule(when)
    payload=runtime.workers['left'].jobs[-1].payload
    assert payload['intent']==newest and payload['goal']==newest.goal
    assert payload['source_history']==encode_history(())
    assert runtime._source_histories['left'].snapshot()==()
    assert [e for e in runtime.trace.events if e.get('kind')=='plan_submitted'][-1]['history_samples']==0
    rate=estimate_packed(payload['source_history'],newest,when)
    assert not rate.admitted and rate.linear==rate.angular==(0,0,0)
    assert rate.expiry_ns==newest.source.earliest_ns+200_000_000
