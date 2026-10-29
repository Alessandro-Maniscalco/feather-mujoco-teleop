"""Original-clock owner regressions from the 2026-10-29 review."""
import time
from types import SimpleNamespace

import pytest

from collision import CollisionResult
from demo import Fixture
from runtime import MinimalRuntime, configuration
from test_runtime import CANDIDATE, rig, target
from teleop_v2.workers import Result


def test_timely_ik_result_polled_after_compute_deadline_keeps_original_authority(rig):
    rt, f = rig
    f.acquire()
    intent = target(rt, f, 'left', .1)
    submitted = time.monotonic_ns()
    deadline = submitted + 40_000_000
    goal = rt.body.state.position[:7].copy()
    goal[0] += .02
    result = Result('late-poll', deadline, submitted + 1_000_000, deadline - 1_000_000,
        dict(accepted=True, target=goal.tolist(), configuration=rt.configuration.identity,
             model=rt.model.identity), None)
    rt.workers = {'left': SimpleNamespace(poll=lambda: result, submit=lambda job: False)}
    rt.pending['left'] = ('late-poll', intent, submitted, deadline)
    try:
        time.sleep(.045)
        now = time.monotonic_ns()
        assert now > deadline and rt.supervisor._intent_reason(intent, now) is None
        rt._arms(now)
        assert rt.stats['targets'] == 1
        assert rt.stats['ik_refusals'] == 0
        assert rt.body.mode('left') == 'pursuit'
        assert rt.body.deadline('left') == intent.source.earliest_ns + rt.latency_profile.input_ns
        assert rt.arm_intents['left'] is intent
    finally:
        rt.workers = {}


def test_clear_measured_collision_hold_allows_fresh_y_enable(rig):
    rt, f = rig
    assert rt._collision_check().accepted
    rt._collision_hold(CollisionResult(False, 'collision_coverage_expired', 'measured'), time.monotonic_ns())
    assert rt.collision_hold is not None and not rt.supervisor.operator_enabled
    for _ in range(6):
        began = time.monotonic()
        f.health(); rt.step()
        time.sleep(max(0, .04 - (time.monotonic() - began)))
    f.health()
    assert f.state('y', False).accepted
    ack = f.state('y', True)
    assert ack.accepted and ack.reason == 'enable_acknowledged', (
        ack, rt.operations.phase, rt.operations.reason, rt.at_rest(time.monotonic_ns()),
        rt.supervisor.enable_ready(time.monotonic_ns()), list(rt.events)[-5:])
    assert rt.collision_hold is None and rt.supervisor.operator_enabled and not rt.collision_recovery


def test_held_y_cannot_become_a_new_enable_when_geometry_clears(rig, monkeypatch):
    rt, f = rig
    hazard = CollisionResult(False, 'collision_threshold', 'measured', (1, 2), -.001)
    monkeypatch.setattr(rt, '_collision_check', lambda reference=None: hazard)
    rt._collision_hold(hazard, time.monotonic_ns())
    for _ in range(6):
        began = time.monotonic(); f.health(); rt.step()
        time.sleep(max(0, .04 - (time.monotonic() - began)))
    f.health(); assert f.state('y', False).accepted
    held = f.state('y', True)
    assert held.accepted and held.reason == 'y_recovery_modifier'
    assert not rt.supervisor.operator_enabled
    monkeypatch.setattr(rt, '_collision_check', lambda reference=None: CollisionResult(True, 'clear', 'measured'))
    f.health(); f.state('y', True)
    assert not rt.supervisor.operator_enabled and rt.collision_hold is not None
    assert f.state('y', False).accepted
    f.health(); ack = f.state('y', True)
    assert ack.accepted and ack.reason == 'enable_acknowledged'
    assert rt.collision_hold is None and not rt.collision_recovery


@pytest.mark.parametrize('failure', ['late_completion', 'worker_expiry', 'refused', 'malformed_target',
                                     'wrong_model', 'wrong_deadline', 'future_completion', 'expired_intent'])
def test_late_poll_never_revives_expired_or_invalid_ik_result(rig, failure):
    rt, f = rig
    f.acquire(); intent = target(rt, f, 'left', .1)
    submitted = time.monotonic_ns()
    deadline = submitted + (180_000_000 if failure == 'future_completion' else 40_000_000)
    finish = deadline if failure == 'late_completion' else (submitted + 100_000_000 if failure == 'future_completion' else submitted + 2_000_000)
    payload = dict(accepted=failure != 'refused', target=rt.body.state.position[:7].tolist(),
                   configuration=rt.configuration.identity, model=rt.model.identity)
    if failure == 'malformed_target': payload['target'] = [float('nan')] * 7
    if failure == 'wrong_model': payload['model'] = 'wrong-model'
    result = Result('invalid-result', deadline + int(failure == 'wrong_deadline'), submitted + 1_000_000,
        finish, payload, 'expired_during_work' if failure == 'worker_expiry' else None)
    rt.workers = {'left': SimpleNamespace(poll=lambda: result, submit=lambda job: False)}
    rt.pending['left'] = ('invalid-result', intent, submitted, deadline)
    try:
        time.sleep(.205 if failure == 'expired_intent' else .045)
        if failure == 'expired_intent': f.health()
        rt._arms(time.monotonic_ns())
        assert rt.stats['targets'] == 0
        assert rt.body.mode('left') != 'pursuit'
        assert rt.arm_intents['left'] is intent
    finally:
        rt.workers = {}


def test_real_collision_worker_clear_hold_reenables_only_on_fresh_y():
    from test_async_lifecycle_control import fixture_after_worker_startup, wait_ready, ingress_enable
    with MinimalRuntime(configuration(CANDIDATE), workers=True) as rt:
        f = fixture_after_worker_startup(rt)
        wait_ready(rt, f); ingress_enable(rt, f)
        old_epoch = rt.collision_monitor.epoch
        rt.collision_monitor._hold('collision_coverage_stale')
        rt._collision_hold(CollisionResult(False, 'collision_coverage_stale', 'measured'), time.monotonic_ns())
        wait_ready(rt, f)
        assert rt.collision_coverage.hold and rt.collision_coverage.result.accepted
        assert rt.collision_hold is not None and not rt.supervisor.operator_enabled
        ingress_enable(rt, f)
        assert rt.collision_hold is None and rt.collision_monitor.epoch != old_epoch
        assert not rt.collision_recovery and not rt.faults


@pytest.mark.parametrize('profile,lifetime', [('local-v1', 200_000_000), ('wan-mujoco-v1', 400_000_000)])
def test_enable_rebuilds_reference_generators_with_selected_lifetime(profile, lifetime):
    with MinimalRuntime(configuration(CANDIDATE, latency_profile_name=profile), workers=False) as rt:
        f = Fixture(rt)
        for _ in range(6):
            began = time.monotonic()
            f.health(); rt.step()
            time.sleep(max(0, .04 - (time.monotonic() - began)))
        assert rt.body.input_lifetime_ns == lifetime and rt.wheels.reference.input_lifetime_ns == lifetime
        assert f.state('y', False).accepted
        ack = f.state('y', True)
        assert ack.accepted and ack.reason == 'enable_acknowledged'
        assert rt.body.input_lifetime_ns == lifetime and rt.wheels.reference.input_lifetime_ns == lifetime
