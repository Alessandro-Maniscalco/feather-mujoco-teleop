"""A disabled preview can deliberately Enable after its initial coverage hold."""
import time
from runtime import MinimalRuntime, configuration
from test_runtime import CANDIDATE
from test_async_lifecycle_control import fixture_after_worker_startup, wait_ready, ingress_enable


def test_disabled_stale_coverage_requires_fresh_acknowledged_enable():
    with MinimalRuntime(configuration(CANDIDATE), workers=True) as rt:
        f = fixture_after_worker_startup(rt)
        rt.collision_monitor._hold('collision_snapshot_invalid_or_stale')
        wait_ready(rt, f)
        assert rt.collision_coverage.hold and rt.collision_coverage.result.accepted
        assert not rt.supervisor.operator_enabled and not rt.plant.support_enabled
        ingress_enable(rt, f)
        assert rt.supervisor.operator_enabled and rt.plant.support_enabled
        assert not rt.collision_coverage.hold
        assert rt.collision_coverage.sample_ns <= time.monotonic_ns()


def test_actual_stale_initial_observation_then_fresh_enable():
    with MinimalRuntime(configuration(CANDIDATE), workers=True) as rt:
        f = fixture_after_worker_startup(rt)
        initial = rt.last_observation
        now_ns = time.monotonic_ns()
        assert initial.sample_ns <= now_ns
        remaining_ns = max(0, initial.sample_ns + 150_000_000 - now_ns)
        time.sleep(remaining_ns / 1_000_000_000)
        before_ns = time.monotonic_ns()
        assert rt.last_observation is initial
        assert before_ns - initial.sample_ns >= 120_000_000
        print('STALE_INITIAL', dict(sample_ns=initial.sample_ns, before_step_ns=before_ns), flush=True)
        rt.step()
        assert rt.collision_coverage.hold
        assert rt.collision_coverage.reason == 'collision_snapshot_invalid_or_stale'
        wait_ready(rt, f)
        assert rt.collision_coverage.hold and rt.collision_coverage.result.accepted
        assert not rt.supervisor.operator_enabled and not rt.plant.support_enabled
        ingress_enable(rt, f)
        assert rt.supervisor.operator_enabled and rt.plant.support_enabled
        assert not rt.collision_coverage.hold
