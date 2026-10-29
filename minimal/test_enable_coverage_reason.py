"""A rejected fresh Enable keeps its collision-coverage diagnosis."""
from dataclasses import asdict
from types import SimpleNamespace
import time

from collision import CollisionResult
from collision_monitor import CollisionMonitor
from test_runtime import rig
from teleop_v2.workers import Result


class Worker:
    def __init__(self):
        self.ready = SimpleNamespace(is_set=lambda: True)
        self.health = SimpleNamespace(value=1)
        self.process = SimpleNamespace(is_alive=lambda: True)
        self.output_drops = SimpleNamespace(value=0)
        self.jobs = []
        self.results = []

    def submit(self, job):
        self.jobs.append(job)
        return True

    def poll(self):
        return self.results.pop(0) if self.results else None

    def close(self, timeout_s=.2):
        return dict(exit_code=0, forced=False)


def clear_result(monitor, worker, rt, revision):
    now = time.monotonic_ns()
    assert monitor.submit(rt.last_observation.qpos, sample_ns=now, revision=revision,
                          simulation_s=revision * .04, now_ns=now)
    job = worker.jobs[-1]
    value = dict(snapshot=job.payload['snapshot'], model_identity=monitor.model_identity,
                 configuration_identity=monitor.configuration_identity,
                 result=asdict(CollisionResult(True, 'clear', 'measured',
                                                margin_m=.01, elapsed_ns=1, queries=1)))
    worker.results.append(Result(job.identity, job.deadline_ns, now, now, value, None))
    coverage = monitor.poll()
    assert coverage.result.accepted and coverage.sample_ns == now
    return coverage


def test_prior_collision_hold_reports_one_failed_enable_then_fresh_rearm(rig):
    rt, f = rig
    hold = CollisionResult(False, 'collision_submit_unavailable', 'measured')
    rt._collision_hold(hold, time.monotonic_ns())
    for _ in range(6):
        began = time.monotonic(); f.health(); rt.step()
        time.sleep(max(0, .04 - (time.monotonic() - began)))
    assert rt.at_rest(time.monotonic_ns()) and rt.plant.support_enabled
    f.health(); assert f.state('y', False).accepted
    worker = Worker()
    monitor = CollisionMonitor(rt.configuration, rt.model.identity,
                               len(rt.last_observation.qpos), worker=worker)
    rt.collision_monitor = monitor
    clear_result(monitor, worker, rt, 1)
    monitor._hold('collision_submit_unavailable')
    assert monitor.coverage().result.accepted and monitor.coverage().hold
    old_epoch = monitor.epoch
    prior_native, prior_ctx = rt.native, rt.native.driver.ctx
    ack = f.state('y', True)
    assert not ack.accepted and ack.reason == 'enable_rejected'
    assert rt.collision_hold is hold and rt.operations.phase == 'supported_hold'
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert rt.plant.support_enabled and rt.native is prior_native and rt.native.driver.ctx == prior_ctx
    assert monitor.epoch == old_epoch and rt._pending_transaction is None
    assert rt.operations.reason == 'collision_enable_coverage_lost'
    failed = [e for e in rt.events if e.get('kind') == 'operation_rejected' and
              e.get('operation') == 'enable' and e.get('reason') == 'collision_enable_coverage_lost']
    assert len(failed) == 1
    # Polling the retained Hold is not another failed operation.
    for _ in range(3): rt._poll_collision()
    assert len([e for e in rt.events if e.get('kind') == 'operation_rejected' and
                e.get('reason') == 'collision_enable_coverage_lost']) == 1
    assert not rt.supervisor.operator_enabled and rt.collision_hold is hold
    # A second deliberate Y edge without newer coverage is a second failure.
    f.health(); assert f.state('y', False).accepted
    again = f.state('y', True)
    assert not again.accepted and again.reason == 'enable_rejected'
    assert rt.collision_hold is hold and monitor.epoch == old_epoch
    assert len([e for e in rt.events if e.get('kind') == 'operation_rejected' and
                e.get('reason') == 'collision_enable_coverage_lost']) == 2
    # A genuinely newer accepted clear result and a new Y edge are required.
    clear_result(monitor, worker, rt, 2)
    f.health(); assert f.state('y', False).accepted
    ack = f.state('y', True)
    assert ack.accepted and ack.reason == 'enable_acknowledged'
    assert rt.supervisor.operator_enabled and rt.collision_hold is None
    assert monitor.epoch != old_epoch and monitor.coverage().awaiting_new_epoch
    assert not rt.collision_recovery and rt.plant.support_enabled and rt.native is prior_native
    assert not rt.faults


def test_failed_initial_enable_records_one_operation_and_one_new_collision_hold():
    from runtime import MinimalRuntime, configuration
    from transaction_test_support import CANDIDATE, initial
    with MinimalRuntime(configuration(CANDIDATE), workers=False) as rt:
        f = initial(rt)
        assert rt.collision_hold is None and not rt.plant.support_enabled
        worker = Worker()
        monitor = CollisionMonitor(rt.configuration, rt.model.identity,
                                   len(rt.last_observation.qpos), worker=worker)
        rt.collision_monitor = monitor
        clear_result(monitor, worker, rt, 1)
        monitor._hold('collision_submit_unavailable')
        ack = f.state('y', True)
        assert not ack.accepted and ack.reason == 'enable_rejected'
        assert rt.collision_hold.reason == 'collision_enable_coverage_lost'
        assert rt.operations.reason == 'collision_enable_coverage_lost'
        assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
        assert rt.plant.support_enabled and rt.native is not None and rt._pending_transaction is None
        matching = [e for e in rt.events if e.get('reason') == 'collision_enable_coverage_lost']
        assert [e['kind'] for e in matching] == ['collision_hold', 'operation_rejected']
        assert matching[1]['operation'] == 'enable'
