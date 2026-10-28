"""Real geometry worker and Enable arriving inside a passive owner row."""
import time
import pytest
from runtime import MinimalRuntime,configuration
from demo import Fixture
from test_runtime import CANDIDATE
from test_async_owner import cycle


def fixture_after_worker_startup(rt):
    # One-CPU offline fixture: let cold worker imports finish before starting
    # the authenticated health stream. No startup motion authority is granted.
    end=time.monotonic()+25
    workers=[*rt.workers.values(),rt.collision_monitor.worker]
    while time.monotonic()<end and not all(w.ready.is_set()for w in workers):time.sleep(.02)
    assert all(w.ready.is_set()and w.health.value==1 for w in workers),[(w.health.value,bytes(w.initialization_error))for w in workers]
    return Fixture(rt)


def wait_ready(rt,f):
    end=time.monotonic()+25
    while time.monotonic()<end:
        cycle(rt,f)
        c=rt.collision_coverage
        if rt.collision_monitor.ready and c.result is not None and c.result.accepted and rt.at_rest(time.monotonic_ns()):
            return
    pytest.fail(str((rt.collision_coverage,rt.faults,dict(ready=rt.collision_monitor.ready,worker_health=rt.collision_monitor.worker.health.value,error=bytes(rt.collision_monitor.worker.initialization_error).decode().rstrip(chr(0)),exitcode=rt.collision_monitor.worker.process.exitcode,submitted=rt.collision_monitor.submitted,accepted=rt.collision_monitor.accepted))))


def ingress_enable(rt,f):
    f.health();assert f.state('y',False).accepted
    ack=[]
    def ingress(now):
        if not ack:
            ack.append(f.state('y',True))
    pending=[]
    def record(measured,guard,body,wheels):
        if rt.collision_coverage.awaiting_new_epoch:
            pending.append(tuple(rt.body.mode(n)for n in ('left','right','head','torso','steering'))+(rt.wheels.reference.mode,))
    rt.step(health_ingress=ingress,sink=record)
    assert ack[0].accepted and ack[0].reason=='enable_acknowledged',([(a.accepted,a.reason)for a in ack],rt.collision_coverage,rt.collision_hold)
    assert pending and all('pursuit'not in modes for modes in pending)
    assert rt.supervisor.operator_enabled,(rt.collision_hold,rt.collision_coverage)
    assert rt.collision_hold is None,(rt.collision_hold,rt.collision_coverage)
    revision=rt.supervisor.calibration_revision
    old_stamps={name:rt.actions._leases[name].stamp.calibration_revision for name in
        ('focus:global','tracking:left','tracking:right')}
    assert all(value < revision for value in old_stamps.values()),(revision,old_stamps)
    assert not any(rt.actions._fresh_state(name,True,time.monotonic_ns()) for name in old_stamps)
    pre=f.state('y',False)
    assert not pre.accepted and pre.reason=='y_authority_unavailable',(pre,revision,old_stamps)
    f.health()
    fresh_stamps={name:rt.actions._leases[name].stamp.calibration_revision for name in old_stamps}
    assert all(value==revision for value in fresh_stamps.values()),(revision,fresh_stamps)
    assert all(rt.actions._fresh_state(name,True,time.monotonic_ns()) for name in fresh_stamps),fresh_stamps
    post=f.state('y',False)
    print('REENABLE_CONTROL',dict(stale_stamps=old_stamps,calibration_revision=revision,
        pre_refresh_reason=pre.reason,fresh_stamps=fresh_stamps,post_refresh_reason=post.reason),flush=True)
    assert post.accepted,(pre,post,revision,rt.actions._leases)
    end=time.monotonic()+.2
    while rt.collision_coverage.hold and time.monotonic()<end:cycle(rt,f)
    assert not rt.collision_coverage.hold,(rt.collision_hold,rt.collision_coverage)
    assert rt.collision_coverage.sample_ns>=ack[0].ack_time_ns
    assert rt.collision_coverage.coverage_deadline_ns==rt.collision_coverage.sample_ns+120_000_000
    assert rt.supervisor.operator_enabled and not rt.faults


def test_first_enable_inside_passive_row_waits_for_fresh_epoch_without_latching():
    with MinimalRuntime(configuration(CANDIDATE),workers=True) as rt:
        f=fixture_after_worker_startup(rt);wait_ready(rt,f)
        assert not rt.plant.support_enabled
        ingress_enable(rt,f)


def test_real_worker_park_motoroff_then_ingress_reenable():
    with MinimalRuntime(configuration(CANDIDATE),workers=True) as rt:
        f=fixture_after_worker_startup(rt);wait_ready(rt,f);ingress_enable(rt,f)
        initial_epoch=rt.collision_monitor.epoch;native=rt.native;context=native.driver.ctx
        assert f.state('y',False).accepted
        f.health();ack=f.state('y',True);assert ack.accepted,ack
        end=time.monotonic()+3.3
        while time.monotonic()<end and not rt.operations.parking:
            cycle(rt,f);ack=f.state('y',True);assert ack.accepted,ack
        assert rt.operations.parking,(rt.operations.phase,rt.operations.reason,ack)
        f.state('y',False)
        end=time.monotonic()+6
        while time.monotonic()<end and rt.plant.support_enabled:cycle(rt,f)
        assert rt.operations.phase=='parked_disabled',(rt.operations.phase,rt.operations.reason,rt.collision_hold)
        assert not rt.plant.support_enabled and rt.native is native and native.driver.ctx==context and not rt.supervisor.operator_enabled
        assert not rt.plant.data.qfrc_actuator.any()
        for _ in range(2):cycle(rt,f)
        ingress_enable(rt,f)
        assert rt.collision_monitor.epoch != initial_epoch
        assert rt.plant.support_enabled and rt.native is native and native.driver.ctx==context
