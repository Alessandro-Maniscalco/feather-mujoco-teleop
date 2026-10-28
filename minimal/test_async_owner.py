"""Actual native owner with independent sampled geometry and original expiry."""
import os,signal,time
from pathlib import Path
import pytest
from runtime import MinimalRuntime,configuration
from demo import Fixture
from test_runtime import CANDIDATE,target

def cycle(rt,f):
    start=time.monotonic();f.health();result=rt.step();time.sleep(max(0,.04-(time.monotonic()-start)));return result

def fixture_after_worker_startup(rt):
    # One-CPU offline fixture: let cold worker imports finish before starting
    # the authenticated health stream. No startup motion authority is granted.
    end=time.monotonic()+25
    workers=[*rt.workers.values(),rt.collision_monitor.worker]
    while time.monotonic()<end and not all(w.ready.is_set()for w in workers):time.sleep(.02)
    assert all(w.ready.is_set()and w.health.value==1 for w in workers),[(w.health.value,bytes(w.initialization_error))for w in workers]
    return Fixture(rt)

@pytest.fixture
def async_owner():
    with MinimalRuntime(configuration(CANDIDATE),workers=True) as rt:
        f=fixture_after_worker_startup(rt);end=time.monotonic()+10
        while time.monotonic()<end:
            cycle(rt,f);c=rt.collision_coverage
            if rt.collision_monitor.ready and c.result is not None and c.result.accepted and rt.at_rest(time.monotonic_ns()):break
        assert rt.collision_monitor.ready and not rt.faults
        f.state('y',False);ack=f.state('y',True)
        assert ack.accepted and ack.reason=='enable_acknowledged',ack
        f.health();release=f.state('y',False);assert release.accepted,release
        end=time.monotonic()+.15
        while rt.collision_coverage.hold and time.monotonic()<end:cycle(rt,f)
        assert not rt.collision_coverage.hold,(rt.collision_coverage,rt.collision_hold)
        f.health();assert f.action('calibrate').accepted;f.health();f.acquire()
        assert not rt.collision_recovery
        for side in ('left','right'):
            intent=target(rt,f,side);rt.submitted[side]=intent.sequence
        yield rt,f

def test_native_pursuit_has_original_async_coverage_and_fresh_epoch(async_owner):
    rt,f=async_owner;cycle(rt,f)
    assert not rt.faults and rt.supervisor.operator_enabled
    assert all(rt.body.mode(s)=='pursuit'for s in('left','right'))
    gate=[e for e in rt.events if e.get('kind')=='collision_gate'][-1]
    checked=gate['monitor']['latest_checked'];assert checked is not None
    assert gate['coverage_deadline_ns']==checked['snapshot']['sample_ns']+120_000_000
    assert gate['coverage'].received_ns<=gate['original_ns']<gate['coverage_deadline_ns']
    assert gate['first_revision']<gate['final_revision'] and not gate['coverage'].hold

def test_hung_geometry_holds_both_arms_without_blocking_or_auto_rearm(async_owner):
    rt,f=async_owner;cycle(rt,f);process=rt.collision_monitor.worker.process
    os.kill(process.pid,signal.SIGSTOP)
    try:
        work=[]
        for _ in range(4):work.append(cycle(rt,f)['work_ns'])
        assert rt.collision_hold is not None and not rt.supervisor.operator_enabled
        assert rt.collision_hold.reason in('collision_coverage_stale','collision_coverage_expired')
        assert all(rt.body.mode(s)!='pursuit'for s in('left','right'))and not rt.faults
        assert max(work)<200_000_000  # functional nonblocking witness, not S02 admission
    finally:os.kill(process.pid,signal.SIGCONT)
    for _ in range(3):cycle(rt,f)
    assert rt.collision_hold is not None and not rt.supervisor.operator_enabled
    assert f.state('b',True).accepted and rt.supervisor.stop_latched
