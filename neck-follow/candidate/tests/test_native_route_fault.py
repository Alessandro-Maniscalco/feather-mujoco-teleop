"""Transport failure notification must not exit the executor's stepping loop."""
from types import SimpleNamespace
import multiprocessing as mp
import os
import signal
import time

import pytest

from test_native_route_revision import route
from teleop_v2.shared_slot import AtomicValue, SharedFlag


def arm_health(route):
    supervisor=route.runtime.supervisor
    supervisor.healthy=True
    calls=[]
    def external_fault(reason,now_ns,details=None):
        supervisor.healthy=False
        calls.append((now_ns,False))
    route.runtime.external_fault=external_fault
    return calls


def test_native_error_latches_health_and_allows_owner_loop_to_keep_stepping(monkeypatch):
    r=route(monkeypatch);calls=arm_health(r)
    r.next_capture_ns=10**30
    r.transport.events=[{"kind":"error","reason":"injected_native_failure"}]
    steps=0
    started=time.monotonic_ns()
    for _ in range(5):
        assert r.poll(time.monotonic_ns())==([],[])
        steps+=1  # This test proves return-to-owner, not physical braking.
    assert steps==5 and not r.runtime.supervisor.healthy
    assert len(calls)==1 and calls[0][0]>=started
    assert r.health_fault["reason"]=="injected_native_failure"
    assert len([row for row in r.rows if row["kind"]=="transport_fault"])==1


@pytest.mark.parametrize("which",["transport","renderer"])
def test_dead_owned_child_is_detected_without_error_packet_or_close(monkeypatch,which):
    r=route(monkeypatch);calls=arm_health(r)
    r.next_capture_ns=10**30
    owner=r.transport if which=="transport" else r.render
    owner.process=SimpleNamespace(exitcode=-9,pid=99999)
    owner.close=lambda:(_ for _ in ()).throw(AssertionError("blocking close on control path"))
    start=time.monotonic()
    assert r.poll(time.monotonic_ns())==([],[])
    assert time.monotonic()-start<.05
    assert r.health_fault["source"]==which and len(calls)==1


def test_fault_discards_same_batch_control_and_suppresses_future_admission(monkeypatch):
    r=route(monkeypatch);arm_health(r)
    r.next_capture_ns=10**30
    r.control_events=[{"kind":"action","data":b"queued"}]
    r.transport.events=[{"kind":"error","reason":"x"*1000},
                        {"kind":"action","participant_id":"operator","data":b"later"}]
    assert r.poll(time.monotonic_ns())==([],[])
    assert not r.take_control_events() and len(r.health_fault["reason"])<=256
    r.transport.poll=lambda:(_ for _ in ()).throw(AssertionError("faulted route still polls command transport"))
    assert r.poll(time.monotonic_ns())==([],[])


def _owned_pulse(heartbeat,stop):
    while not stop.is_set():
        heartbeat.value=time.monotonic_ns()
        time.sleep(.005)


@pytest.mark.parametrize("failure",["stopped","killed"])
def test_real_owned_transport_process_failure_never_blocks_parent(monkeypatch,failure):
    r=route(monkeypatch);arm_health(r);r.next_capture_ns=10**30
    heartbeat,stop=AtomicValue(),SharedFlag()
    process=mp.get_context("spawn").Process(target=_owned_pulse,args=(heartbeat,stop),daemon=True)
    process.start()
    r.transport.process,r.transport.heartbeat=process,heartbeat
    try:
        deadline=time.monotonic()+3
        while not heartbeat.value:
            assert time.monotonic()<deadline
            time.sleep(.005)
        if failure=="stopped":
            os.kill(process.pid,signal.SIGSTOP)
            time.sleep(.22)
        else:
            process.kill();process.join(1)
        started=time.monotonic()
        assert r.poll(time.monotonic_ns())==([],[])
        assert time.monotonic()-started<.05
        assert r.health_fault and not r.runtime.supervisor.healthy
    finally:
        stop.set()
        if process.is_alive():process.kill()
        process.join(1)
    assert not process.is_alive()
