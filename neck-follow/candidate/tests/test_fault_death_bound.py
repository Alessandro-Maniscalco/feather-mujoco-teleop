"""Elapsed deadline proof and separate late pidfd evidence, with controlled clocks."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import fault_policy as policy


def exercise(monkeypatch, timeline, *, signal_delay_ns=0, cancelled=False, parent_alive=True, progress=None,
             kind="worker-death"):
    clock=[1_000_000_000+signal_delay_ns];calls=[];published=[]
    class Poll:
        def register(self,descriptor,flags):assert (descriptor,flags)==(71,1)
        def poll(self,timeout):
            calls.append(timeout)
            if timeline:
                elapsed,events=timeline.pop(0);clock[0]+=elapsed;return events
            clock[0]+=timeout*1_000_000;return []
    monkeypatch.setattr(policy,"time",SimpleNamespace(monotonic_ns=lambda:clock[0]))
    monkeypatch.setattr(policy,"select",SimpleNamespace(poll=Poll,POLLIN=1,POLLERR=8,POLLNVAL=32))
    monkeypatch.setattr(policy,"os",SimpleNamespace(getppid=lambda:37 if (parent_alive() if callable(parent_alive) else parent_alive) else 1))
    receipt={"kind":kind,"signal_before_ns":1_000_000_000,"signal_after_ns":1_000_000_000+signal_delay_ns}
    policy._observe_owned_death(71,receipt,SimpleNamespace(put_nowait=lambda value:published.append(copy.deepcopy(value))),
        SimpleNamespace(is_set=lambda:cancelled() if callable(cancelled) else cancelled),37,progress)
    return receipt,published,calls


@pytest.mark.parametrize("elapsed",(1,20_000_001,99_999_999,100_000_000))
def test_readable_exact_owned_pidfd_within_approved_worker_bound(monkeypatch,elapsed):
    receipt,published,calls=exercise(monkeypatch,[(elapsed,[(71,1)])])
    assert receipt["death_observed_within_bound"]
    assert receipt["death_bound_policy"]==policy.WORKER_DEATH_POLICY
    assert receipt["death_bound_ns"]==100_000_000
    assert "death_observed_within_20ms" not in receipt and "death_poll20_return_ns" not in receipt
    assert receipt["death_observed_ns"]-receipt["signal_before_ns"]==elapsed
    assert "phase" not in receipt and not published and calls==[10]
    assert policy.worker_death_receipt_valid(dict(receipt,phase="complete"))
    assert not any(name.startswith("late_") for name in receipt)


@pytest.mark.parametrize("elapsed,signal_delay",((100_000_001,0),(101_000_000,0),(1_000_000,100_000_000)))
def test_late_true_poll_cannot_turn_into_completed_death(monkeypatch,elapsed,signal_delay):
    receipt,published,calls=exercise(monkeypatch,[(elapsed,[(71,1)])],signal_delay_ns=signal_delay)
    assert receipt["phase"]=="error" and not receipt["death_observed_within_bound"]
    assert receipt["error"]=="RuntimeError:owned_death_not_observed_100ms"
    assert "death_observed_ns" not in receipt
    assert receipt["late_death_observed_ns"]-receipt["signal_before_ns"]==elapsed+signal_delay
    assert receipt["late_pidfd_readable"] and len(published)==1 and calls==([0] if signal_delay else [10])
    assert "late_death_observed_ns" not in published[0]


def test_late_observation_retains_timeout_and_separate_final_progress(monkeypatch):
    progress=SimpleNamespace(get_nowait=lambda:{"identity":"job","stage":"compute_started"},_load=lambda _:4)
    receipt,published,calls=exercise(monkeypatch,[(100_000_000,[]),(10_000_000,[]),(7_000_000,[(71,1)])],progress=progress)
    assert receipt["phase"]==published[0]["phase"]=="error" and calls==[10,10,10]
    assert receipt["late_death_observed_ns"]==1_117_000_000
    assert receipt["late_progress_complete"] and receipt["late_progress_after_death"]["identity"]=="job"
    assert "progress_complete" not in receipt and "death_observed_ns" not in receipt


@pytest.mark.parametrize("version,ack",((0,0),(3,3),(4,2)))
def test_late_partial_progress_never_becomes_complete(monkeypatch,version,ack):
    progress=SimpleNamespace(get_nowait=lambda:{},_load=lambda offset:version if offset==0 else ack)
    receipt,_,_=exercise(monkeypatch,[(101_000_000,[(71,1)])],progress=progress)
    assert not receipt["late_progress_complete"] and receipt["phase"]=="error"


@pytest.mark.parametrize("events",([(71,32)],[(71,8)],[(72,1)],[(71,9)],[(71,1),(72,1)]))
def test_poll_error_or_other_descriptor_is_not_owned_death(monkeypatch,events):
    receipt,_,calls=exercise(monkeypatch,[(1_000_000,events)])
    assert not receipt["death_observed_within_bound"] and not receipt["late_pidfd_readable"]
    assert receipt["death_pidfd_poll_invalid"] and receipt["late_pidfd_poll_invalid"] and calls==[10]


def test_missing_late_exit_stops_at_absolute_diagnostic_deadline(monkeypatch):
    receipt,_,calls=exercise(monkeypatch,[(100_000_000,[])])
    assert receipt["phase"]=="error" and not receipt["late_pidfd_readable"]
    assert receipt["late_diagnostic_finished_ns"]==receipt["late_diagnostic_deadline_ns"]==2_000_000_000
    assert calls[0]==10 and all(0<=call<=10 for call in calls[1:])


@pytest.mark.parametrize("cancelled,parent_alive",((True,True),(False,False)))
def test_close_or_parent_loss_cancels_worker_wait_and_later_diagnostic(monkeypatch,cancelled,parent_alive):
    receipt,published,calls=exercise(monkeypatch,[],cancelled=cancelled,parent_alive=parent_alive)
    assert receipt["phase"]==published[0]["phase"]=="error" and calls==[]
    assert receipt["death_observation_cancelled"] and not receipt["death_observed_within_bound"]
    assert receipt["error"]=="RuntimeError:owned_death_observation_cancelled"
    assert receipt["late_diagnostic_cancelled"] and not receipt["late_pidfd_readable"]


@pytest.mark.parametrize("lost_parent",(False,True))
def test_cancellation_after_first_late_poll_preserves_failure(monkeypatch,lost_parent):
    checks=[0]
    def changed():
        checks[0]+=1
        return checks[0]>=4
    receipt,_,calls=exercise(monkeypatch,[(100_000_000,[]),(5_000_000,[])],
        cancelled=False if lost_parent else changed,parent_alive=(lambda:not changed()) if lost_parent else True)
    assert calls==[10,10] and receipt["late_diagnostic_finished_ns"]==1_105_000_000
    assert receipt["phase"]=="error" and receipt["late_diagnostic_cancelled"]


def test_late_poll_scheduler_delay_is_observed_without_upgrading_deadline(monkeypatch):
    receipt,_,calls=exercise(monkeypatch,[(100_000_000,[]),(1_100_000_000,[(71,1)])])
    assert receipt["late_pidfd_readable"] and receipt["late_diagnostic_overrun_ns"]==200_000_000
    assert receipt["late_death_observed_ns"]==2_200_000_000 and calls==[10,10]
    assert receipt["phase"]=="error" and not receipt["death_observed_within_bound"]
    assert "death_observed_ns" not in receipt


@pytest.mark.parametrize("kind,elapsed,expected",(("worker-death",1_000_000,"complete"),
    ("worker-death",100_000_000,"complete"),("worker-death",100_000_001,"error"),
    ("transport-death",20_000_000,"complete"),("transport-death",20_000_001,"error")))
def test_full_timer_preserves_elapsed_verdict_through_final_receipt(monkeypatch,kind,elapsed,expected):
    clock=[1_000_000_000];published=[];closed=[]
    class Poll:
        def register(self,descriptor,flags):assert (descriptor,flags)==(71,1)
        def poll(self,timeout):
            assert timeout==(10 if kind=="worker-death" else 20)
            clock[0]+=elapsed
            return [(71,1)]
    monkeypatch.setattr(policy,"time",SimpleNamespace(monotonic_ns=lambda:clock[0],thread_time_ns=lambda:0))
    monkeypatch.setattr(policy,"select",SimpleNamespace(poll=Poll,POLLIN=1,POLLERR=8,POLLNVAL=32))
    monkeypatch.setattr(policy,"os",SimpleNamespace(getppid=lambda:37,close=closed.append))
    monkeypatch.setattr(policy,"signal",SimpleNamespace(SIGKILL=9,SIGSTOP=19,SIGCONT=18,pidfd_send_signal=lambda *_:None))
    monkeypatch.setattr(policy,"resource",SimpleNamespace(RUSAGE_THREAD=1,getrusage=lambda _:SimpleNamespace(ru_nvcsw=0,ru_nivcsw=0)))
    monkeypatch.setattr(policy,"gc",SimpleNamespace(callbacks=[]))
    policy._timer(SimpleNamespace(detach=lambda:71),73,SimpleNamespace(get=lambda **_:dict(kind=kind)),
        SimpleNamespace(put_nowait=lambda value:published.append(copy.deepcopy(value))),SimpleNamespace(set=lambda:None),
        SimpleNamespace(is_set=lambda:False),37)
    assert all(row["phase"]==expected for row in published)
    key="death_observed_within_bound" if kind=="worker-death" else "death_observed_within_20ms"
    assert published[-1][key]==(expected=="complete")
    if kind=="worker-death":
        assert policy.worker_death_receipt_valid(published[-1])==(expected=="complete")
    else:
        assert "death_bound_policy" not in published[-1] and not policy.worker_death_receipt_valid(published[-1])
    assert closed==[71] and policy.gc.callbacks==[]


def test_worker_wait_rechecks_until_absolute_bound_without_extending_signal_budget(monkeypatch):
    receipt,_,calls=exercise(monkeypatch,[(10_000_000,[]),(10_000_000,[]),(500_000,[(71,1)])],
                             signal_delay_ns=79_000_000)
    assert calls==[10,10,1] and receipt["death_observed_ns"]==1_099_500_000
    assert receipt["death_observed_within_bound"]


@pytest.mark.parametrize("parent_loss",(False,True))
def test_worker_wait_cancellation_between_slices_never_passes(monkeypatch,parent_loss):
    checks=[0]
    def changed():
        checks[0]+=1
        return checks[0]>=2
    receipt,_,calls=exercise(monkeypatch,[(10_000_000,[])],
        cancelled=False if parent_loss else changed,parent_alive=(lambda:not changed()) if parent_loss else True)
    assert calls==[10] and receipt["death_observation_cancelled"]
    assert receipt["late_diagnostic_finished_ns"]==1_010_000_000
    assert not policy.worker_death_receipt_valid(dict(receipt,phase="complete"))


def current_receipt():
    return {"kind":"worker-death","phase":"complete","signal_before_ns":1_000_000_000,
        "signal_after_ns":1_000_000_001,"death_observed_ns":1_100_000_000,
        "death_poll_return_ns":1_100_000_000,"death_bound_ns":100_000_000,
        "death_bound_policy":policy.WORKER_DEATH_POLICY,"death_observed_within_bound":True,
        "death_observation_cancelled":False,"death_pidfd_poll_invalid":False}


@pytest.mark.parametrize("field,value",(("kind","transport-death"),("phase","error"),
    ("death_bound_policy","worker_physical_cleanup_20ms_v1"),("death_bound_ns",20_000_000),
    ("death_bound_ns",100_000_000.0),("death_observed_within_bound",1),
    ("death_observation_cancelled",True),("death_pidfd_poll_invalid",True),
    ("signal_before_ns",True),("signal_after_ns",1_100_000_001),
    ("death_observed_ns",1_100_000_001),("death_poll_return_ns",1_100_000_001)))
def test_current_oracle_binds_policy_types_chronology_and_inclusive_bound(field,value):
    receipt=current_receipt()
    assert policy.worker_death_receipt_valid(receipt)
    receipt[field]=value
    assert not policy.worker_death_receipt_valid(receipt)


def test_old_receipt_is_preserved_and_never_upgraded_to_current_policy():
    receipt={"kind":"worker-death","phase":"complete","signal_before_ns":1_000_000_000,
        "signal_after_ns":1_000_000_001,"death_observed_ns":1_020_000_000,
        "death_poll20_return_ns":1_020_000_000,"death_observed_within_20ms":True}
    before=copy.deepcopy(receipt)
    assert not policy.worker_death_receipt_valid(receipt)
    assert receipt==before
