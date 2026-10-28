"""Same-tick result repoll cannot wait, extend deadlines or bypass fences."""
from dataclasses import replace

import numpy as np
import pytest

from teleop_v2.domain import SourceTime
from teleop_v2.motion import JointState
from test_candidate_runtime import rig,due,START


def pending_result():
    r,intent=rig();due(r,intent,.15)
    p=r.pending["left"];result=p.result;p.result=None
    p.activation_ns=START+10_000_000
    result.identity=p.identity;result.deadline_ns=p.activation_ns
    result.started_ns=START+1_000_000;result.finished_ns=START+9_000_000
    class Worker:
        ready=False
        polls=0
        def poll(self):
            self.polls+=1
            if self.ready:
                self.ready=False
                return result
            return None
    worker=Worker();r.workers={"left":worker}
    return r,intent,p,result,worker


def test_result_arriving_during_existing_pre_actuation_work_can_commit_same_tick(monkeypatch):
    import teleop_v2.runtime as module
    r,_,_,_,worker=pending_result()
    clock=[START+8_000_000]
    monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
    def schedule(now):
        clock[0]=START+9_500_000
        worker.ready=True
    r._schedule=schedule
    original=r.plant.step;first=[]
    def step(reference):
        first.append(r.stats["commits"])
        original(reference);clock[0]+=1
        return r.plant.observe(clock[0])
    r.plant.step=step
    r.step()
    assert worker.polls==2 and first[0]==1
    assert r.stats["commits"]==1 and not r.stats["missed_activation"]


@pytest.mark.parametrize("late_ns",(0,1,500_000))
def test_repoll_cannot_admit_compute_finishing_at_or_after_original_deadline(late_ns):
    r,_,p,result,worker=pending_result()
    r._commit_due(START+8_000_000,final=False)
    assert r.pending["left"] is p
    result.finished_ns=p.activation_ns+late_ns
    worker.ready=True;r._poll();r._commit_due(p.activation_ns+600_000)
    assert not r.stats["commits"] and r.stats["expired_results"]==1
    assert "left" not in r.pending


def test_final_poll_never_retains_candidate_past_its_activation_tick():
    r,_,p,_,worker=pending_result()
    r._commit_due(START+8_000_000,final=False)
    assert r.pending["left"] is p
    r._poll();r._commit_due(START+9_000_000)
    assert not r.pending and r.stats["missed_activation"]==1
    worker.ready=True;r.tick_index+=1;r._poll();r._commit_due(START+18_000_000)
    assert not r.stats["commits"]
    event=next(e for e in r.trace.events if e.get("kind")=="plan_result_received")
    assert event["disposition"]=="retired_or_superseded"
    assert event["finished_ns"]==START+9_000_000


def test_first_poll_at_deadline_does_not_defer_missing_result():
    r,_,p,_,_=pending_result()
    r._commit_due(p.activation_ns,final=False)
    assert not r.pending and r.stats["missed_activation"]==1


@pytest.mark.parametrize("change",("latest","stop","other_origin"))
def test_repoll_preserves_latest_stop_and_full_other_arm_origin_fences(change):
    r,intent,_,_,worker=pending_result()
    r._commit_due(START+8_000_000,final=False)
    now=START+9_000_000
    if change=="latest":
        fresh=replace(intent,sequence=intent.sequence+1,source=SourceTime("local-monotonic",now,now,now+1_000_000_000))
        assert r.supervisor.submit_intent(fresh,now)
    elif change=="stop":
        assert r.supervisor.stop("stop","operator",r.supervisor.session_epoch,now)
    else:
        r.references["right"].state=JointState(np.full(7,.001),np.zeros(7),np.zeros(7))
    worker.ready=True;r._poll();r._commit_due(now)
    assert not r.stats["commits"] and not r.pending
