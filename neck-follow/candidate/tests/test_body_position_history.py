"""Position planning retains newest authority and raw evidence without rate fitting."""
from contextlib import nullcontext
from dataclasses import replace
from types import SimpleNamespace
from queue import Empty
import sys
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.transport import ParsedIntent,encode_intent
from teleop_v2.source_history import SourceHistory
from test_ingress_history import setup
sys.path.insert(0,str(PROJECT/'tools'))
import browser_actions


@pytest.mark.parametrize('policy',('ik_position_v1','resolved_rate_v1'))
@pytest.mark.parametrize('stale',(False,True))
def test_newest_original_admission_and_raw_wire_are_unchanged_when_fitting_is_unused(monkeypatch,policy,stale):
    r,proof,prior,event,parsed=setup()
    wire=replace(parsed[-1].wire,sequence=parsed[-1].wire.sequence+1,source_time_ns=parsed[-1].wire.source_time_ns+1_000_000)
    newest=ParsedIntent(encode_intent(wire));event=dict(event,data=newest.raw,parsed_intent=newest,original_pose_history=(*event['original_pose_history'],newest))
    r.refresh(r.now+(203_000_000 if stale else 2_000_000));before=r.s.channels['left'].last_sequence
    class Transport:
        def take_browser_clock_receipt(self):raise Empty
    owner=browser_actions.BrowserActions.__new__(browser_actions.BrowserActions)
    owner.closed=False;owner._body_owner=True;owner._clock_failed=False;owner.proof=proof;owner.rows=[]
    owner.runtime=SimpleNamespace(supervisor=r.s,configuration=SimpleNamespace(arm_control_policy=policy),history_clock_rate_bound_ppm=100,_source_histories={s:SourceHistory()for s in('left','right')})
    owner.route=SimpleNamespace(transport=Transport(),take_control_events=lambda:[])
    owner.dispatcher=SimpleNamespace(tick=lambda now:None,ingress_policy=None,
        ingress_batch=lambda clock:nullcontext())
    owner.counts=dict(intents=0,intents_admitted=0,unqualified_clock=0,invalid_history=0)
    calls=[];original=browser_actions.qualified_history
    def measured(*args,**kwargs):calls.append(True);return original(*args,**kwargs)
    monkeypatch.setattr(browser_actions,'qualified_history',measured)
    monkeypatch.setattr(browser_actions.time,'monotonic_ns',lambda:r.now)
    owner.pump([event])
    assert owner.counts['intents']==1
    assert owner.rows[-1]['raw_hex']==newest.raw.hex()
    assert owner.rows[-1]['admitted']is (not stale)
    assert owner.rows[-1]['admission_reason']==r.s.events[-1].reason
    assert owner.counts['intents_admitted']==int(not stale)
    assert len(calls)==int(not stale and policy=='resolved_rate_v1')
    if stale:assert r.s.channels['left'].last_sequence==before
    else:
        assert r.s.channels['left'].latest.source.original==wire.source_time_ns
        assert r.s.channels['left'].latest.goal.position==wire.position
        assert r.s.channels['left'].last_sequence==wire.sequence
        history=owner.runtime._source_histories['left'].snapshot()
        assert bool(history)is (policy=='resolved_rate_v1')
