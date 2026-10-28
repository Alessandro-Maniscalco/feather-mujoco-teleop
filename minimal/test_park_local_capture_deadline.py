"""Selected live-park bound uses an exact capture and a fresh original action."""
from dataclasses import replace
import time
import pytest
from test_runtime import rig
from test_park_health_continuity import admitted,send
from test_park_presentation_continuity import presentation
from teleop_v2.actions import WirePresentation
from teleop_v2.domain import SourceTime

POLICY="local_capture_original_action_bound_v1"

def setup(rig,monkeypatch):
    rt,f=rig
    rt.profile.raw["park_presentation_deadline_policy"]=POLICY
    rt.profile.raw["park_presentation_continuity_policy"]="captured_global_identity_original_freshness_v1"
    rt.actions=None;f.dispatch=rt.dispatcher(f.select);f.health()
    rt,f,old,op=admitted(rig)
    now=time.monotonic_ns();monkeypatch.setattr(time,"monotonic_ns",lambda:now)
    assert f.dispatch.park_presentation_handler==rt._park_presentation_frame
    a=presentation(f,old)
    a=replace(a,presented_frame=WirePresentation(a.presented_frame.reference,now,now+10_000_000))
    f.records[a.presented_frame.reference]=SourceTime("local-monotonic",now-50_000_000,now-50_000_000,now+1_000_000_000)
    return rt,f,a,op,now

def test_real_dispatcher_retains_exact_live_park_until_original_action_bound(rig,monkeypatch):
    rt,f,a,op,now=setup(rig,monkeypatch)
    assert send(f,a).accepted
    assert rt.supervisor.presentation.valid_until_ns==now+200_000_000
    assert rt.operations.operation is op and rt.operations.parking
    assert rt.supervisor._video_reason(rt.supervisor.presentation,now+199_999_999) is None
    assert rt.supervisor._video_reason(rt.supervisor.presentation,now+200_000_000)=="presentation_missing_or_expired"
    assert not rt.supervisor.operator_enabled and rt.plant.support_enabled
    assert not any(c.grabbed for c in rt.supervisor.channels.values())

@pytest.mark.parametrize("bound",["capture","action_proof","capture_proof"])
def test_each_independent_original_deadline_is_binding(rig,monkeypatch,bound):
    rt,f,a,op,now=setup(rig,monkeypatch)
    capture=f.records[a.presented_frame.reference]
    if bound=="capture":
        capture=replace(capture,earliest_ns=now-475_000_000,latest_ns=now-475_000_000)
    elif bound=="capture_proof":capture=replace(capture,proof_expires_ns=now+25_000_000)
    else:f.proof=replace(f.proof,expires_ns=now+25_000_000)
    f.records[a.presented_frame.reference]=capture
    assert send(f,a).accepted
    assert rt.supervisor.presentation.valid_until_ns==now+25_000_000

@pytest.mark.parametrize("mutation",["unknown","remote","uncertain","changed_original","capture_expired","capture_proof_expired","source_expired","source_future","wire_expired_at_source","prior_video_expired","focus_loss","tracking_loss","clock_loss","health_loss","stop","operation_replaced","operation_aborted","context","order"])
def test_selected_bound_cannot_cross_an_independent_fence(rig,monkeypatch,mutation):
    rt,f,a,op,now=setup(rig,monkeypatch);prior=rt.supervisor.presentation
    c=f.records[a.presented_frame.reference]
    if mutation=="unknown":f.records.pop(a.presented_frame.reference)
    elif mutation=="remote":f.records[a.presented_frame.reference]=replace(c,clock_epoch="another")
    elif mutation=="uncertain":f.records[a.presented_frame.reference]=replace(c,latest_ns=c.latest_ns+1)
    elif mutation=="changed_original":f.records[a.presented_frame.reference]=replace(c,original_ns=c.earliest_ns-1)
    elif mutation=="capture_expired":f.records[a.presented_frame.reference]=replace(c,earliest_ns=now-500_000_000,latest_ns=now-500_000_000)
    elif mutation=="capture_proof_expired":f.records[a.presented_frame.reference]=replace(c,proof_expires_ns=now)
    elif mutation=="source_expired":
        a=replace(a,source_time_ns=now-200_000_000,presented_frame=replace(a.presented_frame,presented_ns=now-200_000_000))
    elif mutation=="source_future":a=replace(a,source_time_ns=now+1_000_000_000)
    elif mutation=="wire_expired_at_source":a=replace(a,presented_frame=replace(a.presented_frame,valid_until_ns=now))
    elif mutation=="prior_video_expired":rt.supervisor.presentation=replace(prior,valid_until_ns=now)
    elif mutation=="focus_loss":rt.supervisor.focused=False
    elif mutation=="tracking_loss":rt.supervisor.set_tracking("left",False,now)
    elif mutation=="clock_loss":rt.supervisor.clock_valid=False
    elif mutation=="health_loss":rt.supervisor.healthy=False
    elif mutation=="stop":assert f.action("stop").accepted
    elif mutation=="operation_replaced":rt.operations.operation=replace(op)
    elif mutation=="operation_aborted":rt.operations.abort("prior_abort",now)
    elif mutation=="context":rt.supervisor.stop_generation+=1
    elif mutation=="order":a=replace(a,presented_frame=replace(a.presented_frame,presented_ns=prior.presented_ns-1))
    ack=send(f,a)
    assert ack is None or not ack.accepted
    assert not rt.supervisor.operator_enabled and rt.plant.support_enabled

def test_selected_handler_keeps_ordinary_mapping_outside_park(rig,monkeypatch):
    rt,f,a,op,now=setup(rig,monkeypatch)
    rt.operations.abort("explicit_abort",now)
    current=replace(a,stamp=replace(rt.supervisor.stamp("left"),grab_generation=0))
    assert send(f,current).accepted
    assert rt.supervisor.presentation.valid_until_ns==now+10_000_000
    assert rt.operations.phase=="supported_hold"

def test_already_valid_ordinary_coverage_is_never_shortened(rig,monkeypatch):
    rt,f,a,op,now=setup(rig,monkeypatch)
    a=replace(a,presented_frame=replace(a.presented_frame,valid_until_ns=now+400_000_000))
    assert send(f,a).accepted
    assert rt.supervisor.presentation.valid_until_ns==now+400_000_000
    assert rt.supervisor._video_reason(rt.supervisor.presentation,now+399_999_999)is None
    assert rt.supervisor._video_reason(rt.supervisor.presentation,now+400_000_000)=="presentation_missing_or_expired"
