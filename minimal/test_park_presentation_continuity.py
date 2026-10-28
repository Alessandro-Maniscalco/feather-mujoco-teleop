"""Prospectively selected exact live-park viewing handoff, no motion grant."""
from dataclasses import replace
import time
import pytest
from test_runtime import rig
from test_park_health_continuity import admitted,send
from teleop_v2.actions import WireAction

POLICY="captured_global_identity_original_freshness_v1"

def setup(rig):
    rt,f,old,operation=admitted(rig)
    rt.profile.raw["park_presentation_continuity_policy"]=POLICY
    return rt,f,old,operation

def presentation(f,old,**changes):
    key=("presentation","global");f.seq[key]=f.seq.get(key,0)+1
    now=time.monotonic_ns()
    a=WireAction("presentation",f"park-presentation-{f.seq[key]}","sim","operator","global",
        old["focus:global"].stamp,f.seq[key],now,"xr",presented_frame=f.shown())
    return replace(a,**changes)

def test_selected_presentation_reuses_normal_mapping_and_keeps_exact_park(rig):
    rt,f,old,op=setup(rig);a=presentation(f,old)
    ack=send(f,a);assert ack.accepted and ack.reason=="park_presentation_continuity"
    assert rt.operations.operation is op and rt.operations.parking
    assert rt.supervisor.presentation.reference==a.presented_frame.reference
    assert rt.plant.support_enabled and not rt.supervisor.operator_enabled
    assert not any(c.grabbed for c in rt.supervisor.channels.values())
    assert rt.events[-1]["kind"]=="body_park_presentation_identity"
    assert rt.events[-1]["original_stamp"]==a.stamp
    assert rt.events[-1]["operation_deadline_ns"]==op.deadline_ns

@pytest.mark.parametrize("mutation",["unselected","calibration","grab","config","model","scene","stop","session","expired_source","future_source","expired_video","capture_unknown","stale_capture","presentation_order","focus_loss","tracking_loss","focus_restored","tracking_restored","clock_loss","health_loss","operation_replaced","operation_aborted","operation_completed","deadline","continuity"])
def test_selected_viewing_never_crosses_an_independent_fence(rig,mutation):
    from teleop_v2.domain import SourceTime
    rt,f,old,op=setup(rig);a=presentation(f,old);prior=rt.supervisor.presentation
    fields={"calibration":"calibration_revision","grab":"grab_generation","config":"config_hash","model":"model_hash","scene":"scene_revision","stop":"stop_generation","session":"session_epoch"}
    if mutation in fields:
        field=fields[mutation];value=getattr(a.stamp,field)
        if mutation=="grab":
            import json
            from teleop_v2.actions import encode_action
            raw=json.loads(encode_action(a));raw["grab_generation"]=2
            assert f.dispatch.dispatch(json.dumps(raw).encode(),time.monotonic_ns(),authenticated_participant="operator",proof=f.proof)is None
            return
        a=replace(a,stamp=replace(a.stamp,**{field:value+"wrong"if isinstance(value,str)else value+2}))
    elif mutation=="unselected":rt.profile.raw.pop("park_presentation_continuity_policy")
    elif mutation=="expired_source":
        source=time.monotonic_ns()-200_000_000
        a=replace(a,source_time_ns=source,presented_frame=replace(a.presented_frame,presented_ns=source))
    elif mutation=="future_source":a=replace(a,source_time_ns=time.monotonic_ns()+1_000_000_000)
    elif mutation=="expired_video":rt.supervisor.presentation=replace(prior,valid_until_ns=time.monotonic_ns())
    elif mutation=="capture_unknown":a=replace(a,presented_frame=replace(a.presented_frame,reference=replace(a.presented_frame.reference,frame_id=999999)))
    elif mutation=="stale_capture":
        ref=replace(a.presented_frame.reference,frame_id=99999);now=time.monotonic_ns()
        f.records[ref]=SourceTime("local-monotonic",now-500_000_000,now-500_000_000,now+1_000_000_000)
        a=replace(a,presented_frame=replace(a.presented_frame,reference=ref))
    elif mutation=="presentation_order":a=replace(a,presented_frame=replace(a.presented_frame,presented_ns=prior.presented_ns-1))
    elif mutation=="focus_loss":assert f.state("focus",False).accepted
    elif mutation=="tracking_loss":rt.supervisor.set_tracking("left",False,time.monotonic_ns())
    elif mutation=="focus_restored":
        assert f.state("focus",False).accepted;assert f.state("focus",True).accepted
    elif mutation=="tracking_restored":
        assert f.state("tracking",False,"left").accepted;assert f.state("tracking",True,"left").accepted
    elif mutation=="clock_loss":rt.supervisor.clock_valid=False
    elif mutation=="health_loss":rt.supervisor.healthy=False
    elif mutation=="operation_replaced":rt.operations.operation=replace(op)
    elif mutation=="operation_aborted":rt.operations.abort("original_abort",time.monotonic_ns())
    elif mutation=="operation_completed":rt.operations.phase="parked_disabled"
    elif mutation=="deadline":
        expired=replace(op,deadline_ns=time.monotonic_ns());rt.operations.operation=expired
        rt._park_health_origin=(expired,rt._park_health_origin[1])
    elif mutation=="continuity":rt.actions._cursors["focus:global"]=replace(rt.actions._cursors["focus:global"],edge_generation=old["focus:global"].edge_generation+2)
    ack=send(f,a);assert ack is None or not ack.accepted
    assert not rt.supervisor.operator_enabled and rt.plant.support_enabled


def test_current_identity_and_strict_original_order_remain_ordinary(rig):
    rt,f,old,op=setup(rig)
    assert f.action("presentation",presented_frame=f.shown()).reason=="presentation_applied"
    a=presentation(f,old);assert send(f,a).accepted
    changed=replace(a,action_id="different-payload",source_time_ns=a.source_time_ns+1)
    assert send(f,changed).reason=="sequence_payload_conflict"


@pytest.mark.parametrize("kind,delta,accepted",[("source",-1,True),("source",0,False),("capture",-1,True),("capture",0,False),("prior_video",-1,True),("prior_video",0,False)])
def test_exact_original_freshness_boundaries(rig,monkeypatch,kind,delta,accepted):
    from teleop_v2.domain import SourceTime
    rt,f,old,op=setup(rig);now=time.monotonic_ns();monkeypatch.setattr(time,"monotonic_ns",lambda:now)
    a=presentation(f,old)
    if kind=="source":
        source=now-(200_000_000+delta)
        # The actual wire parser requires the display assertion before its
        # action source. Keep that independent condition valid at the boundary.
        a=replace(a,source_time_ns=source,presented_frame=replace(a.presented_frame,presented_ns=source))
        rt.supervisor.presentation=replace(rt.supervisor.presentation,presented_ns=source-1)
        captured=source-1
        f.records[a.presented_frame.reference]=SourceTime("local-monotonic",captured,captured,now+1_000_000_000)
    elif kind=="capture":
        ref=replace(a.presented_frame.reference,frame_id=99999);captured=now-(500_000_000+delta)
        f.records[ref]=SourceTime("local-monotonic",captured,captured,now+1_000_000_000)
        a=replace(a,presented_frame=replace(a.presented_frame,reference=ref))
    else:rt.supervisor.presentation=replace(rt.supervisor.presentation,valid_until_ns=now-delta)
    ack=send(f,a);assert ack.accepted is accepted,(kind,delta,ack)
