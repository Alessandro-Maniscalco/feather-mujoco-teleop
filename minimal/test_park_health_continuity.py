"""Selected existing Disable health handoff in the standalone consumer."""
from dataclasses import replace
import time
import pytest
from test_runtime import rig
from teleop_v2.y_gesture import EnableDisableRequest

STREAMS=("focus:global","tracking:left","tracking:right")

def admitted(rig):
    rt,f=rig
    old={n:f.dispatch._leases[n] for n in STREAMS}
    now=time.monotonic_ns()
    req=EnableDisableRequest("disable",0,now,now,now,rt.operations.context())
    assert rt.request_operation(req,now)
    assert rt.operations.parking and not rt.supervisor.operator_enabled
    return rt,f,old,rt.operations.operation

def original_health(f,old,stream,**changes):
    kind,channel=stream.split(":")
    lease=old[stream]
    from teleop_v2.actions import WireAction
    key=(kind,channel);f.seq[key]=f.seq.get(key,0)+1
    a=WireAction(kind,f"park-health-{kind}-{channel}-{f.seq[key]}","sim","operator",channel,
        lease.stamp,f.seq[key],time.monotonic_ns(),"xr",
        pressed=True,edge_generation=lease.edge_generation,edge_source_ns=lease.edge_source_ns)
    return replace(a,stamp=lease.stamp,**changes)

def send(f,action):
    from teleop_v2.actions import encode_action
    return f.dispatch.dispatch(encode_action(action),time.monotonic_ns(),
        authenticated_participant="operator",proof=f.proof)

def test_old_health_originals_continue_only_the_admitted_park(rig):
    rt,f,old,operation=admitted(rig)
    deadline=operation.deadline_ns
    for _ in range(7):
        for stream in STREAMS:
            ack=send(f,original_health(f,old,stream))
            assert ack.accepted and ack.reason=="park_health_continuity"
        assert rt._park_eligible(time.monotonic_ns())
        assert rt.operations.check(time.monotonic_ns(),eligible=True,continuity=rt._continuity())
        assert rt.operations.operation is operation and operation.deadline_ns==deadline
    assert not rt.supervisor.operator_enabled and rt.plant.support_enabled

@pytest.mark.parametrize("mutation",["calibration","grab","config","model","scene","stop","edge","edge_time","expired_source","future_source","expired_lease","focus_removed","tracking_removed","stop_action","operation_replaced","operation_aborted","reset","loss_revision","clock","session","health"])
def test_old_health_cannot_cross_another_fence(rig,mutation):
    rt,f,old,operation=admitted(rig)
    a=original_health(f,old,"tracking:left")
    fields={"calibration":"calibration_revision","grab":"grab_generation","config":"config_hash","model":"model_hash","scene":"scene_revision","stop":"stop_generation"}
    if mutation in fields:
        name=fields[mutation];value=getattr(a.stamp,name)
        a=replace(a,stamp=replace(a.stamp,**{name:value+"wrong" if isinstance(value,str) else value+2}))
    elif mutation=="edge":a=replace(a,edge_generation=a.edge_generation+1)
    elif mutation=="edge_time":a=replace(a,edge_source_ns=a.edge_source_ns+1)
    elif mutation=="expired_source":a=replace(a,source_time_ns=time.monotonic_ns()-200_000_000)
    elif mutation=="future_source":a=replace(a,source_time_ns=time.monotonic_ns()+1_000_000_000)
    elif mutation=="expired_lease":
        rt.actions._leases["tracking:left"]=replace(rt.actions._leases["tracking:left"],
            source=replace(rt.actions._leases["tracking:left"].source,earliest_ns=time.monotonic_ns()-201_000_000))
    elif mutation in ("focus_removed","tracking_removed"):
        stream="focus:global" if mutation=="focus_removed" else "tracking:left"
        kind,channel=stream.split(":")
        assert f.state(kind,False,channel).accepted
    elif mutation=="stop_action":assert f.action("stop").accepted
    elif mutation=="operation_replaced":rt.operations.operation=replace(operation)
    elif mutation=="reset":rt.supervisor.stop_generation+=1
    elif mutation=="loss_revision":
        rt.supervisor.set_tracking("right",False,time.monotonic_ns())
    elif mutation=="clock":rt.supervisor.clock_valid=False
    elif mutation=="session":rt.supervisor.session_epoch="new-session"
    elif mutation=="health":rt.supervisor.healthy=False
    else:rt.operations.abort("test_abort",time.monotonic_ns())
    previous=rt.actions._leases["tracking:left"]
    ack=send(f,a)
    assert ack is None or not ack.accepted
    assert (rt.actions._leases.get("tracking:left") is None if mutation=="session" else rt.actions._leases["tracking:left"] is previous)
    assert not rt.supervisor.operator_enabled

def test_absent_selection_keeps_legacy_generation_rejection(rig):
    rt,f=rig
    rt.profile.raw.pop("park_health_continuity_policy")
    rt.actions=None
    f.dispatch=rt.dispatcher(f.select)
    assert f.dispatch.park_health_handler is None
    f.health()
    rt,f,old,operation=admitted(rig)
    assert send(f,original_health(f,old,"tracking:left")).reason=="action_generation"

def test_current_identity_health_remains_ordinary_and_old_presentation_is_rejected(rig):
    from teleop_v2.actions import WireAction
    rt,f,old,operation=admitted(rig)
    assert f.state("tracking",True,"left").reason=="state_applied"
    assert f.state("tracking",True,"right").reason=="state_applied"
    assert f.state("focus",True).reason=="state_applied"
    a=original_health(f,old,"focus:global")
    assert send(f,a).reason=="park_health_continuity"
    # The existing policy covers true focus/tracking only. Pixels and ordinary
    # motion retain current identity admission.
    stamp=replace(old["focus:global"].stamp,grab_generation=0)
    for kind,kwargs in (("presentation",dict(presented_frame=f.shown())),
                        ("head",dict(presented_frame=f.shown(),head_orientation=(0.,0.,0.,1.)))):
        key=(kind,"global");f.seq[key]=f.seq.get(key,0)+1
        a=WireAction(kind,f"old-{kind}","sim","operator","global",stamp,
            f.seq[key],time.monotonic_ns(),"xr",**kwargs)
        assert send(f,a).reason=="action_generation"
    assert not rt.supervisor.operator_enabled
    assert f.action("presentation",presented_frame=f.shown()).accepted
    assert rt._park_eligible(time.monotonic_ns())

def test_malformed_and_expired_original_never_replace_the_live_lease(rig):
    from teleop_v2.actions import encode_action
    rt,f,old,operation=admitted(rig)
    a=original_health(f,old,"focus:global")
    before=rt.actions._leases["focus:global"]
    assert rt.actions.dispatch(encode_action(a)[:-1],time.monotonic_ns(),
        authenticated_participant="operator",proof=f.proof) is None
    assert rt.actions._leases["focus:global"] is before
