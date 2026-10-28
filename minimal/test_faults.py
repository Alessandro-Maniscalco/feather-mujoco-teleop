"""Current minimal expiry, identity, fault isolation and bounded recovery checks."""
from dataclasses import replace, asdict
from types import SimpleNamespace
import copy, time, os
import numpy as np
import pytest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from fault_probes import enabled_probe, read_expiry_intervals, read_brake_intervals
from teleop_v2.domain import SourceTime
from teleop_v2.y_gesture import EnableDisableRequest

@pytest.fixture
def probe(request):
    with enabled_probe() as p:
        try:yield p
        finally:
            import hashlib
            identity=hashlib.sha256(request.node.nodeid.encode()).hexdigest()[:16]
            base=Path(os.environ.get("TELEOP_FAULT_EVIDENCE_DIR",str(Path(__file__).resolve().parent.parent/"output"/("cases-"+str(os.getpid())))))
            p.save(base/identity)

def test_new_pixels_and_health_never_renew_original_arm_input(probe):
    p=probe;rt=p.rt;intent=p.target();deadline=rt.body.deadline("left")
    for _ in range(20):p.cycle()
    assert rt.body.deadline("left")==deadline
    assert rt.arm_intents["left"].source is intent.source
    assert rt.body.mode("left")=="hold" and rt.plant.support_enabled
    assert rt.supervisor.channels["left"].grabbed
    result=read_expiry_intervals(p.intervals,expiry_ns=deadline)
    assert result["pursuit_intervals"]>0 and not rt.faults
    assert rt.at_rest(time.monotonic_ns())

@pytest.mark.parametrize("bad",["replay","future","stale","regress","torn","skew"])
def test_invalid_feedback_fences_one_arm_and_preserves_peer(probe,bad):
    p=probe;rt=p.rt;p.target("left");p.target("right")
    old=rt.supervisor.channels["left"].observation;now=time.monotonic_ns()
    source=SourceTime("local-monotonic",now,now,now+1_000_000_000)
    fields=(source,)*3;seq=old.sequence+1
    if bad=="replay":seq=old.sequence
    elif bad=="future":fields=(SourceTime("local-monotonic",now+1_000_000,now+1_000_000,now+1_000_000_000),)*3
    elif bad=="stale":fields=(SourceTime("local-monotonic",now-251_000_000,now-251_000_000,now+1_000_000_000),)*3
    elif bad=="regress":fields=old.field_times
    elif bad=="torn":fields=(source,replace(source,clock_epoch="wrong-plant-clock"),source)
    elif bad=="skew":fields=(source,SourceTime("local-monotonic",now-20_000_000,now-20_000_000,now+1_000_000_000),source)
    assert not rt.supervisor.observe(replace(old,sequence=seq,field_times=fields),now)
    rt._fence(time.monotonic_ns())
    assert not rt.supervisor.channels["left"].grabbed and rt.body.mode("left")!="pursuit"
    assert rt.supervisor.channels["right"].grabbed and rt.body.mode("right")=="pursuit"
    assert rt.plant.support_enabled

@pytest.mark.parametrize("channel",["left","right"])
def test_tracking_loss_requires_new_acquisition_without_harming_peer(probe,channel):
    p=probe;rt=p.rt;peer="right" if channel=="left" else "left"
    old=p.target(channel);p.target(peer)
    assert p.fixture.state("tracking",False,channel).accepted
    rt._fence(time.monotonic_ns())
    assert not rt.supervisor.channels[channel].grabbed and rt.body.mode(channel)!="pursuit"
    assert rt.supervisor.channels[peer].grabbed and rt.body.mode(peer)=="pursuit"
    assert p.fixture.state("tracking",True,channel).accepted
    assert not rt.supervisor.submit_intent(old,time.monotonic_ns())
    assert not rt.supervisor.channels[channel].grabbed

@pytest.mark.parametrize("fault",["focus","clock","disconnect","external"])
def test_shared_loss_revokes_targets_and_cannot_auto_rearm(probe,fault):
    p=probe;rt=p.rt;old=p.target();p.target("right");now=time.monotonic_ns()
    if fault=="focus":rt.supervisor.set_health(now,focused=False)
    elif fault=="clock":rt.supervisor.set_health(now,clock_valid=False)
    elif fault=="disconnect":assert rt.supervisor.disconnect(rt.supervisor.session_epoch,now)
    else:rt.external_fault("injected-service-death",now)
    rt._fence(time.monotonic_ns())
    assert all(rt.body.mode(n)!="pursuit" for n in rt.sources)
    assert all(not c.grabbed for c in rt.supervisor.channels.values())
    assert rt.plant.support_enabled and not rt.supervisor.submit_intent(old,time.monotonic_ns())
    if fault!="disconnect":
        rt.supervisor.set_health(time.monotonic_ns(),focused=True,clock_valid=True,healthy=True)
        rt._fence(time.monotonic_ns())
        assert all(not c.grabbed for c in rt.supervisor.channels.values())
        assert all(rt.body.mode(n)!="pursuit" for n in rt.sources)

@pytest.mark.parametrize("fault",["stop","tracking","focus","disconnect","deadline"])
def test_finite_park_abort_preserves_original_deadline_support_and_no_resume(probe,fault):
    p=probe;rt=p.rt;f=p.fixture;now=time.monotonic_ns()
    req=EnableDisableRequest("disable",0,now,now,now,rt.operations.context())
    assert rt.request_operation(req,now);deadline=rt.operations.operation.deadline_ns
    if fault=="stop":assert f.state("b",True).accepted
    elif fault=="tracking":assert f.state("tracking",False,"left").accepted
    elif fault=="focus":rt.supervisor.set_health(time.monotonic_ns(),focused=False)
    elif fault=="disconnect":assert rt.supervisor.disconnect(rt.supervisor.session_epoch,time.monotonic_ns())
    else:rt._fence(time.monotonic_ns(),deadline)
    rt._fence(time.monotonic_ns())
    assert not rt.operations.parking and rt.operations.phase=="supported_hold"
    assert rt.operations.operation.deadline_ns==deadline and rt.plant.support_enabled
    rt.supervisor.set_health(time.monotonic_ns(),focused=True,clock_valid=True,healthy=True)
    rt._fence(time.monotonic_ns())
    assert not rt.operations.parking and not rt.supervisor.operator_enabled

@pytest.mark.parametrize("failure",["late","error","refused","configuration","model","identity"])
def test_ik_failure_does_not_replace_reference_or_renew_deadline(probe,failure):
    p=probe;rt=p.rt;intent=p.target();before=rt.stats["replacements"];deadline=rt.body.deadline("left")
    result=p.result(intent)
    if failure=="late":rt.pending["left"]=(result.identity,intent,time.monotonic_ns()-50_000_000,time.monotonic_ns()-1)
    elif failure=="error":result=replace(result,error="injected failure")
    elif failure=="refused":result=replace(result,payload={**result.payload,"accepted":False})
    elif failure in ("configuration","model"):result=replace(result,payload={**result.payload,failure:"mismatch"})
    else:result=replace(result,identity="unrelated-result")
    p.fixture.command_rows.append(dict(kind="injected_ik_result",result=asdict(result),
        pending_identity=rt.pending["left"][0],pending_deadline_ns=rt.pending["left"][3]))
    rt.workers={"left":SimpleNamespace(poll=lambda:result,submit=lambda job:False)}
    rt._arms(time.monotonic_ns());rt.workers={}
    assert rt.stats["replacements"]==before and rt.body.deadline("left")==deadline
    assert rt.arm_intents["left"] is intent

@pytest.mark.parametrize("target",[None,[float("nan")]*7,[1e9]*7,"missing"])
def test_malformed_ik_target_is_contained_and_brakes_locally(probe,target):
    p=probe;rt=p.rt;intent=p.target();p.target("right");result=p.result(intent)
    payload=dict(result.payload)
    if target=="missing":payload.pop("target")
    else:payload["target"]=target
    result=replace(result,payload=payload)
    p.fixture.command_rows.append(dict(kind="injected_ik_result",result=asdict(result),
        pending_identity=rt.pending["left"][0],pending_deadline_ns=rt.pending["left"][3]))
    rt.workers={"left":SimpleNamespace(poll=lambda:result,submit=lambda job:False)}
    error=None
    try:rt._arms(time.monotonic_ns())
    except Exception as caught:error=repr(caught)
    finally:rt.workers={}
    assert error is None,("uncontained invalid worker target",error)
    assert rt.body.mode("left")!="pursuit"
    assert rt.body.mode("right")=="pursuit" and rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert all(c.grabbed for c in rt.supervisor.channels.values())
    assert "left" not in rt.pending and rt.stats["ik_refusals"]>=1
    assert any(e.get("kind")=="ik_refusal" and e.get("side")=="left" for e in rt.events)

def test_worker_poll_failure_is_contained_without_blocking_local_brake(probe):
    p=probe;rt=p.rt;p.target();p.target("right")
    p.fixture.command_rows.append(dict(kind="injected_poll_failure",error="ValueError:injected invalid result envelope"))
    def failed():raise ValueError("injected invalid result envelope")
    rt.workers={"left":SimpleNamespace(poll=failed,submit=lambda job:False)}
    error=None
    try:rt.step()
    except Exception as caught:error=repr(caught)
    finally:rt.workers={}
    assert error is None,("uncontained worker result decoding failure",error)
    assert rt.body.mode("left")!="pursuit" and rt.plant.support_enabled
    assert rt.body.mode("right")=="pursuit" and rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert all(c.grabbed for c in rt.supervisor.channels.values())
    assert any(e.get("kind")=="ik_refusal" and e.get("side")=="left" for e in rt.events)

def test_expiry_reader_rejects_stale_and_missing_originals(probe):
    p=probe;p.target();p.cycle()
    read_expiry_intervals(p.intervals)
    rows=copy.deepcopy(p.intervals);index=next(i for i,r in enumerate(rows) if r["authority"]["left"]["mode"]=="pursuit")
    rows[index]["before_ns"]=rows[index]["authority"]["left"]["deadline_ns"]
    with pytest.raises(ValueError,match="pursuit_crosses"):read_expiry_intervals(rows)
    with pytest.raises(ValueError,match="missing_original"):read_expiry_intervals([])

@pytest.mark.parametrize("side",["left","right"])
def test_unavailable_ik_expires_only_affected_arm_while_peer_moves(probe,side):
    p=probe;rt=p.rt;peer="right" if side=="left" else "left"
    intent=p.target(side);deadline=rt.body.deadline(side)
    unavailable=SimpleNamespace(poll=lambda:None,submit=lambda job:False,last_submission_error="owned_worker_unavailable")
    rt.workers={side:unavailable}
    positions=[]
    try:
        for index in range(20):
            p.target(peer,offset=.3+.01*index);p.cycle()
            if time.monotonic_ns()>deadline+40_000_000:
                positions.append(rt.body.state.position[7 if peer=="right" else 0])
                assert rt.body.mode(side)!="pursuit"
    finally:rt.workers={}
    assert rt.arm_intents[side] is intent and rt.body.deadline(side)==deadline
    assert rt.body.mode(side)=="hold" and abs(rt.body.state.velocity[0 if side=="left" else 7])<.002
    assert rt.body.mode(peer)=="pursuit" and np.ptp(positions)>.0001
    assert not rt.faults and rt.plant.support_enabled
    read_expiry_intervals(p.intervals,axis=side,expiry_ns=deadline)

def test_feedback_publication_expiry_uses_original_250ms_and_fences_grab(probe,monkeypatch):
    p=probe;rt=p.rt;original=rt.supervisor.channels["left"].observation.field_times[0].earliest_ns
    observe=rt.supervisor.observe
    monkeypatch.setattr(rt.supervisor,"observe",lambda observation,now: False if observation.channel=="left" else observe(observation,now))
    reasons=[]
    for _ in range(18):
        now=time.monotonic_ns()
        reason=rt.supervisor._feedback_reason("left",now);reasons.append((now,reason))
        if reason is None:p.target("left")
        p.cycle()
    assert any(reason=="feedback_stale" and now-original>250_000_000 for now,reason in reasons)
    assert not rt.supervisor.channels["left"].grabbed and rt.body.mode("left")!="pursuit"
    assert rt.plant.support_enabled and not rt.faults

def test_capture_expiry_cannot_be_renewed_by_fresh_input_or_other_health(probe):
    p=probe;rt=p.rt;f=p.fixture
    f.refresh();capture=f.records[f.ref];original=capture.earliest_ns
    reasons=[]
    for _ in range(20):
        now=time.monotonic_ns();reason=rt.supervisor._execution_video_reason(f.frame,now);reasons.append((now,reason))
        for kind,channel,value in (("focus","global",True),("tracking","left",True),("tracking","right",True),("neutral","global",True)):
            assert f.state(kind,value,channel).accepted
        for side in ("left","right"):assert f.state("grip",True,side).accepted
        if reason is None:p.target()
        p.cycle(health=False)
    assert any(reason is not None and now-original>=500_000_000 for now,reason in reasons)
    assert f.records[f.ref] is capture
    assert not rt.supervisor.channels["left"].grabbed and rt.body.mode("left")!="pursuit"
    assert rt.plant.support_enabled and not rt.faults


def test_moving_B_stop_preserves_F11_numerical_brake_and_measured_rest(probe):
    p=probe;rt=p.rt
    for _ in range(5):p.target("left");p.target("right");p.cycle()
    assert min(np.max(abs(rt.last_observation.arm_velocity[:7])),np.max(abs(rt.last_observation.arm_velocity[7:14])))>.01
    trigger=time.monotonic_ns();assert p.fixture.state("b",True).accepted
    for _ in range(22):p.cycle()
    assert rt.supervisor.stop_latched and rt.plant.support_enabled
    assert all(rt.body.mode(n)!="pursuit" for n in rt.sources)
    results={side:read_brake_intervals(p.intervals,trigger_ns=trigger,side=side) for side in ("left","right")}
    assert all(result["rest_wall_ns"]>=100_000_000 for result in results.values())
    assert rt.at_rest(time.monotonic_ns()) and not rt.faults
