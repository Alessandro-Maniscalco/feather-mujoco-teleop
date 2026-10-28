"""Fresh admission transaction and immutable syntax reuse; no timing admission."""
from dataclasses import FrozenInstanceError,replace
from unittest.mock import patch
import pytest
import numpy as np
from test_simple_body_runtime import configuration,context,rig,runtime
from teleop_v2.actions import WirePresentation
from scipy.spatial.transform import Rotation

def pending_head(r):
    initial=r.runtime.body.state.position.copy()
    down=Rotation.from_rotvec((-float(initial[15]),0.,0.))
    for turn in(0.,.04):
        r.now+=1000
        a=r.action("head",presented_frame=WirePresentation(r.ref,r.frame.presented_ns,r.frame.valid_until_ns),
            head_orientation=tuple((Rotation.from_rotvec((0.,turn,0.))*down).as_quat()))
        assert r.send(a).accepted
    return r.runtime.head.latest

def prepared_rig(configuration,context):
    r=rig(configuration,context)
    r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
    r.refresh();r.heartbeat_inputs()
    return r

def prepare_interval(rt,*args,**kwargs):
    # Same production ordering: one target ingress, then the guarded interval.
    from teleop_v2.simple_body_runtime import time
    now=time.monotonic_ns()
    rt._poll_regions(now);rt._poll_ik(now);rt._replace_auxiliary(now)
    return rt._guarded_interval(*args,**kwargs)

def test_fresh_target_revision_prepared_once_before_capture_and_adoption(configuration,context,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        head=pending_head(r);rt=r.runtime;clock=[r.now+1000]
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        start,wstart=rt.body.state,rt.wheels.state
        old=rt.body._revisions["head"];seen=[];target_polls=[]
        guard=rt._next_guarded;poll=rt._replace_auxiliary
        def proof(boundary):
            answer=guard(boundary);seen.append((rt.body._revisions["head"],answer[0]));return answer
        def ingress(now):target_polls.append(now);poll(now)
        rt._next_guarded=proof;rt._replace_auxiliary=ingress
        out=prepare_interval(rt,clock[0]+2000000,clock[0],65000000,False,explicit=False,
            health_ingress=lambda now:None,
            capture=lambda end,wend,d,b:rt._capture_interval_event(start,wstart,end,wend,d,b,clock[0]))
        assert len(target_polls)==1 and len(seen)==1
        assert seen[0][0]==old+1
        assert np.array_equal(out[0].position,seen[0][1].position)
        event=rt._prepared_interval_event
        assert event["sources"]["head"]==head.source
        assert event["source_deadlines"]["head"]==head.source.earliest_ns+200000000
        assert event["frames"]["head"]==head.frame
        assert np.array_equal(event["next_body"].position,out[0].position)
        assert event["upcoming_physics_revision"]==event["measurement_revision"]+1
        assert event["actuation_fenced_ns"]>=clock[0]
    finally:r.close()

@pytest.mark.parametrize("site",("first_guard","target_ingress","re_guard"))
@pytest.mark.parametrize("loss",("stop","focus","expiry"))
def test_loss_inside_each_expensive_phase_is_fenced_before_adoption(configuration,context,site,loss,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        head=pending_head(r);rt=r.runtime;clock=[r.now+1000];queued=[False];proofs=[];polls=[];health_calls=[]
        if loss=="expiry":
            clock[0]=head.source.earliest_ns+196000000
            r.refresh(clock[0]);r.heartbeat_inputs();clock[0]=r.now+1000
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        guard=rt._next_guarded;poll=rt._replace_auxiliary
        def perturb():
            queued[0]=True
            if loss=="expiry":clock[0]=head.source.earliest_ns+201000000
        def proof(boundary):
            result=guard(boundary);proofs.append(rt.body.mode("head"))
            if (site=="first_guard"and len(proofs)==1)or(site=="re_guard"and len(proofs)==2):perturb()
            return result
        def targets(now):
            polls.append(now);poll(now)
            if site=="target_ingress":perturb()
        def health(now):
            health_calls.append(now)
            if site=="re_guard"and len(health_calls)==1:
                # A real revocation forces the bounded fallback re-proof.
                rt.body.brake("head")
            if not queued[0]:return
            if loss=="stop"and not r.s.stop_latched:assert r.s.stop("B","operator",r.s.session_epoch,now)
            if loss=="focus":r.s.set_health(now,focused=False)
        rt._next_guarded=proof;rt._replace_auxiliary=targets
        prepare_interval(rt,clock[0]+2000000,clock[0],65000000,False,explicit=False,health_ingress=health)
        assert queued[0] and len(polls)==1 and rt.body.mode("head")!="pursuit"
        assert proofs[-1]!="pursuit"
        if loss=="stop":assert r.s.stop_latched
        if site!="first_guard":
            assert rt.body.deadline("head")==head.source.earliest_ns+200000000
        assert len(proofs)<=7
    finally:r.close()

def test_no_target_ingress_retry_or_newer_source_chase_during_reproof(configuration,context,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        head=pending_head(r);rt=r.runtime;clock=[r.now+1000];polls=[];health=[]
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        poll=rt._replace_auxiliary
        def targets(now):polls.append(now);poll(now)
        def receive(now):
            health.append(now)
            if len(health)>1:rt._head_receipt=("newer-only-receipt",)
        rt._replace_auxiliary=targets
        prepare_interval(rt,clock[0]+2000000,clock[0],65000000,False,explicit=False,health_ingress=receive)
        assert len(polls)==1 and len(health)==1
        assert rt.committed_sources["head"]==head.source
    finally:r.close()

def test_parse_reuse_is_bounded_immutable_and_never_freshens_original():
    from test_ingress_history import setup
    from teleop_v2.intent_window import _parsed_original,decode,encode
    from teleop_v2.transport import ParsedIntent,encode_intent,to_domain_intent
    r,proof,newest,event,rows=setup()
    _parsed_original.cache_clear();raw=encode(tuple(rows[-3:]))
    a=decode(raw);b=decode(raw)
    assert all(x is y for x,y in zip(a,b))
    assert [p.raw for p in a]==[p.raw for p in rows[-3:]]
    assert _parsed_original.cache_info().maxsize==24
    with pytest.raises(FrozenInstanceError):a[-1].raw=b"changed"
    with pytest.raises(FrozenInstanceError):a[-1].wire.source_time_ns+=1
    source=to_domain_intent(a[-1].wire,proof,r.now,expected_robot_id=r.s.robot_id,authenticated_participant="operator").source
    assert source.original==a[-1].wire.source_time_ns
    assert source.upper_age(source.earliest_ns+200000000)>=200000000
    # A changed byte packet gets an independent strict parse and identity.
    changed=ParsedIntent(encode_intent(replace(a[-1].wire,position=(.1,.2,.3))))
    assert decode(encode((changed,)))[0].wire.position==(.1,.2,.3)
    for seq in range(40):
        p=ParsedIntent(encode_intent(replace(a[-1].wire,sequence=1000+seq)))
        decode(encode((p,)))
    assert _parsed_original.cache_info().currsize==24

@pytest.mark.parametrize("group",("left","right","head","torso","steering"))
def test_persistent_executors_match_original_large_reversal_and_fixed_brake(configuration,group):
    import importlib.util,sys
    from pathlib import Path
    from teleop_v2.motion import JointState
    from teleop_v2.target_references import TargetBodyReferences
    path=Path(__file__).with_name("fixtures")/"target-reference-baseline-v1.py"
    spec=importlib.util.spec_from_file_location("teleop_v2.reference_comparison_v1",path)
    old=importlib.util.module_from_spec(spec);sys.modules[spec.name]=old;spec.loader.exec_module(old)
    plant=configuration.plant();_,profile,_,_=configuration.load()
    state=JointState.create(plant.data.qpos[plant.body_qids])
    before=old.TargetBodyReferences(state,profile);after=TargetBodyReferences(state,profile)
    from teleop_v2.body_groups import INDICES
    at=1000000000;lo=state.position[INDICES[group]].copy()
    span=.015 if group=="torso"else .3
    for step in range(400):
        if step in(0,130,260):
            target=lo.copy();target[0]+=span if step!=130 else -span
            target=np.clip(target,profile.lower[INDICES[group]],profile.upper[INDICES[group]])
            for ref in(before,after):ref.replace(group,target,at+200000000,at)
        if step in(75,205,335):
            for ref in(before,after):ref.brake(group)
        at+=2000000
        a,b=before.preview(at),after.preview(at)
        for k in("position","velocity","acceleration"):
            assert getattr(a,k).tobytes()==getattr(b,k).tobytes()
        frozen=after.state
        for ref in(before,after):ref.adopt(at)
        assert after.state is b
        assert all(not v.flags.writeable for v in(b.position,b.velocity,b.acceleration))
        for k in("position","velocity","acceleration"):
            assert getattr(before.state,k).tobytes()==getattr(after.state,k).tobytes()
        if frozen is not b:
            with pytest.raises(ValueError):frozen.position[0]=1.

def test_reference_snapshot_survives_future_target_replacement_and_adoption(configuration,context):
    from teleop_v2.simple_body_runtime import _immutable_joint_snapshot
    with runtime(configuration,context)as rt:
        state=rt.body.state;snapshot=_immutable_joint_snapshot(state)
        assert snapshot is state
        original=tuple(v.tobytes()for v in(state.position,state.velocity,state.acceleration))
        now=rt.last_observation.sample_ns;target=state.position[:7].copy();target[0]+=.1
        rt.body.replace("left",target,now+200000000,now)
        for i in range(20):rt.body.preview(now+(i+1)*2000000);rt.body.adopt(now+(i+1)*2000000)
        assert tuple(v.tobytes()for v in(snapshot.position,snapshot.velocity,snapshot.acceleration))==original
        assert rt.body.state is not snapshot

@pytest.mark.parametrize("phase",("materialize","current_reserve"))
def test_actual_clock_crossing_original_worker_deadline_is_never_admitted(configuration,context,phase):
    from test_guarded_cycle_simplification import admit_arms
    r=prepared_rig(configuration,context)
    try:
        admit_arms(r);rt=r.runtime;p=rt.ik_pending["left"];clock=[p.deadline_ns-1000]
        rt._admission_clock=lambda:clock[0]
        if phase=="materialize":
            result=rt.workers["left"].result;old=result.materialize
            def decode():clock[0]=p.deadline_ns;return old()
            result.materialize=decode
        else:
            old=rt._assess_current
            def assess(now):
                answer=old(now);clock[0]=p.deadline_ns;return answer
            rt._assess_current=assess
        rt._poll_ik(p.deadline_ns-1000)
        assert rt.stats["arm_commits"]["left"]==0
        assert rt.ik_pending["left"]is None
        rejected=[e for e in rt.events if e["kind"]=="ik_target_rejected"and e["identity"]==p.identity]
        assert len(rejected)==1 and rejected[0]["now_ns"]>=p.deadline_ns
        assert rt.body.mode("left")!="pursuit"
    finally:r.close()

def test_quiet_target_poll_stall_still_enforces_expired_original_lease(configuration,context,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        head=pending_head(r);rt=r.runtime;clock=[head.source.earliest_ns+196000000]
        r.refresh(clock[0]);r.heartbeat_inputs();clock[0]=r.now+1000
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        # A resultless, revisionless poll can consume the remaining source age.
        def stall(now):clock[0]=head.source.earliest_ns+201000000
        rt._poll_regions=stall
        prepare_interval(rt,clock[0]+2000000,clock[0],65000000,False,explicit=False,health_ingress=lambda now:None)
        assert rt.body.mode("head")!="pursuit"
        assert rt.supervisor._last_now_ns==clock[0]
    finally:r.close()

@pytest.mark.parametrize("explicit",(False,True))
def test_admission_clock_scope_restores_on_every_exception(configuration,context,explicit):
    with runtime(configuration,context)as rt:
        sentinel=lambda:123
        rt._admission_clock=sentinel
        def fail(*a,**kw):
            assert (rt._admission_clock is None)==explicit
            raise RuntimeError("deliberate_step_exception")
        rt._step=fail
        with pytest.raises(RuntimeError,match="deliberate_step_exception"):
            rt.step(1000 if explicit else None)
        assert rt._admission_clock is sentinel

@pytest.mark.parametrize("pressed",(None,False,True))
@pytest.mark.parametrize("eligible",(False,True))
def test_idle_y_eligibility_is_irrelevant_but_held_y_still_checks_fresh_gates(pressed,eligible):
    from test_actions import ActionRig
    r=ActionRig();d=r.dispatcher;s=r.s;s.require_enable=True
    from teleop_v2.y_gesture import YGesture
    from teleop_v2.domain import SourceTime
    d.y_gesture=YGesture();g=d.y_gesture;now=r.now
    g.context=d._operation_context();g.released=True
    if pressed is not None:g.last=dict(pressed=pressed,source=SourceTime(s.source_clock_epoch,now,now,now+1000000000))
    calls=[]
    d._operation_eligible=lambda t:(calls.append(t)or eligible)
    d.tick(now)
    assert len(calls)==(1 if pressed else 0)
    if pressed is True and not eligible:assert not g.released
    else:assert g.released==(pressed is not None)


def test_stop_queued_inside_quiet_target_poll_is_received_after_guard_before_adoption(configuration,context,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        pending_head(r);rt=r.runtime;clock=[r.now+1000];order=[];queued=[False]
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        def quiet_poll(now):order.append("target_poll");queued[0]=True;clock[0]+=1000000
        original=rt._next_guarded
        def guard(boundary):order.append("guard");return original(boundary)
        def health(now):
            order.append("health")
            if queued[0]and not r.s.stop_latched:assert r.s.stop("B","operator",r.s.session_epoch,now)
        rt._poll_regions=quiet_poll;rt._next_guarded=guard
        prepare_interval(rt,clock[0]+2000000,clock[0],65000000,False,explicit=False,health_ingress=health)
        assert order[:3]==["target_poll","guard","health"]
        assert r.s.stop_latched and rt.body.mode("head")!="pursuit"
        assert order.count("target_poll")==1
    finally:r.close()


def test_real_step_commit_precedes_checked_snapshot_and_final_actuation_fence(configuration,context,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        head=pending_head(r);rt=r.runtime;clock=[r.now+1000]
        def now():clock[0]+=1000;return clock[0]
        monkeypatch.setattr(module.time,"monotonic_ns",now)
        original=rt._replace_auxiliary
        def targets(at):original(at);clock[0]+=1000000
        rt._replace_auxiliary=targets
        rt.step(health_ingress=lambda at:None)
        commit=next(e for e in rt.events if e["kind"]=="body_target_commit"and e.get("source")==head.source)
        intervals=[e for e in rt.events if e["kind"]=="guarded_motion_interval"and e["checked_ns"]>=commit["now_ns"]]
        assert intervals
        event=intervals[0]
        assert commit["now_ns"]<=event["checked_ns"]<=event["actuation_fenced_ns"]
        assert event["sources"]["head"]==head.source
        assert event["source_deadlines"]["head"]==head.source.earliest_ns+200000000
        assert event["upcoming_physics_revision"]==event["measurement_revision"]+1
    finally:r.close()
