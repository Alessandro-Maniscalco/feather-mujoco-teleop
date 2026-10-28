"""Owner plumbing tests use an explicit guard double, not collision qualification."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import hashlib,json
import numpy as np
import pytest
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_runtime import BodyRuntime,create_body_runtime
from teleop_v2.simple_body_runtime import SimpleBodyRuntime
import test_body_runtime as baseline

@pytest.fixture(scope="module")
def configuration():
    j=json.loads((Path(__file__).parent/"fixtures/simple-motion-v1/configuration.json").read_text())
    root=Path(__file__).parents[1]
    j["files"]=tuple((str(root/"profiles"/Path(p).name),h)for p,h in j["files"])
    for n in("initial_qpos","park_position","root_errors"):j[n]=tuple(j[n])
    j["controls"]=BodyInputPolicy(**j["controls"])
    return replace(BodyConfiguration(**j),motion_policy="guarded_targets_v1")
@pytest.fixture(scope="module")
def context(configuration):
    p=configuration.plant();g=configuration.geometry(p.model)
    return SimpleNamespace(configuration=configuration.identity,model=p.model.identity,limits=p.limits.identity,geometry=g.proof_identity)
class GuardDouble:
    identity="a"*64
    def __init__(self,context,refuse=None):self.certificate=SimpleNamespace(context=context);self.calls=0;self.refuse=refuse
    def assess_current(self,*args,**kwargs):return self.decision(True)
    def decision(self,ok):
        self.calls+=1
        return SimpleNamespace(accepted=ok,reason="unit_guard_double"if ok else"unit_left_boundary",brake_valid=True,
            affected_groups=()if ok else("left",),cell_id="unit-only",minimum_margin_m=1.,scope="unit-only")
    def assess(self,current,measured,next_reference,**kwargs):
        return self.decision(self.refuse is None or not self.refuse(current,next_reference))
def runtime(configuration,context,**kwargs):
    kwargs.pop("workers",None)
    return SimpleBodyRuntime(configuration,workers=False,region_guard=GuardDouble(context),guard_context=context,
        guard_artifact_sha256="b"*64,**kwargs)
def rig(configuration,context):
    with patch.object(baseline,"BodyRuntime",lambda cfg,**kw:runtime(cfg,context,**kw)):
        return baseline.OwnerRig(configuration)
def test_explicit_factory_and_launch_pin_required(configuration):
    with pytest.raises(ValueError,match="explicit_runtime_factory"):BodyRuntime(configuration,workers=False)
    with pytest.raises(ValueError,match="pinned_motion_guard"):create_body_runtime(configuration,workers=False)
def test_mismatched_context_refused_before_enable(configuration,context):
    bad=SimpleNamespace(**vars(context));bad.configuration="c"*64
    with pytest.raises(ValueError,match="binding"):runtime(configuration,bad)
def test_real_mujoco_disabled_enable_and_recording(configuration,context):
    r=rig(configuration,context)
    try:
        r.advance(2)
        assert np.all(r.runtime.plant.data.actuator_force==0)
        r.enable();r.advance(2)
        assert r.s.operator_enabled and not r.runtime._guard_latched
        assert r.runtime.stats["jobs"]==0 and r.runtime.stats["guard_checks"]>=20
        e=next(e for e in r.runtime.events if e["kind"]=="guarded_motion_interval")
        assert e["upcoming_physics_revision"]==e["measurement_revision"]+1
    finally:r.close()

def test_realtime_ingress_after_cycle_start_uses_fresh_sample_time(configuration,context):
    import time
    with runtime(configuration,context)as rt:
        started=time.monotonic_ns()
        ingress=time.monotonic_ns()
        assert started<ingress
        rt.supervisor.tick(ingress)
        observation=rt.step(owner_started_ns=started)
        assert observation.sample_ns>=ingress and rt.plant.revision==20
        assert rt._last_owner_start==started
        cycle=next(e for e in rt.events if e["kind"]=="body_cycle")
        assert cycle["owner_started_ns"]==started
        with pytest.raises(ValueError,match="monotonic_body_owner_clock_required"):
            rt.step(ingress-1)
@pytest.mark.parametrize("site",("interval_ingress","final_fence_ingress","end_cycle_ingress"))
def test_realtime_ingress_completion_precedes_authority_check(configuration,context,site):
    import time
    with runtime(configuration,context)as rt:
        calls=[]
        def ingress(started):
            calls.append(started)
            if len(calls)==(2 if site=="final_fence_ingress"else 1):
                completed=time.monotonic_ns()
                assert completed>started
                rt.supervisor.tick(completed)
        kwargs={"control_ingress"if site=="end_cycle_ingress"else"health_ingress":ingress}
        observation=rt.step(**kwargs)
        assert calls and observation.revision==20
        assert not rt._guard_latched

def test_original_expiry_and_independent_stop(configuration,context):
    r=rig(configuration,context)
    try:
        r.enable();r.advance()
        source=r.proof.map(r.now,r.now);r.runtime.body.replace("head",(0.,1.1),source.earliest_ns+200000000,r.now)
        r.runtime.committed_sources["head"]=source;r.runtime._target_frames["head"]=r.frame
        r.advance(8)
        assert r.runtime.body.mode("head")!="pursuit"
        assert r.state("b",True).accepted;r.advance()
        assert r.s.stop_latched and all(r.runtime.body.mode(n)!="pursuit"for n in("left","right","head","torso","steering"))
        assert r.runtime.stats["jobs"]==0 and not r.runtime._guard_latched
    finally:r.close()
def test_scoped_boundary_preserves_peer(configuration,context):
    with runtime(configuration,context)as rt:
        rt.motion_guard.refuse=lambda current,nxt:nxt.velocity[0]>0
        now=rt.last_observation.sample_ns
        left=rt.body.state.position[:7].copy();left[0]+=.01
        rt.body.replace("left",left,now+200000000,now)
        rt.body.replace("head",(0.,1.1),now+200000000,now)
        _,_,d=rt._next_guarded(now+2000000)
        assert d.accepted and rt.body.mode("left")=="hold"and rt.body.mode("head")=="pursuit"
        assert rt.stats["brake_fallbacks"]==1 and not rt._guard_latched
def test_raw_certificate_hash_precedes_decode(configuration,tmp_path):
    p=tmp_path/"not-json";p.write_text("not JSON")
    with pytest.raises(ValueError,match="launch_digest"):
        SimpleBodyRuntime(configuration,workers=False,motion_guard={"path":str(p),"sha256":"0"*64})

class WorkerDouble:
    def __init__(self,result=None,exitcode=None):
        self.result=result;self.process=SimpleNamespace(exitcode=exitcode);self.ready=SimpleNamespace(is_set=lambda:True);self.offers=[]
    def poll_deferred(self):
        r=self.result;self.result=None
        return r
    def submit(self,job):self.offers.append(job);return True
    def close(self):pass
@pytest.mark.parametrize("fault",("decode","nonnumeric","nan","shape","wrongidentity","deadline","context","revoked"))
def test_bad_ik_result_isolated_and_slot_reusable(configuration,context,fault):
    from teleop_v2.simple_body_runtime import PendingIKTarget
    from teleop_v2.workers import Result
    with runtime(configuration,context)as rt:
        now=rt.last_observation.sample_ns;assert rt.supervisor.connect("operator","worker-test-session",now,authenticated=True)
        intent=SimpleNamespace(source=SimpleNamespace(earliest_ns=now))
        pending=PendingIKTarget("original-left",intent,now,now+40000000,rt._ik_context("left"))
        rt.ik_pending["left"]=pending
        target=["not numeric"]*7 if fault=="nonnumeric"else[float("nan")]*7 if fault=="nan"else[0.]*6 if fault=="shape"else[0.]*7
        result=Result("wrong"if fault=="wrongidentity"else pending.identity,pending.deadline_ns,now,now+1,
            dict(accepted=True,configuration=configuration.identity,model=rt.model.identity,target=target),None)
        def decode():
            if fault=="decode":raise ValueError("intentional corrupt private worker fixture")
            return result
        if fault=="context":pending.context=("obsolete",)
        if fault=="revoked":pending.revoked=True
        rt.workers["left"]=WorkerDouble(SimpleNamespace(identity=pending.identity,materialize=decode))
        if fault=="deadline":now=pending.deadline_ns
        rt._poll_ik(now)
        assert rt.ik_pending["left"]is None and rt.stats["rejections"]==1
        assert rt.stats["commits"]==0 and not rt._guard_latched
        assert rt.body.mode("right")=="hold"
def test_dead_ik_process_retires_original_without_replay(configuration,context):
    from teleop_v2.simple_body_runtime import PendingIKTarget
    with runtime(configuration,context)as rt:
        now=rt.last_observation.sample_ns
        assert rt.supervisor.connect("operator","worker-test-session",now,authenticated=True)
        rt.ik_pending["left"]=PendingIKTarget("dead-original",None,now,now+40000000,rt._ik_context("left"))
        rt.workers["left"]=WorkerDouble(exitcode=7)
        rt._poll_ik(now)
        assert rt.ik_pending["left"]is None
        rt._schedule_ik(now)
        assert not rt.workers["left"].offers and rt.stats["commits"]==0 and not rt._guard_latched
def test_current_reserve_admission_does_not_fake_zero_step_transition(configuration,context):
    with runtime(configuration,context)as rt:
        rt.motion_guard.assess=lambda *a,**k:(_ for _ in()).throw(AssertionError("not a next step"))
        assert rt._assess_current(rt.last_observation.sample_ns).brake_valid
def test_context_invalidation_explicitly_exhausts_instead_of_reusing_region(configuration,context):
    with runtime(configuration,context)as rt:
        rt.supervisor.scene_revision+=1
        with pytest.raises(RuntimeError,match="fallback_unproved"):rt._assess_current(rt.last_observation.sample_ns)
        assert "motion_region_context_changed"in rt._guard_latched


@pytest.mark.parametrize("removal",("expiry","stop"))
def test_expensive_guard_cannot_bridge_original_expiry_or_received_stop(configuration,context,removal,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=rig(configuration,context)
    try:
        r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
        clock=[r.now];source=r.proof.map(r.now,r.now)
        r.runtime.body.replace("head",(.3,1.1),source.earliest_ns+200000000,r.now)
        r.runtime.committed_sources["head"]=source;r.runtime._target_frames["head"]=r.frame
        checked=[]
        def guarded(boundary):
            checked.append(r.runtime.body.mode("head"))
            if len(checked)==1:clock[0]+=22000000
            return r.runtime.body.preview(boundary),r.runtime.wheels.preview(boundary),r.runtime.motion_guard.decision(True)
        r.runtime._next_guarded=guarded
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        if removal=="expiry":
            clock[0]=source.earliest_ns+196000000
            r.refresh(clock[0]);r.heartbeat_inputs()
        def health(now):
            if removal=="stop"and not r.s.stop_latched:r.s.stop("B","operator",r.s.session_epoch,now)
        r.runtime._guarded_interval(clock[0]+2000000,clock[0],65000000,False,explicit=False,health_ingress=health)
        assert checked[0]=="pursuit"and checked[-1]!="pursuit"and len(checked)==2
        assert r.runtime.body.mode("head")!="pursuit"
        if removal=="stop":assert r.s.stop_latched
        assert r.runtime.body.deadline("head")==source.earliest_ns+200000000
    finally:r.close()
def test_late_retired_result_cannot_match_newer_pending_identity(configuration,context):
    from teleop_v2.simple_body_runtime import PendingIKTarget
    with runtime(configuration,context)as rt:
        now=rt.last_observation.sample_ns
        assert rt.supervisor.connect("operator","worker-test-session",now,authenticated=True)
        p=PendingIKTarget("new-original-left",None,now,now+40000000,rt._ik_context("left"))
        rt.ik_pending["left"]=p
        def forbidden():raise AssertionError("late payload must not be materialized")
        rt.workers["left"]=WorkerDouble(SimpleNamespace(identity="retired-old-left",materialize=forbidden))
        rt._poll_ik(now)
        assert rt.ik_pending["left"]is p and rt.stats["commits"]==0


def test_guarded_data_recovery_uses_current_region_and_keeps_rearm_deliberate(configuration,context):
    from body_session_recovery import BodySessionRecovery
    from session_recovery import DataFailure
    r=rig(configuration,context)
    try:
        r.enable();r.advance()
        gate=BodySessionRecovery(r.runtime,DataFailure("transport",r.s.session_epoch,123,r.now))
        assert gate._identities()[-2:]==(r.runtime.motion_guard.identity,r.runtime.guard_artifact_sha256)
        # Old startup polynomial cannot authorize the new selected moving path/recovery.
        r.runtime.validator.drift_valid=lambda *a:(_ for _ in()).throw(AssertionError("legacy certificate unused"))
        assert gate._held_state_valid(r.now)
        for _ in range(15):
            r.now=r.runtime.last_observation.sample_ns+1000000;r.runtime.step(r.now);r.now=r.runtime.last_observation.sample_ns
            if gate.advance_rest(r.now):break
        assert gate.rest_confirmed is not None
        fresh=gate.begin_fresh_session(r.now)
        assert fresh and not r.s.operator_enabled and not r.s.calibrated and r.s.stop_latched
        assert all(p is None for p in r.runtime.ik_pending.values())
    finally:r.close()


def test_two_real_admitted_arm_intents_commit_without_invalidating_peer(configuration,context):
    from teleop_v2.actions import SelectionEvidence,SelectionWitness,WirePresentation
    from teleop_v2.mapping import Pose,matrix_quaternion
    from teleop_v2.domain import Intent
    from teleop_v2.workers import Result
    r=rig(configuration,context)
    try:
        r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
        def selected(side,witness,frame,observed,now):
            g=r.runtime.model.wrist_poses(r.runtime.last_observation.qpos)[side]
            return SelectionEvidence(Pose(tuple(g.translation),matrix_quaternion(g.rotation)),observed.sequence,frame.reference)
        r.dispatcher.select=selected
        for side in("left","right"):
            r.now+=1000;assert r.state("grip",True,side).accepted
            grip=r.states[("grip",side)]
            a=r.action("begin_grab",side,presented_frame=WirePresentation(r.ref,r.frame.presented_ns,r.frame.valid_until_ns),
                selection=SelectionWitness(grip[1],grip[2],(0.,0.,0.),(1.,0.,0.)))
            assert r.send(a).accepted
            r.now+=1000
            g=r.runtime.model.wrist_poses(r.runtime.last_observation.qpos)[side]
            intent=Intent(side,"operator",r.s.stamp(side),1,r.proof.map(r.now,r.now),
                Pose(tuple(g.translation),matrix_quaternion(g.rotation)),r.frame,"sim")
            assert r.s.submit_intent(intent,r.now)
            r.runtime.workers[side]=WorkerDouble()
        r.runtime._schedule_ik(r.now)
        assert sum(p is not None for p in r.runtime.ik_pending.values())==2
        for side in("left","right"):
            p=r.runtime.ik_pending[side];ix=__import__("teleop_v2.body_groups",fromlist=["INDICES"]).INDICES[side]
            result=Result(p.identity,p.deadline_ns,p.submitted_ns,p.submitted_ns+1,
                dict(accepted=True,configuration=configuration.identity,model=r.runtime.model.identity,target=tuple(r.runtime.body.state.position[ix])),None)
            r.runtime.workers[side].result=SimpleNamespace(identity=p.identity,materialize=lambda result=result:result)
        r.runtime._poll_ik(r.now+2)
        assert r.runtime.stats["arm_commits"]=={"left":1,"right":1}
        assert all(p is None for p in r.runtime.ik_pending.values())
        assert r.s._submitted_candidate is None
        assert sum(e["kind"]=="body_target_commit"for e in r.runtime.events)==2
    finally:r.close()
def test_original_three_second_park_and_stop_cancellation_keep_finite_operation(configuration,context):
    r=rig(configuration,context)
    try:
        r.enable();ack=r.disable()
        assert ack.reason=="disable_requested"
        op=r.runtime.operations.operation
        assert op.deadline_ns-op.admitted_ns==20000000000
        if r.runtime.operations.parking:
            assert r.state("b",True).accepted;r.advance()
            assert r.s.stop_latched and not r.runtime.operations.parking
        else:
            assert r.runtime.operations.phase=="parked_disabled"
            assert np.all(r.runtime.plant.data.actuator_force==0)
        assert not r.s.operator_enabled
    finally:r.close()

def test_production_factory_rejects_test_guard_injection(configuration,context):
    with pytest.raises(ValueError,match="not_launchable"):
        create_body_runtime(configuration,workers=False,region_guard=GuardDouble(context),
            guard_context=context,guard_artifact_sha256="b"*64)
    with pytest.raises(ValueError,match="production_guard_launch_pin"):
        SimpleBodyRuntime(configuration,workers=True,region_guard=GuardDouble(context),
            guard_context=context,guard_artifact_sha256="b"*64)

def test_current_profile_data_recovery_reset_then_fresh_enable(configuration,context):
    from body_session_recovery import BodySessionRecovery
    from session_recovery import DataFailure
    from teleop_v2.transport import ClockProof
    r=rig(configuration,context)
    try:
        r.enable();r.advance()
        gate=BodySessionRecovery(r.runtime,DataFailure("transport",r.s.session_epoch,123,r.now))
        for _ in range(15):
            r.now=r.runtime.last_observation.sample_ns+1000000;r.runtime.step(r.now);r.now=r.runtime.last_observation.sample_ns
            if gate.advance_rest(r.now):break
        assert gate.begin_fresh_session(r.now)
        r.sequences={};r.states={}
        old_action=r.action
        r.action=lambda *a,**kw:replace(old_action(*a,**kw),clock_epoch=r.s.source_clock_epoch)
        r.dispatcher=r.runtime.dispatcher(lambda *_:None)
        r.proof=ClockProof(gate.new_clock,0,0,r.now,r.now+30000000000,0)
        r.s.set_health(r.now,clock_valid=True);r.refresh();r.heartbeat_inputs()
        route=SimpleNamespace(runtime=r.runtime,health_fault=None,ready=True,counts={"decoded":2})
        view=SimpleNamespace(ready=SimpleNamespace(is_set=lambda:True),process=SimpleNamespace(exitcode=None),encoder=SimpleNamespace(process=SimpleNamespace(exitcode=None)))
        assert gate.admit_ready(route,view,r.now)
        assert r.state("b",False).accepted
        for _ in range(5):r.advance();assert r.state("b",False).accepted
        ack=r.state("b",True);assert ack.accepted,ack
        for _ in range(55):r.advance();assert r.state("b",True).accepted
        ack=r.state("b",False)
        assert ack.reason=="reset_acknowledged"and not r.s.stop_latched
        # Reset deliberately changes authority. New original physical leases must acknowledge it.
        r.advance()
        assert r.state("y",False).accepted
        assert r.state("y",True).reason=="enable_acknowledged"
        assert r.s.operator_enabled and not r.s.calibrated
    finally:r.close()

@pytest.mark.parametrize("loss",("measurement","context"))
def test_guard_stall_invalidates_acquired_context_even_with_all_groups_held(configuration,context,loss,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    with runtime(configuration,context)as rt:
        clock=[rt.last_observation.sample_ns+(249000000 if loss=="measurement"else 1000)]
        def guarded(boundary):
            if loss=="measurement":clock[0]+=22000000
            else:rt.supervisor.scene_revision+=1
            return rt.body.preview(boundary),rt.wheels.preview(boundary),rt.motion_guard.decision(True)
        rt._next_guarded=guarded
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        with pytest.raises(RuntimeError,match="acquired_context_expired_fallback_unproved"):
            rt._guarded_interval(clock[0]+2000000,clock[0],65000000,True,explicit=False)
        assert rt.plant.revision==0 and rt.body._step_index==0
