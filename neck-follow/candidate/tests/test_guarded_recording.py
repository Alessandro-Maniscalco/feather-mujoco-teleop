"""Original interval evidence survives bounded incidents and follows actuation."""
from collections import deque
from types import SimpleNamespace
import pickle,json
import numpy as np
import pytest
from test_simple_body_runtime import configuration,context,runtime,rig
from teleop_v2.motion import JointState
from teleop_v2.domain import SourceTime
from body_recording import StreamBodyTrace,_body_event_value

def event():
    values=np.linspace(-.123456789123456,.987654321987654,20)
    state=JointState.create(values,values*.123456789,values*.987654321)
    wheel=JointState.create(values[:3],values[:3]*.234567891,values[:3]*.918273645)
    source=SourceTime("original-clock",123456789123456,123456789123456,123456999999999,123456789123456)
    return dict(kind="guarded_motion_interval",interval_id="guard:original:123",upcoming_physics_revision=123,
        measurement_revision=122,measurement_ns=123456789123456,checked_ns=123456789123457,
        boundary_ns=123456791123457,reference_step=22,region_identity="a"*64,
        current_body=state,next_body=state,current_wheels=wheel,next_wheels=wheel,
        sources={n:source for n in("left","right","head","torso","steering")},
        frames={n:None for n in("left","right","head","torso","steering")},
        source_deadlines={n:123456989123456 for n in("left","right","head","torso","steering")},
        accepted=True,reason="native_region",brake_valid=True,cell_id=21,minimum_margin_m=.00123456789,
        scope="coupled",ordinary_groups=("left","right","head"),operation_phase="enabled",operation=None,
        recorded_after_physics_revision=123,recorded_after_measurement_ns=123456792123456)
class Recorder:
    def __init__(self):self.rows=[];self.available=True
    def offer(self,stream,data):self.rows.append((stream,pickle.loads(data)));return self.available
class Incidents:
    def __init__(self):self.pre=deque(maxlen=32);self.rows=[]
    def record(self,row):
        assert len(json.dumps(row,separators=(",",":")).encode())<=4096
        self.rows.append(row);return True
def trace(tail=0):
    t=StreamBodyTrace.__new__(StreamBodyTrace);t.recorder=Recorder();t.stream=7;t.incidents=Incidents();t.tail=tail;t.drops=0
    return t
@pytest.mark.parametrize("tail",(0,8))
def test_full_interval_is_preserved_while_incident_has_only_linked_bounded_summary(tail):
    e=event();full=_body_event_value(e)
    assert len(json.dumps(full).encode())>4096
    t=trace(tail)
    assert t.record(e)
    stream,original=t.recorder.rows[0]
    assert stream==7 and original==full
    summary=(t.incidents.rows if tail else t.incidents.pre)[0]
    assert summary["original_interval_id"]==e["interval_id"]and summary["original_stream"]==7
    assert summary["upcoming_physics_revision"]==123 and summary["measurement_revision"]==122
    assert summary["recorded_after_physics_revision"]==123
    assert "current_body"not in summary and "sources"not in summary
def test_original_writer_loss_remains_explicit_despite_compact_incident():
    t=trace(1);t.recorder.available=False
    assert not t.record(event())and t.drops==1 and len(t.incidents.rows)==1
def test_interval_recording_runs_after_actual_mujoco_actuation(configuration,context):
    with runtime(configuration,context)as rt:
        seen=[]
        def record(e):
            if e["kind"]=="guarded_motion_interval":
                assert rt.plant.revision==e["upcoming_physics_revision"]==e["recorded_after_physics_revision"]
                assert e["measurement_revision"]+1==rt.plant.revision
                assert e["measurement_ns"]<=e["recorded_after_measurement_ns"]
                seen.append(e["interval_id"])
            return True
        rt.trace=SimpleNamespace(record=record)
        rt.step(rt.last_observation.sample_ns)
        assert len(seen)==len(set(seen))==20 and rt.stats["trace_losses"]==0
def test_stop_received_while_recording_completed_interval_fences_next_interval(configuration,context):
    r=rig(configuration,context)
    try:
        r.enable();r.advance();calls=[]
        def record(e):
            if e["kind"]=="guarded_motion_interval":
                calls.append(e)
                if len(calls)==1:r.s.stop("B","operator",r.s.session_epoch,r.runtime.last_observation.sample_ns)
            return True
        r.runtime.trace=SimpleNamespace(record=record)
        r.advance()
        assert r.s.stop_latched and calls[0]["recorded_after_physics_revision"]==calls[0]["upcoming_physics_revision"]
        assert all(not e["ordinary_groups"]for e in calls[1:])
    finally:r.close()

def test_postwrite_live_state_mutation_cannot_change_original_immutable_capture(configuration,context):
    r=rig(configuration,context)
    try:
        originals=[]
        def record(e):
            if e["kind"]=="guarded_motion_interval":
                assert e["checked_before_actuation"]is True
                assert e["snapshot_capture_phase"]=="after_guard_before_reference_adoption"
                q=e["current_body"].position.copy();sources=e["sources"].copy();frames=e["frames"].copy()
                r.runtime.committed_sources["head"]="later live mutation fixture"
                r.runtime._target_frames["head"]="later live mutation fixture"
                np.testing.assert_array_equal(e["current_body"].position,q)
                assert e["sources"]==sources and e["frames"]==frames
                with pytest.raises(ValueError):e["current_body"].position[0]=0
                originals.append(e)
            return True
        r.runtime.trace=SimpleNamespace(record=record)
        r.advance()
        assert len(originals)==20
    finally:r.close()

def test_direct_head_and_body_commits_retain_original_wire_stamp_and_sequence(configuration,context):
    from teleop_v2.actions import WirePresentation
    from teleop_v2.body_inputs import BodyControls
    r=rig(configuration,context)
    try:
        r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
        shown=WirePresentation(r.ref,r.frame.presented_ns,r.frame.valid_until_ns)
        r.now+=1000
        head=r.action("head",presented_frame=shown,head_orientation=(0.,0.,0.,1.))
        assert r.send(head).accepted
        r.runtime._replace_auxiliary(r.now)
        event=next(e for e in reversed(r.runtime.events)if e["kind"]=="body_target_commit"and e["channel"]=="head")
        assert event["stamp"]==head.stamp and event["intent_sequence"]==head.sequence and event["action_id"]==head.action_id
        r.now+=1000
        neutral=r.action("body",presented_frame=shown,body_controls=BodyControls((0.,0.),(0.,0.),False,False))
        assert r.send(neutral).accepted
        r.now+=1000
        body=r.action("body",presented_frame=shown,body_controls=BodyControls((0.,-.3),(0.,-.3),False,True))
        assert r.send(body).accepted;r.runtime._replace_auxiliary(r.now)
        event=next(e for e in reversed(r.runtime.events)if e["kind"]=="body_target_commit"and e["channel"]=="torso")
        assert event["stamp"]==body.stamp and event["intent_sequence"]==body.sequence and event["action_id"]==body.action_id
    finally:r.close()
def test_local_park_stage_retains_original_measurement_reference_and_operation_generation(configuration,context):
    r=rig(configuration,context)
    try:
        r.enable();r.disable();r.advance()
        event=next(e for e in r.runtime.events if e["kind"]=="guarded_park_stage")
        assert event["physics_revision"]==event["original_observation"].revision
        assert event["operation_generation"]==r.runtime.operations.generation
        assert event["original_reference"].position.shape==(20,)
        assert set(event["targets"])==set(event["target_groups"])
        assert event["park_event_id"].startswith("park:")
    finally:r.close()

@pytest.mark.parametrize("loss",("expiry","stop"))
def test_snapshot_preparation_stall_is_followed_by_fresh_wall_and_stop_fence(configuration,context,loss,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=rig(configuration,context)
    try:
        r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
        source=r.proof.map(r.now,r.now);r.runtime.body.replace("head",(.2,1.1),source.earliest_ns+200000000,r.now)
        r.runtime.committed_sources["head"]=source;r.runtime._target_frames["head"]=r.frame
        clock=[source.earliest_ns+196000000 if loss=="expiry"else r.now]
        r.refresh(clock[0]);r.heartbeat_inputs()
        captures=[]
        def snapshot(end,wend,decision,boundary):
            captures.append(r.runtime.body.mode("head"))
            if len(captures)==1:
                clock[0]+=22000000
                if loss=="stop":r.s.stop("B","operator",r.s.session_epoch,clock[0])
            return dict(original_source=source.original,source_deadline=source.earliest_ns+200000000)
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        r.runtime._guarded_interval(clock[0]+2000000,clock[0],65000000,False,explicit=False,capture=snapshot)
        assert captures[0]=="pursuit"and captures[-1]!="pursuit"and len(captures)==2
        assert r.runtime._prepared_interval_event["original_source"]==source.original
        if loss=="stop":assert r.s.stop_latched
    finally:r.close()

def test_dynamic_cell_full_proof_uses_bounded_incident_identity_summary():
    t=trace(1)
    original=dict(kind="guarded_region_cell_installed",identity="region:1",request_identity="a"*64,
        received_ns=1002,worker_finished_ns=1001,worker_deadline_ns=40001000,
        event=dict(event="region_cell_installed",cell_id=13,pinned_cell_id=2,cache_size=14,cache_capacity=64,
            evicted_cell_ids=[],result=dict(native_witness=[float(i)/1000 for i in range(1000)])))
    assert len(json.dumps(original).encode())>4096
    assert t.record(original)
    assert t.recorder.rows[0][1]==original
    compact=t.incidents.rows[0]
    assert compact["original_kind"]==original["kind"]and compact["request_identity"]==original["request_identity"]
    assert compact["cell_id"]==13 and"event"not in compact

def test_postguard_context_change_cancels_geometry_extensions_before_any_actuation(monkeypatch):
    from test_simple_body_runtime import configuration,context,runtime
    import teleop_v2.simple_body_runtime as module
    from types import SimpleNamespace
    cfg=configuration.__wrapped__();ctx=context.__wrapped__(cfg)
    with runtime(cfg,ctx)as rt:
        calls=[];rt.region_service=SimpleNamespace(invalidate=lambda reason,now:calls.append((reason,now)))
        now=rt.last_observation.sample_ns
        def guarded(boundary):
            rt.supervisor.scene_revision+=1
            return rt.body.preview(boundary),rt.wheels.preview(boundary),rt.motion_guard.decision(True)
        rt._next_guarded=guarded
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:now+1000)
        with pytest.raises(RuntimeError,match="acquired_context_expired_fallback_unproved"):
            rt._guarded_interval(now+2000000,now,65000000,True,explicit=False)
        assert calls==[("acquired_context_expired",now+1000)]
        assert rt.plant.revision==0 and rt.body._step_index==0
