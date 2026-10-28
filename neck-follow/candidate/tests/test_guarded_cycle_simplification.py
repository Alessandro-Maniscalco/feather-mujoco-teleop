"""Final ingress stays between guarded preparation and actual reference adoption."""
from types import SimpleNamespace
import pytest
from test_simple_body_runtime import configuration,context,runtime,rig,WorkerDouble

def test_one_final_health_poll_for_each_physics_interval(configuration,context,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    with runtime(configuration,context)as rt:
        clock=[rt.last_observation.sample_ns+1000]
        def now():clock[0]+=1000;return clock[0]
        monkeypatch.setattr(module.time,"monotonic_ns",now)
        guard=rt._next_guarded;acquire=rt.plant.step;seen=[];guarded=[]
        def prepare(boundary):
            result=guard(boundary);guarded.append(rt.plant.revision);return result
        def health(received):
            assert guarded[-1]==rt.plant.revision
            completed=now();rt.supervisor.tick(completed)
            seen.append((rt.plant.revision,received,completed))
        def physics():
            assert seen[-1][0]==rt.plant.revision
            assert rt.supervisor._last_now_ns>=seen[-1][2]
            return acquire()
        rt._next_guarded=prepare;rt.plant.step=physics
        rt.step(health_ingress=health)
        assert [x[0]for x in seen]==list(range(20))
        events=[e for e in rt.events if e["kind"]=="guarded_motion_interval"]
        assert len(events)==20
        assert all(e["actuation_fenced_ns"]>=row[2]for e,row in zip(events,seen))
        assert not rt._guard_latched

def admit_arms(r):
    from teleop_v2.actions import SelectionEvidence,SelectionWitness,WirePresentation
    from teleop_v2.mapping import Pose,matrix_quaternion
    from teleop_v2.domain import Intent
    from teleop_v2.workers import Result
    from teleop_v2.body_groups import INDICES
    def select(side,witness,frame,observed,now):
        pose=r.runtime.model.wrist_poses(r.runtime.last_observation.qpos)[side]
        return SelectionEvidence(Pose(tuple(pose.translation),matrix_quaternion(pose.rotation)),observed.sequence,frame.reference)
    r.dispatcher.select=select
    for side in("left","right"):
        assert r.state("grip",True,side).accepted
        grip=r.states[("grip",side)]
        assert r.send(r.action("begin_grab",side,
            presented_frame=WirePresentation(r.ref,r.frame.presented_ns,r.frame.valid_until_ns),
            selection=SelectionWitness(grip[1],grip[2],(0.,0.,0.),(1.,0.,0.)))).accepted
        r.now+=1000;pose=r.runtime.model.wrist_poses(r.runtime.last_observation.qpos)[side]
        intent=Intent(side,"operator",r.s.stamp(side),1,r.proof.map(r.now,r.now),
            Pose(tuple(pose.translation),matrix_quaternion(pose.rotation)),r.frame,"sim")
        assert r.s.submit_intent(intent,r.now)
        r.runtime.workers[side]=WorkerDouble()
    r.runtime._schedule_ik(r.now)
    for side in("left","right"):
        p=r.runtime.ik_pending[side];target=r.runtime.body.state.position[INDICES[side]].copy();target[0]+=.01
        result=Result(p.identity,p.deadline_ns,p.submitted_ns,p.submitted_ns+1,
            dict(accepted=True,configuration=r.runtime.configuration.identity,model=r.runtime.model.identity,target=tuple(target)),None)
        r.runtime.workers[side].result=SimpleNamespace(identity=p.identity,materialize=lambda result=result:result)
    # Results are deliberately left pending for the preguard owner admission.

@pytest.mark.parametrize("removal",("stop","left_grip","focus","expiry"))
def test_unseen_removal_after_ik_admission_fences_first_actuation(configuration,context,removal,monkeypatch):
    import teleop_v2.simple_body_runtime as module
    r=rig(configuration,context)
    try:
        r.enable();r.advance();assert r.send(r.action("calibrate")).accepted;r.advance()
        r.refresh();r.heartbeat_inputs();admit_arms(r);clock=[r.now+1000]
        source=r.runtime.ik_pending["left"].intent.source
        guard=r.runtime._next_guarded;prepared=[];observed=[];start_revision=r.runtime.plant.revision
        def next_guarded(boundary):
            result=guard(boundary);prepared.append(tuple(r.runtime.body.mode(n)for n in("left","right")))
            if len(prepared)==1:
                clock[0]+=22000000
                if removal=="expiry":clock[0]=source.earliest_ns+201000000
            return result
        def health(now):
            if observed:return
            assert r.runtime.stats["arm_commits"]=={"left":1,"right":1},repr([e for e in r.runtime.events if e["kind"].startswith("ik_")])
            assert prepared[0]==("pursuit","pursuit")
            if removal=="stop":assert r.s.stop("B","operator",r.s.session_epoch,now)
            elif removal in("left_grip","focus"):
                r.now=now
                assert r.state("grip"if removal=="left_grip"else"focus",False,"left"if removal=="left_grip"else"global").accepted
                clock[0]=r.now
            observed.append(now)
        original=r.runtime.plant.advance_interval;first=[]
        def advance(*args):
            if not first:
                first.append(tuple(r.runtime.body.mode(n)for n in("left","right")))
                assert first[0][0]!="pursuit"
                if removal=="left_grip":assert first[0][1]=="pursuit"
                else:assert first[0][1]!="pursuit"
            return original(*args)
        r.runtime._next_guarded=next_guarded;r.runtime.plant.advance_interval=advance
        monkeypatch.setattr(module.time,"monotonic_ns",lambda:clock[0])
        r.runtime.step(health_ingress=health)
        assert observed and first and len(prepared)>=21
        assert r.runtime.plant.revision==start_revision+20
        assert r.runtime.body.deadline("left")==source.earliest_ns+200000000
        assert r.runtime.body.mode("left")!="pursuit"
        if removal=="stop":assert r.s.stop_latched and all(r.runtime.body.mode(n)!="pursuit"for n in("left","right","head","torso","steering"))
    finally:r.close()

@pytest.mark.parametrize("value",([0.,-0.,1.,float("inf"),float("-inf"),float("nan")],
    tuple(range(20)),[True,False,None,2**63],[],{"secret":[1,2],"message":"Bearer abc","nested":[[1.,2.],[3.]]}))
def test_numeric_evidence_fast_path_preserves_original_encoding_and_budget(value):
    import pickle
    from teleop_v2.diagnostics import sanitized,SECRET_KEY
    import re
    # Exact original recursive algorithm is retained here as an independent oracle.
    def old(v,depth=0,budget=None):
        budget=[4096]if budget is None else budget;budget[0]-=1
        if depth>32 or budget[0]<0:raise ValueError("diagnostic_structure_limit")
        if isinstance(v,dict):
            if len(v)>4096 or any(not isinstance(k,str)or len(k)>256 for k in v):raise ValueError("diagnostic_key_limit")
            return {k:"[REDACTED]"if SECRET_KEY.search(k)else old(x,depth+1,budget)for k,x in v.items()}
        if isinstance(v,(list,tuple)):
            if len(v)>4096:raise ValueError("diagnostic_sequence_limit")
            return [old(x,depth+1,budget)for x in v]
        if isinstance(v,str):
            if len(v)>4096:raise ValueError("diagnostic_string_limit")
            return re.sub(r"(?i)(Bearer\s+)[A-Za-z0-9._~-]+",r"\1[REDACTED]",v)
        if v is None or isinstance(v,(int,float,bool)):return v
        raise ValueError("non_json_diagnostic_value")
    for depth in(0,31,32,33):
        for nodes in(0,1,2,7,4096):
            outcomes=[]
            for fn in(old,sanitized):
                budget=[nodes]
                try:outcomes.append(("ok",pickle.dumps(fn(value,depth,budget),protocol=5),budget))
                except ValueError as error:outcomes.append(("error",str(error),budget))
            assert outcomes[0]==outcomes[1]

@pytest.mark.parametrize("length",(4095,4096,4097))
def test_numeric_evidence_sequence_and_node_boundaries(length):
    from teleop_v2.diagnostics import sanitized
    values=[1.]*length
    if length==4095:
        budget=[4096];out=sanitized(values,_budget=budget)
        assert out==values and out is not values and budget==[0]
        values[0]=2.;assert out[0]==1.
    else:
        with pytest.raises(ValueError,match="diagnostic_sequence_limit"if length==4097 else"diagnostic_structure_limit"):
            sanitized(values)
class NumericSubclass(int):pass
def test_numeric_evidence_subclasses_and_nested_secrets_are_not_trusted():
    from teleop_v2.diagnostics import sanitized
    values=[NumericSubclass(3)]
    clean=sanitized({"authorization":values,"safe":values,"text":"Bearer abc"})
    assert clean["authorization"]=="[REDACTED]"and clean["text"]=="Bearer [REDACTED]"
    assert type(clean["safe"][0])is NumericSubclass and clean["safe"]is not values
