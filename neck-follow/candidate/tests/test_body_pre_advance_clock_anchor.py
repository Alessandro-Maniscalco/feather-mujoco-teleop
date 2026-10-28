"""A later resubmission must predict the same conservative expiry quantums."""
import pytest
from teleop_v2.body_groups import GROUPS,context_key,predict_context,reference_context,GroupProfile
from teleop_v2.motion import PolynomialTrajectory,PolynomialPhase
from teleop_v2.wheel_motion import predict_context as wheel_prediction
from test_body_pre_advance_retirement import cfg,inputs,setup

@pytest.mark.parametrize("elapsed_ns,wall_overrun",[(1_000_000,False),(5_000_000,False),(11_000_000,False),(5_000_000,True)])
def test_late_resubmission_uses_original_snapshot_clock_for_all_physics_expiry(cfg,monkeypatch,elapsed_ns,wall_overrun):
    import teleop_v2.body_runtime as module
    r,start,old=setup(cfg);clock=[start];snapshots=[];boundaries=[]
    ref=r.body._refs["right"]
    path=PolynomialTrajectory(.1,tuple((PolynomialPhase(.1,float(q),0.,0.,.5 if i==0 else 0.),)
        for i,q in enumerate(ref.state.position)))
    from teleop_v2.body_polynomial_codec import encode
    deadline=start+22_500_000
    ref.commit(path,deadline,pursuit_budget_ns=24_000_000);r.body._bytes["right"]=encode(path)
    wheel_path=PolynomialTrajectory(.1,tuple((PolynomialPhase(.1,float(q),0.,0.,.5),)
        for q in r.wheels.state.position))
    r.wheels.reference.commit(wheel_path,deadline,pursuit_budget_ns=24_000_000)
    r.wheels.path_bytes=encode(wheel_path)
    def now():clock[0]+=1000;return clock[0]
    monkeypatch.setattr(module.time,"monotonic_ns",now)
    poll=r._poll;calls=[]
    def polling(when):
        calls.append(when);poll(when)
        if len(calls)==1:clock[0]+=elapsed_ns
    r._poll=polling
    schedule=r._schedule
    def scheduling(when):
        schedule(when)
        if r.pending is not old and r.pending is not None:snapshots.append(r.pending.snapshot)
    r._schedule=scheduling
    advance=r.body.advance
    def advancing(now_ns,**kw):
        boundaries.append(kw["boundary_ns"])
        result=advance(now_ns,**kw)
        if wall_overrun and len(boundaries)==4:clock[0]+=30_000_000
        return result
    r.body.advance=advancing
    try:
        r.step(owner_started_ns=start)
        assert len(snapshots)==1 and r.body._step_index==20
        snap=snapshots[0];assert start+elapsed_ns<=snap.submitted_ns<start+elapsed_ns+100_000
        predicted={n:predict_context(c,snap.delay_s,snap.submitted_ns,GroupProfile(r.body_profile,n))
            for n,c in snap.contexts}
        actual={n:reference_context(r.body._refs[n],r.body._bytes[n])for n in GROUPS}
        at=snap.submitted_ns+round(snap.delay_s*1e9)
        ws=r.pending.wheel_snapshot
        wheel_predicted=wheel_prediction(ws.context,ws.delay_s,ws.submitted_ns,r.dynamics.wheels)
        wheel_actual=reference_context(r.wheels.reference,r.wheels.path_bytes)
        wheel_matches=context_key({"wheels":wheel_actual},at,0.,names=("wheels",))==context_key(
            {"wheels":wheel_predicted},at,0.,names=("wheels",))
        assert wheel_matches is (not wall_overrun)
        assert r.wheels.reference.deadline_ns==deadline
        matches=context_key(actual,at,0.)==context_key(predicted,at,0.)
        assert matches is (not wall_overrun)
        if wall_overrun:
            assert boundaries[4]>=start+elapsed_ns+32_000_000
            assert actual["right"].mode!="pursuit"
        else:
            assert all(snap.submitted_ns+(i+1)*2_000_000<=b<snap.submitted_ns+(i+1)*2_000_000+100_000 for i,b in enumerate(boundaries))
        assert r.body.deadline("right")==deadline
        assert r.pending.worker_deadline_ns-snap.submitted_ns==40_000_000
        assert r.stats["commits"]==0 and r.stats["late"]==1
        assert not r._guard_latched
    finally:r.close()
