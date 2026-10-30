"""R16-R18/S05-S06 modeled snapshots, checker refusal, local Hold/recovery."""
from pathlib import Path
from dataclasses import replace
import os,sys,time,json
import numpy as np
import mujoco
import pytest
TASK=Path(__file__).resolve().parent.parent
CANDIDATE=Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE",str(TASK/"candidate")))
sys.path[:0]=[str(CANDIDATE/"src"),str(TASK/"minimal")]
from runtime import MinimalRuntime,configuration
from collision import ModeledCollision,CollisionResult
from test_runtime import rig,target

@pytest.fixture(scope="module")
def geometry():
    p=configuration(CANDIDATE).plant()
    return p,ModeledCollision(p.model,p.body_qids)


def test_pair_coverage_thresholds_and_exclusions(geometry):
    p,c=geometry;m=p.model.mj
    actual=set(zip(c.first,c.second));expected=set();interarm=[]
    masks=getattr(p.model,"collision_contype",m.geom_contype)
    affinities=getattr(p.model,"collision_conaffinity",m.geom_conaffinity)
    active=[i for i in range(m.ngeom) if masks[i] or affinities[i]]
    excluded=set(m.exclude_signature)
    for i,a in enumerate(active):
        ba=int(m.geom_bodyid[a]);wa=int(m.body_weldid[ba])
        for b in active[i+1:]:
            bb=int(m.geom_bodyid[b]);wb=int(m.body_weldid[bb])
            if wa==wb or (min(ba,bb)<<16)+max(ba,bb) in excluded:continue
            if wa and wb and (m.body_weldid[m.body_parentid[wa]]==wb or m.body_weldid[m.body_parentid[wb]]==wa):continue
            if not ((masks[a]&affinities[b]) or (masks[b]&affinities[a])):continue
            if (ba==0 and "wheel_link" in m.body(bb).name) or (bb==0 and "wheel_link" in m.body(ba).name):continue
            expected.add((a,b))
    assert actual==expected
    named={}
    for a,b,t in zip(c.first,c.second,c.thresholds):
        names=tuple(sorted((m.body(int(m.geom_bodyid[a])).name,m.body(int(m.geom_bodyid[b])).name)))
        named.setdefault(names,set()).add(float(t))
        if names[0].startswith("left_") and names[1].startswith("right_"):interarm.append((int(a),int(b)))
    assert len(interarm)>0
    assert named[("column_outer_link_1","head_link_1")]=={.001}
    assert named[("head_link_1","neck_base_link_1")]=={.003}
    assert named[("base_link","world")]=={.0003}
    interarm=set(interarm)
    assert all(t==.004 for a,b,t in zip(c.first,c.second,c.thresholds) if (int(a),int(b)) in interarm)
    assert set(np.unique(c.thresholds))=={.0003,.001,.003,.004}


def test_real_snapshot_and_exact_batch_agree_and_bind_next_reference(geometry):
    p,c=geometry;q=p.data.qpos.copy()
    assert c.check(q,q[c.qids]).accepted
    # Independent exact-distance batch bypasses the selected AABB partition.
    c.data.qpos[:]=q;mujoco.mj_kinematics(c.model,c.data)
    assert c.native.check(c.model,c.data,c.first,c.second,c.thresholds)[0]
    bad=q[c.qids].copy();bad[0]=np.nan
    assert c.check(q,bad).reason.startswith("collision_checker_invalid")
    # A lowered free root creates a real robot/environment threshold breach.
    lowered=q.copy();lowered[2]-=.3
    result=c.check(lowered)
    assert not result.accepted and result.reason=="collision_threshold"
    assert 0 in (int(c.model.geom_bodyid[g]) for g in result.pair)


def test_real_interarm_collision_is_in_checked_pairs(geometry,tmp_path):
    p,c=geometry;m=c.model
    ix=np.array([i for i,(a,b) in enumerate(zip(c.first,c.second))
        if {m.body(int(m.geom_bodyid[a])).name.split("_")[0],m.body(int(m.geom_bodyid[b])).name.split("_")[0]}=={"left","right"}])
    rng=np.random.default_rng(41);q=p.data.qpos.copy();found=None
    # Offline kinematic fixtures only: no plant state or actuator writes.
    for _ in range(300):
        q[p.model.qpos_ids]=rng.uniform(p.model.profile.lower,p.model.profile.upper)
        c.data.qpos[:]=q;mujoco.mj_kinematics(m,c.data)
        failed,margin,_,breach=c.native.partition(m,c.data,c.first[ix],c.second[ix],c.thresholds[ix],c.thresholds[ix])
        if breach:found=(q.copy(),int(ix[failed[0]]),margin);break
    assert found is not None
    q,index,margin=found
    assert margin<0
    assert not c.native.check(m,c.data,c.first[ix],c.second[ix],c.thresholds[ix])[0]
    # Full check may encounter a different hazard first; all inter-arm pairs
    # still participate, and a collision-free baseline cannot authorize it.
    assert not c.check(q).accepted
    ref=q[c.qids];result=c.check(p.data.qpos,ref)
    assert not result.accepted and result.snapshot=="next_reference"
    (tmp_path/"interarm-fixture.json").write_text(json.dumps(dict(qpos=q.tolist(),pair=[int(c.first[index]),int(c.second[index])],margin_m=margin)))


@pytest.mark.parametrize("threshold",[.004,.0003,.001,.003])
def test_exact_native_distance_threshold_on_real_shapes(geometry,threshold):
    _,selected=geometry
    # Free-root spheres exercise signed actual distances on both sides of
    # each declared threshold, independently of the full robot fixture.
    m=mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom type="sphere" size=".01"/><body pos=".1 0 0"><freejoint/><geom type="sphere" size=".01" mass="1"/></body></worldbody></mujoco>')
    d=mujoco.MjData(m);a=np.array([0],dtype=np.int64);b=np.array([1],dtype=np.int64);t=np.array([threshold])
    for offset,breach in [(-1e-6,True),(1e-6,False)]:
        d.qpos[0]=.02+threshold+offset;mujoco.mj_kinematics(m,d)
        failed,margin,_,actual=selected.native.partition(m,d,a,b,t,t)
        assert actual is breach
        if breach:assert failed.tolist()==[0] and margin<0


def test_invalid_checker_results_are_refused(geometry,monkeypatch):
    p,c=geometry
    with monkeypatch.context() as mp:
        mp.setattr(c.native,"partition",lambda *args:(np.array([],dtype=int),float("nan"),1,False))
        assert c.check(p.data.qpos).reason.startswith("collision_checker_invalid")
    for margin in (-1.,-float("inf")):
        with monkeypatch.context() as mp:
            mp.setattr(c.native,"partition",lambda *args:(np.array([],dtype=int),margin,0,False))
            assert c.check(p.data.qpos).reason.startswith("collision_checker_invalid")
    q=p.data.qpos.copy();q[0]=float("inf")
    assert c.check(q).reason.startswith("collision_checker_invalid")


def test_collision_hold_brakes_revokes_targets_and_requires_fresh_enable(rig,monkeypatch,tmp_path):
    """Clear geometry needs fresh Enable; explicit held-Y grab remains available."""
    rt,f=rig;f.acquire();target(rt,f,"left");target(rt,f,"right")
    rt.step();before=rt.body.state
    assert np.max(abs(before.velocity))>0
    original_deadline=rt.body.deadline("left")
    reason=CollisionResult(False,"collision_threshold","next_reference",(1,2),-.001)
    original=rt.collision.check
    monkeypatch.setattr(rt.collision,"check",lambda *args:reason)
    samples=[];rt.step(sink=lambda o,g,r,w:samples.append((o,g,r)))
    assert rt.collision_hold is reason and rt.status_label=="Holding" and not rt.faults
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert all(not c.grabbed and c.latest is None for c in rt.supervisor.channels.values())
    assert not rt.pending and rt.plant.support_enabled and rt.body.deadline("left")==original_deadline
    assert all(rt.body.mode(n)!="pursuit" for n in rt.sources)
    for side in ("left","right"):assert f.state("release",False,side).accepted
    # Failed checker cannot prevent the retained local numerical brake.
    for _ in range(16):
        started=time.monotonic();f.health();rt.step(sink=lambda o,g,r,w:samples.append((o,g,r)));time.sleep(max(0,.04-(time.monotonic()-started)))
    assert rt.body.at_rest and rt.wheels.at_rest and rt.at_rest(time.monotonic_ns())
    assert all(g.accepted for _,g,_ in samples)
    assert np.max(abs(rt.body.state.position-before.position))<.10
    f.state("y",True);assert not rt.supervisor.operator_enabled
    f.state("y",False);monkeypatch.setattr(rt.collision,"check",original)
    # Healthy geometry alone cannot restore Enable or the old targets.
    f.health();rt.step();assert rt.collision_hold is reason and not rt.supervisor.operator_enabled
    f.health();ack=f.state("y",True);assert ack.accepted and ack.reason=="enable_acknowledged",ack
    # Fresh Enable clears the hold but does not restore any previous targets,
    # grabs or calibration. The same physical Y hold may then select recovery.
    assert rt.collision_hold is None and not rt.collision_recovery
    assert rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert all(not c.grabbed and c.latest is None for c in rt.supervisor.channels.values())
    assert not rt.pending
    # Only a fresh direct measured-wrist grab under the held Y enters recovery.
    f.health();assert f.state("y",True).accepted
    from teleop_v2.actions import DirectSelectionWitness
    assert f.state("grip",True,"left").accepted
    edge=f.states[("grip","left")];point=rt.last_observation.wrists["left"][0]
    ack=f.action("begin_grab","left",presented_frame=f.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))
    assert ack.accepted and ack.reason=="recovery_grab_acknowledged",ack
    assert rt.collision_hold is None and rt.collision_recovery
    assert rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert rt.supervisor.channels["left"].grabbed and not rt.supervisor.channels["right"].grabbed
    assert all(c.latest is None for c in rt.supervisor.channels.values()) and not rt.pending
    assert f.state("y",False).accepted
    assert not rt.collision_recovery and rt.collision_hold is None
    assert rt.supervisor.operator_enabled and rt.supervisor.calibrated and rt.supervisor.channels["left"].grabbed
    assert rt.collision_checks>=2 and rt.collision_max_simulation_gap_s<=.0400000001
    (tmp_path/"hold-braking.json").write_text(json.dumps(dict(
        checks=rt.collision_checks,max_wall_gap_ns=rt.collision_max_wall_gap_ns,
        max_simulation_gap_s=rt.collision_max_simulation_gap_s,
        all_numerical_verdicts_accepted=all(g.accepted for _,g,_ in samples),
        max_reference_travel_rad=float(np.max(abs(rt.body.state.position[:14]-before.position[:14]))),
        recovered_by_fresh_y_grab=rt.collision_hold is None and rt.supervisor.channels["left"].grabbed)))


def test_checker_failure_preserves_stop_and_rejects_enable_and_park(rig,monkeypatch):
    rt,f=rig
    def broken(*args):raise RuntimeError("offline injected checker failure")
    monkeypatch.setattr(rt.collision,"check",broken)
    from teleop_v2.y_gesture import EnableDisableRequest
    now=time.monotonic_ns();req=EnableDisableRequest("disable",0,now,now,now,rt.operations.context())
    assert not rt.request_operation(req,now) and rt.collision_hold is not None
    assert rt.plant.support_enabled and not rt.operations.parking
    assert f.state("b",True).accepted and rt.supervisor.stop_latched
    rt.step();assert rt.plant.support_enabled and not rt.faults
    assert rt.status_label==rt.supervisor.status_label


def test_startup_unavailable_checker_never_enables(monkeypatch):
    import runtime
    from demo import Fixture
    def unavailable(*args):raise RuntimeError("offline missing checker")
    monkeypatch.setattr(runtime,"ModeledCollision",unavailable)
    with MinimalRuntime(configuration(CANDIDATE),workers=False) as rt:
        assert rt.collision is None and rt.collision_hold.reason.startswith("collision_checker_unavailable")
        f=Fixture(rt)
        for _ in range(6):
            started=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-started)))
        f.state("y",False);f.state("y",True)
        assert not rt.supervisor.operator_enabled and not rt.plant.support_enabled


def test_slow_real_geometry_result_keeps_its_collision_verdict(geometry,monkeypatch):
    # A delayed clear result is not a geometric hazard. A delayed breach must
    # still expose the actual pair/margin instead of hiding it as a timeout.
    import collision
    p,c=geometry;clock=iter([0,16_000_000,20_000_000,36_000_000])
    monkeypatch.setattr(collision.time,"monotonic_ns",lambda:next(clock))
    result=c.check(p.data.qpos)
    assert result.accepted and result.reason=="clear" and result.elapsed_ns==16_000_000
    q=p.data.qpos.copy();q[2]-=.3
    result=c.check(q)
    assert not result.accepted and result.reason=="collision_threshold"
    assert result.pair is not None and result.margin_m<0 and result.elapsed_ns==16_000_000


def test_input_expiring_during_slow_clear_check_cannot_authorize_pursuit(rig,monkeypatch):
    rt,f=rig;f.acquire();intent=target(rt,f,"left");rt.step();f.health()
    original=rt.collision.check;called=[];deadline=rt.body.deadline("left")
    def slow_check(*args):
        result=original(*args);assert result.accepted
        if not called:
            called.append(True);time.sleep(.205)
        return result
    monkeypatch.setattr(rt.collision,"check",slow_check)
    rows=[];rt.step(sink=lambda o,g,r,w:rows.append(rt.last_applied_interval))
    assert called and rows and rt.collision_hold is None and rt.plant.support_enabled
    assert all(next(a for a in row['axes'] if a[0]=='left')[1]!='pursuit' for row in rows)
    assert rt.body.deadline("left")==deadline and rt.arm_intents['left'].source is intent.source
    assert not rt.faults
