"""Focused behavior checks for the isolated owner, with explicit private imports."""
from pathlib import Path
import sys,time,os
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
TASK=Path(__file__).resolve().parent.parent
CANDIDATE=Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE",str(TASK/"candidate")))
sys.path.insert(0,str(CANDIDATE/"src"));sys.path.insert(0,str(TASK/"minimal"))
import teleop_v2
assert Path(teleop_v2.__file__).resolve().is_relative_to(CANDIDATE/"src")
from runtime import MinimalRuntime,configuration
from demo import Fixture
from teleop_v2.domain import Intent,SourceTime
from teleop_v2.mapping import Pose,matrix_quaternion
from teleop_v2.actions import DirectSelectionWitness
from teleop_v2.body_inputs import BodyControls
from teleop_v2.workers import Result

@pytest.fixture
def rig():
    rt=MinimalRuntime(configuration(CANDIDATE),workers=False);f=Fixture(rt)
    for _ in range(6):
        started=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-started)))
    assert not rt.faults and not rt.plant.support_enabled
    assert f.state("y",False).accepted
    ack=f.state("y",True);assert ack.accepted and ack.reason=="enable_acknowledged",ack
    f.state("y",False);f.health();assert f.action("calibrate").accepted;f.health();assert f.state("y",False).accepted
    try:yield rt,f
    finally:rt.close()

def target(rt,f,side,offset=.3):
    pose=rt.model.wrist_poses(rt.last_observation.qpos)[side]
    intent=Intent(side,"operator",rt.supervisor.stamp(side),1,f.proof.map(time.monotonic_ns(),time.monotonic_ns()),
        Pose(tuple(pose.translation),matrix_quaternion(pose.rotation)),f.frame,"sim")
    assert rt.supervisor.submit_intent(intent,time.monotonic_ns())
    q=rt.body.state.position[:7 if side=="left" else 14].copy() if side=="left" else rt.body.state.position[7:14].copy()
    q[0]+=offset if side=="left" else -offset
    rt._replace(side,q,intent.source,time.monotonic_ns());rt.arm_intents[side]=intent
    return intent

def test_direct_acquisition_requires_current_grip_point_proximity(rig):
    rt,f=rig;f.state("grip",True,"left");edge=f.states[("grip","left")]
    p=rt.last_observation.wrists["left"][0]
    ack=f.action("begin_grab","left",presented_frame=f.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(p+1)))
    assert not ack.accepted and not rt.supervisor.channels["left"].grabbed
    f.state("release",False,"left");f.acquire()
    assert all(c.grabbed for c in rt.supervisor.channels.values())

def test_release_brakes_only_its_arm_without_homing_or_disabling(rig):
    rt,f=rig;f.acquire();target(rt,f,"left");target(rt,f,"right")
    rt.step();before=rt.body.state.position.copy();assert f.state("release",False,"left").accepted
    rt.step()
    assert rt.body.mode("left")!="pursuit" and rt.body.mode("right")=="pursuit"
    assert rt.plant.support_enabled and rt.supervisor.operator_enabled
    assert np.max(abs(rt.body.state.position[:7]-before[:7]))<.1
    assert not rt.faults


def test_fault_restart_y_needs_a_fresh_release_and_continuous_hold(rig, monkeypatch):
    rt, _ = rig
    rt.interactive_preview = True
    rt.faults.append({'reason': 'measured_numerical_limits'})
    leases = {}
    left_tracked = True

    def fresh(stream, pressed, when):
        if stream == 'tracking:left':
            return left_tracked
        if stream != 'y:global':
            return True
        prior = leases.get(stream)
        return prior is not None and prior.pressed == pressed and when - prior.source.original < 200_000_000

    monkeypatch.setattr(rt.actions, '_leases', leases)
    monkeypatch.setattr(rt.actions, '_fresh_state', fresh)

    def sample(pressed, generation, edge, stamp):
        source = SourceTime('fixture', stamp, stamp, stamp, stamp + 200_000_000)
        action = SimpleNamespace(pressed=pressed, edge_generation=generation, edge_source_ns=edge, source=source)
        assert rt._observe_recovery_y(action, source, stamp)
        leases['y:global'] = action

    start = 10_000_000_000
    for i in range(32):
        sample(True, 1, start, start + i * 100_000_000)
    assert not rt.restart_requested  # Holding from before the fault is insufficient.
    sample(False, 2, start + 3_200_000_000, start + 3_200_000_000)
    edge = start + 3_300_000_000
    for i in range(21):
        sample(True, 3, edge, edge + i * 100_000_000)
    left_tracked = False
    sample(True, 3, edge, edge + 2_100_000_000)
    left_tracked = True
    for i in range(22, 35):
        sample(True, 3, edge, edge + i * 100_000_000)
    assert not rt.restart_requested
    release = edge + 3_500_000_000
    sample(False, 4, release, release)
    edge = release + 100_000_000
    for i in range(30):
        sample(True, 5, edge, edge + i * 100_000_000)
    assert not rt.restart_requested
    sample(True, 5, edge, edge + 3_000_000_000)
    assert rt.restart_requested

def test_original_expiry_is_never_renewed_by_reference_replacement(rig):
    rt,f=rig;f.acquire();intent=target(rt,f,"left");original=rt.body.deadline("left")
    time.sleep(.205);f.health();rt.step()
    assert rt.body.mode("left")!="pursuit" and rt.body.deadline("left")==original
    assert rt.arm_intents["left"].source is intent.source

def test_stop_after_native_binding_is_fenced_before_ordinary_actuation(rig):
    rt,f=rig
    assert f.action("head",presented_frame=f.shown(),head_orientation=(0.,0.,0.,1.)).accepted
    bind=rt._bind_interval;called=[]
    def stopped_binding(*args,**kwargs):
        bind(*args,**kwargs)
        if not called:
            assert rt.body.mode("head")=="pursuit"
            called.append(True);assert f.state("b",True).accepted
    rt._bind_interval=stopped_binding
    samples=[];rt.step(sink=lambda o,g,r,w:samples.append((o,r)))
    assert called==[True]
    assert rt.supervisor.stop_latched and all(rt.body.mode(n)!="pursuit" for n in rt.sources)
    assert rt.wheels.reference.mode!="pursuit"
    assert max(abs(r.velocity).max() for _,r in samples)==0.
    assert rt.plant.support_enabled and not rt.faults

def test_direct_sticks_require_independent_current_neutral_without_click(rig):
    rt,f=rig
    def controls(left,right,r3=False):
        return f.action("body",presented_frame=f.shown(),body_controls=BodyControls(left,right,False,r3))
    assert controls((0.,-.8),(0.,-.8),True).accepted
    v=rt._fresh_body(time.monotonic_ns());assert not v.base_active and not v.torso_active
    assert controls((0.,-.8),(0.,0.)).accepted
    assert controls((0.,-.8),(0.,-.8)).accepted
    v=rt._fresh_body(time.monotonic_ns());assert not v.base_active and v.torso_active
    assert 0<v.lift_m_s<=.02
    assert controls((0.,0.),(0.,-.8),True).accepted
    assert controls((0.,-.8),(0.,-.8)).accepted
    v=rt._fresh_body(time.monotonic_ns());assert v.base_active and v.torso_active
    assert controls((0.,-.8),(0.,0.),True).accepted
    v=rt._fresh_body(time.monotonic_ns());assert v.base_active and not v.torso_active


def test_no_click_torso_actuates_then_neutral_and_expiry_brake_locally(rig):
    rt,f=rig;rows=[]
    def cycle(up=None):
        begin=time.monotonic();f.health()
        if up is not None:
            assert f.action("body",presented_frame=f.shown(),body_controls=BodyControls((0.,0.),(0.,up),False,False)).accepted
        rt.step(sink=lambda o,g,r,w:rows.append((o.body.position[16],o.body.velocity[16],g.accepted)))
        time.sleep(max(0,.04-(time.monotonic()-begin)))
    cycle(0.);start=rt.last_observation.qpos[rt.plant.body_qids[16]]
    for _ in range(18):cycle(-.7)
    assert rt.last_observation.qpos[rt.plant.body_qids[16]]-start>.004
    cycle(0.)
    assert not rt._fresh_body(time.monotonic_ns()).torso_active
    for _ in range(10):cycle(0.)
    assert abs(rt.last_observation.qvel[rt.plant.body_dofs[16]])<.002
    for _ in range(8):cycle(-.7)
    from teleop_v2.actions import decode_action
    old=rt._fresh_body(time.monotonic_ns());assert old.torso_active
    old_wire=decode_action(bytes.fromhex(list(f.command_rows)[-1]["raw_hex"]))
    assert (old.source.original,old.sequence)==(old_wire.source_time_ns,old_wire.sequence)
    context=rt._body_context()
    original=rt.body.deadline("torso");assert original==old.source.earliest_ns+200_000_000
    for _ in range(14):cycle()
    expired=rt._fresh_body(time.monotonic_ns())
    assert rt.body.deadline("torso")==original and rt.body.mode("torso")!="pursuit"
    assert rt.sources["torso"] is old.source and expired.source is None and not expired.torso_active
    assert rt._body_context()==context
    assert abs(rt.last_observation.qvel[rt.plant.body_dofs[16]])<.002
    cycle(-.7);fresh=rt._fresh_body(time.monotonic_ns())
    new_wire=decode_action(bytes.fromhex(list(f.command_rows)[-1]["raw_hex"]))
    assert (fresh.source.original,fresh.sequence)==(new_wire.source_time_ns,new_wire.sequence)
    assert fresh.torso_active and fresh.source.original>old.source.original and fresh.sequence>old.sequence
    assert rt._body_context()==context and rt.body.mode("torso")=="pursuit"
    assert rt.sources["torso"] is fresh.source and rt.body.deadline("torso")==fresh.source.earliest_ns+200_000_000
    cycle(0.);cycle(-.7);assert rt._fresh_body(time.monotonic_ns()).torso_active
    assert rows and all(ok for _,_,ok in rows) and not rt.faults
    print({"no_click_torso_excursion_m":max(q for q,_,_ in rows)-start,"physics_intervals":len(rows),"peak_lift_velocity_m_s":max(abs(v) for _,v,_ in rows),"faults":rt.faults,"R3":False})


def test_late_ik_result_never_replaces_executing_state(rig):
    rt,f=rig;f.acquire();intent=target(rt,f,"left")
    before=rt.body.state
    now=time.monotonic_ns();deadline=now-1;identity="late-fixture"
    result=Result(identity,deadline,now-4,deadline,dict(accepted=True,target=[0.]*7,
        configuration=rt.configuration.identity,model=rt.model.identity),None)
    fake=SimpleNamespace(poll=lambda:result,submit=lambda job:False)
    rt.workers={"left":fake};rt.pending["left"]=(identity,intent,now-40_000_001,deadline)
    try:
        rt._arms(now);assert rt.body.state is before and rt.stats["ik_refusals"]==1
    finally:rt.workers={}

def test_park_aborts_on_view_expiry_and_keeps_support(rig):
    rt,f=rig
    # The gesture is covered by unchanged YGesture tests; this check starts at
    # its real authenticated request boundary without waiting three seconds.
    from teleop_v2.y_gesture import EnableDisableRequest
    now=time.monotonic_ns()
    req=EnableDisableRequest(kind="disable",edge_generation=0,edge_original_ns=now,source_original_ns=now,recognized_ns=now,context=rt.operations.context())
    assert rt.request_operation(req,now)
    admitted=rt.operations.operation.deadline_ns
    rt.supervisor.presentation=replace(f.frame,valid_until_ns=now)
    rt.step()
    assert not rt.operations.parking and rt.operations.phase=="supported_hold"
    assert rt.operations.operation.deadline_ns==admitted and rt.plant.support_enabled

def test_three_second_y_finishes_park_after_release_and_observes_motor_off(rig):
    rt,f=rig;native=rt.native;context=native.driver.ctx
    assert f.action("head",presented_frame=f.shown(),head_orientation=(0.,0.,0.,1.)).accepted
    rt.step()
    assert f.state("y",True).accepted
    admitted=False;deadline=time.monotonic()+4.
    while time.monotonic()<deadline:
        begin=time.monotonic();f.health();ack=f.state("y",True)
        rt.step()
        if ack.reason=="disable_requested":admitted=True;break
        time.sleep(max(0,.04-(time.monotonic()-begin)))
    assert admitted and rt.operations.parking,(ack,rt.faults,vars(f.dispatch.y_gesture))
    original_deadline=rt.operations.operation.deadline_ns
    f.health();f.state("y",False)
    deadline=time.monotonic()+6.
    while rt.operations.parking and time.monotonic()<deadline:
        begin=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-begin)))
    assert rt.operations.phase=="parked_disabled",rt.operations.reason
    assert rt.operations.operation.deadline_ns==original_deadline
    assert not rt.plant.support_enabled and not rt.supervisor.operator_enabled
    assert np.all(rt.plant.data.actuator_force==0) and not rt.faults
    assert rt.native is native and native.driver.ctx==context
    for _ in range(6):
        began=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-began)))
    f.health();assert f.state('y',False).accepted
    assert f.state('y',True).reason=='enable_acknowledged'
    assert rt.native is native and native.driver.ctx==context and rt.plant.support_enabled

def test_b_reset_keeps_support_and_requires_release_then_fresh_y(rig):
    rt,f=rig;assert f.state("b",True).accepted;rt.step();f.health()
    assert f.state("b",False).accepted
    for _ in range(6):
        begin=time.monotonic();f.health();assert f.state("b",False).accepted;rt.step();time.sleep(max(0,.04-(time.monotonic()-begin)))
    assert rt.at_rest(time.monotonic_ns())
    ack=f.state("b",True);assert ack.accepted,ack
    began=time.monotonic()
    while time.monotonic()-began<2.05:
        begin=time.monotonic();f.health();assert f.state("b",True).accepted;rt.step()
        time.sleep(max(0,.04-(time.monotonic()-begin)))
    ack=f.state("b",False);assert ack.accepted and ack.reason=="reset_acknowledged",ack
    assert not rt.supervisor.stop_latched and not rt.supervisor.operator_enabled
    assert not rt.supervisor.calibrated and rt.plant.support_enabled
    f.health();assert f.state("y",True).reason!="enable_acknowledged"
    assert f.state("y",False).accepted
    assert f.state("y",True).reason=="enable_acknowledged"
    assert not any(c.grabbed for c in rt.supervisor.channels.values())
    f.health();assert f.action("calibrate").accepted;f.health()
    for up,active in ((-.8,False),(0.,False),(-.8,True)):
        assert f.action("body",presented_frame=f.shown(),body_controls=BodyControls((0.,-.8),(0.,up),False,False)).accepted
        v=rt._fresh_body(time.monotonic_ns());assert v.torso_active is active and not v.base_active



def test_new_session_deflection_cannot_reuse_previous_stick_arming(rig):
    rt,f=rig
    def controls(up):
        return f.action("body",presented_frame=f.shown(),body_controls=BodyControls((0.,-.8),(0.,up),False,False))
    assert controls(0.).accepted and controls(-.8).accepted
    assert rt._fresh_body(time.monotonic_ns()).torso_active
    old=rt.supervisor.session_epoch
    assert rt.supervisor.disconnect(old,time.monotonic_ns())
    assert not rt._fresh_body(time.monotonic_ns()).torso_active
    assert rt.supervisor.connect("operator","replacement-session",time.monotonic_ns(),authenticated=True)
    for _ in range(6):
        begin=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-begin)))
    f.health();assert f.state("y",False).accepted
    ack=f.state("y",True);assert ack.reason=="enable_acknowledged",ack
    f.state("y",False);f.health();assert f.action("calibrate").accepted;f.health()
    assert controls(-.8).accepted
    v=rt._fresh_body(time.monotonic_ns());assert not v.base_active and not v.torso_active
    assert controls(0.).accepted and controls(-.8).accepted
    v=rt._fresh_body(time.monotonic_ns());assert not v.base_active and v.torso_active


def test_32s_source_stop_occurs_during_demand_and_keeps_16s_source_family():
    from demo import arm_posture,course_arm_time
    q=np.zeros(20)
    for t in np.linspace(0.,16.,81):
        assert np.array_equal(arm_posture(q,t),arm_posture(q,course_arm_time(t,16.)))
    t=30.;dt=.001
    velocity=(arm_posture(q,course_arm_time(t,32.))-arm_posture(q,course_arm_time(t-dt,32.)))/dt
    assert abs(velocity[0])>.1 and abs(velocity[7])>.1
    assert max(abs(velocity))<.70
