"""Manual recovery permission and native original held-Y expiry; MuJoCo only."""
import time
import numpy as np
import pytest
from collision import CollisionResult
from test_runtime import rig,target

HAZARD=CollisionResult(False,'collision_threshold','measured',(1,2),-.001)

def enter(rt,f,monkeypatch):
    native=rt.native
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    f.health();f.state('y',False)
    # Neither long hold nor stationary admission is needed. Fresh direct
    # measured geometry plus physical Y/grip supplies the actual entry.
    rt.supervisor.auxiliary_rest_check=lambda now:False
    ack=f.state('y',True)
    assert ack.accepted and not rt.collision_recovery and not rt.supervisor.operator_enabled
    f.acquire()
    assert rt.native is native  # Collision recovery alone preserves native continuity.
    assert rt.collision_recovery and rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert rt.operations.reason=='collision_recovery_held_y'
    assert rt._recovery_valid(time.monotonic_ns())
    f.health();assert f.state('y',True).accepted

def test_held_recovery_moves_under_joint_limits_without_suppressing_diagnostics(rig,monkeypatch):
    rt,f=rig;enter(rt,f,monkeypatch);start=rt.last_observation.arm_position.copy();target(rt,f,'left',.2)
    for _ in range(6):
        began=time.monotonic();f.health();assert f.state('y',True).accepted
        rt.step()
        assert rt.collision_result==HAZARD and rt.collision_recovery and not rt.faults
        assert rt.operations.phase=='enabled' and not rt.operations.parking
        time.sleep(max(0,.04-(time.monotonic()-began)))
    assert np.max(abs(rt.last_observation.arm_position-start))>.005
    assert np.max(abs(rt.last_observation.arm_velocity))<=1.2+1e-8
    # Release revokes immediately even though a new operation ACK requires
    # released grips/neutral input. No positive release ACK grants authority.
    f.state('y',False)
    assert not rt.collision_recovery and not rt.supervisor.operator_enabled
    rt._fence(time.monotonic_ns())
    assert not rt.collision_recovery and not rt.supervisor.operator_enabled
    assert rt.operations.phase=='supported_hold' and rt.plant.support_enabled
    assert rt.body.mode('left')!='pursuit'
    assert not any(c.grabbed for c in rt.supervisor.channels.values())

@pytest.mark.parametrize('loss',['expiry','expiry_then_renewal','focus','tracking','focus_roundtrip','tracking_roundtrip','stop','fault','session','feedback','video'])
def test_other_authority_losses_cannot_be_bypassed(rig,monkeypatch,loss):
    rt,f=rig;enter(rt,f,monkeypatch);target(rt,f,'left',.2)
    if loss=='expiry':
        time.sleep(.205);f.health()  # No new Y acquisition.
    elif loss=='expiry_then_renewal':
        time.sleep(.205);f.health();f.state('y',True)
    elif loss=='focus':assert f.state('focus',False).accepted
    elif loss=='tracking':assert f.state('tracking',False,'left').accepted
    elif loss=='focus_roundtrip':
        assert f.state('focus',False).accepted;assert f.state('focus',True).accepted
    elif loss=='tracking_roundtrip':
        assert f.state('tracking',False,'left').accepted;assert f.state('tracking',True,'left').accepted
    elif loss=='stop':assert f.state('b',True).accepted
    elif loss=='fault':rt.external_fault('injected_plant_fault',time.monotonic_ns())
    elif loss in ('feedback','video'):
        from dataclasses import replace
        from teleop_v2.domain import SourceTime
        now=time.monotonic_ns();age=250_000_001 if loss=='feedback' else 500_000_001
        stale=SourceTime('local-monotonic',now-age,now-age,now+1_000_000_000)
        if loss=='feedback':
            channel=rt.supervisor.channels['left']
            channel.observation=replace(channel.observation,field_times=(stale,)*3)
        else:f.records[f.ref]=stale
    else:rt.supervisor.disconnect(rt.supervisor.session_epoch,time.monotonic_ns())
    rt._fence(time.monotonic_ns())
    assert not rt.collision_recovery and not rt.supervisor.operator_enabled
    assert rt.plant.support_enabled and rt.body.mode('left')!='pursuit'

def test_native_row_cannot_outlive_original_y_hold_without_owner_help(rig,monkeypatch):
    rt,f=rig;enter(rt,f,monkeypatch);target(rt,f,'left',.2)
    source=rt._recovery_y_source(time.monotonic_ns());deadline=source.earliest_ns+200_000_000
    rt.native.flush();health,_=rt.native.feedback()
    assert np.all(health<=deadline)
    row=rt.native.driver.run(steps=20,delay_us=20000)
    # This bypasses Python fences deliberately. The unchanged C executor must
    # brake within the row when its supplied original-Y health expires.
    seen=False
    for stamp in row['stamps']:
        if stamp[0]>=deadline:
            seen=True;assert not any(stamp[143:150]==1)
    assert seen

def test_normal_clear_enable_does_not_enter_override(rig):
    rt,f=rig
    assert not rt.collision_recovery
    assert rt._recovery_y_source(time.monotonic_ns())is None

def test_clear_y_release_keeps_enable_calibration_and_grab(rig,monkeypatch):
    rt,f=rig;enter(rt,f,monkeypatch);target(rt,f,'left',.2)
    before=rt.supervisor.stamp('left')
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:CollisionResult(True,'clear','measured'))
    ack=f.state('y',False)
    assert ack.accepted and not rt.collision_recovery
    assert rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert rt.supervisor.channels['left'].grabbed and rt.supervisor.stamp('left')==before
    assert rt.operations.phase=='enabled' and rt.collision_hold is None

def test_normal_enabled_fresh_y_then_grab_enters_override(rig):
    rt,f=rig
    assert f.state('y',True).accepted
    assert not rt.collision_recovery
    f.acquire()
    assert rt.collision_recovery and rt.operations.reason=='collision_recovery_held_y'

def test_moving_collision_recovery_keeps_current_native_and_reference_state(rig,monkeypatch):
    rt,f=rig;f.acquire();target(rt,f,'left',.2);rt.step()
    assert np.max(abs(rt.last_observation.arm_velocity))>.0001
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    native=rt.native
    reference=tuple(x.copy() for x in (rt.body.state.position,rt.body.state.velocity,rt.body.state.acceleration))
    for side in ('left','right'):f.state('release',False,side)
    f.health();f.state('y',False);f.state('y',True);f.acquire()
    assert rt.collision_recovery and rt.native is native
    assert native.stop_generation==rt.supervisor.stop_generation
    for before,after in zip(reference,(rt.body.state.position,rt.body.state.velocity,rt.body.state.acceleration)):
        assert np.array_equal(before,after)

def test_grip_before_y_needs_no_second_long_enable_gesture(rig,monkeypatch):
    rt,f=rig;monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns());f.health();f.state('y',False)
    assert f.state('grip',True,'left').accepted
    assert f.state('y',True).accepted
    edge=f.states[('grip','left')];point=rt.last_observation.wrists['left'][0]
    from teleop_v2.actions import DirectSelectionWitness
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))
    assert ack.accepted and ack.reason=='recovery_grab_acknowledged'
    assert rt.collision_recovery and rt.supervisor.channels['left'].grabbed

def test_lost_recovery_y_cannot_be_reused_with_fresh_grip(rig,monkeypatch):
    rt,f=rig;enter(rt,f,monkeypatch)
    time.sleep(.205);f.health();f.state('y',True);rt._fence(time.monotonic_ns())
    assert not rt.collision_recovery
    for side in ('left','right'):f.state('release',False,side)
    f.health();f.state('y',True);f.state('grip',True,'left')
    edge=f.states[('grip','left')];point=rt.last_observation.wrists['left'][0]
    from teleop_v2.actions import DirectSelectionWitness
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))
    assert not ack.accepted and not rt.collision_recovery

def test_collision_stop_reset_then_fresh_y_grab_and_clear_release(rig,monkeypatch):
    """Reset grants no motion and does not need collision clearance."""
    rt,f=rig
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    assert f.state('b',True).reason=='stopped'
    stopped_native=rt.native
    f.health();f.state('y',True);rt._fence(time.monotonic_ns())
    assert rt.supervisor.stop_latched and not rt.collision_recovery
    assert not rt.supervisor.operator_enabled
    assert rt.native is stopped_native
    for side in ('left','right'):f.state('release',False,side)
    f.state('y',False)
    def cycle(held_b=False):
        began=time.monotonic();f.health()
        if held_b:f.state('b',True)
        rt.step();time.sleep(max(0,.04-(time.monotonic()-began)))
    end=time.monotonic()+2
    while not rt.at_rest(time.monotonic_ns()) and time.monotonic()<end:cycle()
    assert rt.at_rest(time.monotonic_ns()) and not rt.faults
    stopped_native=rt.native
    assert stopped_native.stop_generation!=rt.supervisor.stop_generation
    assert f.state('b',False).accepted
    cycle();ack=f.state('b',True)
    assert ack.accepted and rt.supervisor._gesture_start is not None,ack
    end=time.monotonic()+2.05
    while time.monotonic()<end:cycle(True)
    f.health();ack=f.state('b',False)
    assert ack.accepted and ack.reason=='reset_acknowledged',ack
    assert not rt.supervisor.stop_latched
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert rt.native is stopped_native  # Reset itself cannot restart native execution.
    assert rt.collision_hold is not None and rt._collision_check()==HAZARD
    assert rt.plant.support_enabled and not any(c.grabbed for c in rt.supervisor.channels.values())
    assert all(rt.body.mode(n)!='pursuit' for n in rt.sources)
    f.health();assert f.state('y',False).accepted
    assert f.state('y',True).accepted
    f.acquire()
    assert rt.collision_recovery and rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert all(c.grabbed for c in rt.supervisor.channels.values())
    assert rt.native is stopped_native and stopped_native.driver.ctx
    assert rt.native.stop_generation==rt.supervisor.stop_generation
    assert rt.native.stop_generation==rt.supervisor.stop_generation
    origin=rt.last_observation.arm_position.copy()
    target(rt,f,'left',.1)
    for _ in range(4):
        began=time.monotonic();f.health();assert f.state('y',True).accepted
        rt.step();assert rt.body.mode('left')=='pursuit'
        time.sleep(max(0,.04-(time.monotonic()-began)))
    assert np.max(abs(rt.last_observation.arm_position-origin))>.0001
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:CollisionResult(True,'clear','measured'))
    assert f.state('y',False).accepted
    assert not rt.collision_recovery and rt.collision_hold is None
    assert rt.supervisor.operator_enabled and rt.supervisor.calibrated
    assert all(c.grabbed for c in rt.supervisor.channels.values())
    f.health();target(rt,f,'right',.1)
    assert rt.body.mode('right')=='pursuit'
    rt.step()
    assert rt.body.mode('right')=='pursuit' and not rt.faults,dict(
        enabled=rt.supervisor.operator_enabled,calibrated=rt.supervisor.calibrated,
        collision_hold=rt.collision_hold,collision_result=rt.collision_result,
        reasons=[c.reason for c in rt.supervisor.channels.values()],
        common=rt.supervisor._common_reason(),events=list(rt.events)[-3:])


@pytest.mark.parametrize('with_monitor',[False,True])
def test_native_coverage_hold_recovers_with_fresh_y_grab_without_b(rig,monkeypatch,with_monitor):
    rt,f=rig;f.acquire();target(rt,f,"left",.2)
    rt.step()
    native=rt.native;driver=native.driver
    driver.set_collision_coverage(0)
    f.health();rt.step()
    assert driver.lib.driver_fault(driver.ctx)==128 and not rt.faults
    assert rt.collision_hold.reason=="collision_coverage_expired"
    assert not rt.supervisor.stop_latched and rt.supervisor.stop_generation==native.stop_generation
    reference=tuple(x.copy() for x in (rt.body.state.position,rt.body.state.velocity,rt.body.state.acceleration))
    assert np.max(abs(reference[1]))>0  # Recovery is admitted during braking.
    if with_monitor:
        from types import SimpleNamespace
        from collision_monitor import Coverage
        o=rt.last_observation
        coverage=Coverage(True,'collision_threshold',o.revision,o.sample_ns,o.simulation_time_s,
            time.monotonic_ns(),o.sample_ns+80_000_000,HAZARD)
        rt.collision_monitor=SimpleNamespace(accepted=1,ready=True,submit=lambda *a,**kw:True,
            poll=lambda **kw:coverage,evidence=lambda:dict(fixture='persistent collision diagnostic'),
            close=lambda:dict(closed=True))
    for side in ("left","right"):f.state("release",False,side)
    enter(rt,f,monkeypatch)
    assert rt.native is native and rt.native.driver is driver
    for before,after in zip(reference,(rt.body.state.position,rt.body.state.velocity,rt.body.state.acceleration)):
        assert np.array_equal(before,after)
    target(rt,f,"left",.1)
    f.health();f.state("y",True);rt.step()
    assert rt.collision_recovery and rt.body.mode("left")=="pursuit"
    assert driver.lib.driver_fault(driver.ctx)==0 and not rt.faults
    if with_monitor:assert rt.collision_coverage.hold and rt.collision_result==HAZARD



@pytest.mark.parametrize('blocker',['stop','numerical','expired_y','future_y'])
def test_native_collision_recovery_cannot_clear_other_faults_or_invalid_y(rig,blocker):
    rt,f=rig;driver=rt.native.driver
    driver.set_collision_coverage(0)
    if blocker=='numerical':rt.plant.data.qvel[rt.plant.body_dofs[0]]=2.
    row=driver.run(steps=1)
    assert row['fault']&128
    if blocker=='stop':driver.signal(stop=True)
    if blocker=='numerical':assert row['fault']&~128
    deadline=time.monotonic_ns()+150_000_000
    if blocker=='expired_y':deadline=time.monotonic_ns()
    if blocker=='future_y':deadline=time.monotonic_ns()+201_000_000
    assert not driver.recover_collision(deadline)
    assert driver.lib.driver_fault(driver.ctx)==row['fault']
    assert driver.run(steps=1)['fault']&128


def test_native_ordinary_coverage_renewal_and_y_alone_cannot_clear_hold(rig):
    rt,f=rig;f.acquire();target(rt,f,'left',.2)
    driver=rt.native.driver;driver.set_collision_coverage(0)
    f.health();rt.step()
    assert driver.lib.driver_fault(driver.ctx)==128
    driver.set_collision_coverage(time.monotonic_ns()+80_000_000)
    f.health();f.state('y',False);f.state('y',True)
    rt.step()
    assert driver.lib.driver_fault(driver.ctx)==128
    assert not rt.supervisor.operator_enabled and not rt.collision_recovery
    assert all(not c.grabbed for c in rt.supervisor.channels.values())


def test_failed_native_recovery_clear_fences_provisional_grab_and_enable(rig,monkeypatch):
    rt,f=rig
    monkeypatch.setattr(rt,'_collision_check',lambda reference=None:HAZARD)
    rt._collision_hold(HAZARD,time.monotonic_ns())
    rt.native.driver.signal(stop=True)  # Independent native Stop cannot be cleared.
    f.health();f.state('y',False);f.state('y',True);f.state('grip',True,'left')
    edge=f.states[('grip','left')];point=rt.last_observation.wrists['left'][0]
    from teleop_v2.actions import DirectSelectionWitness
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=DirectSelectionWitness(edge[1],edge[2],tuple(point)))
    assert not ack.accepted and not rt.collision_recovery
    assert not rt.supervisor.operator_enabled and not rt.supervisor.calibrated
    assert all(not c.grabbed for c in rt.supervisor.channels.values())
    assert rt.operations.phase=='supported_hold' and rt.plant.support_enabled


def test_native_midrow_y_expiry_irreversibly_fences_same_recovery_gesture(rig,monkeypatch):
    rt,f=rig;enter(rt,f,monkeypatch);target(rt,f,'left',.2)
    edge=rt.recovery_y_edge;run=rt.native.driver.run
    def slow_row(**kwargs):return run(**kwargs,delay_us=15000)
    monkeypatch.setattr(rt.native.driver,'run',slow_row)
    f.health();assert f.state('y',True).accepted
    rt.step()
    assert not rt.collision_recovery and not rt.supervisor.operator_enabled
    assert rt.recovery_blocked_y_edge==edge
    for side in ('left','right'):f.state('release',False,side)
    f.health();f.state('y',True);f.state('grip',True,'left')
    grip=f.states[('grip','left')];point=rt.last_observation.wrists['left'][0]
    from teleop_v2.actions import DirectSelectionWitness
    ack=f.action('begin_grab','left',presented_frame=f.shown(),selection=DirectSelectionWitness(grip[1],grip[2],tuple(point)))
    assert not ack.accepted and not rt.collision_recovery
