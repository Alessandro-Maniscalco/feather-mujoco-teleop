"""Actual support/off lifecycle; virtual presentation is not headset evidence."""
from dataclasses import replace
import numpy as np
import pytest
from teleop_v2.body_operations import BodyOperations,PARK_MAX_NS
from teleop_v2.body_plant import BodyPlant
from teleop_v2.domain import MS
from teleop_v2.motion import JointState,MotionGenerator
from teleop_v2.wheel_geometry import POLICY
from teleop_v2.y_gesture import EnableDisableRequest
from test_body_plant import inputs,PARK
from test_actions import ActionRig


class Rig(ActionRig):
    def __init__(self,inputs,parked=True,*,motion_limits=None,dynamics_limits=None):
        super().__init__(require_enable=True)
        profile,limits,q,qids=inputs;q=q.copy()
        if motion_limits is not None:limits=motion_limits
        if parked:q[qids]=PARK
        self.plant=BodyPlant(profile,limits,q,PARK,coupling_policy='measured_root_wheel_coupling_v1',
            timing_policy='current_reference_interval_v1',wheel_geometry_policy=POLICY,
            drive_limits=None if dynamics_limits is None else dynamics_limits.wheels)
        for _ in range(500):self.plant.step()
        # The authority fixture owns synthetic source/feedback/video clocks.
        # Actuator support, state and motor-off are actual MuJoCo observations.
        self.s.model_hash=self.plant.model.identity
        self.operations=BodyOperations(self.s,self.plant)
        self.s.auxiliary_rest_check=lambda now:self.plant._at_rest()
        self.dispatcher.operation_handler=lambda request,now:self.operations.request(request,now,
            eligible=self.dispatcher._operation_eligible(now),continuity=self.continuity())
        self.refresh();self.rest();self.heartbeat_inputs()
        self.body=JointState.create(self.plant.data.qpos[self.plant.body_qids])
        self.wheels=JointState.create(self.plant.data.qpos[self.plant.wheel_qids])

    def continuity(self):
        return tuple(self.dispatcher._cursors[name].edge_generation for name in
            ('focus:global','tracking:left','tracking:right'))

    def pulse(self,pressed,dt=30):
        self.advance(dt)
        return self.state('y',pressed)

    def advance(self,dt=30,*,healthy=True,reference_rest=True,body=None):
        if self.plant.support_enabled:
            for _ in range(dt//2):
                end=self.body if body is None else body
                self.plant.advance_interval(self.body,end,self.wheels,self.wheels);self.body=end
        else:
            for _ in range(dt//2):self.plant.step()
        self.refresh(self.now+dt*MS);self.rest();self.heartbeat_inputs()
        self.dispatcher.tick(self.now)
        return self.operations.update(self.now,eligible=healthy,continuity=self.continuity(),
                                      references_at_rest=reference_rest)

    def enable(self):
        assert self.pulse(False).accepted
        ack=self.pulse(True)
        assert ack.accepted and ack.reason=='enable_acknowledged'
        self.body,self.wheels=self.operations.hold_origin

    def disable(self):
        self.pulse(False)
        assert self.pulse(True).reason=='y_enabled'
        for _ in range(99):assert self.pulse(True).reason=='y_enabled'
        ack=self.pulse(True)
        assert ack.accepted and ack.reason=='disable_requested'
        assert self.operations.parking and not self.s.operator_enabled


def test_actual_y_release_finishes_park_then_stays_disabled_until_fresh_enable(inputs):
    r=Rig(inputs);r.enable();r.disable()
    operation=r.operations.operation
    assert operation.deadline_ns-operation.admitted_ns==PARK_MAX_NS
    assert r.plant.support_enabled and r.operations.phase=='parking'
    assert r.pulse(False).accepted  # Release cannot cancel the admitted park.
    assert r.pulse(True).reason=='enable_rejected'  # No queued Enable.
    for _ in range(20):r.advance()
    assert r.operations.phase=='parked_disabled' and not r.plant.support_enabled
    assert np.all(r.plant.data.actuator_force==0) and not r.s.operator_enabled
    for _ in range(10):assert r.pulse(True).reason=='y_disabled'
    assert not r.plant.support_enabled
    r.enable()
    assert r.plant.support_enabled and r.s.operator_enabled
    assert r.operations.operation is None and r.operations.phase=='enabled'


@pytest.mark.parametrize('fault',['stop','focus','tracking','video','feedback','context','continuity','eligibility'])
def test_aborted_park_keeps_support_and_never_automatically_resumes(inputs,fault):
    r=Rig(inputs,False);r.enable();r.disable()
    deadline=r.operations.operation.deadline_ns
    if fault=='stop':assert r.state('b',True).accepted
    elif fault=='focus':r.s.set_health(r.now,focused=False)
    elif fault=='tracking':r.s.set_tracking('right',False,r.now)
    elif fault=='video':r.s.presentation=None
    elif fault=='feedback':r.s.channels['left'].observation=None
    elif fault=='context':r.s.scene_revision+=1
    continuity=r.continuity()
    if fault=='continuity':continuity=(continuity[0]+2,*continuity[1:])
    assert not r.operations.update(r.now,eligible=fault!='eligibility',continuity=continuity,references_at_rest=True)
    assert r.operations.phase=='supported_hold' and r.plant.support_enabled
    r.advance()
    assert not r.operations.parking and not r.s.operator_enabled
    assert r.operations.operation.deadline_ns==deadline


def test_deadline_is_fixed_and_rejected_segments_can_abort_without_removing_support(inputs):
    r=Rig(inputs,False);r.enable();r.disable();operation=r.operations.operation
    request=replace(operation.request,recognized_ns=r.now,context=r.operations.context())
    assert not r.operations.request(request,r.now,eligible=True,continuity=r.continuity())
    assert r.operations.operation is operation
    # Refresh virtual independent health at the exact fixed deadline. No old
    # Y source is re-dated or required for this local operation.
    while r.now<operation.deadline_ns:
        next_time=min(r.now+100*MS,operation.deadline_ns)
        if next_time>=r.proof.expires_ns-500*MS:
            r.proof=replace(r.proof,established_ns=r.now,expires_ns=r.now+10_000*MS)
        r.refresh(next_time);r.rest();r.heartbeat_inputs()
        if r.now<operation.deadline_ns:
            assert not r.operations.update(r.now,eligible=True,continuity=r.continuity(),references_at_rest=False)
            assert r.operations.parking
    assert not r.operations.update(r.now,eligible=True,continuity=r.continuity(),references_at_rest=False)
    assert r.operations.reason=='park_deadline' and r.plant.support_enabled
    r.enable()
    assert r.operations.phase=='enabled'  # Supported Hold re-enable, no gain cycle.
    r.disable()
    assert r.operations.abort('complete_park_segment_rejected',r.now)
    assert r.operations.phase=='supported_hold' and r.plant.support_enabled


def test_park_completion_requires_reference_rest_and_independent_physics_progress(inputs):
    r=Rig(inputs);r.enable();r.disable()
    for _ in range(10):r.advance(reference_rest=False)
    assert r.operations.parking and r.plant.support_enabled
    # Repeated acquisitions and healthy owner clock cannot substitute for
    # actual advancing physics/rest observations.
    for _ in range(10):
        r.refresh(r.now+30*MS);r.rest();r.heartbeat_inputs()
        assert not r.operations.update(r.now,eligible=True,continuity=r.continuity(),references_at_rest=True)
    assert r.operations.parking
    for _ in range(6):r.advance()
    assert r.operations.phase=='parked_disabled'


def test_enable_rejection_never_turns_support_on_or_replays_an_old_target(inputs):
    r=Rig(inputs);r.s.presentation=None
    request=EnableDisableRequest('enable',1,r.now,r.now,r.now,r.operations.context())
    before=r.plant.observe()
    assert not r.operations.request(request,r.now,eligible=True,continuity=r.continuity())
    assert not r.plant.support_enabled and not r.s.operator_enabled
    assert np.array_equal(before.qpos,r.plant.data.qpos) and np.all(r.plant.data.actuator_force==0)


def test_supported_hold_enable_freezes_actual_pose_without_changing_gains_or_time(inputs):
    r=Rig(inputs,False);r.enable();r.disable();r.operations.abort('test_abort',r.now)
    r.advance();p=r.plant;gains=p.model.mj.actuator_gainprm.copy();before=p.observe()
    r.enable()
    # The pulse advances physics, but the actual support re-enable operation
    # itself changes neither qpos nor gain policy. Its new reference is actual.
    assert np.array_equal(gains,p.model.mj.actuator_gainprm)
    assert np.array_equal(r.body.position,p.data.qpos[p.body_qids])
    assert not r.s.calibrated and all(c.latest is None and not c.grabbed for c in r.s.channels.values())
    assert max(abs(p.data.qacc))<.05
