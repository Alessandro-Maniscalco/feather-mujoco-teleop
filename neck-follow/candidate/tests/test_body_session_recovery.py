"""Actual all-body rest with virtual control clocks and declared endpoint state.

These do not certify a real process death, rebuild, RGB stream or G1 route.
"""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys,threading
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from body_session_recovery import BodySessionRecovery
from session_recovery import DataFailure
from teleop_v2.transport import ClockProof
from test_body_runtime import configuration,OwnerRig,inputs


class RecoveryRig(OwnerRig):
    def action(self,*args,**kwargs):
        return replace(super().action(*args,**kwargs),clock_epoch=self.s.source_clock_epoch)


def fixture(configuration,enabled=False):
    rig=RecoveryRig(configuration)
    if enabled:rig.enable()
    else:rig.advance(20)
    gate=BodySessionRecovery(rig.runtime,DataFailure('transport',rig.s.session_epoch,123,rig.now))
    return rig,gate


def step(rig,gate):
    now=rig.runtime.last_observation.sample_ns+1_000_000
    rig.runtime.step(now);rig.now=rig.runtime.last_observation.sample_ns
    return gate.advance_rest(rig.now)


def rest(rig,gate):
    for _ in range(25):
        if step(rig,gate):return
    raise AssertionError('continuous_actual_rest_not_confirmed')


def endpoints(runtime):
    ready=threading.Event();ready.set()
    return(SimpleNamespace(runtime=runtime,health_fault=None,ready=True,counts={'decoded':2}),
        SimpleNamespace(ready=ready,process=SimpleNamespace(exitcode=None),encoder=SimpleNamespace(process=SimpleNamespace(exitcode=None))))


def bind(rig,gate):
    rig.sequences={};rig.states={}
    rig.dispatcher=rig.runtime.dispatcher(lambda *_:None)
    rig.proof=ClockProof(gate.new_clock,0,0,rig.now,rig.now+30_000_000_000,0)
    rig.s.set_health(rig.now,clock_valid=True)
    rig.refresh();rig.heartbeat_inputs()


@pytest.mark.parametrize('enabled',[False,True])
def test_fresh_body_session_preserves_actual_pose_support_certificate_and_stop_without_motion(configuration,enabled):
    rig,gate=fixture(configuration,enabled)
    try:
        r=rig.runtime;s=rig.s
        assert not s.connected and not s.healthy and s.stop_latched and not s.operator_enabled
        rest(rig,gate)
        pose=r.plant.data.qpos.copy();gains=r.model.mj.actuator_gainprm.copy()
        reference=r.body.state.position.copy();wheel=r.wheels.state.position.copy();certificate=r.certificate
        generation=s.stop_generation;context=gate.begin_fresh_session(rig.now)
        assert context and s.session_epoch!=gate.failure.session and not s.clock_valid
        assert r.certificate is certificate and r.pending is None and r.actions is None
        assert np.array_equal(pose,r.plant.data.qpos)and np.array_equal(gains,r.model.mj.actuator_gainprm)
        assert np.array_equal(reference,r.body.state.position)and np.array_equal(wheel,r.wheels.state.position)
        assert r.plant.support_enabled is enabled and not s.operator_enabled and not s.calibrated
        route,view=endpoints(r)
        assert not gate.admit_ready(route,view,rig.now)
        bind(rig,gate)
        assert gate.admit_ready(route,view,rig.now)
        assert s.healthy and s.stop_latched and s.stop_generation==generation
        assert not s.operator_enabled and not s.calibrated and not r._guard_latched
        assert r.stats['guard_faults']==1
        assert not any(c.grabbed or c.latest is not None for c in s.channels.values())
        assert all(source is None for source in r.committed_sources.values())
        assert not gate.admit_ready(route,view,rig.now)
    finally:rig.close()


def test_recovered_disarmed_session_can_reset_then_separately_enable(configuration):
    rig,gate=fixture(configuration,True)
    try:
        rest(rig,gate);assert gate.begin_fresh_session(rig.now)
        bind(rig,gate);route,view=endpoints(rig.runtime)
        assert gate.admit_ready(route,view,rig.now)
        assert rig.state('b',False).accepted;rig.advance(5)
        assert rig.state('b',True).accepted
        for _ in range(75):rig.advance();assert rig.state('b',True).accepted
        ack=rig.state('b',False)
        assert ack.reason=='reset_acknowledged'and not rig.s.stop_latched
        assert not rig.s.operator_enabled and not rig.s.calibrated
        assert rig.state('y',False).accepted
        assert rig.state('y',True).reason=='enable_acknowledged'
        assert rig.s.operator_enabled and not rig.s.calibrated and rig.runtime.stats['commits']==0
    finally:rig.close()


@pytest.mark.parametrize('fault',['measured','timing','model','gain','profile','deadline'])
def test_any_additional_fault_or_changed_context_blocks_recovery(configuration,fault):
    rig,gate=fixture(configuration)
    try:
        rest(rig,gate)
        if fault=='measured':rig.runtime.external_fault('body_measured_constraints',rig.now)
        elif fault=='timing':rig.runtime._guard_latched.add('body_owner_overrun')
        elif fault=='model':rig.s.model_hash='changed-model'
        elif fault=='gain':rig.s.translation_gain=3
        elif fault=='profile':rig.runtime.profile.raw['identity']='changed-profile'
        now=gate.deadline_ns if fault=='deadline'else rig.now
        assert gate.begin_fresh_session(now)is None and gate.phase=='blocked'
        assert not rig.s.healthy and rig.s.stop_latched
    finally:rig.close()


def test_duplicate_acquisitions_cannot_prove_continuous_physics_rest_and_other_threads_cannot_admit(configuration):
    rig,gate=fixture(configuration)
    try:
        assert not gate.advance_rest(rig.now)
        for i in range(100):assert not gate.advance_rest(rig.now+i)
        assert gate.begin_fresh_session(rig.now)is None
        errors=[]
        def foreign():
            try:gate.advance_rest(rig.now)
            except RuntimeError as error:errors.append(str(error))
        thread=threading.Thread(target=foreign);thread.start();thread.join(1)
        assert errors==['recovery_executor_owner_only']
        assert not rig.s.connected and not rig.s.healthy
    finally:rig.close()


def test_a_preexisting_fault_cannot_be_classified_away_as_a_data_outage(configuration):
    rig=RecoveryRig(configuration)
    try:
        rig.runtime.external_fault('unrelated-constraint',rig.now)
        with pytest.raises(ValueError,match='prior_fault'):
            BodySessionRecovery(rig.runtime,DataFailure('renderer',rig.s.session_epoch,123,rig.now))
        assert not rig.s.healthy and rig.runtime._guard_latched=={'unrelated-constraint'}
    finally:rig.close()


@pytest.mark.parametrize('group,index,acceleration',[
    ('body',0,.051),('body',7,.051),('body',14,.051),('body',16,.0051),
    ('body',17,.051),('wheels',0,.051),('wheels',2,.051),('root',0,.051),('root',5,.051)])
def test_an_intermediate_measured_transient_retracts_the_continuous_rest_suffix(configuration,group,index,acceleration):
    # Synthetic individual measurement boundary, not a dynamics/actuation test.
    from copy import deepcopy
    with __import__('teleop_v2.body_runtime',fromlist=['BodyRuntime']).BodyRuntime(configuration,workers=False)as runtime:
        now=runtime.last_observation.sample_ns
        for i in range(10):runtime.step(now+i*30_000_000)
        assert runtime.at_rest(runtime.last_observation.sample_ns)
        o=deepcopy(runtime.plant._body_observation(runtime.last_observation))
        raw=replace(o.original,revision=o.original.revision+1,sample_ns=o.original.sample_ns+2_000_000,
            simulation_time_s=o.original.simulation_time_s+.002)
        o=replace(o,original=raw)
        if group=='root':raw.qacc[index]=acceleration
        else:
            state=getattr(o,group);state.acceleration[index]=acceleration
            dof=runtime.plant.body_dofs[index]if group=='body'else runtime.plant.wheel_dofs[index]
            raw.qacc[dof]=acceleration
        runtime._update_measured_rest(o,True)
        assert runtime.measured_rest_since_ns is None
        assert runtime.measured_rest_since_simulation_s is None
