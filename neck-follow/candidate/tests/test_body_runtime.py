"""Actual sole body owner with explicitly virtual wire/video/source clocks.

These do not establish a real-time operator, headset or cloud workflow pass.
"""
from dataclasses import replace
import time,json
import numpy as np
import pytest
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.domain import PresentedFrame,FrameReference,SourceTime
from teleop_v2.transport import ClockProof
from teleop_v2.model import PROJECT
from test_body_plant import inputs,PARK
from test_actions import ActionRig


@pytest.fixture(scope='module')
def configuration(inputs):
    initial=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019/disabled-down-equilibrium-v1.json'
    q=np.asarray(json.loads(initial.read_text())['qpos'])
    return BodyConfiguration.create(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json',
        PROJECT/'profiles/body-motion-rounded-interval-prospective.json',
        PROJECT/'profiles/body-dynamics-rounded-interval-prospective.json',q,PARK,BodyInputPolicy(.25,.4,.02),
        enable_proof_policy='stationary_16ms_20ms_v1')


class OwnerRig(ActionRig):
    def __init__(self,configuration):
        self.runtime=BodyRuntime(configuration,robot_id='sim',source_clock_epoch='xr',workers=False)
        self.s=self.runtime.supervisor;self.now=self.runtime.last_observation.sample_ns
        assert self.s.connect('operator','body-session',self.now,authenticated=True)
        self.records={};self.s.resolve_capture=self.records.get  # Explicit virtual presentation fixture.
        self.dispatcher=self.runtime.dispatcher(lambda *_:None)
        self.sequences={};self.states={};self.frames=0
        self.proof=ClockProof('xr',0,0,self.now,self.now+30_000_000_000,0)
        self.refresh();self.heartbeat_inputs()

    def refresh(self,now=None):
        self.now=self.now+1_000_000 if now is None else now
        self.runtime._observe(self.runtime.plant.observe(self.now))
        self.frames+=1;self.ref=FrameReference('virtual-body-camera',self.frames,'virtual-rgb-profile')
        source=SourceTime('local-monotonic',self.now,self.now,self.now+1_000_000_000)
        self.records[self.ref]=source
        self.frame=PresentedFrame(self.ref,self.now,self.now+1_000_000_000)
        assert self.s.present(self.frame,'operator',self.s.session_epoch,self.now)

    def state(self,kind,pressed,channel='global',*,edge_source=None):
        # Distinct original acquisitions, even when virtual actions are issued
        # consecutively. Receipt time never replaces these source times.
        self.now+=1000
        return super().state(kind,pressed,channel,edge_source=edge_source)

    def advance(self,cycles=1):
        for _ in range(cycles):
            self.refresh();self.heartbeat_inputs()
            if self.states.get(('y','global'),(True,))[0]is False:self.state('y',False)
            self.runtime.step(self.now);self.now=self.runtime.last_observation.sample_ns
        self.refresh();self.heartbeat_inputs()

    def enable(self):
        self.advance(20)
        assert self.state('y',False).accepted
        ack=self.state('y',True)
        assert ack.accepted and ack.reason=='enable_acknowledged',(ack,tuple(e for e in self.runtime.events if e['kind'].startswith('body_enable_hold')))
        return ack

    def disable(self):
        self.advance()  # Fresh physical leases adopt Enable's acknowledged revision.
        assert self.state('y',False).accepted
        assert self.state('y',True).reason=='y_enabled'
        for _ in range(110):
            self.advance();ack=self.state('y',True)
            if ack.reason=='disable_requested':return ack
        raise AssertionError('continuous_original_three_second_y_not_admitted')

    def close(self):self.runtime.close()


def test_exact_disabled_startup_has_one_writer_and_no_commanded_motion(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        p=runtime.plant;initial=p.data.qpos.copy();now=runtime.last_observation.sample_ns
        for i in range(20):runtime.step(now+i*30_000_000)
        assert runtime.stats['substeps']==300 and p.revision==300
        assert not runtime.qualified and not runtime.supervisor.operator_enabled and not p.support_enabled
        assert not runtime._guard_latched,tuple(runtime.events)
        assert np.all(p.data.actuator_force==0)and max(abs(p.data.qpos-initial))<.001
        assert runtime.stats['commits']==0 and runtime.neck is None
        assert runtime.status_label=='Disconnected'


def test_y_support_freezes_measured_pose_and_does_not_raise_camera(configuration):
    r=OwnerRig(configuration)
    try:
        before=r.runtime.plant.data.qpos.copy();r.enable()
        enabled=r.runtime.plant.data.qpos.copy()
        assert r.runtime.plant.support_enabled and r.s.operator_enabled and not r.s.calibrated
        assert np.array_equal(r.runtime.body.state.position,enabled[r.runtime.plant.body_qids])
        r.advance(10)
        assert not r.runtime._guard_latched,tuple(r.runtime.events)
        assert abs(r.runtime.last_observation.qpos[r.runtime.plant.body_qids[15]]-PARK[15])<.0002
        assert r.runtime.stats['commits']==0
        assert r.send(r.action('calibrate')).accepted  # Approved automatic alignment uses this protocol action.
        assert r.s.calibrated
    finally:r.close()


def test_three_second_y_latches_park_after_release_and_stays_off_until_new_enable(configuration):
    # This tests the lifecycle law with the explicit current Enable budget;
    # legacy8ms deadline refusal remains covered by the proof-budget tests.
    r=OwnerRig(replace(configuration,enable_proof_policy='stationary_16ms_20ms_v1'))
    try:
        r.enable();ack=r.disable()
        assert ack.reason=='disable_requested'and r.runtime.operations.parking
        r.state('y',False)  # Release cannot cancel the admitted local operation.
        assert r.runtime.operations.parking
        r.advance(20)
        assert r.runtime.operations.phase=='parked_disabled'
        assert not r.s.operator_enabled and not r.runtime.plant.support_enabled
        assert np.all(r.runtime.plant.data.actuator_force==0)
        assert r.runtime.status_label=='Parked'
        r.advance(10)
        assert r.runtime.operations.phase=='parked_disabled'
        fresh=r.state('y',True)
        assert fresh.reason=='enable_acknowledged',(fresh,tuple(e for e in r.runtime.events if e['kind'].startswith('body_enable_hold')))
        assert r.runtime.plant.support_enabled and r.s.operator_enabled
    finally:r.close()


def test_stop_during_park_aborts_with_support_and_y_does_not_clear_stop(configuration):
    r=OwnerRig(configuration)
    try:
        r.enable();r.disable()
        assert r.runtime.operations.parking
        assert r.state('b',True).accepted
        r.advance()
        assert not r.runtime.operations.parking and r.runtime.operations.phase=='supported_hold'
        assert r.runtime.plant.support_enabled and r.s.stop_latched
        assert r.state('y',False).accepted is False
        assert r.state('y',True).accepted is False
        assert r.s.stop_latched
    finally:r.close()


def test_mutated_configuration_or_nonparked_startup_cannot_construct_an_owner(configuration):
    changed=list(configuration.initial_qpos);changed[-1]+=.01
    # Every declared source byte must still match, including worker startup.
    files=list(configuration.files);files[1]=(files[1][0],'0'*64)
    with pytest.raises(ValueError,match='input_bytes'):BodyRuntime(replace(configuration,files=tuple(files)),workers=False)
    p=configuration.plant();changed=list(configuration.initial_qpos);changed[p.body_qids[0]]+=.1
    with pytest.raises(ValueError,match='parked_startup'):BodyRuntime(replace(configuration,initial_qpos=tuple(changed)),workers=False)


def test_nominal_arm_out_root_equilibrium_does_not_qualify_the_down_park_start(configuration,inputs):
    _,_,q,qids=inputs;q=q.copy();q[qids]=PARK
    nominal=replace(configuration,initial_qpos=tuple(float(x)for x in q))
    with BodyRuntime(nominal,workers=False)as runtime:
        runtime.step(runtime.last_observation.sample_ns)
        assert 'body_measured_constraints'in runtime._guard_latched
        first=next(e for e in runtime.events if e['kind']=='body_fault')
        assert first['measured'].revision==1
        assert set(first['details']['reasons'])=={'body_jerk','root_linear_jerk'}
        assert np.all(runtime.plant.data.actuator_force==0)


def test_disable_ack_does_not_expire_the_original_fresh_physical_health_leases(configuration):
    r=OwnerRig(configuration)
    try:
        r.enable();r.disable();operation=r.runtime.operations.operation
        assert operation.request.context[-1]+1==operation.admitted_context[-1]
        assert r.runtime._park_eligible(r.now)
        oldest=min(r.dispatcher._leases[n].source.earliest_ns for n in
            ('focus:global','tracking:left','tracking:right'))
        assert r.runtime._park_eligible(oldest+199_000_000)
        assert not r.runtime._park_eligible(oldest+200_000_000)
        # No new tracking/focus samples after the ACK. These ORIGINAL leases
        # remain fresh; only the owner's deliberate Disable revision changed.
        r.runtime.step(r.now);r.now=r.runtime.last_observation.sample_ns
        assert r.runtime.operations.parking,r.runtime.operations.reason
        assert r.runtime.operations.operation is operation
        assert not r.s.operator_enabled and r.runtime.plant.support_enabled
    finally:r.close()


def test_a_more_conservative_root_proof_has_a_separate_configuration_and_cannot_use_the_old_certificate(configuration):
    wider=replace(configuration,root_errors=(.0002,.0004))
    assert wider.identity!=configuration.identity
    with BodyRuntime(configuration,workers=False)as narrow,BodyRuntime(wider,workers=False)as runtime:
        assert runtime.model.identity==narrow.model.identity
        assert runtime.certificate.model_identity!=narrow.certificate.model_identity
        assert not runtime.validator.drift_valid(narrow.certificate,runtime.last_observation.qpos,runtime.body.state.position)
        assert runtime.body.certificate_identity==runtime.certificate.model_identity
        assert np.all(runtime.geometry.required>=narrow.geometry.required)
    with pytest.raises(ValueError,match='cannot_silently_narrow'):
        replace(configuration,root_errors=(.0001,.0004)).load()


def test_authority_feedback_publishes_current_boundaries_while_all_physics_is_guarded(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        before=runtime.observation_sequence
        runtime.step(runtime.last_observation.sample_ns)
        assert runtime.stats['substeps']==15 and runtime.guard.last_revision==15
        assert runtime.observation_sequence==before+2
        for channel in runtime.supervisor.channels.values():
            assert channel.observation.sequence==runtime.observation_sequence
            assert channel.observation.field_times[0].original==runtime.last_observation.sample_ns
        assert not runtime._guard_latched


@pytest.mark.parametrize('field,value',[('arm_velocity',.003),('arm_acceleration',.06)])
def test_a_brief_intermediate_movement_retracts_rest_even_if_the_final_sample_will_be_quiet(configuration,field,value):
    with BodyRuntime(configuration,workers=False)as runtime:
        now=runtime.last_observation.sample_ns
        quiet=replace(runtime.last_observation,sample_ns=now+1000)
        runtime._observe(quiet)
        assert runtime.supervisor.channels['left'].stationary
        values=getattr(quiet,field).copy();values[0]=value
        transient=replace(quiet,sample_ns=now+2000,**{field:values})
        sequence=runtime.observation_sequence
        runtime._observe_substep(transient,final=False)
        assert runtime.observation_sequence==sequence+1
        channel=runtime.supervisor.channels['left']
        assert not channel.stationary and channel.stationary_since_ns is None
        assert channel.observation.field_times[0].original==transient.sample_ns
        # A quiet intermediate read cannot grant rest or extend feedback life.
        runtime._observe_substep(replace(quiet,sample_ns=now+3000),final=False)
        assert not channel.stationary and channel.observation.field_times[0].original==transient.sample_ns
        runtime._observe_substep(replace(quiet,sample_ns=now+4000),final=True)
        assert channel.stationary and channel.stationary_since_ns==now+4000
