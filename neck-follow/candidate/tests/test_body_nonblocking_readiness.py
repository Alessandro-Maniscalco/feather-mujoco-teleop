"""Remove owner waiting; the next read must retain the exact activation state."""
from dataclasses import replace
from types import SimpleNamespace
import json
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.model import PROJECT, SimulationProfile
from test_body_plant import PARK
from test_body_runtime import configuration, inputs


def exercise(configuration, monkeypatch, ready_ns, follow=False):
    import teleop_v2.body_runtime as module
    r=BodyRuntime(replace(configuration,scheduling_policy='end_cycle_complete_batch_v1',
        arm_control_policy='ik_position_v1'),workers=False)
    start=r.last_observation.sample_ns+1_000_000;clock=[start];polls=[];accepted=[];job=[]
    def now():clock[0]+=1000;return clock[0]
    monkeypatch.setattr(module.time,'monotonic_ns',now)
    monkeypatch.setattr(module.time,'sleep',lambda _:pytest.fail('nonblocking owner slept'))
    raw=dict(r.profile.raw,candidate_idle_poll_policy='nonblocking_same_activation_v2')
    raw.pop('candidate_commit_offset_s',None);raw.pop('candidate_idle_poll_interval_ns',None)
    r.profile=SimpleNamespace(raw=raw);r._enforce=lambda _:None
    def submit(when):
        if not job:
            p=SimpleNamespace(channel='left',snapshot=r.body.snapshot(when,.03),identity='original',token=None)
            job.append(p);r.pending=p
    def poll(when):
        polls.append((r.body._step_index,when))
        if r.pending is not None and r.body._step_index==15 and ready_ns is not None and when-start>=ready_ns:
            accepted.append((r.pending, r.body._step_index));r.pending=None
    r._schedule=submit;r._poll=poll
    try:
        r.step(owner_started_ns=start)
        first=dict(elapsed=clock[0]-start,pending=r.pending is not None)
        if follow:
            assert r.pending is job[0]
            clock[0]=start+40_000_000;r.step(owner_started_ns=clock[0])
        return first,polls,accepted,job[0]
    finally:r.close()


def test_missing_result_does_not_wait_or_advance_extra_physics(configuration,monkeypatch):
    first,polls,accepted,_=exercise(configuration,monkeypatch,None)
    assert first['pending'] and first['elapsed']<1_000_000 and not accepted
    assert [step for step,_ in polls]==[0,15,15]


def test_ready_result_keeps_immediate_exact_boundary_admission(configuration,monkeypatch):
    first,_,accepted,original=exercise(configuration,monkeypatch,0)
    assert not first['pending'] and accepted==[(original,15)]


def test_later_ready_result_is_read_before_any_next_cycle_physics(configuration,monkeypatch):
    first,polls,accepted,original=exercise(configuration,monkeypatch,35_000_000,follow=True)
    assert first['pending'] and accepted==[(original,15)]
    assert polls[3][0]==15 and polls[3][1]>=polls[0][1]+40_000_000
    assert original.snapshot.activation_step==15


@pytest.mark.parametrize('mutation', [None,{'candidate_commit_offset_s':.034},
    {'candidate_idle_poll_interval_ns':1_000_000},{'executor_period_s':.03},
    {'candidate_admission_policy':'submitted_source_rate_correlated_40ms_v2'},
    {'candidate_commit_phase':'next_cycle_v1'}])
def test_nonblocking_profile_has_no_wait_knobs_and_requires_arm80(tmp_path,mutation):
    raw=json.loads((PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-group1-statev2-roll-v070-head60-arm80-hb50-burst5-prospective.json').read_text())
    raw['candidate_idle_poll_policy']='nonblocking_same_activation_v2'
    raw.pop('candidate_commit_offset_s');raw.pop('candidate_idle_poll_interval_ns')
    # Exercise this policy's validation before unrelated pacing validation.
    raw.pop('owner_cpu_burst_ns');raw['owner_pacing_policy']='cpu_reserve_without_catchup_v1'
    if mutation:raw.update(mutation)
    p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
    if mutation is None:SimulationProfile.load(p)
    else:
        with pytest.raises(ValueError,match='idle_poll'):SimulationProfile.load(p)


@pytest.mark.parametrize('schedule', ['end_cycle_complete_batch_v1','end_cycle_serialized_v1',
    'end_cycle_bilateral_v1','serialized_fair_v1'])
def test_actual_complete_body_configuration_admits_only_complete_nonblocking_schedule(schedule):
    initial=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019/disabled-down-equilibrium-v1.json'
    def create():
        return BodyConfiguration.create(
            PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-group1-statev2-roll-v070-head60-arm80-hb50-burst5-nonblocking-prospective.json',
            PROJECT/'profiles/body-motion-owner40-v070-prospective.json',
            PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-prospective.json',
            json.loads(initial.read_text())['qpos'],PARK,BodyInputPolicy(.25,.4,.02),
            root_errors=(.0002,.0006),guard_backend='native_numeric_v1',
            arm_control_policy='ik_position_v1',park_activation_cycles=4,
            root_pose_error_policy='fixed_world_floor_v1',disabled_hold_policy='proved_passive_hold_v1',
            scheduling_policy=schedule,enable_proof_policy='stationary_16ms_20ms_v1',
            actuation_timing_policy='observed_control_interval_v2')
    if schedule=='end_cycle_complete_batch_v1':
        arm,body,_,_=create().load()
        assert arm.raw['candidate_idle_poll_policy']=='nonblocking_same_activation_v2'
        assert 'candidate_commit_offset_s'not in arm.raw and body.executor_period_s==.04
    else:
        with pytest.raises(ValueError,match='idle_poll_requires_complete_batch_schedule'):create()
