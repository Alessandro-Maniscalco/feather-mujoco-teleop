"""Actual owner ordering with virtual clocks and deterministic worker results.

These bounded tests execute real MuJoCo motor-off steps; they prove control-flow,
not wall performance, useful motion, numerical retarget equivalence or G1.
"""
from dataclasses import replace
from types import SimpleNamespace
import json
import pytest
from teleop_v2.body_runtime import BodyRuntime,PendingBodyJob
from teleop_v2.body_configuration import BodyConfiguration
from teleop_v2.body_batch import GroupTarget
from teleop_v2.body_inputs import BodyInputPolicy
from teleop_v2.model import PROJECT
from teleop_v2.workers import Result
from test_body_plant import PARK,inputs
from test_body_bilateral import Worker

@pytest.fixture(scope='module')
def cfg(inputs):
    initial=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019/disabled-down-equilibrium-v1.json'
    return BodyConfiguration.create(
        PROJECT/'profiles/normal-teleop-zed-rgb640-avc-owner40-group1-statev2-roll-v070-head60-arm80-hb50-burst5-nonblocking-prospective.json',
        PROJECT/'profiles/body-motion-owner40-v070-prospective.json',
        PROJECT/'profiles/body-dynamics-proportional-wheels-jerk480-root120-linear24-prospective.json',
        json.loads(initial.read_text())['qpos'],PARK,BodyInputPolicy(.25,.4,.02),root_errors=(.0002,.0006),
        arm_control_policy='ik_position_v1',park_activation_cycles=4,root_pose_error_policy='fixed_world_floor_v1',
        disabled_hold_policy='proved_passive_hold_v1',scheduling_policy='end_cycle_complete_batch_v1',
        enable_proof_policy='stationary_16ms_20ms_v1',actuation_timing_policy='observed_control_interval_v2')


def setup(cfg,*,policy=True):
    r=BodyRuntime(cfg,workers=False);now=r.last_observation.sample_ns+1_000_000
    if not policy:r.profile.raw.pop('candidate_idle_poll_policy')
    offers={}
    for side in ('left','right'):
        intent=SimpleNamespace(channel=side,stamp=side,sequence=1)
        offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},
            frames={side:'frame'},intent=intent,ordinary_s=.1)
    offers['body']=dict(targets={'head':GroupTarget('position',(0.,1.),.1)},deadlines={'head':now+150_000_000},
        sources={'head':SimpleNamespace(original=2)},frames={'head':'frame'},intent=None)
    r._offers=lambda _:{k:{**v,**{n:dict(v[n])for n in ('targets','deadlines','sources','frames')}}for k,v in offers.items()}
    r.supervisor.register_submitted_batch=lambda *a:None;r.supervisor.register_submitted_candidate=lambda *a:None
    r.workers={name:Worker()for name in ('left','right','body')}
    r._schedule(now);assert r.pending.channel=='bilateral'
    old=r.pending
    # Represent the exact unchanged activation boundary retained from the prior
    # owner. No reference or actual plant state is teleported.
    old.snapshot=replace(old.snapshot,activation_step=r.body._step_index)
    r._enforce=lambda _:None
    return r,now,old


def test_empty_exact_boundary_retires_and_reschedules_before_first_physics(cfg):
    r,now,old=setup(cfg);first=[]
    original=r.body.advance
    def advance(*a,**kw):
        if not first:first.append((r.pending.channel,r.pending.identity,r.body._step_index,len(r.workers['body'].jobs)))
        return original(*a,**kw)
    r.body.advance=advance
    try:
        r.step(now)
        assert first==[('body',r.pending.identity,0,1)],first
        assert old.identity!=r.pending.identity and r.pending.snapshot.activation_step==20
        assert old.worker_deadline_ns-old.submitted_ns==40_000_000 and old.cutoff_ns-old.submitted_ns==80_000_000
        assert r.pending.deadlines=={'head':now+150_000_000}
        assert r.body._step_index==20 and r.stats['substeps']==20
        retired=[e for e in r.events if e['kind']=='body_job_retired'and e['identity']==old.identity]
        assert len(retired)==1 and retired[0]['reason']=='activation_missed'
        assert r._late_workers=={'left':old.identity}and r.stats['late']==1
    finally:r.close()


def test_legacy_selected_behavior_is_unchanged(cfg):
    r,now,old=setup(cfg,policy=False);first=[];advance=r.body.advance
    def observed(*a,**kw):
        if not first:first.append((r.pending.identity,r.body._step_index))
        return advance(*a,**kw)
    r.body.advance=observed
    try:
        r.step(now)
        assert first==[(old.identity,0)]and r.pending is old
        assert len(r.workers['body'].jobs)==0 and r.stats['late']==0
    finally:r.close()


def test_the_first_quantum_makes_the_old_snapshot_irreversible(cfg):
    r,now,old=setup(cfg)
    try:
        r.body.advance(now,boundary_ns=now+2_000_000)
        assert r.body._step_index==old.snapshot.activation_step+1
        r.workers['left'].result=SimpleNamespace(identity=old.identity,materialize=lambda:pytest.fail('past-step result materialized'))
        r._poll(now+2_000_000)
        assert r.pending is None and r.stats['late']==1
        assert any(e['kind']=='body_job_retired'and e['identity']==old.identity for e in r.events)
    finally:r.close()


def test_final_read_can_admit_ready_result_only_at_unchanged_boundary(cfg):
    r,now,old=setup(cfg);calls=[];accepted=[]
    def poll():
        calls.append(r.body._step_index)
        if len(calls)==2:return SimpleNamespace(identity=old.identity,materialize=lambda:'exact-result')
    r.workers['left'].poll_deferred=poll
    def admit(result,when):
        accepted.append((result,r.body._step_index,r.pending.identity));r._retire('admitted');return True
    r._admit=admit
    try:
        r.step(now)
        assert accepted==[('exact-result',0,old.identity)]and calls[:2]==[0,0]
        assert old.identity not in r._late_workers.values()and r.stats['late']==0
        assert r.body._step_index==20
    finally:r.close()


def test_result_of_retired_identity_is_drained_without_materialization_or_adoption(cfg):
    r,now,old=setup(cfg);materialized=[]
    try:
        r.step(now);fresh=r.pending
        r.workers['left'].result=SimpleNamespace(identity=old.identity,materialize=lambda:materialized.append(True))
        r._poll(now+41_000_000)
        assert materialized==[]and r.pending is fresh and 'left'not in r._late_workers
        assert r.stats['commits']==0
    finally:r.close()


def test_fallback_preserves_body_then_available_right_then_left_slots(cfg):
    r,now,old=setup(cfg);sequence=[]
    try:
        r.step(now);sequence.append(r.pending.channel);r._retire('admitted')
        # The exact old left-role result has not returned. A healthy independent
        # right worker must get the next slot instead of waiting for the pair.
        r._schedule(now+40_000_000);sequence.append(r.pending.channel);assert sequence==['body','right']
        # Actual _admit clears this flag before retiring. This scheduler-only
        # fixture acknowledges the same completed batch without inventing a plan.
        r._body_fallback=False;r._retire('admitted')
        r.workers['left'].result=SimpleNamespace(identity=old.identity)
        r._poll(now+41_000_000);r._schedule(now+42_000_000);sequence.append(r.pending.channel)
        assert sequence==['body','right','left']
    finally:r.close()


@pytest.mark.parametrize('change',['stop','disconnect'])
def test_authority_removal_before_final_read_cannot_admit_or_reschedule_old_motion(cfg,change):
    r,now,old=setup(cfg);materialized=[]
    try:
        # Restore the real offer/authority law. These lifecycle changes retire
        # the old generation before the pending result can be materialized.
        r._offers=BodyRuntime._offers.__get__(r);r._enforce=BodyRuntime._enforce.__get__(r)
        r.supervisor.connect('operator','new-authority',now,authenticated=True)
        old.context=r._context()
        if change=='stop':r.supervisor.stop('test','operator','new-authority',now)
        else:r.supervisor.disconnect('new-authority',now)
        r.workers['left'].result=SimpleNamespace(identity=old.identity,materialize=lambda:materialized.append(True))
        r.step(now)
        assert materialized==[]and r.pending is None and r.stats['commits']==0
        assert not r.plant.support_enabled and not r.supervisor.operator_enabled
        assert all(not c.grabbed for c in r.supervisor.channels.values())
    finally:r.close()


@pytest.mark.parametrize('error,finished_delta',[('expired_during_work',-1),(None,0),(None,1)])
def test_final_read_retains_original_worker_deadline_rejection(cfg,error,finished_delta):
    r,now,old=setup(cfg);polls=[]
    r._source_admission=lambda *_:True
    result=Result(old.identity,old.worker_deadline_ns,old.submitted_ns,old.worker_deadline_ns+finished_delta,None,error)
    def poll():
        polls.append(True)
        return SimpleNamespace(identity=old.identity,materialize=lambda:result)if len(polls)==2 else None
    r.workers['left'].poll_deferred=poll
    try:
        r.step(now)
        assert r.stats['commits']==0 and r.stats['rejections']==1
        assert any(e['kind']=='body_job_retired'and e['identity']==old.identity and e['reason']=='result_time_or_authority'for e in r.events)
    finally:r.close()


@pytest.mark.parametrize('change',['stop','disconnect'])
def test_removal_at_the_last_read_wins_over_a_just_published_result(cfg,change):
    r,now,old=setup(cfg);polls=[];materialized=[];enforces=[]
    try:
        r.supervisor.connect('operator','late-removal',now,authenticated=True);old.context=r._context()
        r._offers=BodyRuntime._offers.__get__(r)
        def enforce(when):
            enforces.append(r.body._step_index)
            if len(enforces)==3:
                if change=='stop':r.supervisor.stop('test','operator','late-removal',when)
                else:r.supervisor.disconnect('late-removal',when)
            BodyRuntime._enforce(r,when)
        r._enforce=enforce
        def poll():
            polls.append(r.body._step_index)
            if len(polls)==2:return SimpleNamespace(identity=old.identity,materialize=lambda:materialized.append(True))
        r.workers['left'].poll_deferred=poll
        r.step(now)
        assert polls[:2]==[0,0]and enforces[:3]==[0,0,0]
        assert materialized==[]and r.pending is None and r.stats['commits']==0
        assert not r.supervisor.operator_enabled and not r.plant.support_enabled
    finally:r.close()


def test_local_park_is_not_early_retired_by_the_ordinary_nonblocking_rule(cfg):
    r,now,old=setup(cfg);polls=[];old.channel='park'
    r.workers['left'].poll_deferred=lambda:polls.append(r.body._step_index)
    try:
        r.step(now)
        assert polls==[0]and r.pending is old and r.stats['late']==0
    finally:r.close()


def test_collected_pair_failure_keeps_the_existing_body_left_right_fair_order(cfg):
    r,now,old=setup(cfg);sequence=[]
    try:
        r.step(now);sequence.append(r.pending.channel)
        r.workers['left'].result=SimpleNamespace(identity=old.identity)
        r._poll(now+40_000_000);assert 'left'not in r._late_workers
        r._body_fallback=False;r._retire('admitted')
        r._schedule(now+40_000_000);sequence.append(r.pending.channel)
        r._body_fallback=False;r._retire('admitted')
        r._schedule(now+80_000_000);sequence.append(r.pending.channel)
        assert sequence==['body','left','right']
    finally:r.close()
