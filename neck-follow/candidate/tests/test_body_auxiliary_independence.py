"""Independent ordinary offers retain complete proof and current source gates."""
from dataclasses import replace
from pathlib import Path
import hashlib,json,pickle,time
import pytest
from teleop_v2.model import SimulationProfile
from teleop_v2.body_planning import planning_factory
from test_body_runtime import inputs,configuration
from test_body_pre_advance_retirement import cfg
from test_body_worker_fairness import setup
FIXTURES=Path(__file__).resolve().parents[1]/'qualification/fixtures/browser-baseline-independence-v1'
PROFILE=Path(__file__).resolve().parents[1]/'profiles/normal-teleop-owner40-independent-auxiliary-v1-prospective.json'

def selected(cfg):
    raw=PROFILE.read_bytes()
    return replace(cfg,files=((str(PROFILE),hashlib.sha256(raw).hexdigest()),*cfg.files[1:]))

@pytest.mark.parametrize('reason',['admitted','worker_refused','result_time_or_authority','activation_missed'])
def test_simultaneous_demand_keeps_each_original_offer_and_body_progress(cfg,reason):
    r,now=setup(selected(cfg),True)
    r.profile.raw['body_ordinary_coupling_policy']='independent_auxiliary_fair_v1'
    try:
        seen=[]
        for i in range(12):
            r._schedule(now+i*40_000_000)
            p=r.pending;seen.append(p.channel)
            if p.channel=='body':assert set(p.sources)=={'head'}and set(p.deadlines)=={'head'}
            else:
                assert set(p.sources)<= {'left','right'}and set(p.deadlines)<= {'left','right'}
                job=r.workers['left'if p.channel=='bilateral'else p.channel].jobs[-1]
                assert job.payload['targets']=={}and set(job.payload['references'])=={'left','right','head','torso','steering'}
                assert job.payload['deadline_ns']==p.submitted_ns+r.period_ns
            assert p.snapshot.activation_step==r.body._step_index+r.physics_steps
            if reason=='activation_missed':p.deferred_result=object() # Completed role; do not simulate an absent late worker.
            r._retire(reason)
        assert seen.count('body')>=4
        assert any(c in('left','bilateral')for c in seen)and any(c in('right','bilateral')for c in seen)
        if reason=='admitted':assert seen==['bilateral','body']*6
    finally:r.close()

@pytest.mark.parametrize('value',[None,False,True,1,'unknown'])
def test_unrecognized_policy_fails(tmp_path,value):
    raw=json.loads(PROFILE.read_text());raw['body_ordinary_coupling_policy']=value
    p=tmp_path/'policy.json';p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='ordinary_coupling'):SimulationProfile.load(p)

@pytest.fixture(scope='module')
def archived_compute():
    from body_entry import load_configuration
    D=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/orchestration/20261021-wave2/browser-successor-root-review-v1/baseline-preparation-v1/runs/normal')
    cfg=load_configuration(D/'configuration.json',json.loads((D/'configuration.json').read_text())['files'][0][0])
    return planning_factory(selected(cfg),'left')

@pytest.mark.parametrize('identity',['bilateral275','bilateral278','bilateral279','bilateral507','left509'])
def test_original_payload_is_never_mutated_or_relabeled_and_new_independent_proof_is_complete(identity,archived_compute):
    # New prospective computation under500ms diagnostic budget. This is NOT
    # the original40ms worker outcome or a measured continuity qualification.
    from body_entry import load_configuration
    D=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/orchestration/20261021-wave2/browser-successor-root-review-v1/baseline-preparation-v1/runs/normal')
    cfg=load_configuration(D/'configuration.json',json.loads((D/'configuration.json').read_text())['files'][0][0])
    before=(FIXTURES/(identity+'-job.pickle')).read_bytes();assert hashlib.sha256(before).hexdigest()==json.loads((FIXTURES/'index.json').read_text())['files'][identity+'-job.pickle'];job=pickle.loads(before);decoded_before=pickle.dumps(job,protocol=5)
    payload=dict(job.payload,targets={},deadline_ns=time.monotonic_ns()+500_000_000)
    for key in('wheel_velocity','wheel_ordinary_s'):payload.pop(key,None)
    result=archived_compute(payload)
    assert result['accepted'],result
    assert {p.group for p in result['plans']}==({'left'}if identity=='left509'else{'left','right'})
    assert all(p.certificate.accepted and len(p.complete_body.axes)==20 for p in result['plans'])
    assert pickle.dumps(job,protocol=5)==decoded_before
    assert (FIXTURES/(identity+'-job.pickle')).read_bytes()==before

@pytest.mark.parametrize('identity',['bilateral:275','bilateral:278','bilateral:279','bilateral:507','left:509'])
def test_original_rejections_are_preserved_with_exact_causal_join(identity):
    x=json.loads((FIXTURES/'causal-join.json').read_text())
    row=next(r for r in x['rows']if r['identity']==identity)
    if identity in('bilateral:275','bilateral:278'):
        assert all(row['source_lags'][s]['correlated_lag_ns']<=80_000_000 for s in('left','right'))
        assert row['source_lags']['head']['correlated_lag_ns']>60_000_000
        assert row['retirement']['reason']=='result_time_or_authority'
    elif identity=='bilateral:279':assert row['retirement']['reason']=='admission_rejected'
    elif identity=='bilateral:507':
        assert row['last_poll_ns']<row['publication_finished_ns']<row['worker_deadline_ns']
        assert row['retirement']['reason']=='activation_missed'
    else:
        assert row['source_lags']['left']['correlated_lag_ns']>80_000_000
        assert row['retirement']['reason']=='result_time_or_authority'

@pytest.mark.parametrize('schedule,arm',[('end_cycle_bilateral_v1','ik_position_v1'),('end_cycle_complete_batch_v1','resolved_rate_v1')])
def test_selected_policy_rejects_unsupported_configuration(cfg,schedule,arm):
    bad=replace(selected(cfg),scheduling_policy=schedule,arm_control_policy=arm)
    with pytest.raises(ValueError,match='independent_auxiliary_requires'):bad.load()

def test_only_one_new_profile_policy_field_and_all_old_values_are_identical():
    parent=Path(__file__).resolve().parents[1]/'profiles/normal-teleop-owner40-owned-geometry-lookahead1-v1-prospective.json'
    assert hashlib.sha256(parent.read_bytes()).hexdigest()=='09812b52c1cdec437ff1a4b39f519d3fb2de6b78fe2d3c3477370532695d3f4a'
    old=json.loads(parent.read_text())
    new=json.loads(PROFILE.read_text());assert new.pop('body_ordinary_coupling_policy')=='independent_auxiliary_fair_v1';assert new==old

@pytest.mark.parametrize('release',[False,True])
def test_selected_actual_sole_owner_retains_atomic_release_fence(cfg,release):
    from test_body_bilateral import test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state
    test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state(selected(cfg),release,True)
