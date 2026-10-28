"""Complete numerical proof, fair fallback and sole-owner atomic adoption.

Protocol/worker clocks are explicit fixtures; actual timing is separately tested.
"""
from dataclasses import replace
from types import SimpleNamespace
import hashlib,json,pickle,time
import numpy as np
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.body_planning import planning_factory
from teleop_v2.body_groups import INDICES
from teleop_v2.domain import Intent,SourceTime
from teleop_v2.mapping import Pose
from teleop_v2.model import PROJECT
from test_body_runtime import configuration,inputs,OwnerRig
from test_body_planning_choices import load_configuration

def selected(configuration):
    return replace(configuration,scheduling_policy='end_cycle_bilateral_v1',arm_control_policy='ik_position_v1',
        enable_proof_policy='stationary_16ms_20ms_v1')

@pytest.mark.parametrize('combined',[False,True])
def test_bilateral_worker_proves_both_named_targets_in_one_complete_path_and_legacy_refuses(combined):
    root=PROJECT/'qualification/fixtures';index=json.loads((root/'body-planning-jobs-v1.json').read_text())
    cp=root/index['configuration'];cfg=selected(load_configuration(cp,json.loads(cp.read_text())['files'][0][0]))
    jobs={}
    for side in ('left','right'):
        e=index['jobs'][side];raw=(root/e['file']).read_bytes();assert hashlib.sha256(raw).hexdigest()==e['sha256'];jobs[side]=pickle.loads(raw)
    payload=dict(jobs['left'].payload,arm_intents=tuple(jobs[s].payload['intent']for s in ('left','right')),
        arm_ordinary_s={s:jobs[s].payload['ordinary_s']for s in ('left','right')})
    if combined:
        from teleop_v2.body_batch import GroupTarget
        cfg=replace(cfg,scheduling_policy='end_cycle_complete_batch_v1')
        head=payload['references']['head'].state.position
        payload['targets']={'head':GroupTarget('position',tuple(float(v)for v in head),.1)}
    compute=planning_factory(cfg,'left')
    payload['deadline_ns']=time.monotonic_ns()+500_000_000;original=pickle.dumps(payload,protocol=5)
    result=compute(payload);assert result['accepted'],result
    assert pickle.dumps(payload,protocol=5)==original
    plans=result['plans'];assert {p.group for p in plans}==({'left','right','head'}if combined else{'left','right'})
    assert plans[0].certificate is plans[1].certificate and plans[0].complete_body is plans[1].complete_body
    assert plans[0].certificate.accepted and len(plans[0].complete_body.axes)==20
    legacy=planning_factory(replace(cfg,scheduling_policy='end_cycle_serialized_v1'),'left')
    payload['deadline_ns']=time.monotonic_ns()+500_000_000
    assert legacy(payload)['reason']=='bilateral_job_identity'

class Worker:
    process=SimpleNamespace(exitcode=None);ready=SimpleNamespace(is_set=lambda:True)
    def __init__(self):self.jobs=[];self.result=None
    def submit(self,job):self.jobs.append(job);return True
    def poll_deferred(self):r=self.result;self.result=None;return r
    def close(self):pass


@pytest.mark.parametrize('combined',[False,True])
def test_complete_batch_preserves_body_sources_and_failed_combination_yields_to_body(configuration,combined):
    from teleop_v2.body_batch import GroupTarget
    cfg=selected(configuration)
    if combined:cfg=replace(cfg,scheduling_policy='end_cycle_complete_batch_v1')
    with BodyRuntime(cfg,workers=False)as r:
        now=r.last_observation.sample_ns;offers={}
        for side in ('left','right'):
            intent=SimpleNamespace(channel=side,stamp=side,sequence=1)
            offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},
                frames={side:'arm-frame'},intent=intent,ordinary_s=.1)
        offers['body']=dict(targets={'head':GroupTarget('position',(0.,1.),.1)},
            deadlines={'head':now+150_000_000},sources={'head':SimpleNamespace(original=2)},frames={'head':'head-frame'},intent=None)
        r._offers=lambda _:{k:{**v,**{n:dict(v[n])for n in('targets','deadlines','sources','frames')}}for k,v in offers.items()}
        r.supervisor.register_submitted_batch=lambda *a:None;r.supervisor.register_submitted_candidate=lambda *a:None
        r.workers={name:Worker()for name in('left','right','body')}
        r._schedule(now);p=r.pending
        assert p.channel=='bilateral'
        assert set(p.sources)==({'left','right','head'}if combined else{'left','right'})
        if combined:
            job=r.workers['left'].jobs[-1]
            assert set(job.payload['targets'])=={'head'}and p.deadlines['head']==now+150_000_000
            assert p.frames['head']=='head-frame'
            r._retire('worker_refused');r._schedule(now)
            assert r.pending.channel=='body'and set(r.pending.sources)=={'head'}

@pytest.mark.parametrize('release_peer',[False,True])
@pytest.mark.parametrize('complete',[False,True])
def test_actual_sole_owner_adopts_both_or_neither_at_exact_future_state(configuration,release_peer,complete):
    cfg=selected(configuration)
    if complete:cfg=replace(cfg,scheduling_policy='end_cycle_complete_batch_v1')
    rig=OwnerRig(cfg);r=rig.runtime
    try:
        rig.enable();assert r.supervisor.calibrate('operator',r.supervisor.session_epoch,rig.now)
        goals=r.model.wrist_poses(r.last_observation.qpos)
        target_qpos=r.last_observation.qpos.copy()
        target_qpos[r.plant.body_qids[3]]+=.01;target_qpos[r.plant.body_qids[10]]-=.01
        desired=r.model.wrist_poses(target_qpos)
        for side in ('left','right'):
            g=goals[side];quaternion=np.asarray(__import__('pinocchio').Quaternion(g.rotation).coeffs()).ravel()
            goal=Pose(tuple(g.translation),tuple(quaternion))
            assert r.supervisor.grip(side,False,'operator',r.supervisor.session_epoch,rig.now)
            assert r.supervisor.grip(side,True,'operator',r.supervisor.session_epoch,rig.now)
            ack=r.supervisor.begin_grab(side,'direct-'+side,'operator',r.supervisor.stamp(side),goal,
                r.supervisor.channels[side].observation.sequence,rig.now,geometry_qualified=True)
            assert ack is not None
            moved=Pose(tuple(desired[side].translation),tuple(np.asarray(__import__('pinocchio').Quaternion(desired[side].rotation).coeffs()).ravel()))
            intent=Intent(side,'operator',r.supervisor.stamp(side),1,
                SourceTime('xr',rig.now,rig.now,rig.now+1_000_000_000),moved,rig.frame,'sim')
            assert r.supervisor.submit_intent(intent,rig.now)
        r.workers={name:Worker()for name in ('left','right','body')};now=rig.now;r._schedule(now);pending=r.pending
        assert pending.channel=='bilateral'
        compute=planning_factory(r.configuration,'left');payload=dict(r.workers['left'].jobs[-1].payload)
        payload['deadline_ns']=time.monotonic_ns()+500_000_000;result=compute(payload);assert result['accepted'],result
        response=SimpleNamespace(identity=pending.identity,deadline_ns=pending.worker_deadline_ns,
            started_ns=now,finished_ns=now+1_000_000,error=None,payload=result)
        r.workers['left'].result=SimpleNamespace(identity=pending.identity,materialize=lambda:response)
        if release_peer:r.supervisor.grip('right',False,'operator',r.supervisor.session_epoch,now)
        r.step(now)
        assert not r._guard_latched
        assert r.stats['arm_commits']==({'left':0,'right':0}if release_peer else{'left':1,'right':1})
        if not release_peer:
            assert r.last_commit_identity==pending.identity and r.supervisor._submitted_candidate is None
            assert all(r.committed_sources[s]is pending.sources[s]for s in ('left','right'))
        else:assert r.last_commit_identity!=pending.identity
    finally:rig.close()

def test_failed_pair_gets_two_single_arm_fallback_offers_before_retry(configuration):
    with BodyRuntime(selected(configuration),workers=False)as r:
        now=r.last_observation.sample_ns;offers={}
        for side in ('left','right'):
            intent=SimpleNamespace(channel=side,stamp=side,sequence=1)
            offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},
                frames={side:'frame'},intent=intent,ordinary_s=.1)
        r._offers=lambda _:{k:{**v,**{n:dict(v[n])for n in ('targets','deadlines','sources','frames')}}for k,v in offers.items()}
        r.supervisor.register_submitted_batch=lambda *a:None;r.supervisor.register_submitted_candidate=lambda *a:None
        r.workers={name:Worker()for name in ('left','right','body')}
        channels=[]
        for i in range(4):
            r._schedule(now);channels.append(r.pending.channel);r._retire('worker_refused')
        assert channels==['bilateral','left','right','bilateral']


@pytest.mark.parametrize('availability',['missing','starting','dead'])
def test_unavailable_pair_worker_does_not_consume_healthy_peer_offer(configuration,availability):
    with BodyRuntime(selected(configuration),workers=False)as r:
        now=r.last_observation.sample_ns;offers={}
        for side in ('left','right'):
            intent=SimpleNamespace(channel=side,stamp=side,sequence=1)
            offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},
                frames={side:'frame'},intent=intent,ordinary_s=.1)
        r._offers=lambda _:{k:{**v,**{n:dict(v[n])for n in ('targets','deadlines','sources','frames')}}for k,v in offers.items()}
        r.supervisor.register_submitted_batch=lambda *a:None;r.supervisor.register_submitted_candidate=lambda *a:None
        r.workers={name:Worker()for name in ('left','right','body')}
        if availability=='missing':r.workers.pop('left')
        elif availability=='starting':r.workers['left'].ready=SimpleNamespace(is_set=lambda:False)
        else:r.workers['left'].process=SimpleNamespace(exitcode=-9)
        for _ in range(4):
            r._schedule(now)
            assert r.pending is not None and r.pending.channel=='right'
            assert set(r.workers['right'].jobs[-1].payload['sources'])=={'right'}
            r._retire('test_complete')
        assert len(r.workers['right'].jobs)==4


def test_refused_pair_offer_yields_to_single_arm_before_another_pair(configuration):
    with BodyRuntime(selected(configuration),workers=False)as r:
        now=r.last_observation.sample_ns;offers={}
        for side in ('left','right'):
            intent=SimpleNamespace(channel=side,stamp=side,sequence=1)
            offers[side]=dict(targets={},deadlines={side:now+200_000_000},sources={side:SimpleNamespace(original=1)},
                frames={side:'frame'},intent=intent,ordinary_s=.1)
        r._offers=lambda _:{k:{**v,**{n:dict(v[n])for n in ('targets','deadlines','sources','frames')}}for k,v in offers.items()}
        r.supervisor.register_submitted_candidate=lambda *a:None
        r.workers={name:Worker()for name in ('left','right','body')}
        r.workers['left'].submit=lambda _:False
        r._schedule(now)
        assert r.pending is None and r._bilateral_cooldown==2
        r._schedule(now)
        assert r.pending.channel=='right'and len(r.workers['right'].jobs)==1
