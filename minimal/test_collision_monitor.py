"""Original coverage and lifecycle controls; geometry is offline kinematics only."""
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace as NS
import json, multiprocessing as mp, os, time
import numpy as np
import pytest
from teleop_v2.workers import Job, Result, LatestWorker
from collision import CollisionResult, ModeledCollision
from collision_monitor import CollisionMonitor, MAX_AGE_NS, geometry_check, sticky_checker

OUT=Path(os.environ['MONITOR_OUTPUT'])

class Flag:
    def is_set(self):return True
class Fake:
    def __init__(self):
        self.jobs=[];self.values=[];self.ready=Flag();self.health=NS(value=1)
        self.process=NS(is_alive=lambda:True);self.dropped=0;self.output_drops=NS(value=0)
    def submit(self,j):self.jobs.append(j);return True
    def poll(self):return self.values.pop(0) if self.values else None
    def close(self,timeout_s=.2):return dict(exit_code=0,forced=False)

def qpos():return np.array([0.,0.,0.,1.,0.,0.,0.])
def fake_monitor():
    w=Fake();return CollisionMonitor(NS(identity='c'),'m',7,max_age_ns=80_000_000,worker=w),w

def publish(m,w,ns=1_000_000_000,rev=1,sim=0.):
    assert m.submit(qpos(),sample_ns=ns,revision=rev,simulation_s=sim,now_ns=ns)
    j=w.jobs[-1]
    p=dict(snapshot=j.payload['snapshot'],model_identity='m',configuration_identity='c',
           result=asdict(CollisionResult(True,'clear','measured',margin_m=.01,elapsed_ns=5,queries=1)))
    r=Result(j.identity,j.deadline_ns,ns+1,ns+10,p,None);w.values.append(r)
    return r

def test_original_deadline_is_not_completion_or_poll_time_and_horizon_is_absolute():
    m,w=fake_monitor();r=publish(m,w);c=m.poll(1_010_000_000,horizon_ns=1_012_000_000)
    assert not c.hold and c.coverage_deadline_ns==1_080_000_000
    assert c.sample_ns==1_000_000_000 and c.checked_ns==1_000_000_010
    assert not m.poll(1_079_000_000,horizon_ns=1_079_999_999).hold
    assert m.poll(1_079_000_000,horizon_ns=1_080_000_000).reason=='collision_coverage_stale'
    assert m.poll(1_080_000_000).hold

def test_directional_contact_remains_measured_without_clearing_expiry():
    config = NS(identity='c')
    class Checker:
        def check(self, q):
            return CollisionResult(False, 'collision_threshold', 'measured', (1, 2), -.001, queries=1)

    with CollisionMonitor(config, 'm', 7, inline_check=geometry_check(
            Checker(), 'm', 'c', directional=True), directional=True) as monitor:
        acquired = time.monotonic_ns()
        assert monitor.submit(qpos(), sample_ns=acquired, revision=1, simulation_s=0., now_ns=acquired)
        current = monitor.poll()
        assert not current.hold and current.reason == 'collision_threshold'
        assert current.result.pair == (1, 2) and not current.result.accepted
        assert monitor.first_failure is None
        assert monitor.poll(acquired + MAX_AGE_NS).reason == 'collision_coverage_stale'

def test_new_clear_does_not_rearm_missing_stale_or_faulted_authority():
    m,w=fake_monitor();assert m.poll(999_000_000).reason=='collision_coverage_unavailable'
    publish(m,w);assert m.poll(1_001_000_000).hold
    assert m.rearm_after_enable(1_002_000_000)
    assert m.poll(1_003_000_000).hold
    publish(m,w,1_004_000_000,2,.04);assert not m.poll(1_005_000_000).hold
    assert m.poll(1_084_000_000).hold
    publish(m,w,1_085_000_000,3,.08);assert m.poll(1_086_000_000).hold
    assert m.rearm_after_enable(1_087_000_000)

@pytest.mark.parametrize('change,reason',[
 ('identity','collision_result_unknown_or_replayed'),('deadline','collision_result_time_or_deadline'),
 ('future','collision_result_time_or_deadline'),('model','collision_result_identity'),
 ('configuration','collision_result_identity'),('snapshot','collision_result_identity'),
 ('malformed','collision_result_malformed'),('error','collision_worker_error:'),
 ('expired','collision_coverage_stale')])
def test_invalid_results_cannot_refresh_coverage(change,reason):
    m,w=fake_monitor();r=publish(m,w);w.values.clear();now=1_010_000_000
    if change=='identity':r=replace(r,identity='unknown')
    elif change=='deadline':r=replace(r,deadline_ns=r.deadline_ns+1)
    elif change=='future':r=replace(r,finished_ns=now+1)
    elif change=='error':r=replace(r,error='injected_exception',payload=None)
    elif change=='expired':now=1_081_000_000
    else:
        p=dict(r.payload)
        if change=='model':p['model_identity']='wrong'
        elif change=='configuration':p['configuration_identity']='wrong'
        elif change=='snapshot':p['snapshot']=dict(p['snapshot'],sample_ns=1_000_000_001)
        else:p['result']=dict(p['result'],accepted='yes')
        r=replace(r,payload=p)
    w.values.append(r);c=m.poll(now)
    assert c.hold and c.reason.startswith(reason)
    assert c.coverage_deadline_ns in (0,1_080_000_000)

def test_replay_and_reordering_latch_and_require_a_new_clear_after_bad_result():
    m,w=fake_monitor();first=publish(m,w);assert not m.poll(1_001_000_000).hold
    second=publish(m,w,1_010_000_000,2,.04);assert not m.poll(1_011_000_000).hold
    w.values.append(first);assert m.poll(1_012_000_000).hold
    assert not m.rearm_after_enable(1_013_000_000)
    publish(m,w,1_014_000_000,3,.08);assert m.poll(1_015_000_000).hold
    assert m.rearm_after_enable(1_016_000_000)
    m,w=fake_monitor();old=publish(m,w);w.values.clear()
    publish(m,w,1_010_000_000,2,.04);assert not m.poll(1_011_000_000).hold
    w.values.append(old);assert m.poll(1_012_000_000).reason=='collision_result_order'

@pytest.mark.parametrize('kw',[
 dict(sample_ns=1_000_000_001),dict(revision=True),dict(simulation_s=float('nan')),
 dict(qpos=np.zeros(7)),dict(qpos=np.ones(8)),dict(now_ns=1_080_000_000),
 dict(sample_ns=(1<<63)-1,now_ns=(1<<63)-1)])
def test_bad_original_snapshot_fails_closed(kw):
    m,w=fake_monitor();args=dict(qpos=qpos(),sample_ns=1_000_000_000,revision=1,simulation_s=0.,now_ns=1_000_000_000);args.update(kw)
    assert not m.submit(**args) and m.coverage().hold and not w.jobs

def test_snapshot_copy_original_order_bounded_metadata_and_malformed_horizon():
    m,w=fake_monitor();q=qpos();assert m.submit(q,sample_ns=100,revision=1,simulation_s=0.,now_ns=100)
    q[0]=2;assert w.jobs[0].payload['qpos'][0]==0
    assert not m.submit(qpos(),sample_ns=101,revision=1,simulation_s=.1,now_ns=101)
    assert m.poll(102,horizon_ns=101).reason
    assert m.poll('bad').hold
    for i in range(2,100):assert m.submit(qpos(),sample_ns=100+i,revision=i,simulation_s=i*.04,now_ns=100+i)
    assert len(m.pending)==64

def test_hazard_is_distinct_from_unavailable_coverage_and_latches():
    m,w=fake_monitor();r=publish(m,w);w.values.clear()
    d=asdict(CollisionResult(False,'collision_threshold','measured',(1,2),-.001,100,10))
    w.values.append(replace(r,payload=dict(r.payload,result=d)))
    c=m.poll(1_001_000_000);assert c.hold and c.reason=='collision_threshold' and c.result.pair==(1,2)
    assert not m.rearm_after_enable(1_002_000_000)

def simple_factory(delay=0.,mode='clear',started=None):
    def check(p):
        if started is not None:started.set()
        if mode=='death':os._exit(17)
        if mode=='exception':raise RuntimeError('injected')
        time.sleep(delay)
        result=asdict(CollisionResult(True,'clear','measured',margin_m=.1,elapsed_ns=round(delay*1e9),queries=1))
        return dict(snapshot=p['snapshot'],model_identity=p['model_identity'],configuration_identity=p['configuration_identity'],result=result)
    return check

def ready(w):
    assert w.ready.wait(8) and w.health.value==1

def wait_result(m,seconds=1.):
    end=time.monotonic()+seconds;c=None
    while time.monotonic()<end:
        c=m.poll(time.monotonic_ns())
        if m.accepted or m.last_rejection and ('worker_error' in m.last_rejection or 'unavailable' in m.last_rejection and m.worker.health.value<0):break
        time.sleep(.001)
    return c

def test_slow_worker_skips_snapshots_without_backlog_and_owner_calls_stay_small():
    event=mp.get_context('spawn').Event();w=LatestWorker(simple_factory,.04,'clear',event,name='monitor-slow')
    m=CollisionMonitor(NS(identity='c'),'m',7,worker=w);cost=[]
    try:
        ready(w);n=time.monotonic_ns();assert m.submit(qpos(),sample_ns=n,revision=1,simulation_s=0.,now_ns=n)
        assert event.wait(1)
        for i in range(2,23):
            n=time.monotonic_ns();t=time.thread_time_ns();assert m.submit(qpos(),sample_ns=n,revision=i,simulation_s=i*.002,now_ns=n);m.poll(time.monotonic_ns());cost.append(time.thread_time_ns()-t)
            time.sleep(.001)
        end=time.monotonic()+.13
        while time.monotonic()<end:m.poll(time.monotonic_ns());time.sleep(.001)
        assert w.dropped>0 and m.accepted<=3 and w.incoming.qsize()<=1
        assert max(cost)<10_000_000
        (OUT/'slow-metrics.json').write_text(json.dumps(dict(submitted=m.submitted,checked=m.accepted,replacements=w.dropped,owner_combined_thread_cpu_ns=cost,max_owner_combined_thread_cpu_ns=max(cost),maximum_pending_slots=1,evidence=m.evidence()),indent=2))
    finally:cleanup=m.close()
    assert cleanup['exit_code']==0 and not w.process.is_alive()

@pytest.mark.parametrize('mode,delay',[('exception',0.),('clear',.15),('death',0.),('clear',10.)])
def test_exception_stale_hang_death_and_bounded_cleanup(mode,delay):
    event=mp.get_context('spawn').Event();w=LatestWorker(simple_factory,delay,mode,event,name='monitor-failure')
    m=CollisionMonitor(NS(identity='c'),'m',7,worker=w)
    try:
        ready(w);n=time.monotonic_ns();assert m.submit(qpos(),sample_ns=n,revision=1,simulation_s=0.,now_ns=n);assert event.wait(1)
        time.sleep(.09);c=m.poll(time.monotonic_ns());assert c.hold
        if mode=='death':assert c.reason=='collision_worker_unavailable'
        if mode=='exception':assert 'worker_error' in c.reason
    finally:
        begin=time.monotonic();cleanup=m.close(.05);elapsed=time.monotonic()-begin
    assert not w.process.is_alive() and elapsed<1
    assert m.close()==cleanup and m.poll(time.monotonic_ns()).hold
    with (OUT/'cleanup.jsonl').open('a') as f:f.write(json.dumps(dict(mode=mode,delay_s=delay,cleanup=cleanup,elapsed_s=elapsed))+'\n')

@pytest.fixture(scope='module')
def geometry():
    from runtime import configuration
    candidate=Path(os.environ['MONITOR_CANDIDATE']);cfg=configuration(candidate);p=cfg.plant()
    return cfg,p,ModeledCollision(p.model,p.body_qids)

def test_inline_checks_remeasure_paused_state_without_extending_old_evidence(geometry):
    cfg, plant, checker = geometry
    qpos = plant.data.qpos.copy()
    check = geometry_check(checker, plant.model.identity, cfg.identity)
    with CollisionMonitor(cfg, plant.model.identity, plant.model.mj.nq, inline_check=check) as monitor:
        first = time.monotonic_ns()
        assert monitor.submit(qpos, sample_ns=first, revision=1, simulation_s=0., now_ns=first)
        assert monitor.poll().coverage_deadline_ns == first + MAX_AGE_NS
        assert monitor.rearm_after_enable()

        second = time.monotonic_ns()
        assert monitor.submit(qpos, sample_ns=second, revision=1, simulation_s=0., now_ns=second)
        coverage = monitor.poll()
        assert not coverage.hold
        assert coverage.sample_ns == second and coverage.coverage_deadline_ns == second + MAX_AGE_NS
        assert coverage.result.accepted and coverage.result.queries > 0
        assert monitor.poll(second + MAX_AGE_NS).reason == 'collision_coverage_stale'

        changed = qpos.copy()
        changed[2] -= .3
        third = time.monotonic_ns()
        assert not monitor.submit(changed, sample_ns=third, revision=1, simulation_s=0., now_ns=third)
        assert monitor.last_rejection == 'collision_snapshot_order'
        assert monitor.submit(changed, sample_ns=third, revision=2, simulation_s=.002, now_ns=third)
        coverage = monitor.poll()
        assert coverage.hold and coverage.result.reason == 'collision_threshold'

def test_unchanged_real_geometry_normal_environment_and_interarm(geometry):
    cfg,p,checker=geometry;q=p.data.qpos.copy();assert checker.check(q).accepted
    lower=q.copy();lower[2]-=.3
    assert checker.check(lower).reason=='collision_threshold'
    m=checker.model
    ix=np.array([i for i,(a,b) in enumerate(zip(checker.first,checker.second)) if {m.body(int(m.geom_bodyid[a])).name.split('_')[0],m.body(int(m.geom_bodyid[b])).name.split('_')[0]}=={'left','right'}])
    rng=np.random.default_rng(41);bad=q.copy();pair=None
    import mujoco
    for _ in range(300):
        bad[p.model.qpos_ids]=rng.uniform(p.model.profile.lower,p.model.profile.upper)
        checker.data.qpos[:]=bad;mujoco.mj_kinematics(m,checker.data)
        failed,margin,_,breach=checker.native.partition(m,checker.data,checker.first[ix],checker.second[ix],checker.thresholds[ix],checker.thresholds[ix])
        if breach:
            at=ix[failed[0]];pair=(int(checker.first[at]),int(checker.second[at]));break
    assert pair is not None and margin<0 and not checker.check(bad).accepted
    records=[]
    with CollisionMonitor(cfg,p.model.identity,m.nq) as monitor:
        ready(monitor.worker)
        for i,state in enumerate((q,q,lower,bad),1):
            before=monitor.accepted;n=time.monotonic_ns()
            assert monitor.submit(state,sample_ns=n,revision=i,simulation_s=i*.04,now_ns=n)
            end=time.monotonic()+1
            while time.monotonic()<end and monitor.accepted==before:
                monitor.poll(time.monotonic_ns());time.sleep(.001)
            assert monitor.accepted>before
            c=monitor.coverage();assert c.result.accepted is (i<=2)
            if i==1:
                assert monitor.rearm_after_enable(time.monotonic_ns())
                assert monitor.coverage().hold
            if i==2:assert not monitor.coverage().hold
            records.append(dict(coverage=asdict(monitor.coverage()),evidence=monitor.evidence()))
    assert not monitor.worker.process.is_alive()
    (OUT/'geometry-metrics.json').write_text(json.dumps(dict(pairs=len(checker.first),interarm_pairs=len(ix),independent_interarm_pair=pair,independent_interarm_margin_m=float(margin),snapshots=records,cleanup=monitor.cleanup),indent=2))


def broken_factory():raise RuntimeError('initialization_failed_control')

def test_initialization_failure_is_unavailable_and_cleaned():
    w=LatestWorker(broken_factory,name='monitor-init-failure')
    m=CollisionMonitor(NS(identity='c'),'m',7,worker=w)
    try:
        assert w.ready.wait(3) and w.health.value<0
        assert m.poll(time.monotonic_ns()).reason=='collision_worker_unavailable'
        assert not m.rearm_after_enable(time.monotonic_ns())
    finally:cleanup=m.close()
    assert not w.process.is_alive() and 'initialization_failed_control' in cleanup['initialization_error']


def test_late_completion_is_unavailable_not_a_geometric_collision_and_preserves_original():
    w=LatestWorker(simple_factory,.10,'clear',name='monitor-late')
    m=CollisionMonitor(NS(identity='c'),'m',7,max_age_ns=80_000_000,worker=w)
    try:
        ready(w);n=time.monotonic_ns();assert m.submit(qpos(),sample_ns=n,revision=7,simulation_s=.2,now_ns=n)
        time.sleep(.13);c=m.poll(time.monotonic_ns());e=m.evidence()
        assert c.hold and c.reason=='collision_coverage_stale' and c.result.accepted
        a=e['latest_attempt'];assert a['snapshot']['sample_ns']==n and a['snapshot']['revision']==7
        assert a['deadline_ns']==n+80_000_000 and a['finished_ns']>=a['deadline_ns']
        assert a['error'] is None and e['latest_checked']['result']['accepted'] is True
        (OUT/'late-result.json').write_text(json.dumps(e,indent=2))
    finally:m.close()
    assert not w.process.is_alive()


def overwrite_factory():
    def check(p):
        bad=p['qpos'][0]>.5
        if p['qpos'][1]>.5:time.sleep(.10)
        result=CollisionResult(not bad,'collision_threshold' if bad else 'clear','measured',
            (1,2) if bad else None,-.001 if bad else .1,10,1)
        return dict(snapshot=p['snapshot'],model_identity=p['model_identity'],configuration_identity=p['configuration_identity'],result=asdict(result))
    return sticky_checker(check)


def test_real_outgoing_overwrite_preserves_first_hazard_until_explicit_new_epoch():
    w=LatestWorker(overwrite_factory,name='monitor-overwrite');m=CollisionMonitor(NS(identity='c'),'m',7,worker=w)
    try:
        ready(w);a=qpos();a[0]=1.;n=time.monotonic_ns()
        assert m.submit(a,sample_ns=n,revision=1,simulation_s=.01,now_ns=n)
        end=time.monotonic()+1
        while time.monotonic()<end and w.outgoing.qsize()==0:time.sleep(.001)
        assert w.outgoing.qsize()==1
        # Do not poll A. B's publication replaces A's notice.
        n2=time.monotonic_ns();assert m.submit(qpos(),sample_ns=n2,revision=2,simulation_s=.02,now_ns=n2)
        end=time.monotonic()+1
        while time.monotonic()<end and w.output_drops.value==0:time.sleep(.001)
        assert w.output_drops.value>=1
        c=m.poll(time.monotonic_ns());e=m.evidence()
        assert c.result.accepted and c.revision==2 and c.hold
        assert e['first_failure']['snapshot']['revision']==1
        assert e['first_failure']['result']['reason']=='collision_threshold'
        assert e['first_failure']['result']['pair']==(1,2)
        # First cause remains valid after bounded metadata evicts its old job.
        m.recent.clear();n_mid=time.monotonic_ns()
        assert m.submit(qpos(),sample_ns=n_mid,revision=3,simulation_s=.025,now_ns=n_mid)
        before=m.accepted;end=time.monotonic()+1
        while time.monotonic()<end and m.accepted==before:m.poll(time.monotonic_ns());time.sleep(.001)
        assert m.accepted>before and m.coverage().result.accepted and m.first_failure is not None
        old_epoch=m.epoch;assert m.rearm_after_enable(time.monotonic_ns())
        assert m.epoch!=old_epoch and m.coverage().hold and m.coverage().coverage_deadline_ns==0
        n3=time.monotonic_ns();assert m.submit(qpos(),sample_ns=n3,revision=4,simulation_s=.03,now_ns=n3)
        end=time.monotonic()+1
        while time.monotonic()<end and m.last is None:m.poll(time.monotonic_ns());time.sleep(.001)
        assert not m.coverage().hold and m.evidence()['first_failure'] is None
        assert m.evidence()['previous_epoch_failure']['snapshot']['revision']==1
        (OUT/'overwrite.json').write_text(json.dumps(dict(before_enable=e,after_new_epoch=m.evidence()),indent=2))
    finally:m.close()
    assert not w.process.is_alive()


def test_expired_clear_notice_cannot_hide_previously_checked_hazard():
    w=LatestWorker(overwrite_factory,name='monitor-expired-overwrite');m=CollisionMonitor(NS(identity='c'),'m',7,max_age_ns=80_000_000,worker=w)
    try:
        ready(w);a=qpos();a[0]=1.;n=time.monotonic_ns()
        assert m.submit(a,sample_ns=n,revision=1,simulation_s=.01,now_ns=n)
        end=time.monotonic()+1
        while time.monotonic()<end and w.outgoing.qsize()==0:time.sleep(.001)
        assert w.outgoing.qsize()==1
        b=qpos();b[1]=1.;n2=time.monotonic_ns()
        assert m.submit(b,sample_ns=n2,revision=2,simulation_s=.02,now_ns=n2)
        end=time.monotonic()+1
        while time.monotonic()<end and w.output_drops.value==0:time.sleep(.001)
        assert w.output_drops.value>=1
        c=m.poll(time.monotonic_ns());e=m.evidence()
        assert c.hold and c.reason=='collision_threshold' and c.result.accepted
        assert c.checked_ns>=c.coverage_deadline_ns
        assert e['first_failure']['snapshot']['revision']==1
        assert not m.rearm_after_enable(time.monotonic_ns())
        (OUT/'expired-overwrite.json').write_text(json.dumps(e,indent=2))
    finally:m.close()
    assert not w.process.is_alive()


def test_new_epoch_wait_is_bounded_and_retired_notice_never_supplies_coverage():
    m,w=fake_monitor();old=publish(m,w);m.poll(1_001_000_000)
    assert m.rearm_after_enable(1_002_000_000)
    w.values.append(old);c=m.poll(1_003_000_000)
    assert c.hold and c.awaiting_new_epoch and c.reason=='collision_new_epoch_pending'
    assert c.coverage_deadline_ns==0 and m.retired_results==1
    assert c.epoch_establishment_deadline_ns==1_082_000_000
    c=m.poll(1_082_000_000);assert c.hold and not c.awaiting_new_epoch
    publish(m,w,1_083_000_000,2,.04);assert m.poll(1_084_000_000).hold


def test_real_clock_uses_receipt_after_transport_read_without_renewing_coverage(monkeypatch):
    import collision_monitor
    m,w=fake_monitor();publish(m,w)
    clock=iter((1_000_000_005,1_000_000_020))
    monkeypatch.setattr(collision_monitor.time,'monotonic_ns',lambda:next(clock))
    c=m.poll()
    assert not c.hold and c.received_ns==1_000_000_020
    assert c.coverage_deadline_ns==1_080_000_000


def test_real_clock_still_rejects_a_genuinely_future_result(monkeypatch):
    import collision_monitor
    m,w=fake_monitor();r=publish(m,w);w.values[:]=[replace(r,finished_ns=1_000_000_030)]
    clock=iter((1_000_000_005,1_000_000_020))
    monkeypatch.setattr(collision_monitor.time,'monotonic_ns',lambda:next(clock))
    assert m.poll().reason=='collision_result_time_or_deadline'


def test_real_enable_receipt_does_not_renew_original_epoch_wait_budget(monkeypatch):
    import collision_monitor
    m,w=fake_monitor();publish(m,w)
    clock=iter((1_000_000_005,1_000_000_007,1_000_000_020,1_000_000_025))
    monkeypatch.setattr(collision_monitor.time,'monotonic_ns',lambda:next(clock))
    assert m.rearm_after_enable()
    c=m.coverage();assert c.awaiting_new_epoch and c.coverage_deadline_ns==0
    assert c.epoch_establishment_deadline_ns==1_080_000_005


def test_recovery_release_retires_preceding_overlap_but_requires_new_clear():
    m,w=fake_monitor();r=publish(m,w)
    p=dict(r.payload);p['result']=asdict(CollisionResult(False,'collision_threshold','measured',(1,2),-.001,5,1))
    w.values[:]=[replace(r,payload=p)]
    assert m.poll(1_001_000_000).hold
    old=m.epoch
    # Trusted owner current-point check already clear; async result is older.
    assert m.rearm_after_recovery_release(1_002_000_000)
    assert m.epoch!=old and m.coverage().awaiting_new_epoch and m.coverage().hold
    w.values.append(r);assert m.poll(1_003_000_000).awaiting_new_epoch
    publish(m,w,1_004_000_000,2,.04)
    assert not m.poll(1_005_000_000).hold


def test_recovery_release_cannot_clear_checker_fault_or_new_epoch_timeout():
    m,w=fake_monitor();r=publish(m,w);w.values[:]=[replace(r,error='injected_exception',payload=None)]
    assert m.poll(1_001_000_000).hold
    assert not m.rearm_after_recovery_release(1_002_000_000)
    m,w=fake_monitor();assert m.rearm_after_recovery_release(1_000_000_000)
    assert m.poll(1_080_000_000).hold and not m.coverage().awaiting_new_epoch


def test_recovery_release_does_not_hide_checker_error_behind_old_collision():
    m,w=fake_monitor();r=publish(m,w)
    p=dict(r.payload);p['result']=asdict(CollisionResult(False,'collision_threshold','measured',(1,2),-.001,5,1))
    w.values[:]=[replace(r,payload=p)]
    assert m.poll(1_001_000_000).reason=='collision_threshold'
    r=publish(m,w,1_002_000_000,2,.04);w.values[:]=[replace(r,error='injected_exception',payload=None)]
    assert m.poll(1_003_000_000).reason=='collision_threshold'
    assert m.last_rejection.startswith('collision_worker_error:')
    assert not m.rearm_after_recovery_release(1_004_000_000)
