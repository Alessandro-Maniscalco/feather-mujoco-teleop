"""Exact accepted-byte evidence, replacement accounting and owned-resource races."""
import json
import os
from pathlib import Path
import select
import signal
import sys
import time

import pytest

from teleop_v2.worker_liveness import OwnedLeader
from teleop_v2.worker_archive import WorkerArchive, ArchiveReconciliation as Reconciliation, read_archive
from teleop_v2.workers import LatestWorker, Job, _snapshot
from test_workers import compute_factory

sys.path.insert(0,str(Path(__file__).parents[1]/'tools'))
from fault_completion import account_death_archive


def journal_worker(*args,**kwargs):
    return LatestWorker(*args,progress_witness=True,**kwargs)


def read_stream(directory,filename='records.bin'):
    return list(read_archive(directory,stream='accepted' if filename=='accepted.bin' else 'worker'))


def stream_counts(receipt):
    return [{key:(receipt['bytes_written'] if key=='bytes' else receipt[key]) for key in
        ('offered','offer_drops','processed','retained','retention_drops','bytes')},receipt['accepted_jobs']]


def patch_allocation(monkeypatch,allocate):
    import teleop_v2.workers as workers
    import teleop_v2.worker_archive as archives
    monkeypatch.setattr(workers,'LatestSharedSlot',allocate)
    monkeypatch.setattr(archives,'LatestSharedSlot',allocate)


def until(predicate,seconds=10):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        value=predicate()
        if value:return value
        time.sleep(.001)
    raise AssertionError('bounded_fixture_timeout')


def stop_owned(worker):
    assert worker.process._parent_pid==os.getpid()
    fd=os.pidfd_open(worker.process.pid)
    try:signal.pidfd_send_signal(fd,signal.SIGSTOP)
    finally:os.close(fd)
    until(lambda:Path(f'/proc/{worker.process.pid}/stat').read_text().rsplit(')',1)[1].split()[0]=='T')


def kill_owned(worker):
    assert worker.process._parent_pid==os.getpid()
    fd=os.pidfd_open(worker.process.pid)
    try:
        before=time.monotonic_ns();signal.pidfd_send_signal(fd,signal.SIGKILL);after=time.monotonic_ns()
        poller=select.poll();poller.register(fd,select.POLLIN)
        started=time.monotonic_ns();first=poller.poll(20);first_end=time.monotonic_ns()
        late=[] if first else poller.poll(980)
        return {'signal_before_ns':before,'signal_after_ns':after,'poll_entry_ns':started,
            'poll20_return_ns':first_end,'death_within_20ms':bool(first),'later_diagnostic_events':late,
            'death_observed_ns':time.monotonic_ns() if first or late else None,'phase':'complete' if first else 'error'}
    finally:os.close(fd)


def original_job(identity='job'):
    return Job(identity,time.monotonic_ns()+2_000_000_000,{'block_ms':0,'value':[1,2,3]})


def accepted_meta(identity='job',serial=1,previous=None,replaced=False,total=0):
    return {'identity':identity,'slot_version':2*serial,'previous_version':2*(serial-1),
            'previous_identity':previous,'replaced_before_ack':replaced,'overwrite_total':total}


def test_live_exact_snapshot_is_shared_with_worker_and_owner_journal(tmp_path):
    worker=journal_worker(compute_factory,archive_dir=tmp_path/'live');closed=False
    try:
        assert worker.ready.wait(5);job=original_job();assert worker.submit(job)
        job.payload['value'].append(99)
        assert until(worker.poll).payload==[1,2,3]
        cleanup=worker.close();closed=True
        assert cleanup['archive']['complete']
        owner=read_stream(tmp_path/'live','accepted.bin');worker_rows=read_stream(tmp_path/'live')
        assert len(owner)==1 and len(worker_rows)==2
        job_row=next(row for row in worker_rows if row[0]['kind']=='job')
        assert owner[0][1]==job_row[1] and owner[0][0]['raw_sha256']==job_row[0]['raw_sha256']
    finally:
        if not closed:worker.close()


def test_result_first_cross_queue_order_reconciles_without_inventing_arrival_order(tmp_path):
    archive=WorkerArchive(tmp_path/'reorder');closed=False
    try:
        until(lambda:archive.health.value==1)
        worker,owner=archive.publisher(),archive.accepted_publisher()
        job=_snapshot(original_job());result=b'finite-local-result'
        assert worker.offer(1,'job',job,{'identity':'job'})
        assert worker.offer(1,'result',result,{'identity':'job'})
        until(lambda:archive.counts[0]['processed'].value==2)
        assert archive.counts[1]['processed'].value==0
        assert owner.offer(1,'accepted_job',job,accepted_meta())
        receipt=archive.close();closed=True
        assert receipt['complete']
        assert json.loads((tmp_path/'reorder/recorder.json').read_text())['reconciliation']=={
            'identities':1,'errors':[],'accepted_without_receive':0,'received_without_accepted':0,'results_without_receive':0,
            'pending_jobs':0,'superseded_before_receive':0,'received_despite_replacement':0,'overwrite_total':0}
    finally:
        if not closed:archive.close()


@pytest.mark.parametrize('fault',['duplicate_accepted','mismatched_bytes','missing_owner','missing_worker_job','serial_mismatch','identity_capacity'])
def test_bounded_reconciliation_rejects_adversarial_joins(fault):
    ledger=Reconciliation(1)
    job={'identity':'same','kind':'job','serial':1,'raw_sha256':'abc'}
    accepted=dict(job,**{k:v for k,v in accepted_meta('same').items() if k!='identity'},kind='accepted_job')
    result=dict(job,kind='result',raw_sha256='result')
    if fault!='missing_worker_job':ledger.add(job)
    ledger.add(result)
    if fault!='missing_owner':ledger.add(dict(accepted,raw_sha256='changed') if fault=='mismatched_bytes' else accepted)
    if fault=='duplicate_accepted':ledger.add(accepted)
    if fault=='serial_mismatch':
        ledger=Reconciliation(1);ledger.add(job);ledger.add(dict(result,serial=2));ledger.add(accepted)
    if fault=='identity_capacity':ledger.add(dict(accepted,identity='extra'))
    summary=ledger.summary()
    assert any(summary[key] for key in ('errors','accepted_without_receive','received_without_accepted','results_without_receive','pending_jobs'))
    assert len(ledger.rows)<=1


def test_stopped_recorder_owner_queue_overflow_stays_nonblocking_and_incomplete(tmp_path,record_property):
    worker=journal_worker(compute_factory,archive_dir=tmp_path/'overflow',archive_options={'capacity':2});closed=False
    try:
        assert worker.ready.wait(5);until(lambda:worker.archive.health.value==1)
        pid=worker.archive.process.pid;fd=os.pidfd_open(pid)
        try:signal.pidfd_send_signal(fd,signal.SIGSTOP)
        finally:os.close(fd)
        until(lambda:Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[0]=='T')
        durations=[]
        for index in range(8):
            start=time.monotonic_ns();assert worker.submit(original_job(str(index)));durations.append(time.monotonic_ns()-start)
            assert until(worker.poll).payload==[1,2,3]
        assert worker.archive.counts[1]['offer_drops'].value==6
        start=time.monotonic_ns();cleanup=worker.close();closed=True;close_ns=time.monotonic_ns()-start
        assert not cleanup['archive']['complete'] and cleanup['archive']['forced']
        assert close_ns<1_000_000_000 and max(durations)<10_000_000
        record_property('overflow',json.dumps({'submit_ns':durations,'close_ns':close_ns,'cleanup':cleanup}))
    finally:
        if not closed:worker.close()


def test_owned_leader_guard_fails_closed_for_malformed_changed_and_reaped_identity(monkeypatch):
    worker=LatestWorker(compute_factory);guard=None
    try:
        assert worker.ready.wait(5);guard=OwnedLeader(worker.process);assert guard.available()
        pid,parent,start=guard.identity
        with monkeypatch.context() as patch:
            for value in ((pid,'Z',parent,start),(pid,'?',parent,start),(pid,'S',parent,start+1),(pid+1,'S',parent,start)):
                patch.setattr(guard,'read',lambda:value);assert not guard.available()
            patch.setattr(guard,'read',lambda:(_ for _ in ()).throw(OSError('gone')));assert not guard.available()
        kill_owned(worker);worker.process.join(1);assert not guard.available()
        other=LatestWorker(compute_factory)
        try:assert other.ready.wait(5);assert not guard.available()
        finally:other.close()
    finally:
        if guard is not None:guard.close()
        worker.close()


@pytest.mark.parametrize('bound',['jobs','bytes'])
def test_both_journal_streams_share_declared_retention_bounds(tmp_path,bound):
    options={'max_jobs':1} if bound=='jobs' else {'max_bytes':600}
    archive=WorkerArchive(tmp_path/'retention',**options);closed=False
    try:
        until(lambda:archive.health.value==1);worker,owner=archive.publisher(),archive.accepted_publisher()
        for serial in (1,2):
            identity=str(serial);job=b'x'*100
            assert worker.offer(serial,'job',job,{'identity':identity})
            assert worker.offer(serial,'result',b'result',{'identity':identity})
            assert owner.offer(serial,'accepted_job',job,accepted_meta(identity,serial,None if serial==1 else str(serial-1)))
        receipt=archive.close();closed=True
        assert not receipt['complete'] and receipt['writer_health']==2
        assert sum(row['retention_drops'] for row in stream_counts(receipt))>0
        if bound=='jobs':
            assert [row['retained'] for row in stream_counts(receipt)]==[2,1]
            assert [row['retention_drops'] for row in stream_counts(receipt)]==[2,1]
        else:assert sum(row['bytes'] for row in stream_counts(receipt))<=600
    finally:
        if not closed:archive.close()


def test_live_started_job_without_result_is_durable_but_not_ordinary_complete(tmp_path):
    archive=WorkerArchive(tmp_path/'interrupted');closed=False
    try:
        until(lambda:archive.health.value==1);job=b'exact-started-input'
        assert archive.publisher().offer(1,'job',job,{'identity':'started'})
        assert archive.accepted_publisher().offer(1,'accepted_job',job,accepted_meta('started'))
        receipt=archive.close();closed=True
        assert receipt['writer_health']==1 and not receipt['complete']
        assert receipt['reconciliation']['pending_jobs']==1
        assert receipt['reconciliation']['accepted_without_receive']==0
        assert all(row['offered']==row['processed']==row['retained'] for row in stream_counts(receipt))
    finally:
        if not closed:archive.close()


@pytest.mark.parametrize('recover',[False,True])
def test_latest_input_replacement_retains_every_accepted_job_with_exact_disposition(tmp_path,record_property,recover):
    worker=journal_worker(compute_factory,archive_dir=tmp_path/'latest');closed=False
    try:
        assert worker.ready.wait(5);until(lambda:worker.archive.health.value==1);stop_owned(worker)
        for index in range(5):assert worker.submit(original_job(str(index)))
        assert worker.incoming.overwrites==4
        if recover:
            fd=os.pidfd_open(worker.process.pid)
            try:signal.pidfd_send_signal(fd,signal.SIGCONT)
            finally:os.close(fd)
            assert until(worker.poll).identity=='4'
        else:kill_owned(worker)
        cleanup=worker.close();closed=True;archive=cleanup['archive'];summary=archive['reconciliation']
        assert len(read_stream(tmp_path/'latest','accepted.bin'))==5
        assert summary['superseded_before_receive']==4 and summary['overwrite_total']==4
        assert archive['overwrite_accounting_matches']
        assert summary['accepted_without_receive']==(0 if recover else 1)
        assert archive['complete'] is recover
        record_property('latest_dispositions',json.dumps({'recover':recover,'cleanup':cleanup}))
    finally:
        if not closed:worker.close()


def test_unacknowledged_replacement_can_still_have_been_received():
    ledger=Reconciliation(2)
    for serial,identity in ((1,'first'),(2,'second')):
        metadata=accepted_meta(identity,serial,None if serial==1 else 'first',serial==2,serial-1)
        ledger.add(dict(metadata,kind='accepted_job',serial=serial,raw_sha256=identity))
    for serial,identity in ((1,'first'),(2,'second')):
        ledger.add(dict(identity=identity,kind='job',serial=serial,raw_sha256=identity))
        ledger.add(dict(identity=identity,kind='result',serial=serial,raw_sha256='result'))
    summary=ledger.summary()
    assert not summary['errors'] and summary['overwrite_total']==1
    assert summary['received_despite_replacement']==1 and summary['superseded_before_receive']==0
    assert summary['accepted_without_receive']==summary['pending_jobs']==0


@pytest.mark.parametrize('field,value',[('slot_version',4),('previous_identity','foreign'),('previous_version',False),
    ('replaced_before_ack',1),('overwrite_total',True),('overwrite_total',1)])
def test_invalid_publication_chain_never_explains_missing_input(field,value):
    ledger=Reconciliation(2);metadata=accepted_meta();metadata[field]=value
    ledger.add(dict(metadata,kind='accepted_job',serial=1,raw_sha256='job'))
    assert ledger.summary()['errors']==['invalid_accepted_publication_chain']
    assert ledger.summary()['accepted_without_receive']==1


@pytest.mark.parametrize('fail_at',range(1,8))
def test_partial_constructor_unlinks_only_its_created_slots(tmp_path,monkeypatch,fail_at):
    import teleop_v2.workers as module
    original=module.LatestSharedSlot;created=[];calls=0
    def allocate(*args,**kwargs):
        nonlocal calls
        calls+=1
        if calls==fail_at:raise OSError('injected_allocation_failure')
        slot=original(*args,**kwargs);created.append(slot._memory.name);return slot
    patch_allocation(monkeypatch,allocate)
    with pytest.raises(OSError,match='injected_allocation_failure'):
        journal_worker(compute_factory,archive_dir=tmp_path/'partial',archive_options={'capacity':2})
    assert all(not (Path('/dev/shm')/name).exists() for name in created)


def test_archive_start_failure_releases_both_queues_and_worker_slots(tmp_path,monkeypatch):
    import multiprocessing.context
    import teleop_v2.workers as module
    original=module.LatestSharedSlot;created=[]
    def allocate(*args,**kwargs):
        slot=original(*args,**kwargs);created.append(slot._memory.name);return slot
    def failed_start(self):raise OSError('injected_start_failure')
    patch_allocation(monkeypatch,allocate)
    monkeypatch.setattr(multiprocessing.context.SpawnProcess,'start',failed_start)
    with pytest.raises(OSError,match='injected_start_failure'):
        journal_worker(compute_factory,archive_dir=tmp_path/'start-failure',archive_options={'capacity':2})
    assert len(created)==7 and all(not (Path('/dev/shm')/name).exists() for name in created)


def test_leader_open_failure_cleans_started_owned_children_and_slots(tmp_path,monkeypatch):
    import teleop_v2.workers as module
    import teleop_v2.lifetime as lifetime
    original=module.LatestSharedSlot;register=lifetime.register_owned_child;created=[];children=[]
    def allocate(*args,**kwargs):
        slot=original(*args,**kwargs);created.append(slot._memory.name);return slot
    def record(process,role):children.append(process);return register(process,role)
    def unavailable(process):raise OSError('injected_leader_failure')
    patch_allocation(monkeypatch,allocate)
    monkeypatch.setattr(lifetime,'register_owned_child',record)
    monkeypatch.setattr(module,'OwnedLeader',unavailable)
    with pytest.raises(OSError,match='injected_leader_failure'):
        journal_worker(compute_factory,archive_dir=tmp_path/'leader-failure',archive_options={'capacity':2})
    assert len(children)==2 and all(not process.is_alive() for process in children)
    assert all(not (Path('/dev/shm')/name).exists() for name in created)


def test_leader_constructor_read_failure_closes_preopened_descriptor(monkeypatch):
    worker=LatestWorker(compute_factory);opened=[];original=os.open
    try:
        assert worker.ready.wait(5)
        def record(path,*args,**kwargs):
            fd=original(path,*args,**kwargs)
            if path==f'/proc/{worker.process.pid}/stat':opened.append(fd)
            return fd
        monkeypatch.setattr(os,'open',record)
        monkeypatch.setattr(OwnedLeader,'read',lambda self:(_ for _ in ()).throw(ValueError('bad_stat')))
        with pytest.raises(ValueError,match='bad_stat'):OwnedLeader(worker.process)
        assert len(opened)==1
        with pytest.raises(OSError):os.fstat(opened[0])
    finally:worker.close()


def test_new_resource_close_is_idempotent(tmp_path):
    worker=journal_worker(compute_factory,archive_dir=tmp_path/'idempotent')
    assert worker.ready.wait(5);fd=worker.leader.fd
    first=worker.close();assert worker.close()==first
    with pytest.raises(OSError):os.fstat(fd)


@pytest.mark.parametrize('kill_at',['after_return','between_publication_and_journal'])
def test_exact_accepted_bytes_survive_kill_before_receive(tmp_path,monkeypatch,kill_at):
    import teleop_v2.workers as workers
    worker=journal_worker(compute_factory,archive_dir=tmp_path/'death');closed=False;death=None
    try:
        assert worker.ready.wait(5);until(lambda:worker.archive.health.value==1)
        stop_owned(worker);job=original_job('accepted-unreceived');encoded=_snapshot(job)
        original_latest=workers._latest
        def publish_then_kill(queue,value,*args):
            nonlocal death
            result=original_latest(queue,value,*args)
            if queue is worker.incoming:
                death=kill_owned(worker)
                job.payload['value'].append(99)
                job.__dict__['identity']='mutated-after-publication'
            return result
        if kill_at=='between_publication_and_journal':monkeypatch.setattr(workers,'_latest',publish_then_kill)
        assert worker.submit(job)
        if kill_at=='after_return':death=kill_owned(worker)
        cleanup=worker.close();closed=True
        accepted=read_stream(tmp_path/'death','accepted.bin')
        assert len(accepted)==1 and accepted[0][1]==encoded
        assert accepted[0][0]['identity']=='accepted-unreceived'
        assert read_stream(tmp_path/'death')==[]
        assert cleanup['archive']['reconciliation']['accepted_without_receive']==1
        assert not cleanup['archive']['complete'] and cleanup['archive']['writer_health']==1
        checks,_=account_death_archive(tmp_path/'death',death,cleanup['archive'],
            [{'kind':'plan_submitted','channel':'left','identity':'accepted-unreceived'}],'left')
        assert checks['death_every_submitted_job_journalled']
        assert checks['death_accepted_archive_durable_without_drop']
        assert not checks['death_every_accepted_job_disposition_known']
    finally:
        if not closed:worker.close()


def test_admission_refuses_exact_unavailable_leader_without_publishing(monkeypatch):
    worker=LatestWorker(compute_factory)
    try:
        assert worker.ready.wait(5)
        version=worker.incoming._load(0)
        monkeypatch.setattr(worker.leader,'available',lambda:False)
        assert not worker.submit(original_job())
        assert worker.incoming._load(0)==version
    finally:worker.close()
