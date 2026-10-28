"""Real spawned disk writer: exact long-session originals and bounded faults."""
import functools
import hashlib
import json
import os
import signal
import time
from pathlib import Path
import pytest
from teleop_v2.shared_slot import SharedFlag
from teleop_v2.worker_archive import WorkerArchive, ArchiveReconciliation, DISK_POLICY
from teleop_v2.plan_segments import read_archive


def until(fn, seconds=8):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if value:=fn():return value
        time.sleep(.001)
    raise TimeoutError('disk_archive_test_deadline')


def archive(root, **options):
    return WorkerArchive(root,storage_policy=DISK_POLICY,max_jobs=(1<<63)-1,**options)


def meta(i):
    return dict(identity=str(i),slot_version=2*i,previous_version=2*(i-1),
        previous_identity=None if i==1 else str(i-1),replaced_before_ack=False,overwrite_total=0)


def seed(a,i,raw=b'job',answer=b'result'):
    assert a.accepted_publisher().offer(i,'accepted_job',raw,meta(i))
    assert a.publisher().offer(i,'job',raw,{'identity':str(i)})
    assert a.publisher().offer(i,'result',answer,{'identity':str(i)})


def test_5001_jobs_have_exact_originals_and_reconciliation_with_fixed_descriptor_count(tmp_path):
    before=len(list(Path('/proc/self/fd').iterdir()))
    a=archive(tmp_path/'archive',max_bytes=64*1024**2)
    try:
        until(lambda:a.health.value==1)
        descriptors=len(list(Path('/proc/self/fd').iterdir()))
        assert descriptors<before+30
        for i in range(1,5002):
            if i%16==0:until(lambda:a.processed.value>=2*(i-1))
            seed(a,i,i.to_bytes(8,'little'),(i+1).to_bytes(8,'little'))
        receipt=a.close(8,input_overwrites=0)
        assert receipt['complete'] and receipt['reconciliation']['identities']==5001
        assert len(list(Path('/proc/self/fd').iterdir()))<=descriptors
        oracle=ArchiveReconciliation(6000);counts={}
        for stream in ('worker','accepted'):
            count=0
            for row,raw in read_archive(a.directory,stream):
                oracle.add(row);count+=1;i=int(row['identity'])
                assert raw==(i+(row['kind']=='result')).to_bytes(8,'little')
            counts[stream]=count
        assert counts==dict(worker=10002,accepted=5001)
        assert oracle.summary()==receipt['reconciliation']
        summary=json.loads((Path(a.directory)/'recorder.json').read_text())
        assert sum(p.stat().st_size for p in Path(a.directory).iterdir())<=a.max_bytes
        assert summary['ledger_bytes']<=summary['reserved_ledger_and_rollback_bytes']//2
        # Exact original corruption must fail independently of a healthy close.
        manifest=json.loads((Path(a.directory)/'segments.json').read_text())
        p=Path(a.directory)/manifest['worker'][0]['name'];raw=p.read_bytes();p.write_bytes(raw[:-1]+bytes([raw[-1]^1]))
        with pytest.raises(ValueError,match='plan_segment_binding'):list(read_archive(a.directory,'worker'))
    finally:a.close()


def slow_record(*args,entered,release):
    import teleop_v2.worker_archive_disk as disk
    original=os.fsync
    def sync(fd):
        if os.readlink('/proc/self/fd/'+str(fd)).endswith('.bin'):
            entered.set()
            if not release.wait(5):raise TimeoutError('injected_raw_sync_block')
        return original(fd)
    os.fsync=sync
    try:return disk_record(*args)
    finally:os.fsync=original


from teleop_v2.worker_archive_disk import record as disk_record


def test_durable_ack_waits_for_raw_sync_and_ledger_commit(tmp_path,monkeypatch):
    import teleop_v2.worker_archive_disk as disk
    entered=SharedFlag();release=SharedFlag()
    monkeypatch.setattr(disk,'record',functools.partial(slow_record,entered=entered,release=release))
    a=archive(tmp_path/'slow')
    try:
        until(lambda:a.health.value==1);seed(a,1)
        assert entered.wait(5)
        assert all(row['processed'].value==row['retained'].value==0 for row in a.counts)
        release.set();until(lambda:a.processed.value==2)
        assert a.close()['complete']
    finally:release.set();a.close()


def test_disk_reserve_and_quota_are_visible_incomplete_failures(tmp_path):
    a=archive(tmp_path/'reserve',min_free_bytes=1<<63)
    try:
        until(lambda:a.health.value<0)
        receipt=a.close();assert not receipt['complete'] and 'free_space_reserve'in receipt['failure']
    finally:a.close()
    a=archive(tmp_path/'quota',max_bytes=4*1024**2)
    try:
        until(lambda:a.health.value==1)
        for i in (1,2):seed(a,i,b'j'*500000,b'r'*500000)
        until(lambda:a.health.value==2)
        receipt=a.close();assert not receipt['complete'] and receipt['retention_drops']+receipt['accepted_jobs']['retention_drops']>0
    finally:a.close()


def test_killed_writer_close_is_bounded_and_never_complete(tmp_path):
    a=archive(tmp_path/'dead',capacity=2)
    try:
        until(lambda:a.health.value==1)
        fd=os.pidfd_open(a.process.pid)
        try:signal.pidfd_send_signal(fd,signal.SIGKILL)
        finally:os.close(fd)
        a.process.join(2);began=time.monotonic()
        receipt=a.close();assert time.monotonic()-began<1 and not receipt['complete'] and receipt['exit_code']==-9
    finally:a.close()
