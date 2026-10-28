import hashlib
import json
import os
import pickle
import signal
import time

from teleop_v2.worker_archive import WorkerArchive, read_archive
from teleop_v2.workers import LatestWorker,Job,Result
from test_workers import compute_factory


def until(fn, timeout=5):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        value=fn()
        if value:return value
        time.sleep(.002)
    raise AssertionError('condition did not become true')


def test_archive_exact_job_result_bytes_and_named_stage_order(tmp_path):
    worker=LatestWorker(compute_factory,archive_dir=tmp_path/'exact')
    try:
        assert worker.ready.wait(5)
        job=Job('exact-original',time.monotonic_ns()+1_000_000_000,{'block_ms':0,'value':[1,2,3]})
        assert worker.submit(job)
        job.payload['value'].append(99)
        result=until(worker.poll)
        assert result.payload==[1,2,3]
        until(lambda:worker.archive.processed.value==2)
    finally:receipt=worker.close()
    archived=receipt['archive'];assert archived['complete'] and archived['retained']==2
    root=tmp_path/'exact';records=list(read_archive(root));assert len(records)==2
    job_raw=records[0][1];result_raw=records[1][1]
    saved_job=pickle.loads(job_raw);saved_result=pickle.loads(result_raw)
    assert type(saved_job) is Job and saved_job.payload['value']==[1,2,3]
    assert type(saved_result) is Result and saved_result==result
    meta=records[1][0]
    assert meta['raw_sha256']==hashlib.sha256(result_raw).hexdigest()
    assert (meta['received_ns']<=meta['decoded_ns']<=meta['job_archive_offer_end_ns']<=meta['started_ns']<=
            meta['finished_ns']<=meta['snapshot_started_ns']<=meta['snapshot_finished_ns']<=
            meta['publication_started_ns']<=meta['publication_finished_ns'])
    submitted=worker.last_submission_timing
    assert submitted['entry_ns']<=submitted['publication_started_ns']<=submitted['publication_returned_ns']
    assert submitted['entry_ns']<=submitted['snapshot_started_ns']<=submitted['snapshot_finished_ns']<=submitted['publication_started_ns']
    assert 0<=submitted['snapshot_thread_cpu_ns']<=submitted['preparation_thread_cpu_ns']
    assert meta['started_ns']>=submitted['publication_started_ns']
    assert all(meta[name]>=0 for name in ('decode_thread_cpu_ns','job_archive_thread_cpu_ns',
        'compute_thread_cpu_ns','snapshot_thread_cpu_ns','publication_thread_cpu_ns'))


def test_sigstopped_recorder_cannot_block_worker_results_or_owned_shutdown(tmp_path):
    worker=LatestWorker(compute_factory,archive_dir=tmp_path/'stopped',archive_options={'capacity':2})
    try:
        assert worker.ready.wait(5)
        until(lambda:worker.archive.health.value==1)
        os.kill(worker.archive.process.pid,signal.SIGSTOP)
        for n in range(12):
            assert worker.submit(Job(str(n),time.monotonic_ns()+1_000_000_000,{'block_ms':0,'value':b'x'*60_000}))
            assert until(worker.poll).error is None
        assert worker.archive.offer_drops.value>0
        start=time.monotonic();receipt=worker.close()
        assert time.monotonic()-start<1.0
        assert not receipt['forced'] and not worker.process.is_alive()
        assert receipt['archive']['forced'] and not receipt['archive']['complete']
        assert not worker.archive.process.is_alive()
    finally:
        for p in (worker.process,worker.archive.process):
            if p.is_alive():p.kill();p.join(1)


def test_stalled_worker_preserves_input_but_archive_is_explicitly_unpaired(tmp_path):
    worker=LatestWorker(compute_factory,archive_dir=tmp_path/'stalled-worker')
    try:
        assert worker.ready.wait(5)
        worker.submit(Job('stall',time.monotonic_ns()+5_000_000_000,{'block_ms':2000,'value':1}))
        until(lambda:worker.archive.retained.value==1)
        start=time.monotonic();receipt=worker.close(timeout_s=.01)
        assert time.monotonic()-start<1.0
        assert receipt['forced'] and not receipt['archive']['complete']
        assert receipt['archive']['pending_jobs']==1
        assert list(read_archive(tmp_path/'stalled-worker'))[0][0]['kind']=='job'
    finally:
        for process in (worker.process,worker.archive.process):
            if process.is_alive():process.kill();process.join(1)


def test_retention_exhaustion_is_visible_and_does_not_change_computation(tmp_path):
    worker=LatestWorker(compute_factory,archive_dir=tmp_path/'limited',archive_options={'max_jobs':1})
    try:
        assert worker.ready.wait(5)
        for n in range(2):
            assert worker.submit(Job(str(n),time.monotonic_ns()+1_000_000_000,{'block_ms':0,'value':n}))
            assert until(worker.poll).payload==n
        until(lambda:worker.archive.processed.value==4)
    finally:receipt=worker.close()
    assert not receipt['archive']['complete'] and receipt['archive']['retention_drops']==2
    assert receipt['archive']['retained']==2 and receipt['archive']['writer_health']==2
    assert len(list(read_archive(tmp_path/'limited')))==2


def test_archive_create_once_failure_is_visible_without_stopping_worker(tmp_path):
    existing=tmp_path/'existing';existing.mkdir();(existing/'keep').write_text('unchanged')
    worker=LatestWorker(compute_factory,archive_dir=existing)
    try:
        assert worker.ready.wait(5)
        until(lambda:worker.archive.health.value<0)
        assert worker.submit(Job('valid',time.monotonic_ns()+1_000_000_000,{'block_ms':0,'value':17}))
        assert until(worker.poll).payload==17
    finally:receipt=worker.close()
    assert not receipt['archive']['complete'] and receipt['archive']['writer_health']==-1
    assert (existing/'keep').read_text()=='unchanged'


def test_archive_reader_rejects_truncation_and_corruption(tmp_path):
    import pytest
    import struct
    root=tmp_path/'bad';root.mkdir();path=root/'records.bin'
    for raw in (b'x',struct.pack('!I',100)+b'partial',struct.pack('!I',10_000_000)):
        path.write_bytes(raw)
        with pytest.raises(ValueError):list(read_archive(root))
    body=b'invalid-data'
    metadata=json.dumps({'raw_bytes':len(body),'raw_sha256':'0'*64}).encode()
    frame=struct.pack('!I',len(metadata))+metadata+body
    path.write_bytes(struct.pack('!I',len(frame))+frame)
    with pytest.raises(ValueError,match='hash_mismatch'):list(read_archive(root))


def test_archive_fifo_wraparound_never_overwrites_unread_records():
    from teleop_v2.worker_archive import _ArchiveQueue
    from queue import Empty,Full
    import pytest
    queue=_ArchiveQueue(2)
    try:
        for base in range(0,20,2):
            queue.put_nowait(str(base).encode());queue.put_nowait(str(base+1).encode())
            with pytest.raises(Full):queue.put_nowait(b'overflow')
            assert queue.get_nowait()==str(base).encode()
            assert queue.get_nowait()==str(base+1).encode()
            with pytest.raises(Empty):queue.get_nowait()
        assert all(slot.overwrites==0 for slot in queue.slots)
    finally:queue.close()
