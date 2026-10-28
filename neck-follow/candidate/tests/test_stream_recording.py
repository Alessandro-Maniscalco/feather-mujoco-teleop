import hashlib,json,os,pickle,signal,struct,time,threading,zlib
import pytest
from teleop_v2.stream_recording import RECORD,StreamingRecorder,read_records

def start(path,**kwargs):
    options=dict(capacity=8,max_payload=4096,min_free_bytes=1,segment_bytes=4096);options.update(kwargs)
    return StreamingRecorder(path,**options)

def payload_hash(rows):
    digest=hashlib.sha256()
    for sequence,stream,data in rows:
        digest.update(struct.pack('<QII',sequence,stream,len(data)));digest.update(data)
    return digest.hexdigest()

def test_original_records_rotate_replay_exactly_and_memory_stays_bounded(tmp_path):
    r=start(tmp_path/'records');stream=r.stream('original',{'clock':'original-source-clock'});original=[]
    try:
        for i in range(1000):
            row=dict(source_ns=2**60+i,sequence=i,original=bytes(range(256))*5);data=pickle.dumps(row,protocol=5)
            deadline=time.monotonic()+1
            # Pace the source before offer; retrying a failed recorder offer is
            # not permitted to hide an actual incident gap.
            while r.ring.load(0)-r.ring.load(8)>=r.ring.capacity and time.monotonic()<deadline:time.sleep(.001)
            assert r.offer(stream,data);original.append(row)
        receipt=r.close();assert receipt['drained']and receipt['dropped']==0
        records=list(read_records(r.directory));assert len(records)==1001
        assert [pickle.loads(raw)for _,s,raw in records if s==stream]==original
        assert all(p.suffix=='.tv2r' for p in r.directory.glob('*.tv2r'))
        assert not list(r.directory.glob('*.tv2r.xz'))
        assert json.loads((r.directory/'writer-result.json').read_text())['compression']=='raw'
        assert len(list(r.directory.glob('*.tv2r')))>1
        assert receipt['memory_bytes']<40000
    finally:r.close()

def test_raw_default_matches_legacy_record_envelopes_byte_for_byte(tmp_path):
    r=start(tmp_path/'raw-bytes');metadata={'clock':'original-source-clock'}
    stream=r.stream('original',metadata);payload=b'raw-compatible-payload'
    assert r.offer(stream,payload);assert r.close()['drained']
    descriptor=pickle.dumps(dict(stream=1,name='original',metadata=metadata),protocol=5)
    expected=b''
    for sequence,number,data in ((1,0,descriptor),(2,stream,payload)):
        compressed=zlib.compress(data,1)
        expected+=RECORD.pack(b'TV2R',sequence,number,len(data),len(compressed),zlib.crc32(data))+compressed
    path=next(r.directory.glob('*.tv2r'))
    assert path.read_bytes()==expected
    assert not list(r.directory.glob('*.tv2r.xz'))

def test_suspended_or_dead_writer_never_blocks_producer_and_loss_is_explicit(tmp_path):
    r=start(tmp_path/'records');os.kill(r.process.pid,signal.SIGSTOP)
    try:
        data=pickle.dumps({'source_ns':123});began=time.monotonic_ns()
        results=[r.offer(1,data)for _ in range(100)]
        elapsed=time.monotonic_ns()-began
        assert sum(results)<=8 and r.ring.dropped>=92 and elapsed<50_000_000
        assert not r.healthy(time.monotonic_ns())
        os.kill(r.process.pid,signal.SIGKILL);r.process.join(1)
        assert not r.healthy(time.monotonic_ns());before=time.monotonic_ns()
        assert r.offer(1,data)is False and time.monotonic_ns()-before<10_000_000
    finally:
        os.kill(r.process.pid,signal.SIGCONT)if r.process.is_alive()else None
        receipt=r.close();assert not receipt['drained']

def test_quota_failure_is_terminal_reported_and_does_not_certify_missing_records(tmp_path):
    r=start(tmp_path/'records',quota_bytes=1)
    assert r.offer(1,pickle.dumps({'source_ns':123}))
    deadline=time.monotonic()+2
    while r.ring.load(16)==1 and time.monotonic()<deadline:time.sleep(.001)
    assert r.ring.load(16)==2 and not r.healthy(time.monotonic_ns())
    result=r.close();assert not result['drained'] and result['written']==0

def test_corrupted_or_truncated_originals_are_rejected(tmp_path):
    r=start(tmp_path/'records');assert r.offer(1,pickle.dumps({'source_ns':123}));assert r.close()['drained']
    p=next(r.directory.glob('*.tv2r'));raw=p.read_bytes();p.write_bytes(raw[:-1])
    with pytest.raises(ValueError,match='truncated_record_payload'):list(read_records(r.directory))
    p.write_bytes(raw[:-1]+bytes([raw[-1]^1]))
    with pytest.raises((ValueError,__import__('zlib').error)):list(read_records(r.directory))

def test_other_thread_cannot_become_a_second_recorder_producer(tmp_path):
    r=start(tmp_path/'records');errors=[]
    def other():
        try:r.offer(1,b'payload')
        except RuntimeError as e:errors.append(str(e))
    t=threading.Thread(target=other);t.start();t.join(1)
    assert errors==['one_original_recorder_producer_required'];assert r.close()['drained']

def test_writer_publication_after_cycle_start_is_not_a_false_health_fault(tmp_path):
    r=start(tmp_path/'records');cycle_start=time.monotonic_ns();time.sleep(.02)
    try:
        assert r.ring.load(56)>cycle_start
        assert r.healthy(cycle_start)
    finally:r.close()

@pytest.mark.parametrize('encoding',['physics-fixed-layout-v1','complete-body-physics-fixed-layout-v1'])
def test_delta_encoding_retains_every_original_bit_and_restarts_each_segment(tmp_path,encoding):
    import numpy as np
    r=start(tmp_path/'records');number=r.stream('physics',{'encoding':encoding});original=[]
    try:
        for i in range(200):
            data=(np.arange(512,dtype=np.uint64)+i).tobytes()
            while r.ring.load(0)-r.ring.load(8)>=r.ring.capacity:time.sleep(.001)
            assert r.offer(number,data);original.append(data)
        assert r.close()['drained']
        assert [raw for _,s,raw in read_records(r.directory)if s==number]==original
        assert any(b'TV2D'in p.read_bytes()for p in r.directory.glob('*.tv2r'))
        assert len(list(r.directory.glob('*.tv2r')))>1
    finally:r.close()


def test_xz_round_trip_rotates_segments_and_binds_exact_payload_hashes(tmp_path):
    r=start(tmp_path/'xz-records',compression='xz');stream=r.stream('original',{'clock':'original-source-clock'});original=[]
    try:
        for i in range(100):
            data=bytes((i+j)%251 for j in range(1200))
            while r.ring.load(0)-r.ring.load(8)>=r.ring.capacity:time.sleep(.001)
            assert r.offer(stream,data);original.append(data)
        receipt=r.close();assert receipt['drained']and receipt['dropped']==0
        paths=sorted(r.directory.glob('*.tv2r.xz'));assert len(paths)>1
        assert not list(r.directory.glob('*.tv2r')) and not list(r.directory.glob('*.partial'))
        records=list(read_records(r.directory));assert [raw for _,sid,raw in records if sid==stream]==original
        assert [sequence for sequence,_,_ in records]==list(range(1,len(original)+2))
        writer=json.loads((r.directory/'writer-result.json').read_text())
        assert writer['compression']=='xz'and writer['segments']==len(paths)
        assert writer['bytes']==sum(p.stat().st_size for p in paths)
        for path,segment in zip(paths,writer['segment_manifest']):
            selected=[row for row in records if segment['first_sequence']<=row[0]<=segment['last_sequence']]
            assert segment['name']==path.name and segment['records']==len(selected)
            assert payload_hash(selected)==segment['payload_sha256']
            assert hashlib.sha256(path.read_bytes()).hexdigest()==segment['file_sha256']
            assert segment['stored_bytes']==path.stat().st_size
    finally:r.close()

def test_xz_corruption_truncation_and_uncommitted_segment_fail_closed(tmp_path):
    r=start(tmp_path/'xz-corrupt',compression='xz');stream=r.stream('original',{})
    assert r.offer(stream,b'payload'*200);assert r.close()['drained']
    path=next(r.directory.glob('*.tv2r.xz'));original=path.read_bytes()
    path.write_bytes(original[:-1])
    with pytest.raises(ValueError,match='record_segment_size|record_segment_file_hash'):list(read_records(r.directory))
    path.write_bytes(original[:-1]+bytes([original[-1]^1]))
    with pytest.raises(ValueError,match='record_segment_file_hash'):list(read_records(r.directory))
    interrupted=tmp_path/'interrupted';interrupted.mkdir()
    (interrupted/'000000.tv2r.xz.partial').write_bytes(original[:32])
    with pytest.raises(ValueError,match='uncommitted_record_segment'):list(read_records(interrupted))

def test_xz_quota_and_low_space_fail_without_committing_segments(tmp_path):
    quota=start(tmp_path/'xz-quota',compression='xz',quota_bytes=1);stream=quota.stream('original',{})
    assert quota.offer(stream,b'payload'*200);assert not quota.close()['drained']
    quota_result=json.loads((quota.directory/'writer-result.json').read_text())
    assert quota_result['error']and not list(quota.directory.glob('*.tv2r.xz'))
    assert list(quota.directory.glob('*.tv2r.xz.partial'))
    with pytest.raises(ValueError,match='uncommitted_record_segment'):list(read_records(quota.directory))

    low=start(tmp_path/'xz-low-space',compression='xz',min_free_bytes=10**15);stream=low.stream('original',{})
    assert low.offer(stream,b'payload'*200);assert not low.close()['drained']
    low_result=json.loads((low.directory/'writer-result.json').read_text())
    assert 'diagnostic_storage_exhausted'in low_result['error']
    assert not list(low.directory.glob('*.tv2r.xz'))and not list(low.directory.glob('*.partial'))
    with pytest.raises(ValueError,match='incomplete_record_writer'):list(read_records(low.directory))


def test_abrupt_xz_writer_death_leaves_no_accepted_segment(tmp_path):
    r=start(tmp_path/'xz-interrupted',compression='xz',segment_bytes=16*1024*1024)
    stream=r.stream('original',{})
    try:
        for _ in range(128):
            while r.ring.load(0)-r.ring.load(8)>=r.ring.capacity:time.sleep(.001)
            assert r.offer(stream,os.urandom(4096))
        deadline=time.monotonic()+3;partials=[]
        while time.monotonic()<deadline:
            partials=list(r.directory.glob('*.tv2r.xz.partial'))
            if partials and partials[0].stat().st_size>0:break
            time.sleep(.001)
        assert partials and partials[0].stat().st_size>0
        os.kill(r.process.pid,signal.SIGKILL);r.process.join(1)
        assert r.process.exitcode==-signal.SIGKILL
        receipt=r.close();assert not receipt['drained']
        assert not list(r.directory.glob('*.tv2r.xz'))
        assert not (r.directory/'writer-result.json').exists()
        with pytest.raises(ValueError,match='uncommitted_record_segment'):list(read_records(r.directory))
    finally:
        if r.process.is_alive():os.kill(r.process.pid,signal.SIGKILL);r.process.join(1)
        r.close()


def test_xz_reader_requires_complete_producer_receipt(tmp_path):
    r=start(tmp_path/'xz-receipt',compression='xz')
    assert r.offer(1,b'exact original');assert r.close()['drained']
    producer=r.directory/'producer-result.json';value=json.loads(producer.read_text())
    producer.unlink()
    with pytest.raises(ValueError,match='complete_original_producer'):list(read_records(r.directory))
    value['drained']=False;value['dropped']=23;value['offered']+=23
    producer.write_text(json.dumps(value))
    with pytest.raises(ValueError,match='complete_original_producer'):list(read_records(r.directory))


def test_xz_segment_without_final_writer_commit_is_not_complete(tmp_path):
    r=start(tmp_path/'xz-uncommitted',compression='xz')
    assert r.offer(1,b'original');assert r.close()['drained']
    (r.directory/'writer-result.json').unlink()
    with pytest.raises(ValueError,match='compressed_record_manifest'):list(read_records(r.directory))
