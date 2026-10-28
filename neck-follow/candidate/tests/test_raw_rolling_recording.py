"""Existing raw envelopes in rolling evidence retain strict original guarantees."""
from pathlib import Path
import hashlib,json,os,pickle,sys,time
import pytest
from teleop_v2 import stream_recording as recording
from teleop_v2 import rolling_evidence as rolling

MINIMAL=next(parent/'minimal'for parent in Path(__file__).resolve().parents if(parent/'minimal/g4_rolling_retention.json').is_file())
sys.path.insert(0,str(MINIMAL))
import route_endurance as retention
import g4_campaign

def make(tmp_path,*,delay=0):
    root=tmp_path/'rolling';root.mkdir()
    rolling.atomic(root/'validator.json',dict(original_ns=time.monotonic_ns()))
    recorder=recording.StreamingRecorder(tmp_path/'owner',capacity=8,max_payload=4096,
        quota_bytes=2**20,min_free_bytes=1,segment_bytes=2048,compression='raw',rolling_root=root,write_delay_s=delay)
    return recorder,root

def paced(recorder,sid,raw):
    deadline=time.monotonic()+3
    while recorder.ring.load(0)-recorder.ring.load(8)>=recorder.ring.capacity and time.monotonic()<deadline:time.sleep(.001)
    assert recorder.offer(sid,raw)

def test_selected_profile_is_raw_owner_only_and_all_bounds_match():
    value=retention.g4_rolling_retention();path=MINIMAL/'g4_rolling_retention.json'
    assert g4_campaign.load_retention(path,g4_campaign.digest(path))==value
    assert value['originals_compression']=='raw'and value['journals_compression']=='xz'
    assert (value['originals_quota_bytes'],value['journals_quota_bytes'],value['browser_retained_allowance_bytes'],value['metadata_allowance_bytes'])==(384*1024**2,64*1024**2,64*1024**2,64*1024**2)
    assert (value['raw_retention_seconds'],value['raw_ring_bytes'],value['owner_ring_capacity'],value['reserve_bytes'])==(60,512*1024**2,1536,8*1024**3)
    assert retention.g4_retention()['originals_compression']==retention.g4_diagnostic_retention()['originals_compression']=='xz'
    assert g4_campaign.expected_counts()==dict(cold_starts=30,initial_grabs_per_arm=1,paired_tracking_recoveries=50,paired_routine_regrabs=49,fresh_grab_acks_per_arm=100,motion_seconds=7200,owner_session_seconds=7350,windows_30s=240)

@pytest.mark.parametrize('field,value',[('originals_compression','xz'),('journals_compression','raw'),('owner_ring_capacity',1537)])
def test_unselected_profile_variants_stay_rejected(tmp_path,field,value):
    chosen=retention.g4_rolling_retention();chosen[field]=value
    path=tmp_path/'retention.json';path.write_text(json.dumps(chosen))
    with pytest.raises(ValueError,match='exact_prospective_g4'):g4_campaign.load_retention(path,g4_campaign.digest(path))

def test_real_raw_rolling_writer_publishes_exact_payloads_and_closes(tmp_path):
    recorder,root=make(tmp_path);expected=[]
    try:
        sid=recorder.stream('exact-owned-original',dict(encoding='owned-pickle5'))
        for i in range(40):
            raw=pickle.dumps(dict(source_ns=2**60+i,original=os.urandom(1024)),protocol=5)
            paced(recorder,sid,raw);expected.append(raw)
        deadline=time.monotonic()+3
        while not list(rolling.chunks(root,'owner'))and time.monotonic()<deadline:time.sleep(.001)
        assert recorder.process.is_alive()
        # The explicit live API consumes only manifest-bound closed chunks.
        # Manifestless raw remains historical/offline compatibility.
        assert not (recorder.directory/'writer-result.json').exists()
        assert recorder.close()['drained']
        chunks=list(rolling.chunks(root,'owner'));assert len(chunks)>1
        assert all(row['name'].endswith('.tv2r')for row in chunks)
        rows=[value for chunk in chunks for value in recording.read_closed_chunk(recorder.directory,chunk)]
        assert [raw for _,stream,raw in rows if stream==sid]==expected
        assert rows==list(recording.read_records(recorder.directory))
    finally:recorder.close()

@pytest.mark.parametrize('fault',['missing_producer','dropped','drained','last_sequence','corrupt','missing_chunk','malformed_manifest','null_manifest'])
def test_modern_raw_originals_require_complete_uncorrupted_terminal_evidence(tmp_path,fault):
    recorder,root=make(tmp_path)
    try:
        sid=recorder.stream('original',{});paced(recorder,sid,b'exact-original'*100)
        assert recorder.close()['drained']
        if fault=='missing_producer':(recorder.directory/'producer-result.json').unlink()
        elif fault in('dropped','drained'):
            p=recorder.directory/'producer-result.json';row=json.loads(p.read_text());row[fault]=1 if fault=='dropped'else False;p.write_text(json.dumps(row))
        elif fault=='last_sequence':
            p=recorder.directory/'writer-result.json';row=json.loads(p.read_text());row['last_sequence']+=1;p.write_text(json.dumps(row))
        elif fault in('malformed_manifest','null_manifest'):
            (recorder.directory/'writer-result.json').write_text('{'if fault=='malformed_manifest'else'null')
        else:
            chunk=next(rolling.chunks(root,'owner'));path=recorder.directory/chunk['name']
            if fault=='missing_chunk':path.unlink()
            else:path.write_bytes(path.read_bytes()[:-1]+b'!')
        with pytest.raises(ValueError):list(recording.read_records(recorder.directory))
    finally:recorder.close()

def test_raw_rolling_capacity_loss_is_not_erased_by_later_drain(tmp_path):
    recorder,root=make(tmp_path,delay=.01)
    try:
        sid=recorder.stream('original',{})
        for i in range(200):recorder.offer(sid,pickle.dumps(dict(original_ns=i),protocol=5))
        result=recorder.close();assert result['dropped']>0 and not result['drained']
        with pytest.raises(ValueError):list(recording.read_records(recorder.directory))
    finally:recorder.close()

def test_raw_rolling_freeze_stays_failed_and_incomplete(tmp_path):
    recorder,root=make(tmp_path)
    try:
        sid=recorder.stream('original',{});paced(recorder,sid,b'exact-original')
        rolling.freeze(root,'deliberate_independent_reader_failure')
        deadline=time.monotonic()+1
        while recorder.ring.load(16)==1 and time.monotonic()<deadline:time.sleep(.001)
        result=recorder.close();assert not result['drained']and result['writer_state']==3
        with pytest.raises(ValueError):list(recording.read_records(recorder.directory))
    finally:recorder.close()
