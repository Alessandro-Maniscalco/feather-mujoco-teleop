"""Real recorder rotation stalls remain bounded and every failed offer stays visible."""
from pathlib import Path
from functools import partial
import json,os,time
import pytest
import teleop_v2.stream_recording as recording
import preview,route_endurance,g4_campaign

def rotation_stall_write(marker,resume,*args):
    """One existing writer, paused inside its first durable segment finish."""
    original=recording._SegmentSink.finish;stalled=False
    def finish(sink,*values):
        nonlocal stalled
        if not stalled:
            stalled=True;Path(marker).write_text('inside_first_segment_finish\n')
            until=time.monotonic()+5
            while not Path(resume).exists():
                if time.monotonic()>until:raise TimeoutError('bounded_test_rotation_pause')
                time.sleep(.001)
        return original(sink,*values)
    recording._SegmentSink.finish=finish
    recording._write(*args)

def wait(predicate,seconds=3):
    end=time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>end:raise TimeoutError('recorder_test_peer_wait')
        time.sleep(.001)

def rss(pid):
    return next(int(x.split()[1])*1024 for x in Path(f'/proc/{pid}/status').read_text().splitlines() if x.startswith('VmRSS:'))

@pytest.mark.parametrize('capacity,burst',[(512,1192),(1024,1192),(1536,1192),(1536,1537)])
def test_original_burst_during_real_writer_rotation(capacity,burst,tmp_path,monkeypatch):
    marker=tmp_path/'rotation-entered';resume=tmp_path/'rotation-resume'
    monkeypatch.setattr(recording,'_write',partial(rotation_stall_write,str(marker),str(resume)))
    r=recording.StreamingRecorder(tmp_path/'originals',capacity=capacity,max_payload=32768,
        min_free_bytes=1,segment_bytes=8*1024**2,compression='xz')
    payload=bytes(range(256))*128
    source_rss=[rss(os.getpid())];writer_rss=[rss(r.process.pid)]
    try:
        stream=r.stream('original-rotation-test',{'encoding':'original-bytes'})
        wait(lambda:r.ring.load(8)==r.ring.load(0))
        warmup=0
        while not marker.exists():
            assert r.offer(stream,payload);warmup+=1
            assert warmup<=257
            wait(lambda:marker.exists() or r.ring.load(24)==r.ring.load(0))
        assert r.ring.load(8)==r.ring.load(0)
        outcomes=[r.offer(stream,payload) for _ in range(burst)]
        source_rss.append(rss(os.getpid()));writer_rss.append(rss(r.process.pid))
        assert sum(outcomes)==min(capacity,burst)
        assert r.ring.dropped==max(0,burst-capacity)
        if burst>capacity:assert not r.healthy(time.monotonic_ns())
        resume.write_text('resume\n')
        wait(lambda:r.ring.load(8)==r.ring.load(0),5)
        source_rss.append(rss(os.getpid()));writer_rss.append(rss(r.process.pid))
        tail=int(burst>capacity)
        if tail:
            assert r.offer(stream,b'original-after-the-gap')
            wait(lambda:r.ring.load(8)==r.ring.load(0))
        result=r.close();writer=json.loads((r.directory/'writer-result.json').read_text())
        assert writer['error'] is None and result['reentrant_offers']==0
        assert result['written']==1+warmup+min(capacity,burst)+tail
        assert result['drained'] is (burst<=capacity)
        if result['drained']:
            rows=list(recording.read_records(r.directory))
            assert [x[0] for x in rows]==list(range(1,burst+warmup+2))
            assert all(raw==payload for _,sid,raw in rows if sid==stream)
        else:
            with pytest.raises(ValueError,match='complete_original_producer_required'):
                list(recording.read_records(r.directory))
            with pytest.raises(ValueError,match='original_record_serial_contiguous'):
                for chunk in writer['segment_manifest']:
                    list(recording.read_closed_chunk(r.directory,chunk))
        report=dict(capacity=capacity,burst=burst,warmup=warmup,dropped=result['dropped'],written=result['written'],drained=result['drained'],
            ring_memory_bytes=result['memory_bytes'],source_rss_samples=source_rss,writer_rss_samples=writer_rss,
            writer_process_max_rss_bytes=writer['writer_process_max_rss_bytes'],scope='Isolated real recorder only; no owner, physics, browser or future disk-stall guarantee')
        directory=os.environ.get('TELEOP_RECORD_GAP_REPORT_DIR')
        if directory:Path(directory,f'capacity-{capacity}-burst-{burst}.json').write_text(json.dumps(report,indent=2)+'\n')
    finally:
        resume.touch();r.close()

def test_selected_capacity_changes_only_explicit_rolling_profile():
    assert preview.owner_recorder_capacity(None)==512
    assert preview.owner_recorder_capacity(route_endurance.g4_retention())==512
    assert preview.owner_recorder_capacity(route_endurance.g4_diagnostic_retention())==512
    selected=route_endurance.g4_rolling_retention()
    assert selected['owner_ring_capacity']==preview.owner_recorder_capacity(selected)==1536
    path=Path(route_endurance.__file__).with_name('g4_rolling_retention.json')
    assert g4_campaign.load_retention(path,g4_campaign.digest(path))==selected
    assert selected['raw_ring_bytes']==512*1024**2 and selected['metadata_allowance_bytes']==64*1024**2
    assert route_endurance.g4_storage_bytes(selected)==576*1024**2

def test_missing_or_changed_capacity_cannot_select_a_rolling_profile(tmp_path):
    selected=route_endurance.g4_rolling_retention();del selected['owner_ring_capacity']
    path=tmp_path/'missing.json';path.write_text(json.dumps(selected))
    with pytest.raises(ValueError,match='exact_prospective_g4'):
        g4_campaign.load_retention(path,g4_campaign.digest(path))
    for value in (None,512,1024,1535,1537,4097,True):
        selected=route_endurance.g4_rolling_retention();selected['owner_ring_capacity']=value
        path=tmp_path/'changed.json';path.write_text(json.dumps(selected))
        with pytest.raises(ValueError,match='exact_prospective_g4'):
            g4_campaign.load_retention(path,g4_campaign.digest(path))
