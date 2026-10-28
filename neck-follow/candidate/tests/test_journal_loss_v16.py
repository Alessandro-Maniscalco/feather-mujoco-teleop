"""Exact loss witness and actual writer durability; no owner or model."""
from pathlib import Path
from queue import Empty
from types import SimpleNamespace as NS
import json,os,stat,zlib
import pytest
import teleop_v2.journal_archive as j
from teleop_v2.journal_ring import JournalRing
FIXTURE=json.loads(Path(__file__).with_name('journal_loss_v16_fixture.json').read_text())

def test_saved_first_loss_is_capacity_before_failed_archive_state_and_freeze():
    fail=FIXTURE['failure'];w=fail['counters']['first_failure'];terminal=FIXTURE['terminal_stream']
    assert fail['stream']==13 and fail['label'].startswith('native-control-publish:')
    assert w==dict(reason='capacity',attempt=638620,committed=638619,durably_archived=638363,original_ns=2528658697656397,payload_bytes=166,archive_state=1)
    assert w['committed']-w['durably_archived']==terminal['queue_capacity']==256
    assert fail['counters']['health_fault']==0 and fail['counters']['dropped']==49
    assert terminal['counters']['dropped']==108 and terminal['complete']is False
    last=FIXTURE['control_last'];assert last['sequence']==638363 and last['time_ns']==2528657615048615
    assert w['original_ns']-last['time_ns']==1_082_607_782
    assert w['original_ns']<FIXTURE['freeze']['original_ns']
    assert all(v['reason']=='archive_state'and v['original_ns']>w['original_ns']for v in FIXTURE['other_first_refusals'])


def test_saved_exact_full_counter_refusal_preserves_original_prefix_and_first_witness(monkeypatch):
    ring=JournalRing(256,2048)
    try:
        ring.activate_archive();ring._writer_role()
        # Reconstruct only the exact counters; do not pretend absent slot bytes exist.
        ring.store(0,638619);ring.writer_head=638619;ring.store(8,638363);ring.attempts=638619
        monkeypatch.setattr(j.time,'monotonic_ns',lambda:2528658697656397)
        assert not ring.offer(b'x'*166)
        witness=ring.counters()['first_failure'];assert witness==FIXTURE['failure']['counters']['first_failure']
        assert not ring.offer(b'y'*166)
        assert ring.counters()['first_failure']==witness and ring.load(24)==2
        assert ring.load(0)==638619 and ring.load(8)==638363
    finally:ring.close()

class Registrations:
    def __init__(self,ring):self.ring=ring;self.used=False
    def get_nowait(self):
        if self.used:raise Empty
        self.used=True;return 13,'native-control-publish:bounded-reproduction',self.ring
    def close(self):pass

class Feed:
    def __init__(self,*a):self.rows=[]
    def guard(self):pass
    def quota(self,quota):return quota
    def commit(self,row):self.rows.append(row)
    def close(self,error):self.error=error

@pytest.mark.parametrize('failure',['none','capacity','fsync'])
def test_actual_writer_stalled_durability_keeps_slots_and_strict_loss_failure(tmp_path,monkeypatch,failure):
    import teleop_v2.rolling_evidence as rolling
    monkeypatch.setattr(rolling,'Feed',Feed)
    ring=JournalRing(256,2048);activate=ring.activate_archive;actual_fsync=os.fsync;injected=[False];attempts=[];acks=[];before_close=[];original_close=ring.close
    def populate():
        activate()
        for i in range(128):assert ring.append(['original',i])
    monkeypatch.setattr(ring,'activate_archive',populate)
    def fsync(fd):
        if stat.S_ISREG(os.fstat(fd).st_mode)and not injected[0]:
            injected[0]=True
            assert ring.load(0)==128 and ring.load(8)==0 # read/copy has freed nothing
            if failure=='fsync':raise OSError('deliberate_durability_failure')
            if failure=='capacity':
                for i in range(128,257):attempts.append(ring.append(['original',i]))
                assert attempts==[True]*128+[False]
            ring.request_end()
        actual_fsync(fd)
    monkeypatch.setattr(j.os,'fsync',fsync)
    actual_ack=ring.acknowledge_durable
    def ack(n):
        assert injected[0];acks.append(n);actual_ack(n)
    monkeypatch.setattr(ring,'acknowledge_durable',ack)
    def close():
        if not ring.closed:before_close.append(ring.counters())
        original_close()
    monkeypatch.setattr(ring,'close',close)
    state=NS(value=0)
    try:j._run(Registrations(ring),NS(is_set=lambda:injected[0]),state,NS(value=0),NS(value=0),str(tmp_path),10**7,8*1024**2,0,.1,0,'xz',str(tmp_path/'rolling'))
    finally:
        if not ring.closed:ring.close()
    manifest=json.loads((tmp_path/'manifest.json').read_text())
    observation=manifest['phase_observations'];assert observation is not None
    assert len(json.dumps(observation,separators=(',',':')).encode())<=65536
    assert any(x['phase']=='stream_read_write_sweep'and x['stream']==13 and x['prefix_before']['committed']==128 for x in observation['recent'])
    if failure=='capacity':
        assert manifest['phase_observation_scope']=='first_archive_failure_before_cleanup'
        assert any(x['phase']=='stream_read_write_sweep'and x['error']and x['prefix_before']['committed']==256 for x in observation['recent'])

        assert manifest['error']=='ValueError:journal_original_observer_loss'
        witness=manifest['failure']['counters']['first_failure']
        assert witness['reason']=='capacity'and witness['committed']==256 and witness['durably_archived']==0
        assert witness['attempt']==257 and witness['archive_state']==1
        assert manifest['failure']['counters']['dropped']==1 and state.value==3
        assert not manifest['streams']['13']['complete']
        assert acks==[64] # fsync may later succeed; prior loss is irreversible
    elif failure=='fsync':
        assert manifest['error']=='OSError:deliberate_durability_failure'and not acks and state.value==3
        assert before_close[-1]['durably_archived']==0 and before_close[-1]['committed']==128
    else:
        assert manifest['error']is None and state.value==4 and manifest['streams']['13']['complete']
        assert acks[-1]==128 and before_close[-1]['dropped']==0
        expected=1
        for segment in manifest['segments']:
            with j._open_segment(tmp_path/segment['name'],'xz')as stream:
                while header:=stream.read(j.BLOCK.size):
                    magic,sid,sequence,size,n,crc=j.BLOCK.unpack(header);raw=zlib.decompress(stream.read(n))
                    assert sid==13 and sequence==expected and zlib.crc32(raw)==crc
                    assert json.loads(raw)==['original',expected-1];expected+=1
        assert expected==129


def test_observation_recent_slow_depth_and_encoded_byte_bounds(monkeypatch):
    from contextlib import ExitStack
    clock=[0]
    def stamp():clock[0]+=20_000_000;return(clock[0],clock[0]//2,clock[0]//2+100)
    monkeypatch.setattr(j._ArchivePhases,'stamp',staticmethod(stamp))
    phases=j._ArchivePhases();prefix=lambda:dict(committed=(1<<63)-1,durably_archived=(1<<63)-1,pending=(1<<63)-1,archived_records=(1<<63)-1)
    for i in range(200):
        with j._phase(phases,'stream_read_write_sweep',4096,prefix):pass
    with ExitStack()as stack:
        for i in range(10):stack.enter_context(j._phase(phases,'durable_combined'))
        snapshot=phases.snapshot();assert len(snapshot['active'])==8
    snapshot=phases.snapshot();assert len(snapshot['recent'])==64 and len(snapshot['slow'])==16 and not snapshot['active']
    assert len(json.dumps(snapshot,separators=(',',':')).encode())<=65536
    assert all(x['wall_ns']>=10_000_000 for x in snapshot['slow'])
    assert len({x['ordinal']for x in snapshot['recent']})==64

@pytest.mark.parametrize('bad',['missing','regressed','malformed','prefix'])
def test_missing_or_invalid_passive_observation_never_changes_wrapped_result(monkeypatch,bad):
    values=iter([None,None]if bad=='missing'else[(10,10,10),(9,9,9)]if bad=='regressed'else[(True,10,10),(20,20,20)]if bad=='malformed'else[(10,10,10),(20,20,20)])
    monkeypatch.setattr(j._ArchivePhases,'stamp',staticmethod(lambda:next(values)))
    phases=j._ArchivePhases();prefix=(lambda:(_ for _ in()).throw(RuntimeError('unavailable')))
    with j._phase(phases,'stream_read_write_sweep',13,prefix):result=7
    row=phases.snapshot()['recent'][-1];assert result==7 and row['prefix_before']is None and row['prefix_after']is None
    if bad!='prefix':assert row['wall_ns']is None

@pytest.mark.parametrize('where',['begin','end','snapshot'])
def test_observer_exceptions_never_replace_original_error_or_success(where):
    class Broken:
        def begin(self,*a):
            if where=='begin':raise OSError('observation')
            return object()
        def end(self,*a):
            if where=='end':raise OSError('observation')
        def snapshot(self):raise OSError('observation')
    observer=Broken()
    with j._phase(observer,'durable_combined'):value=7
    assert value==7
    with pytest.raises(RuntimeError,match='original_failure'):
        with j._phase(observer,'durable_combined'):raise RuntimeError('original_failure')
    assert j._phase_snapshot(observer)is None


def test_clock_sampling_is_not_activated_without_observer(monkeypatch):
    monkeypatch.setattr(j._ArchivePhases,'stamp',staticmethod(lambda:(_ for _ in()).throw(AssertionError('must not sample'))))
    with j._phase(None,'durable_combined'):result=7
    assert result==7 and j._phase_snapshot(None)is None


def test_legacy_and_selected_sink_bytes_match_preimage_and_fsync_events(tmp_path,monkeypatch):
    import importlib.util,sys
    import teleop_v2.stream_recording as current
    # The optional preimage comparison is private qualification, not a runtime dependency.
    canonical=Path(__file__).resolve().parents[3]
    preserved=canonical/'qualification/evidence/rolling-evidence-20261026/before-journal-phases-v16/candidate/src/teleop_v2/stream_recording.py'
    preimage=Path(os.environ.get('TELEOP_JOURNAL_PREIMAGE',str(preserved)))
    spec=importlib.util.spec_from_file_location('teleop_v2._journal_v16_preimage',preimage);old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
    versions=[('before',old._SegmentSink,{}),('default',current._SegmentSink,{})]
    phases=j._ArchivePhases();versions.append(('selected',current._SegmentSink,dict(phase_observer=lambda name:j._phase(phases,name))))
    actual_fsync=os.fsync;events=[];encoded=[]
    monkeypatch.setattr(current.os,'fsync',lambda fd:(events.append('fsync'),actual_fsync(fd))[-1])
    for name,kind,kwargs in versions:
        root=tmp_path/name;root.mkdir();sink=kind(root,0,'xz',suffix='.tv2j',**kwargs);start=len(events);total=0
        for n in range(3):
            block=(f'original-{n}-'+'payload'*200).encode();total+=sink.write_block(block,10**7,total);total+=sink.durable(10**7,total)
        total+=sink.finish(10**7,total);encoded.append((sink.final_path.read_bytes(),events[start:],total,sink.members))
    assert encoded[0]==encoded[1]==encoded[2]and encoded[0][3]==3
    assert {x['phase']for x in phases.snapshot()['recent']}=={'encoder_flush_write','stream_flush_fsync'}

@pytest.mark.parametrize('where',['factory','enter','exit'])
@pytest.mark.parametrize('io_error',[False,True])
def test_optional_sink_observer_failure_cannot_suppress_or_replace_io(tmp_path,monkeypatch,where,io_error):
    import teleop_v2.stream_recording as recording
    class Broken:
        def __enter__(self):
            if where=='enter':raise RuntimeError('observer_enter')
        def __exit__(self,*args):
            if where=='exit':raise RuntimeError('observer_exit')
            return True # Even a suppressing observer must not suppress the I/O exception.
    def observer(name):
        if where=='factory':raise RuntimeError('observer_factory')
        return Broken()
    sink=recording._SegmentSink(tmp_path,0,'xz',phase_observer=observer);total=sink.write_block(b'original',10**6,0)
    if io_error:monkeypatch.setattr(recording.os,'fsync',lambda fd:(_ for _ in()).throw(OSError('original_io_failure')))
    try:
        if io_error:
            with pytest.raises(OSError,match='original_io_failure'):sink.durable(10**6,total)
        else:
            sink.durable(10**6,total);assert sink.members==1 and not sink.dirty
    finally:
        sink.stream.close();sink.closed=True

@pytest.mark.parametrize('stage',['encoder_flush_write','stream_flush_fsync'])
def test_actual_encoder_and_fsync_stalls_are_separate_measured_phases(tmp_path,monkeypatch,stage):
    import time
    import teleop_v2.rolling_evidence as rolling
    monkeypatch.setattr(rolling,'Feed',Feed)
    writer=j.Segments(tmp_path,10**6,8*1024**2,0,'xz',str(tmp_path/'rolling'));writer.counter_snapshot=lambda:dict(counter_observed_ns=0,producer_counters={})
    raw=b'["actual",1]';writer.write(13,1,raw,zlib.crc32(raw));sink=writer.sink
    if stage=='encoder_flush_write':
        encoder=sink.encoder
        class DelayEncoder:
            def flush(self):time.sleep(.015);return encoder.flush()
        sink.encoder=DelayEncoder()
    else:
        actual_fsync=os.fsync;target_fd=sink.stream.fileno()
        def fsync(fd):
            if fd==target_fd and not sink.stream.closed:time.sleep(.015)
            actual_fsync(fd)
        monkeypatch.setattr(j.os,'fsync',fsync)
    writer.durable();snapshot=writer.observations.snapshot();writer.close()
    chosen=[x for x in snapshot['recent']if x['phase']==stage];assert chosen and chosen[-1]['wall_ns']>=15_000_000
    assert chosen[-1]['thread_cpu_ns']<chosen[-1]['wall_ns']
    other='stream_flush_fsync'if stage=='encoder_flush_write'else'encoder_flush_write'
    assert any(x['phase']==other and x['started_ns']is not None for x in snapshot['recent'])

@pytest.mark.parametrize('unavailable',['constructor','snapshot','clock'])
def test_actual_rolling_writer_missing_diagnostics_still_preserves_and_reads_originals(tmp_path,monkeypatch,unavailable):
    import teleop_v2.rolling_evidence as rolling
    monkeypatch.setattr(rolling,'Feed',Feed)
    if unavailable=='constructor':monkeypatch.setattr(j,'_ArchivePhases',lambda:(_ for _ in()).throw(OSError('optional observer unavailable')))
    elif unavailable=='snapshot':monkeypatch.setattr(j._ArchivePhases,'snapshot',lambda self:(_ for _ in()).throw(OSError('optional snapshot unavailable')))
    else:monkeypatch.setattr(j._ArchivePhases,'stamp',staticmethod(lambda:None))
    ring=JournalRing(256,2048);activate=ring.activate_archive
    def populate():
        activate()
        for i in range(3):assert ring.append(['original',i])
        ring.request_end()
    monkeypatch.setattr(ring,'activate_archive',populate)
    try:j._run(Registrations(ring),NS(is_set=lambda:True),NS(value=0),NS(value=0),NS(value=0),str(tmp_path),10**6,8*1024**2,0,.1,0,'xz',str(tmp_path/'rolling'))
    finally:
        if not ring.closed:ring.close()
    manifest=json.loads((tmp_path/'manifest.json').read_text());ledger=manifest['streams']['13']
    assert manifest['error']is None and ledger['complete']and ledger['records']==3
    if unavailable=='clock':assert all(x['wall_ns']is None for x in manifest['phase_observations']['recent'])
    else:assert manifest['phase_observations']is None
    receipt=dict(schema='streamed-original-journal-v1',archive=str(tmp_path),stream=13,records=3,bytes=ledger['raw_bytes'],sha256=ledger['sha256'],complete=True)
    assert list(j.read_rows(receipt,tmp_path))==[['original',i]for i in range(3)]
