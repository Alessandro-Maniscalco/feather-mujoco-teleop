"""Lossless journal compression, durable-prefix ordering and fail-closed controls."""
from pathlib import Path
from types import SimpleNamespace
import hashlib,json,lzma,os,stat,struct,time,zlib
from queue import Empty
import pytest
import teleop_v2.journal_archive as journal
from teleop_v2.journal_ring import JournalRing


def blocks(raw):
    rows=[];offset=0
    while offset<len(raw):
        header=raw[offset:offset+journal.BLOCK.size];assert len(header)==journal.BLOCK.size
        magic,stream,sequence,size,n,crc=journal.BLOCK.unpack(header);offset+=journal.BLOCK.size
        payload=zlib.decompress(raw[offset:offset+n]);offset+=n
        assert magic==b'TV2J' and len(payload)==size and zlib.crc32(payload)==crc
        rows.append((stream,sequence,payload))
    return rows


def archive_one(root):
    archive=journal.JournalArchive(root,compression='xz',min_free_bytes=0,quota_bytes=1000000,
        segment_bytes=4096,flush_period_s=.01)
    try:
        stream,ring=archive.register('originals',capacity=64,max_payload=1024)
        rows=[['original',i,'same-frozen-context'] for i in range(20)]
        for row in rows:assert ring.append(row)
        receipt=archive.seal(stream,source_quiescent=True);assert receipt['complete']
    finally:closed=archive.close()
    assert closed['exit_code']==0 and not closed['forced']
    return receipt,rows


def test_default_raw_journal_envelopes_are_byte_identical(tmp_path):
    writer=journal.Segments(tmp_path,1000000,4096,0)
    payloads=[b'{"original":1}',b'["original",2]'];expected=b''
    for sequence,raw in enumerate(payloads,1):
        compressed=zlib.compress(raw,1);crc=zlib.crc32(raw)
        expected+=journal.BLOCK.pack(b'TV2J',1,sequence,len(raw),len(compressed),crc)+compressed
        writer.write(1,sequence,raw,crc)
    writer.close()
    assert (tmp_path/'000000.tv2j').read_bytes()==expected
    assert writer.total==len(expected) and writer.durable_members==0


def test_each_durable_xz_prefix_is_a_complete_concatenated_member(tmp_path):
    writer=journal.Segments(tmp_path,1000000,4096,0,compression='xz');expected=[]
    for i in range(3):
        raw=json.dumps(['original',i]).encode();expected.append((1,i+1,raw))
        writer.write(1,i+1,raw,zlib.crc32(raw));writer.durable()
        partial=tmp_path/'000000.tv2j.xz.partial'
        assert blocks(lzma.decompress(partial.read_bytes()))==expected
        assert not (tmp_path/'000000.tv2j.xz').exists()
    writer.close()
    assert blocks(lzma.decompress((tmp_path/'000000.tv2j.xz').read_bytes()))==expected
    assert writer.durable_members==3 and writer.segments[0]['members']==3
    assert writer.total==(tmp_path/'000000.tv2j.xz').stat().st_size


@pytest.mark.parametrize('failure',[None,'fsync','quota','low_free'])
def test_complete_member_fsync_precedes_ring_ack_and_failure_never_releases(tmp_path,monkeypatch,failure):
    ring=JournalRing(64,512);activate=ring.activate_archive;ack=ring.acknowledge_durable
    events=[];raw=b'["original",1]'
    def populate():
        activate();assert ring.offer(raw);ring.request_end()
    monkeypatch.setattr(ring,'activate_archive',populate)
    if failure=='low_free':
        calls=[]
        def disk_usage(_):
            calls.append(True);return SimpleNamespace(free=1000000 if len(calls)==1 else 0)
        monkeypatch.setattr(journal.shutil,'disk_usage',disk_usage)
    actual_fsync=os.fsync
    def fsync(fd):
        if stat.S_ISREG(os.fstat(fd).st_mode):
            if failure=='fsync':raise OSError('deliberate_fsync_failure')
            partial=next(tmp_path.glob('*.partial'))
            assert blocks(lzma.decompress(partial.read_bytes()))==[(1,1,raw)]
            actual_fsync(fd);events.append('fsync')
        else:actual_fsync(fd)
    monkeypatch.setattr(journal.os,'fsync',fsync)
    def acknowledge(sequence):
        assert events and events[-1]=='fsync';events.append('ack');ack(sequence)
    monkeypatch.setattr(ring,'acknowledge_durable',acknowledge)
    class Registrations:
        done=False
        def get_nowait(self):
            if self.done:raise Empty
            self.done=True;return 1,'original',ring
        def close(self):pass
    state=SimpleNamespace(value=0)
    try:
        journal._run(Registrations(),SimpleNamespace(is_set=lambda:True),state,SimpleNamespace(value=0),
            SimpleNamespace(value=0),str(tmp_path),32 if failure=='quota' else 1000000,4096,1 if failure=='low_free'else 0,.1,0,'xz')
    finally:
        if not ring.closed:ring.close()
    manifest=json.loads((tmp_path/'manifest.json').read_text())
    if failure:
        assert 'ack' not in events and state.value==3
        assert manifest['error'] and not manifest['streams']['1']['complete']
        assert list(tmp_path.glob('*.partial')) and not list(tmp_path.glob('*.tv2j.xz'))
    else:
        assert events.index('fsync')<events.index('ack') and state.value==4
        assert manifest['streams']['1']['complete'] and manifest['partial_segments']==[]


def test_xz_archive_rotates_multiple_streams_and_reconciles_every_original(tmp_path):
    root=tmp_path/'archive';archive=journal.JournalArchive(root,compression='xz',quota_bytes=1000000,
        min_free_bytes=0,segment_bytes=1024,flush_period_s=.01,ring_capacity=256)
    receipts=[];expected=[]
    try:
        for side in range(2):
            stream,ring=archive.register('stream-'+str(side),capacity=256,max_payload=1024)
            rows=[['original',side,i,'context-'*5] for i in range(100)]
            for row in rows:assert ring.append(row)
            receipt=archive.seal(stream,source_quiescent=True);assert receipt['complete'];receipts.append(receipt);expected.append(rows)
    finally:closed=archive.close()
    manifest=json.loads((root/'manifest.json').read_text())
    assert closed['exit_code']==0 and not closed['forced'] and len(manifest['segments'])>10
    assert manifest['bytes']==sum(p.stat().st_size for p in root.glob('*.tv2j.xz'))
    for receipt,rows in zip(receipts,expected):assert list(journal.read_rows(receipt,root))==rows


def test_complete_target_cannot_hide_another_unsealed_compressed_producer(tmp_path):
    root=tmp_path/'archive';archive=journal.JournalArchive(root,compression='xz',min_free_bytes=0)
    try:
        stream,first=archive.register('sealed');assert first.append(['original',1])
        receipt=archive.seal(stream,source_quiescent=True);assert receipt['complete']
        _,second=archive.register('unsealed');assert second.append(['original',2])
    finally:archive.close()
    with pytest.raises(ValueError,match='producer_drain'):next(journal.read_rows(receipt,root))


@pytest.mark.parametrize('mutation,reason',[
    ('missing','inventory'),('extra','inventory'),('partial','producer_drain'),
    ('corrupt','segment_hash'),('truncated',None),('crc','block_crc'),
    ('sequence','original_sequence'),('segment_records','inventory'),
    ('payload_hash','segment_accounting'),('ledger','ledger_accounting')])
def test_compressed_inventory_crc_hash_sequence_truncation_and_drain_fail_closed(tmp_path,mutation,reason):
    root=tmp_path/'archive';receipt,rows=archive_one(root)
    manifest=json.loads((root/'manifest.json').read_text());segment=root/manifest['segments'][0]['name']
    if mutation=='missing':segment.unlink()
    elif mutation=='extra':(root/'999999.tv2j.xz').write_bytes(b'uncommitted')
    elif mutation=='partial':(root/'999999.tv2j.xz.partial').write_bytes(b'partial')
    elif mutation=='corrupt':
        data=bytearray(segment.read_bytes());data[-1]^=1;segment.write_bytes(data)
    elif mutation in ('truncated','crc','sequence'):
        data=segment.read_bytes()
        if mutation=='truncated':data=data[:-1]
        else:
            raw=bytearray(lzma.decompress(data));fields=list(journal.BLOCK.unpack(raw[:journal.BLOCK.size]))
            if mutation=='crc':fields[-1]^=1
            else:fields[2]+=1
            raw[:journal.BLOCK.size]=journal.BLOCK.pack(*fields);data=lzma.compress(bytes(raw),preset=1)
        segment.write_bytes(data);manifest['segments'][0].update(bytes=len(data),sha256=hashlib.sha256(data).hexdigest());manifest['bytes']=len(data)
    elif mutation=='segment_records':manifest['segments'][0]['records']+=1
    elif mutation=='payload_hash':manifest['segments'][0]['payload_sha256']='0'*64
    elif mutation=='ledger':manifest['streams']['1']['sha256']='0'*64;receipt['sha256']='0'*64
    (root/'manifest.json').write_text(json.dumps(manifest))
    with pytest.raises((ValueError,EOFError,lzma.LZMAError),match=reason):list(journal.read_rows(receipt,root))


def test_xz_low_space_refuses_before_writing_a_segment(tmp_path,monkeypatch):
    writer=journal.Segments(tmp_path,1000000,4096,100,compression='xz')
    monkeypatch.setattr(journal.shutil,'disk_usage',lambda _:SimpleNamespace(free=99))
    with pytest.raises(RuntimeError,match='journal_storage_exhausted'):writer.write(1,1,b'original',zlib.crc32(b'original'))
    writer.close();assert writer.total==0 and not list(tmp_path.iterdir())


@pytest.mark.parametrize('compression',[None,True,'gzip','XZ'])
def test_unselected_compression_fails_before_storage_or_process(tmp_path,compression):
    with pytest.raises(ValueError,match='journal_compression'):
        journal.JournalArchive(tmp_path/'no-output',compression=compression)
    assert not (tmp_path/'no-output').exists()


@pytest.mark.parametrize('compression',['raw','xz'])
@pytest.mark.parametrize('busy_index',[0,1])
def test_pressure_releases_durable_slots_before_the_periodic_deadline(tmp_path,monkeypatch,compression,busy_index):
    # A bounded producer delivers128 originals, then64 per archive sweep.
    # Copying them does not free slots: only the archive's fsync/ACK may do so.
    # The virtual clock stays below the ordinary100ms flush deadline.
    rings=[JournalRing(256 if side==busy_index else 64,512)for side in range(2)]
    raw=[[json.dumps(["original",side,i]).encode() for i in range(384 if side==busy_index else 7)]
        for side in range(2)]
    offered=[0,0];clock=[0.];acks=[];durable=[]
    actual_fsync=os.fsync
    for side,ring in enumerate(rings):
        activate=ring.activate_archive
        def populate(side=side,ring=ring,activate=activate):
            activate()
            n=128 if side==busy_index else 1
            for _ in range(n):
                assert ring.offer(raw[side][offered[side]]);offered[side]+=1
        monkeypatch.setattr(ring,'activate_archive',populate)
        acknowledge=ring.acknowledge_durable
        def ack(sequence,side=side,acknowledge=acknowledge):
            assert durable and durable[-1][0]=='fsync'
            acks.append((side,sequence,clock[0]));acknowledge(sequence)
        monkeypatch.setattr(ring,'acknowledge_durable',ack)
    def sleep(seconds):
        clock[0]+=seconds
        for side,ring in enumerate(rings):
            if ring.closed:continue
            for _ in range(min(64 if side==busy_index else 1,len(raw[side])-offered[side])):
                ring.offer(raw[side][offered[side]]);offered[side]+=1
            if offered[side]==len(raw[side]):ring.request_end()
    monkeypatch.setattr(journal.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(journal.time,'sleep',sleep)
    def fsync(fd):
        actual_fsync(fd)
        if stat.S_ISREG(os.fstat(fd).st_mode):durable.append(('fsync',clock[0]))
    monkeypatch.setattr(journal.os,'fsync',fsync)
    class Registrations:
        index=0
        def get_nowait(self):
            if self.index==len(rings):raise Empty
            self.index+=1;return self.index,'original-'+str(self.index),rings[self.index-1]
        def close(self):pass
    state=SimpleNamespace(value=0)
    try:
        journal._run(Registrations(),SimpleNamespace(is_set=lambda:all(
            n==len(rows) for n,rows in zip(offered,raw))),state,SimpleNamespace(value=0),
            SimpleNamespace(value=0),str(tmp_path),1000000,65536,0,.1,0,compression)
    finally:
        for ring in rings:
            if not ring.closed:ring.close()
    manifest=json.loads((tmp_path/'manifest.json').read_text())
    print(json.dumps(dict(compression=compression,busy_index=busy_index,state=state.value,error=manifest['error'],
        streams=manifest['streams'],acks=acks,virtual_elapsed_s=clock[0])))
    assert state.value==4 and manifest['error']is None
    assert all(v['complete']and v['source_journal_dropped']==0 for v in manifest['streams'].values())
    assert [manifest['streams'][str(i+1)]['records'] for i in range(2)]==[384 if side==busy_index else 7 for side in range(2)]
    assert any(side==0 and stamp<.1 for side,_,stamp in acks)
    assert any(side==1 and stamp<.1 for side,_,stamp in acks)
    recovered=[[],[]]
    for segment in manifest['segments']:
        path=tmp_path/segment['name']
        data=lzma.decompress(path.read_bytes())if compression=='xz'else path.read_bytes()
        for stream,_,payload in blocks(data):recovered[stream-1].append(payload)
    assert recovered==raw


@pytest.mark.parametrize('compression',['raw','xz'])
def test_pressure_fsync_failure_never_releases_a_copied_prefix(tmp_path,monkeypatch,compression):
    ring=JournalRing(256,512);activate=ring.activate_archive;close=ring.close
    acknowledgments=[];snapshots=[];actual_fsync=os.fsync;failed=[False]
    def populate():
        activate()
        for i in range(128):assert ring.append(["original",i])
    monkeypatch.setattr(ring,'activate_archive',populate)
    monkeypatch.setattr(ring,'acknowledge_durable',lambda sequence:acknowledgments.append(sequence))
    def capture_close():
        if not ring.closed:snapshots.append(ring.counters())
        close()
    monkeypatch.setattr(ring,'close',capture_close)
    def fsync(fd):
        if stat.S_ISREG(os.fstat(fd).st_mode) and not failed[0]:
            failed[0]=True;raise OSError('pressure_fsync_failed')
        actual_fsync(fd)
    monkeypatch.setattr(journal.os,'fsync',fsync)
    def sleep(_):raise AssertionError('pressure_not_flushed_before_next_sweep')
    monkeypatch.setattr(journal.time,'sleep',sleep)
    class Registrations:
        done=False
        def get_nowait(self):
            if self.done:raise Empty
            self.done=True;return 1,'busy-originals',ring
        def close(self):pass
    state=SimpleNamespace(value=0)
    try:
        journal._run(Registrations(),SimpleNamespace(is_set=lambda:False),state,
            SimpleNamespace(value=0),SimpleNamespace(value=0),str(tmp_path),
            1000000,65536,0,1,0,compression)
    finally:
        if not ring.closed:ring.close()
    manifest=json.loads((tmp_path/'manifest.json').read_text())
    assert failed[0]and state.value==3 and manifest['error']=='OSError:pressure_fsync_failed'
    assert acknowledgments==[]and snapshots[-1]['committed']==128
    assert snapshots[-1]['durably_archived']==0 and not manifest['streams']['1']['complete']
