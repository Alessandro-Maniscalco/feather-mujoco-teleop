"""Single-pass G4 original journal integrity and immutable input binding."""
from pathlib import Path
import hashlib,json
import pytest
import teleop_v2.journal_archive as journal
from read_g4_campaign import _verify_journal_originals
from route_endurance import g4_retention

@pytest.mark.parametrize('mutation',[None,'missing','corrupt','incomplete','missing_receipt','bad_manifest_binding','bad_counter','during_read','extra_during_read','owner_observer_loss','gateway_observer_loss'])
def test_g4_journals_use_one_authentic_terminal_and_reject_incomplete_originals(tmp_path,monkeypatch,mutation):
    runtime=tmp_path/'runtime';runtime.mkdir();root=runtime/'journal-archive';retention=g4_retention()
    archive=journal.JournalArchive(root,compression='xz',quota_bytes=retention['journals_quota_bytes'],min_free_bytes=0,flush_period_s=.1)
    receipts=[]
    try:
        for label in ('original-control-publications','another-original-source'):
            sid,ring=archive.register(label,capacity=64,max_payload=2048)
            for i in range(20):assert ring.append(['original',label,i])
            receipt=archive.seal(sid,source_quiescent=True);assert receipt['complete'];receipts.append(receipt)
    finally:closed=archive.close()
    # Both objects below are actual original writer return values.
    close=dict(journals=closed,route=dict(transport=dict(control_publish_journal=receipts[0])),
        action_history=dict(drops=0),view=dict(control=dict(counts={})))
    manifest_path=root/'manifest.json';manifest=json.loads(manifest_path.read_text());segment=root/manifest['segments'][0]['name']
    if mutation=='missing':segment.unlink()
    elif mutation=='corrupt':
        raw=bytearray(segment.read_bytes());raw[-1]^=1;segment.write_bytes(raw)
    elif mutation=='incomplete':
        manifest['streams']['2']['complete']=False;manifest_path.write_text(json.dumps(manifest))
        close['journals']['manifest_sha256']=hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    elif mutation=='missing_receipt':del close['route']['transport']['control_publish_journal']
    elif mutation=='bad_manifest_binding':close['journals']['manifest_sha256']='0'*64
    elif mutation=='bad_counter':receipts[0]['counters']['durably_archived']-=1
    elif mutation=='owner_observer_loss':close['action_history']['drops']=1
    elif mutation=='gateway_observer_loss':close['view']['control']['counts']['feedback_trace_failures']=1
    calls=[];original=journal.read_rows
    def counted(*args,**kwargs):
        calls.append(True);yield from original(*args,**kwargs)
        if mutation=='during_read':segment.write_bytes(segment.read_bytes()+b'changed')
        if mutation=='extra_during_read':(root/'999999.tv2j.xz').write_bytes(b'changed')
    monkeypatch.setattr(journal,'read_rows',counted)
    hashes={};stats={}
    if mutation is not None:
        with pytest.raises((ValueError,KeyError)):_verify_journal_originals(runtime,close,retention,hashes,stats)
        assert len(calls)<=1
    else:
        result=_verify_journal_originals(runtime,close,retention,hashes,stats)
        assert calls==[True]and result['decoder_passes']==1 and result['complete']
        assert result['streams']==2 and result['records']==40 and result['terminal_records']==20
        assert set(hashes)==set(stats)=={str(manifest_path),str(segment)}
        assert hashes==result['original_files_sha256']
        assert all(hashes[str(p)]==hashlib.sha256(p.read_bytes()).hexdigest()for p in (manifest_path,segment))
