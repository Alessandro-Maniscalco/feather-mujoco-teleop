import copy,json,threading
from queue import Empty,Full
import pytest
from teleop_v2.shared_frame_fifo import SharedFrameFifo
from teleop_v2.journal_archive import JournalArchive,read_rows
from teleop_v2.model import PROJECT,SimulationProfile

def test_shared_ack_fifo_preserves_the_full_512_message_backlog_without_a_feeder():
    before={t.ident for t in threading.enumerate()};q=SharedFrameFifo(512)
    try:
        for i in range(512):
            value={'ack':i,'original_ns':i*16666667,'payload':[i]};q.put_nowait(value);value['payload'][0]=-1
        with pytest.raises(Full):q.put_nowait({'must_not_evict':True})
        assert {t.ident for t in threading.enumerate()}==before
        assert [q.get_nowait()for _ in range(512)]==[{'ack':i,'original_ns':i*16666667,'payload':[i]}for i in range(512)]
        with pytest.raises(Empty):q.get_nowait()
        receipt=q.receipt();assert receipt['capacity']==512 and receipt['published']==receipt['consumed']==512
        assert receipt['pending']==receipt['slot_overwrites']==0
    finally:q.close()

@pytest.mark.parametrize('capacity',[0,1025,True,1.5])
def test_invalid_shared_fifo_capacity_rejects(capacity):
    with pytest.raises(ValueError,match='finite_shared_frame_fifo_capacity'):SharedFrameFifo(capacity)

def test_threadless_archive_registration_preserves_originals_and_has_no_parent_feeder(tmp_path):
    before={t.ident for t in threading.enumerate()}
    archive=JournalArchive(tmp_path/'archive',quota_bytes=1000000,segment_bytes=4096,min_free_bytes=0,flush_period_s=.01,threadless_registration=True)
    try:
        stream,ring=archive.register('threadless-originals',capacity=32,max_payload=256)
        for i in range(20):assert ring.append(['original',i,i*16666667])
        receipt=archive.seal(stream,source_quiescent=True)
        assert receipt['complete']and {t.ident for t in threading.enumerate()}==before
    finally:closed=archive.close()
    assert closed['exit_code']==0 and not closed['forced']
    assert list(read_rows(receipt,tmp_path/'archive'))==[['original',i,i*16666667]for i in range(20)]

def test_shared_frame_profile_preserves_every_motion_clock_and_geometry_setting():
    old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-reused-forward-prospective.json').raw
    new=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-shared-frames-prospective.json').raw
    assert {k for k in old.keys()|new.keys()if old.get(k)!=new.get(k)}=={'identity','owner_ipc_policy'}

@pytest.mark.parametrize('bad',[None,False,'lossy','new-timestamps'])
def test_unknown_owner_ipc_cannot_select_a_profile(tmp_path,bad):
    raw=copy.deepcopy(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-shared-frames-prospective.json').raw)
    raw['owner_ipc_policy']=bad;p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='explicit_owner_ipc_policy'):SimulationProfile.load(p)
