from dataclasses import replace
from types import SimpleNamespace
import queue
import pytest
from teleop_v2.capture_window import CaptureReceiptWindow, notice_entries, POLICY, CAPACITY
from teleop_v2.shared_slot import LatestSharedSlot
from teleop_v2.rendering import FRAME_HANDOFF_HASH
from test_native_route_revision import route, frame

def receipt(epoch, i):
    return replace(frame(epoch, i), render_started_ns=i*100+1, render_finished_ns=i*100+2)

def test_overwritten_metadata_still_registers_first_original_and_decodes_it(monkeypatch):
    r=route(monkeypatch);r.transport.capture_receipt_policy=POLICY;r.next_capture_ns=10000
    a,b=receipt(r.capture_epoch,1),receipt(r.capture_epoch,2);producer=CaptureReceiptWindow();slot=LatestSharedSlot(65536)
    try:
        slot.put_nowait(producer.notice(a,110));slot.put_nowait(producer.notice(b,210))
        event=slot.get_nowait();decoded=dict(kind='decoded',reference=a.capture.reference,capture_ns=100,decode_ns=300)
        r.transport.events=[event,decoded]
        assert r.poll(400)==([], [decoded])
        assert slot.overwrites==1
        assert r.runtime.registry.capture(a.capture.reference)==a.capture
        assert r.runtime.registry.capture(b.capture.reference)==b.capture
        assert r.counts['rendered']==2 and r.health_fault is None
        rows=list(r.rows)
        originals=[x for x in rows if x['kind']=='rendered']
        assert [x['native_submitted_ns']for x in originals]==[110,210]
    finally:slot.close();r.close()

def test_repeated_overlap_keeps_exact_source_and_registers_each_once(monkeypatch):
    r=route(monkeypatch);r.transport.capture_receipt_policy=POLICY;r.next_capture_ns=10000;p=CaptureReceiptWindow()
    for i in range(1,12):
        f=receipt(r.capture_epoch,i);e=p.notice(f,i*100+10)
        r.transport.events=[e];assert r.poll(i*100+20)==([],[])
        assert len(e['original_receipts'])==min(i,CAPACITY)
    assert r.counts['rendered']==11 and len(r._capture_receipts)==11
    assert [x['capture_ns']for x in r.rows if x['kind']=='rendered']==[i*100 for i in range(1,12)]
    r.close()

@pytest.mark.parametrize('kind',['missing','list','empty','oversize','reorder','wrong_newest','changed_known_time','changed_known_geometry','foreign_model','foreign_mount','foreign_profile','foreign_epoch','too_early_submission'])
def test_bad_original_window_is_rejected_before_new_registry_mutation(monkeypatch,kind):
    r=route(monkeypatch);r.transport.capture_receipt_policy=POLICY;r.next_capture_ns=10000;p=CaptureReceiptWindow()
    a,b=receipt(r.capture_epoch,1),receipt(r.capture_epoch,2)
    first=p.notice(a,110);r.transport.events=[first];r.poll(150)
    event=p.notice(b,210);pairs=list(event['original_receipts'])
    if kind=='missing':event.pop('capture_receipt_policy');event.pop('original_receipts')
    elif kind=='list':event['original_receipts']=pairs
    elif kind=='empty':event['original_receipts']=()
    elif kind=='oversize':event['original_receipts']=tuple(pairs*3)
    elif kind=='reorder':event['original_receipts']=tuple(reversed(pairs))
    elif kind=='wrong_newest':event['receipt']=a
    elif kind=='changed_known_time':event['original_receipts']=((a,111),(b,210))
    elif kind=='too_early_submission':event['original_receipts']=((a,101),(b,210))
    elif kind=='changed_known_geometry':
        matrix=list(a.capture.left_world);matrix[3]+=.001
        altered=replace(a,capture=replace(a.capture,left_world=tuple(matrix)))
        event['original_receipts']=((altered,110),(b,210))
    else:
        cap=b.capture
        if kind=='foreign_model':cap=replace(cap,model_hash='other')
        elif kind=='foreign_mount':cap=replace(cap,mount_hash='other')
        elif kind=='foreign_profile':cap=replace(cap,reference=replace(cap.reference,profile_hash='other'))
        elif kind=='foreign_epoch':cap=replace(cap,reference=replace(cap.reference,epoch='other'))
        altered=replace(b,capture=cap);event['receipt']=altered;event['original_receipts']=((a,110),(altered,210))
    r.transport.events=[event];assert r.poll(250)==([],[])
    assert r.health_fault is not None
    assert r.runtime.registry.capture(a.capture.reference)==a.capture
    assert r.runtime.registry.capture(b.capture.reference)is None
    r.close()

def test_revision_clears_producer_originals_and_owner_receipt_memory(monkeypatch):
    r=route(monkeypatch);r.transport.capture_receipt_policy=POLICY;r.next_capture_ns=10000;p=CaptureReceiptWindow()
    a=receipt(r.capture_epoch,1);r.transport.events=[p.notice(a,110)];r.poll(150);assert len(r._capture_receipts)==1
    r.runtime.supervisor.calibration_revision+=1;r.sync_revision();assert not r._capture_receipts
    b=receipt(r.capture_epoch,2);event=p.notice(b,210)
    assert len(event['original_receipts'])==1
    r.next_capture_ns=10000;r.transport.events=[event];r.poll(250)
    assert r.health_fault is None and r.runtime.registry.capture(a.capture.reference)is None and r.runtime.registry.capture(b.capture.reference)==b.capture
    r.close()

def test_window_and_actual_capture_metadata_fit_existing_slot():
    import pickle
    p=CaptureReceiptWindow()
    for i in range(1,100):
        event=p.notice(receipt('native-'+'f'*32,i),i*100+10)
        assert len(pickle.dumps(event,protocol=5))<65536
    assert len(event['original_receipts'])==4
