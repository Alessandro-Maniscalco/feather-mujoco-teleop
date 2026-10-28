"""Real-GC callback, single-producer publication and terminal drain regressions."""
from contextlib import contextmanager
from pathlib import Path
import gc,inspect,json,os,pickle,signal,sys,threading,time
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.stream_recording import RecordRing,StreamingRecorder,read_records,_read_raw_legacy
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
from recording import GCAudit


def recorder(path):
    return StreamingRecorder(path,capacity=8,max_payload=4096,min_free_bytes=1,segment_bytes=4096)


@pytest.fixture
def controlled_gc():
    enabled=gc.isenabled();prior=tuple(gc.callbacks);gc.disable()
    try:yield
    finally:
        assert tuple(gc.callbacks)==prior
        if enabled:gc.enable()


@contextmanager
def collect_inside_offer(fragment):
    lines,start=inspect.getsourcelines(RecordRing.offer)
    line=start+next(i for i,s in enumerate(lines)if fragment in s)
    fired=[];prior=sys.gettrace()
    def trigger(frame,event,arg):
        if not fired and event=='line' and frame.f_code is RecordRing.offer.__code__ and frame.f_lineno==line:
            fired.append(frame.f_locals.get('sequence'));gc.collect()
        return trigger
    sys.settrace(trigger)
    try:yield fired
    finally:sys.settrace(prior)


def gc_rows(r,audit):
    return [pickle.loads(raw)for _,s,raw in read_records(r.directory)if s==audit.stream]


@pytest.mark.parametrize('fragment',['head,tail=self.load','start=HEADER+','self.memory.buf[start+SLOT.size:','self.store(0,head+1)'])
def test_reentrant_gc_offer_is_explicit_loss_without_overwriting_outer(tmp_path,controlled_gc,fragment):
    r=recorder(tmp_path/'records');outer=r.stream('capture-native-route',{});nested=r.stream('gc-events',{});results=[]
    def old_callback(phase,info):
        if phase=='stop':results.append(r.offer(nested,b'nested-gc'))
    gc.callbacks.append(old_callback)
    try:
        with collect_inside_offer(fragment)as fired:assert r.offer(outer,b'original-rendered')
        assert fired and results==[False]
        assert not r.healthy(time.monotonic_ns())
    finally:gc.callbacks.remove(old_callback);receipt=r.close()
    assert receipt['offered']==4 and receipt['dropped']==receipt['reentrant_offers']==1
    assert receipt['published']==receipt['consumed']==receipt['written']==3 and not receipt['drained']
    with pytest.raises(ValueError,match='complete_original_producer_required'):
        list(read_records(r.directory))
    # Diagnostic raw parsing checks the bytes without claiming a complete recording.
    assert json.loads((r.directory/'writer-result.json').read_text())['compression']=='raw'
    assert [(s,raw)for _,s,raw in _read_raw_legacy(r.directory)if s]==[(outer,b'original-rendered')]


@pytest.mark.parametrize('fragment',['head,tail=self.load','start=HEADER+','self.memory.buf[start+SLOT.size:','self.store(0,head+1)'])
def test_real_gc_during_offer_stages_then_records_every_original(tmp_path,controlled_gc,fragment):
    r=recorder(tmp_path/'records');outer=r.stream('capture-native-route',{});audit=GCAudit(r)
    try:
        with collect_inside_offer(fragment)as fired:assert r.offer(outer,pickle.dumps(dict(kind='rendered')))
        assert fired and audit.observed==1 and audit.recorded==0 and len(audit.pending)==1
        staged=dict(audit.pending[0]);assert audit.drain()
        final=audit.close();receipt=r.close()
        assert final['drained'] and final['observed']==final['recorded']==1
        assert receipt['drained'] and receipt['offered']==receipt['written']==4
        assert receipt['dropped']==receipt['reentrant_offers']==0
        rows=list(read_records(r.directory));assert [seq for seq,_,_ in rows]==[1,2,3,4]
        assert pickle.loads(rows[2][2])==dict(kind='rendered')
        assert gc_rows(r,audit)==[staged]
        assert staged['original_ns']>=staged['started_ns'] and staged['elapsed_ns']==staged['original_ns']-staged['started_ns']
    finally:audit.close();r.close()


def test_gc_during_drain_waits_for_next_bounded_drain(tmp_path,controlled_gc):
    r=recorder(tmp_path/'records');audit=GCAudit(r)
    try:
        gc.collect();first=dict(audit.pending[0])
        with collect_inside_offer('start=HEADER+')as fired:assert audit.drain()
        assert fired and audit.recorded==1 and audit.observed==2 and len(audit.pending)==1
        second=dict(audit.pending[0]);assert second['original_ns']>first['original_ns']
        assert audit.close()['drained'] and r.close()['drained']
        assert gc_rows(r,audit)==[first,second]
    finally:audit.close();r.close()


def test_other_thread_gc_is_staged_without_becoming_recorder_producer(tmp_path,controlled_gc):
    r=recorder(tmp_path/'records');audit=GCAudit(r);errors=[]
    try:
        t=threading.Thread(target=gc.collect);t.start();t.join(2);assert not t.is_alive()
        assert len(audit.pending)==1 and r.ring.offered==1
        def foreign_drain():
            try:audit.drain()
            except RuntimeError as exc:errors.append(str(exc))
        t=threading.Thread(target=foreign_drain);t.start();t.join(2)
        assert errors==['gc_audit_owner_drain_required']
        assert audit.close()['drained'] and r.close()['drained']
        assert len(gc_rows(r,audit))==1
    finally:audit.close();r.close()


def test_overflow_preserves_retained_originals_and_fails_complete_receipt(tmp_path,controlled_gc):
    r=recorder(tmp_path/'records');audit=GCAudit(r,capacity=2)
    try:
        for _ in range(5):gc.collect()
        originals=list(audit.pending);assert len(originals)==2
        assert audit.observed==5 and audit.overflow==3 and not audit.drain()
        result=audit.close();assert not result['drained'] and result['recorded']==2 and result['overflow']==3
        assert r.close()['drained'] and gc_rows(r,audit)==originals
    finally:audit.close();r.close()


@pytest.mark.parametrize('cause',['full','exception'])
def test_failed_gc_offer_is_terminal_visible_and_close_removes_callback(tmp_path,controlled_gc,monkeypatch,cause):
    r=recorder(tmp_path/'records');audit=GCAudit(r)
    def fail(*args):
        if cause=='exception':raise RuntimeError('injected-recorder-failure')
        return False
    try:
        gc.collect();monkeypatch.setattr(r,'offer',fail)
        result=audit.close();assert not result['drained'] and result['offer_drops']==1 and result['pending']==0
        assert result['error']==('RuntimeError'if cause=='exception'else None)
        assert audit.callback not in gc.callbacks and audit.close()is result
        before=audit.observed;gc.collect();assert audit.observed==before
    finally:audit.close();r.close()


def test_signal_requests_stop_and_teardown_drains_pending_gc_before_recorder(tmp_path,controlled_gc):
    r=recorder(tmp_path/'records');outer=r.stream('capture-native-route',{});audit=GCAudit(r);requests=[]
    prior=signal.signal(signal.SIGTERM,lambda signum,frame:requests.append(signum))
    try:
        with collect_inside_offer('start=HEADER+'):assert r.offer(outer,b'final-original')
        os.kill(os.getpid(),signal.SIGTERM);assert requests==[signal.SIGTERM]
        # The same ordering used by session finally: remove GC callback and drain,
        # close remaining original callers, offer terminal journals, then recorder.
        staged=dict(audit.pending[0]);assert audit.close()['drained']
        terminal=r.stream('journal-archive-terminal',{})
        assert r.offer(terminal,pickle.dumps(dict(state=4,error=None)))
        receipt=r.close();assert receipt['drained'] and gc_rows(r,audit)==[staged]
        rows=list(read_records(r.directory));assert [seq for seq,_,_ in rows]==list(range(1,7))
        assert rows[-1][1]==terminal
    finally:signal.signal(signal.SIGTERM,prior);audit.close();r.close()


def test_terminal_receipt_rejects_original_offered_written_mismatch(tmp_path):
    r=recorder(tmp_path/'records');assert r.offer(1,b'original')
    # Exact historical count signature: the writer drains but an offer vanished.
    r.ring.offered+=1;r.ring.sequence+=1
    receipt=r.close();assert receipt['dropped']==0 and receipt['writer_state']==4 and receipt['process_exit']==0
    assert receipt['offered']==2 and receipt['written']==1 and not receipt['drained']


def test_offer_exception_is_accounted_and_does_not_leave_reentry_guard_set(tmp_path,monkeypatch):
    r=recorder(tmp_path/'records');original=r.ring.load
    def fail(offset):
        if offset==8:raise RuntimeError('injected-load-failure')
        return original(offset)
    monkeypatch.setattr(r.ring,'load',fail)
    with pytest.raises(RuntimeError,match='injected-load-failure'):r.offer(1,b'failed')
    monkeypatch.setattr(r.ring,'load',original)
    assert r.offer(1,b'after-error') and not r.ring._offering
    receipt=r.close();assert receipt['dropped']==1 and receipt['reentrant_offers']==0 and not receipt['drained']
    with pytest.raises(ValueError,match='complete_original_producer_required'):
        list(read_records(r.directory))
    # The raw diagnostic is not an admission of the incomplete producer.
    assert json.loads((r.directory/'writer-result.json').read_text())['compression']=='raw'
    assert [(seq,raw)for seq,_,raw in _read_raw_legacy(r.directory)]==[(2,b'after-error')]


@pytest.mark.parametrize('capacity',[0,65,True,1.5])
def test_gc_staging_requires_finite_small_capacity(capacity):
    with pytest.raises(ValueError,match='bounded_gc_audit_capacity_required'):GCAudit(None,capacity=capacity)


def test_maximum_drain_snapshot_is_bounded_when_every_offer_collects_again(tmp_path,controlled_gc,monkeypatch):
    r=StreamingRecorder(tmp_path/'records',capacity=256,max_payload=4096,min_free_bytes=1,segment_bytes=4096);audit=GCAudit(r)
    try:
        for _ in range(64):gc.collect()
        original=r.offer;calls=[]
        def collecting_offer(*args):
            calls.append(1);gc.collect();return original(*args)
        monkeypatch.setattr(r,'offer',collecting_offer)
        assert audit.drain() and len(calls)==64
        assert audit.observed==128 and audit.recorded==64 and len(audit.pending)==64 and audit.overflow==0
        assert audit.close()['drained'] and len(calls)==128 and r.close()['drained']
        rows=gc_rows(r,audit);assert len(rows)==128
        assert [row['original_ns']for row in rows]==sorted(row['original_ns']for row in rows)
    finally:audit.close();r.close()


@pytest.mark.parametrize('pause_phase,fragment,expected_complete',[
    ('stop','started=self.started;',False),
    ('start','if self.closed:return',True),
])
def test_close_never_claims_complete_for_admitted_foreign_callback(tmp_path,controlled_gc,pause_phase,fragment,expected_complete):
    r=recorder(tmp_path/'records');audit=GCAudit(r);paused=threading.Event();resume=threading.Event()
    prior=threading.gettrace();lines,start=inspect.getsourcelines(GCAudit._callback)
    line=start+next(i for i,s in enumerate(lines)if fragment in s)
    def pause(frame,event,arg):
        if event=='line' and frame.f_code is GCAudit._callback.__code__ and frame.f_lineno==line and frame.f_locals.get('phase')==pause_phase:
            paused.set();assert resume.wait(5)
        return pause
    threading.settrace(pause);t=threading.Thread(target=gc.collect)
    try:
        t.start();assert paused.wait(5)
        # Must return while the callback remains paused, without waiting for it.
        result=audit.close();assert not resume.is_set() and result['drained']==expected_complete
        if not expected_complete:assert result['callback_inflight'] and result['unfinished_collection']
        snapshot=dict(result);resume.set();t.join(5);assert not t.is_alive()
        assert audit.close()==snapshot
        if expected_complete:
            # The entire collection began outside the final admitted scope.
            assert audit.observed==audit.recorded==len(audit.pending)==0
        else:
            assert audit.observed==1 and len(audit.pending)==1 and not result['drained']
        assert r.close()['drained']
    finally:
        resume.set();t.join(5);threading.settrace(prior);audit.close();r.close()


def test_unfinished_collection_fails_close_even_between_callback_phases(tmp_path,controlled_gc):
    r=recorder(tmp_path/'records');audit=GCAudit(r)
    try:
        audit._callback('start',dict(generation=0,collected=0,uncollectable=0))
        result=audit.close();assert result['unfinished_collection'] and not result['drained']
        assert not result['callback_inflight'] and result['observed']==0
        audit._callback('stop',dict(generation=0,collected=0,uncollectable=0))
        assert audit.observed==0 and audit.close()is result
    finally:audit.close();r.close()


def test_callback_gate_contention_is_visible_and_never_waits(tmp_path,controlled_gc):
    r=recorder(tmp_path/'records');audit=GCAudit(r)
    try:
        assert audit._callback_lock.acquire(False)
        try:gc.collect()
        finally:audit._callback_lock.release()
        assert audit.callback_drops==2 and not audit.drain()
        assert not audit.close()['drained']
    finally:audit.close();r.close()
