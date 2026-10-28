"""Exclusive-document boundaries and original owned rejoin notices."""
from pathlib import Path
from queue import Empty,Full
from types import SimpleNamespace
import sys,threading
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from browser_document import BrowserDocumentLease,BrowserRejoin,DOCUMENT_IDLE_NS
from session_data import SessionData
A='a'*32;B='b'*32;C='c'*32

def test_primary_document_activity_prevents_a_foreign_document_taking_over():
    events=[];lease=BrowserDocumentLease('session',events.append,pid=123)
    assert lease.touch(A,0)
    for now in range(100_000_000,2_000_000_000,100_000_000):
        assert lease.touch(A,now)
        assert not lease.touch(B,now+1)
    assert [e['kind']for e in events]==['bound']
    assert lease.snapshot()['pending']is None

@pytest.mark.parametrize('delta,expected',[(DOCUMENT_IDLE_NS-1,False),(DOCUMENT_IDLE_NS,True),(DOCUMENT_IDLE_NS+1,True)])
def test_rejoin_exact_idle_boundary_and_fenced_old_document(delta,expected):
    events=[];lease=BrowserDocumentLease('session',events.append,pid=123)
    assert lease.touch(A,100)
    assert not lease.touch(B,100+delta)
    assert(len(events)==2)==expected
    if expected:
        assert events[-1]==dict(kind='rejoin',session='session',pid=123,old_document=A,new_document=B,last_seen_ns=100,requested_ns=100+delta)
        assert not lease.touch(A,101+delta)
        assert not lease.touch(C,102+delta)
        assert lease.snapshot()['last_seen_ns']==100 and len(events)==2

def test_replacement_view_accepts_only_the_intended_document():
    events=[];lease=BrowserDocumentLease('fresh',events.append,expected_document=B,pid=123)
    assert not lease.touch(A,0)and not lease.touch(C,DOCUMENT_IDLE_NS*100)
    assert lease.touch(B,DOCUMENT_IDLE_NS*100+1)
    assert events==[dict(kind='bound',session='fresh',pid=123,document=B,observed_ns=DOCUMENT_IDLE_NS*100+1)]

@pytest.mark.parametrize('bad',[None,'','A'*32,'a'*31,'a'*33,True,{'id':A}])
def test_missing_or_malformed_document_never_binds_or_refreshes(bad):
    events=[];lease=BrowserDocumentLease('session',events.append)
    with pytest.raises(ValueError,match='document_epoch'):lease.touch(bad,0)
    assert events==[] and lease.snapshot()['document']is None

def test_full_notice_fifo_does_not_commit_a_binding_or_rejoin():
    events=[];full=[True]
    def emit(value):
        if full[0]:raise Full()
        events.append(value)
    lease=BrowserDocumentLease('session',emit,pid=123)
    with pytest.raises(Full):lease.touch(A,0)
    assert lease.snapshot()['document']is None
    full[0]=False;assert lease.touch(A,1)
    full[0]=True
    with pytest.raises(Full):lease.touch(B,1+DOCUMENT_IDLE_NS)
    assert lease.snapshot()['pending']is None and lease.snapshot()['document']==A
    full[0]=False;assert not lease.touch(B,2+DOCUMENT_IDLE_NS)
    assert len(events)==2

def test_competing_restart_requests_publish_one_ordered_rejoin():
    events=[];lease=BrowserDocumentLease('session',events.append,pid=123);assert lease.touch(A,0)
    barrier=threading.Barrier(3);results=[]
    def request(doc):
        barrier.wait();results.append(lease.touch(doc,DOCUMENT_IDLE_NS))
    threads=[threading.Thread(target=request,args=(d,))for d in (B,C)]
    for t in threads:t.start()
    barrier.wait()
    for t in threads:t.join(2);assert not t.is_alive()
    assert results==[False,False]and len(events)==2 and events[-1]['new_document']in(B,C)

def notice_owner(events):
    owner=SessionData.__new__(SessionData);owner.runtime=SimpleNamespace(supervisor=SimpleNamespace(session_epoch='session'));owner.document_epoch=None;owner.events=[]
    def take():
        if not events:raise Empty
        return events.pop(0)
    owner.view=SimpleNamespace(process=SimpleNamespace(pid=123),take_document_event=take)
    owner._record=lambda kind,**fields:owner.events.append(dict(kind=kind,**fields))
    return owner

def test_parent_binds_exact_owned_notice_and_preserves_original_request_times():
    owner=notice_owner([dict(kind='bound',session='session',pid=123,document=A,observed_ns=1),dict(kind='rejoin',session='session',pid=123,old_document=A,new_document=B,last_seen_ns=2,requested_ns=DOCUMENT_IDLE_NS+2)])
    rejoin=owner._document_notice(0)
    assert type(rejoin)is BrowserRejoin and rejoin.requested_ns==DOCUMENT_IDLE_NS+2 and rejoin.last_seen_ns==2
    assert owner.document_epoch==A and owner.events[0]['document_observed_ns']==1

@pytest.mark.parametrize('mutation',[{'pid':124},{'session':'retired'},{'kind':'arbitrary'},{'document':'wrong'}])
def test_foreign_or_malformed_owned_notice_cannot_request_a_rebuild(mutation):
    event=dict(kind='bound',session='session',pid=123,document=A,observed_ns=1);event.update(mutation);owner=notice_owner([event])
    with pytest.raises(ValueError):owner._document_notice(10)
    assert owner.document_epoch is None

def test_rejoin_requires_the_bound_old_document_and_full_idle_grace():
    for old,last,requested in [(C,1,DOCUMENT_IDLE_NS+1),(A,1,DOCUMENT_IDLE_NS)]:
        owner=notice_owner([dict(kind='rejoin',session='session',pid=123,old_document=old,new_document=B,last_seen_ns=last,requested_ns=requested)]);owner.document_epoch=A
        with pytest.raises(ValueError):owner._document_notice(10)
