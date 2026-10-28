"""Owned process/cache protocol fixtures: no synthetic geometry qualification."""
from dataclasses import dataclass,replace
from types import SimpleNamespace
import pickle
import pytest
from teleop_v2.region_service import RegionService
from teleop_v2.workers import Result,DeferredResult

@dataclass(frozen=True)
class Request:
    identity:str
    def to_dict(self):return dict(identity=self.identity)
class Cache:
    def __init__(self):
        self.latest=self.inflight=None;self.cells=["original-brake-cell"];self.events=[];self.invalidated=False
    def queue(self,r):
        if self.invalidated:return False
        self.latest=r;return True
    def next_request(self):
        if self.inflight is not None or self.latest is None:return None
        self.inflight,self.latest=self.latest,None;return self.inflight
    def cancel_inflight(self,key,reason):
        if self.inflight is not None and self.inflight.identity==key:self.inflight=None
        return dict(request_identity=key,reason=reason)
    def install(self,r):
        assert self.inflight.identity==r.request_identity
        if r.refuse:self.inflight=None;return None
        self.inflight=None;self.cells.append(r.request_identity)
        self.events.append(dict(event="region_cell_installed",cell_id=len(self.cells)-1,native_witness="protocol-fixture-only"))
        return len(self.cells)-1
    def drain_events(self):events,self.events=self.events,[];return events
    def invalidate(self):self.invalidated=True;self.latest=self.inflight=None
class Worker:
    def __init__(self):self.offers=[];self.result=None;self.available=True;self.process=SimpleNamespace(exitcode=None);self.ready=SimpleNamespace(is_set=lambda:True)
    def submit(self,j):self.offers.append(j);return self.available
    def poll_deferred(self):result,self.result=self.result,None;return result
def setup():
    cache=Cache();worker=Worker();events=[]
    service=RegionService(cache,worker,lambda p:SimpleNamespace(**p),record=events.append,context="bound-context")
    return service,cache,worker,events
def complete(worker,job,**changes):
    values=dict(identity=job.identity,deadline_ns=job.deadline_ns,started_ns=1001,finished_ns=1002,
        payload=dict(request_identity=job.payload["request"]["identity"],context="bound-context",refuse=False),error=None)
    values.update(changes);r=Result(**values)
    worker.result=DeferredResult(r.identity,r.deadline_ns,r.started_ns,r.finished_ns,r.error,pickle.dumps(r))
def begin():
    s,c,w,e=setup();assert s.queue(Request("original-request"),1000);assert s.dispatch(1000)
    return s,c,w,e
def test_completed_timeless_cell_may_arrive_after_attempt_cutoff_without_any_input_time():
    s,c,w,e=begin();job=w.offers[0];complete(w,job)
    s.poll(job.deadline_ns+1)
    assert c.cells==["original-brake-cell","original-request"]and s.pending is None
    event=e[-1];assert event["late_owner_receipt"]is True and event["worker_finished_ns"]<job.deadline_ns
    assert set(job.payload)=={"request"}and"source"not in repr(job.payload)
@pytest.mark.parametrize("fault",("identity","deadline","started","finished","future","error","payload","context","request","refusal"))
def test_invalid_or_late_worker_result_cannot_change_cached_cells(fault):
    s,c,w,e=begin();job=w.offers[0];kw={}
    if fault=="identity":kw["identity"]="unknown-original"
    if fault=="deadline":kw["deadline_ns"]=job.deadline_ns+1
    if fault=="started":kw["started_ns"]=999
    if fault=="finished":kw["finished_ns"]=job.deadline_ns
    if fault=="future":kw["finished_ns"]=2000
    if fault=="error":kw["error"]="native_fault"
    if fault=="payload":kw["payload"]={}
    if fault=="context":kw["payload"]=dict(request_identity="original-request",context="wrong",refuse=False)
    if fault=="request":kw["payload"]=dict(request_identity="wrong",context="bound-context",refuse=False)
    if fault=="refusal":kw["payload"]=dict(request_identity="original-request",context="bound-context",refuse=True,reason="native_refused")
    complete(w,job,**kw);s.poll(1500)
    assert c.cells==["original-brake-cell"]
def test_dead_worker_cancels_request_preserving_qualified_old_brake_and_latest():
    s,c,w,e=begin();s.queue(Request("newest-geometry"),1001);w.process.exitcode=9;s.poll(1002)
    assert s.pending is None and c.cells==["original-brake-cell"]and c.latest.identity=="newest-geometry"
    assert not s.dispatch(1003)and len(w.offers)==1
def test_pending_geometry_is_latest_bounded_no_dispatch_backlog():
    s,c,w,e=begin()
    for i in range(1000):s.queue(Request("newest-"+str(i)),1001+i)
    assert c.latest.identity=="newest-999"and not s.dispatch(3000)and len(w.offers)==1
def test_expired_unknown_result_cannot_join_replacement_geometry():
    s,c,w,e=begin();old=w.offers[0];s.poll(old.deadline_ns)
    s.queue(Request("new-geometry"),old.deadline_ns+1);assert s.dispatch(old.deadline_ns+1)
    active=s.pending
    complete(w,old);s.poll(old.deadline_ns+2)
    assert s.pending is active and c.cells==["original-brake-cell"]and s.counts["unmatched"]==1
def test_context_invalidation_retains_old_cells_but_never_imports_or_dispatches():
    s,c,w,e=begin();job=w.offers[0];s.invalidate("scene_changed",1001)
    complete(w,job);s.poll(1500)
    assert c.cells==["original-brake-cell"]and c.invalidated and s.invalidated
    assert not s.queue(Request("post-context"),1600)and not s.dispatch(1600)
def test_offer_refusal_cancels_exact_cache_request_without_fake_result():
    s,c,w,e=setup();w.available=False;s.queue(Request("not-delivered"),1000)
    assert not s.dispatch(1000)and s.pending is None and c.inflight is None
    assert c.cells==["original-brake-cell"]and s.counts["offer_refused"]==1
def test_malformed_materialization_is_scoped_to_geometry():
    s,c,w,e=begin()
    def fail():raise ValueError("corrupt owned result fixture")
    w.result=SimpleNamespace(identity=s.pending.identity,materialize=fail);s.poll(1002)
    assert s.pending is None and c.cells==["original-brake-cell"]and s.counts["rejected"]==1
