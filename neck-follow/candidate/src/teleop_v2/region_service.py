"""Bounded owner adapter for timeless region work; never grants motion authority."""
from dataclasses import dataclass
from .workers import Job

ATTEMPT_NS=40_000_000
OFFER_PERIOD_NS=20_000_000

@dataclass(frozen=True)
class PendingRegion:
    identity:str
    request_identity:str
    submitted_ns:int
    deadline_ns:int

class RegionService:
    """One owner, one bounded cache queue, one private owned geometry process."""
    def __init__(self,cache,worker,decode_result,*,record,context):
        self.cache,self.worker,self.decode_result=cache,worker,decode_result
        self.record,self.context=record,context
        self.pending=None;self.serial=0;self.invalidated=False
        self.counts=dict(submitted=0,installed=0,rejected=0,unmatched=0,cancelled=0,offer_refused=0)
    def _event(self,kind,**fields):
        self.record(dict(kind=kind,context=self.context,**fields))
    def queue(self,request,now_ns):
        if self.invalidated:return False
        if not self.cache.queue(request):return False
        self._event("guarded_region_request",request=request.to_dict(),request_identity=request.identity,now_ns=now_ns)
        return True
    def _cancel(self,reason,now_ns):
        p=self.pending
        if p is None:return
        self.pending=None;self.counts["cancelled"]+=1
        receipt=self.cache.cancel_inflight(p.request_identity,reason)
        self._event("guarded_region_cancelled",identity=p.identity,request_identity=p.request_identity,
            reason=reason,now_ns=now_ns,worker_deadline_ns=p.deadline_ns,receipt=receipt)
    def invalidate(self,reason,now_ns):
        if self.invalidated:return
        self._cancel(reason,now_ns);self.cache.invalidate();self.invalidated=True
        self._event("guarded_region_invalidated",reason=reason,now_ns=now_ns)
    def poll(self,now_ns):
        p=self.pending
        try:deferred=self.worker.poll_deferred()
        except Exception as error:
            self._cancel("invalid_result_envelope:"+type(error).__name__,now_ns);return
        if deferred is not None:
            if p is None or deferred.identity!=p.identity:
                self.counts["unmatched"]+=1
                self._event("guarded_region_unmatched_result",identity=deferred.identity,now_ns=now_ns)
            else:
                try:
                    result=deferred.materialize()
                    valid=(not self.invalidated and result.identity==p.identity and result.error is None and
                        result.deadline_ns==p.deadline_ns and
                        p.submitted_ns<=result.started_ns<=result.finished_ns<p.deadline_ns and
                        result.finished_ns<=now_ns)
                    if not valid:raise ValueError("worker_identity_timing_or_result")
                    built=self.decode_result(result.payload)
                    if built.request_identity!=p.request_identity or built.context!=self.context:
                        raise ValueError("region_request_context")
                    accepted=self.cache.install(built)
                    if accepted is None:
                        # A genuine builder refusal consumes the cache slot itself.
                        # Keep existing cells; do not cancel an already consumed slot.
                        self.pending=None;self.counts["rejected"]+=1
                        self._event("guarded_region_refused",identity=p.identity,request_identity=p.request_identity,
                            reason=built.reason,received_ns=now_ns,worker_deadline_ns=p.deadline_ns)
                        return
                    if type(accepted)is not int or accepted<0:raise ValueError("region_cache_invalid_receipt")
                except Exception as error:
                    self.counts["rejected"]+=1
                    self._cancel("result_rejected:"+type(error).__name__+":"+str(error)[:128],now_ns)
                else:
                    self.pending=None;self.counts["installed"]+=1
                    for event in self.cache.drain_events():
                        self._event("guarded_region_cell_installed",identity=p.identity,
                            request_identity=p.request_identity,submitted_ns=p.submitted_ns,
                            worker_deadline_ns=p.deadline_ns,worker_started_ns=result.started_ns,
                            worker_finished_ns=result.finished_ns,received_ns=now_ns,
                            late_owner_receipt=now_ns>=p.deadline_ns,event=event)
        # Polling precedes timeout: a completed-in-budget timeless proof can be
        # imported at a late owner receipt. Already retired outcomes never join.
        if self.pending is not None:
            if self.worker.process.exitcode is not None:self._cancel("worker_exited",now_ns)
            elif now_ns>=self.pending.deadline_ns:self._cancel("worker_deadline",now_ns)
    def dispatch(self,now_ns):
        if(self.invalidated or self.pending is not None or
                self.worker.process.exitcode is not None or not self.worker.ready.is_set()):return False
        request=self.cache.next_request()
        if request is None:return False
        self.serial+=1;identity="region:"+str(self.serial);deadline=now_ns+ATTEMPT_NS
        if not self.worker.submit(Job(identity,deadline,dict(request=request.to_dict()))):
            self.cache.cancel_inflight(request.identity,"worker_offer_refused")
            self.counts["offer_refused"]+=1
            self._event("guarded_region_offer_refused",identity=identity,request_identity=request.identity,now_ns=now_ns)
            return False
        self.pending=PendingRegion(identity,request.identity,now_ns,deadline);self.counts["submitted"]+=1
        self._event("guarded_region_submitted",identity=identity,request_identity=request.identity,
            submitted_ns=now_ns,worker_deadline_ns=deadline)
        return True

def region_builder_factory(configuration,context,origin_qpos):
    """All geometry/model scratch is private to the process; no owner/plant writes."""
    from .qualified_region import GuardContext,guard_context
    from .region_cache import RegionBuilder,RegionRequest
    plant=configuration.plant();geometry=configuration.geometry(plant.model)
    expected=guard_context(configuration,plant,geometry)
    selected=GuardContext(**context)
    if expected!=selected:raise ValueError("region_worker_independent_context")
    builder=RegionBuilder(geometry,plant.limits,origin_qpos,selected,expected_context=expected,budget_ms=8)
    def compute(payload):
        if type(payload)is not dict or set(payload)!={"request"}:raise ValueError("region_job_fields")
        request=RegionRequest.from_dict(payload["request"])
        return builder.build(request).to_dict()
    return compute
