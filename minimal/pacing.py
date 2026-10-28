"""Complete-cycle timing, bounded originals and the selected owner CPU reserve."""
from collections import deque
import gc,pickle,threading,time
from teleop_v2.owner_pacing import OwnerPacer,validate
from teleop_v2.timing_policy import timing_limits,motor_off_budget

class CyclePacer:
    """Measure stimulus, owner and publication on the same owner thread.

    Sleep follows each actual completed cycle; previous phase is never caught up.
    The existing integer token bucket owns the 90 percent / 5 ms policy.
    """
    def __init__(self,profile):
        raw=profile.raw
        if not validate(raw) or raw.get('owner_cpu_burst_ns')!=5_000_000:raise ValueError("selected_owner_cpu_policy_required")
        limits=timing_limits(raw)
        self.pacer=OwnerPacer(limits['period_ns'],limits['start_gap_ns'],raw['owner_cpu_limit_ppm'],
            burst_cpu_ns=raw.get('owner_cpu_burst_ns',0),motor_off_budget_ns=motor_off_budget(raw),
            timing_revision_sha256=raw.get('owner_work_revision_sha256'))
        self.previous_start=None;self.previous_complete_cpu=None;self.carry_cpu_ns=0;self.previous_wait=None
    def begin(self):
        wall=time.monotonic_ns();cpu=time.thread_time_ns()
        self.carry_cpu_ns=0 if self.previous_complete_cpu is None else cpu-self.previous_complete_cpu
        return wall,cpu
    def finish(self,token,owner=None):
        completed=time.monotonic_ns();cpu_completed=time.thread_time_ns()
        cpu=cpu_completed-token[1]+self.carry_cpu_ns
        self.previous_complete_cpu=cpu_completed
        row=self.pacer.complete(token[0],completed,cpu)
        gap=None if self.previous_start is None else token[0]-self.previous_start
        self.previous_start=token[0]
        return dict(loop_started_ns=token[0],loop_completed_ns=completed,loop_work_ns=completed-token[0],
            loop_thread_cpu_ns=cpu,loop_measured_thread_cpu_ns=cpu_completed-token[1],
            thread_cpu_at_start_ns=token[1],thread_cpu_at_complete_ns=cpu_completed,
            carried_tail_cpu_ns=self.carry_cpu_ns,loop_start_gap_ns=gap,pacing=row,previous_wait=self.previous_wait,
            owner_started_ns=None if owner is None else owner['owner_started_ns'],
            owner_completed_ns=None if owner is None else owner['owner_completed_ns'])
    def wait(self,row):
        # Include the evidence-publication tail before spending CPU credit.
        now=time.monotonic_ns();cpu=time.thread_time_ns();p=self.pacer
        tail=cpu-self.previous_complete_cpu
        p.credit_units=min(p.burst_cpu_ns*1_000_000,p.credit_units+
            (now-p.last_completed_ns)*p.cpu_limit_ppm-tail*1_000_000)
        wait=max(0,(-p.credit_units+p.cpu_limit_ppm-1)//p.cpu_limit_ppm)
        p.last_completed_ns=now;self.previous_complete_cpu=cpu
        next_start=max(row['pacing']['next_start_ns'],now+wait)
        self.previous_wait=dict(observed_ns=now,thread_cpu_ns=cpu,publication_tail_cpu_ns=tail,
            cpu_credit_units=p.credit_units,next_start_ns=next_start,
            capacity_exceeded=next_start-row['loop_started_ns']>p.start_gap_ns)
        row['publication_tail']=self.previous_wait
        remaining=next_start-time.monotonic_ns()
        if remaining>0:time.sleep(remaining/1e9)

class BoundedRecords:
    """Retain immutable bytes, avoiding a growing GC-tracked evidence graph.

    Serialization is in memory only. Capacity failure is explicit optional
    evidence loss; it never waits, writes disk or grants control authority.
    """
    def __init__(self,*,max_records=25000,max_bytes=96*1024**2):
        self.rows=[];self.max_records=max_records;self.max_bytes=max_bytes
        self.bytes=self.offered=self.dropped=0
    def append(self,row):
        self.offered+=1
        raw=pickle.dumps(row,protocol=5)
        if len(self.rows)>=self.max_records or self.bytes+len(raw)>self.max_bytes:
            self.dropped+=1;return False
        self.rows.append(raw);self.bytes+=len(raw);return True
    def __iter__(self):return (pickle.loads(raw) for raw in self.rows)
    def __len__(self):return len(self.rows)
    def receipt(self):return dict(offered=self.offered,retained=len(self.rows),dropped=self.dropped,
        bytes=self.bytes,max_records=self.max_records,max_bytes=self.max_bytes,complete=self.dropped==0)

class GCAudit:
    """Stage original collection brackets without calling a recorder callback."""
    def __init__(self,capacity=512):
        if type(capacity)is not int or not 1<=capacity<=512:raise ValueError('bounded_gc_capacity')
        self.rows=deque(maxlen=capacity);self.started=None;self.dropped=0;self.closed=False
        self.callback=self._callback;gc.callbacks.append(self.callback)
    def _callback(self,phase,info):
        if self.closed:return
        now=time.monotonic_ns()
        if phase=='start':self.started=(now,time.thread_time_ns(),threading.get_ident(),info['generation'])
        elif phase=='stop':
            if self.started is None:return
            start,cpu,thread,generation=self.started;self.started=None
            if len(self.rows)==self.rows.maxlen:self.dropped+=1
            self.rows.append(dict(started_ns=start,completed_ns=now,elapsed_ns=now-start,
                thread_cpu_ns=time.thread_time_ns()-cpu,thread=thread,generation=generation,
                collected=info['collected'],uncollectable=info['uncollectable']))
    def close(self):
        if not self.closed:
            self.closed=True;gc.callbacks.remove(self.callback)
        return dict(events=list(self.rows),dropped=self.dropped,unfinished=self.started is not None,
            complete=self.dropped==0 and self.started is None)
