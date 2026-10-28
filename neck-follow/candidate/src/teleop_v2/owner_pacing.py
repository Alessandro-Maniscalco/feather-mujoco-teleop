"""Owner CPU headroom and no busy catch-up. Never motion authority."""
POLICY='cpu_reserve_without_catchup_v1'
BURST_POLICY='cpu_reserve_burst_without_catchup_v2'
FIELDS={'owner_pacing_policy','owner_cpu_limit_ppm','owner_cpu_burst_ns'}

def validate(raw):
    if not FIELDS.intersection(raw):return False
    burst=raw.get('owner_cpu_burst_ns',0)
    policy=raw.get('owner_pacing_policy')
    if (type(raw.get('owner_cpu_limit_ppm'))is not int or raw['owner_cpu_limit_ppm']!=900_000
            or not (policy==POLICY and 'owner_cpu_burst_ns'not in raw or
                policy==BURST_POLICY and type(burst)is int and burst==5_000_000 and raw.get('executor_period_s')==.04)
            or raw.get('owner_ipc_policy')!='shared_frames_without_owner_feeders_v1'):
        raise ValueError('explicit_owner_cpu_reserve_policy_required')
    return True

class OwnerPacer:
    def __init__(self,period_ns,start_gap_ns,cpu_limit_ppm=900_000,*,burst_cpu_ns=0,motor_off_budget_ns=None,timing_revision_sha256=None):
        from .timing_policy import BODY_CEILING55_REVISIONS,BODY_REVISION_50_65,BODY_REVISION_50_100
        selected55=(timing_revision_sha256 in BODY_CEILING55_REVISIONS and
            period_ns==40_000_000 and start_gap_ns==55_000_000 and burst_cpu_ns==5_000_000)
        selected65=(timing_revision_sha256==BODY_REVISION_50_65 and
            period_ns==40_000_000 and start_gap_ns==65_000_000 and burst_cpu_ns==5_000_000)
        selected100=(timing_revision_sha256==BODY_REVISION_50_100 and
            period_ns==40_000_000 and start_gap_ns==100_000_000 and burst_cpu_ns==5_000_000)
        selected_body=selected55 or selected65 or selected100
        if timing_revision_sha256 is not None and not selected_body:
            raise ValueError('explicit_body_target45_ceiling55_pacer_required')
        if (type(period_ns)is not int or type(start_gap_ns)is not int or not 0<period_ns<=start_gap_ns
                or type(cpu_limit_ppm)is not int or cpu_limit_ppm!=900_000
                or type(burst_cpu_ns)is not int or burst_cpu_ns not in(0,5_000_000)
                or burst_cpu_ns and not selected_body and(period_ns!=40_000_000 or start_gap_ns!=50_000_000)
                or start_gap_ns in(55_000_000,65_000_000,100_000_000) and not selected_body):
            raise ValueError('explicit_owner_cpu_reserve_configuration_required')
        self.period_ns=period_ns;self.start_gap_ns=start_gap_ns;self.cpu_limit_ppm=cpu_limit_ppm
        self.burst_cpu_ns=burst_cpu_ns
        if motor_off_budget_ns is not None and (type(motor_off_budget_ns)is not int or
                motor_off_budget_ns!=100_000_000 or not burst_cpu_ns):
            raise ValueError('explicit_motor_off_passive_timing_required')
        self.motor_off_budget_ns=motor_off_budget_ns
        self.credit_units=burst_cpu_ns*1_000_000
        self.last_completed_ns=None
    def complete(self,started_ns,completed_ns,cpu_ns,*,motor_off_passive=False):
        if type(motor_off_passive)is not bool or motor_off_passive and self.motor_off_budget_ns is None:
            raise ValueError('declared_motor_off_passive_cycle_required')
        if (any(type(v)is not int or not 0<=v<(1<<63)for v in(started_ns,completed_ns,cpu_ns))
                or completed_ns<started_ns or self.burst_cpu_ns and self.last_completed_ns is not None and
                started_ns<self.last_completed_ns):raise ValueError('monotonic_owner_cycle_measurement_required')
        cpu_interval=(cpu_ns*1_000_000+self.cpu_limit_ppm-1)//self.cpu_limit_ppm
        next_start=max(started_ns+self.period_ns,started_ns+cpu_interval,completed_ns)
        extra={}
        if self.burst_cpu_ns:
            # Fixed-point token bucket: CPU <= 90% elapsed + at most5ms
            # credit. Idle refills only this finite cap; no phase catch-up.
            cap=self.burst_cpu_ns*1_000_000
            if self.last_completed_ns is not None:
                self.credit_units=min(cap,self.credit_units+
                    (started_ns-self.last_completed_ns)*self.cpu_limit_ppm)
            self.credit_units=min(cap,self.credit_units+
                (completed_ns-started_ns)*self.cpu_limit_ppm-cpu_ns*1_000_000)
            wait=max(0,(-self.credit_units+self.cpu_limit_ppm-1)//self.cpu_limit_ppm)
            next_start=max(started_ns+self.period_ns,completed_ns+wait)
            self.last_completed_ns=completed_ns
            extra=dict(pacing_policy=BURST_POLICY,cpu_burst_ns=self.burst_cpu_ns,
                cpu_credit_after_work_units=self.credit_units,reserve_wait_ns=wait)
        budget=self.motor_off_budget_ns if motor_off_passive else self.start_gap_ns
        if self.motor_off_budget_ns is not None:
            extra.update(motor_off_passive=motor_off_passive,capacity_budget_ns=budget)
        return dict(started_ns=started_ns,completed_ns=completed_ns,work_ns=completed_ns-started_ns,
                    thread_cpu_ns=cpu_ns,next_start_ns=next_start,cpu_reserve_interval_ns=cpu_interval,
                    capacity_exceeded=next_start-started_ns>budget,**extra)
