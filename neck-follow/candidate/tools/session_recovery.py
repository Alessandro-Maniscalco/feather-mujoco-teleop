"""Prototype owner-thread policy for a fresh disarmed data session.

This receives a trusted owner classification, not an external control message.
The caller must establish the exact owned failing process/channel identity.
No reconnect may clear a measured, scene, timing or unclassified failure.
"""
from dataclasses import dataclass
import hashlib,json,threading
from uuid import uuid4
import numpy as np
from browser_document import BrowserRejoin


@dataclass(frozen=True)
class DataFailure:
    role: str
    session: str
    owned_pid: int
    discovered_ns: int

    def __post_init__(self):
        if(self.role not in('renderer','broker','transport','operator')
                or type(self.session)is not str or not self.session
                or type(self.owned_pid)is not int or self.owned_pid<=0
                or type(self.discovered_ns)is not int or self.discovered_ns<0):
            raise ValueError('classified_owned_data_failure_required')


class SessionRecovery:
    def __init__(self,runtime,failure):
        if type(failure)not in(DataFailure,BrowserRejoin):raise ValueError('typed_data_failure_required')
        self.runtime=runtime
        self.thread_id=threading.get_ident()
        self.failure=failure
        self.phase='waiting_rest'
        self.quiet_since=None
        self.last_sample=None
        self.rest_confirmed_sample=None
        self.new_session=None
        self.new_clock=None
        self.deadline_ns=failure.discovered_ns+10_000_000_000
        s=runtime.supervisor
        if failure.session!=s.session_epoch or not s.connected:
            raise ValueError('retired_session_callback')
        self.owner=s.owner
        self.identities=(s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision,s.translation_gain)
        self.profile_hash=self._profile_hash()
        self.stop_latched=s.stop_latched
        runtime.external_fault(('browser_rejoin:'if type(failure)is BrowserRejoin else'owned_data:')+failure.role,failure.discovered_ns,
            dict(role=failure.role,owned_pid=failure.owned_pid,old_session=failure.session))
        s.disconnect(failure.session,failure.discovered_ns)
        # Authority is already fenced. Retire submitted work explicitly; no
        # reference/collision certificate is discarded while braking proceeds.
        for pending in runtime.pending.values():
            s.retire_submitted_candidate(pending.admission_token)
        runtime.pending.clear()

    def _profile_hash(self):
        return hashlib.sha256(json.dumps(self.runtime.profile.raw,sort_keys=True,
                              separators=(',',':'),allow_nan=False).encode()).hexdigest()

    def _owner(self):
        if threading.get_ident()!=self.thread_id:raise RuntimeError('recovery_executor_owner_only')

    def _context(self,now_ns):
        r=self.runtime;s=r.supervisor
        try:profile_unchanged=self._profile_hash()==self.profile_hash
        except (TypeError,ValueError):profile_unchanged=False
        if(now_ns>=self.deadline_ns or r.closed or not r.profile_admitted
                or not r.timing_ready or r._guard_latched!={'external_health'}or s.healthy or not r._non_timing_fault
                or self.identities!=(s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision,s.translation_gain)
                or not profile_unchanged
                or self.stop_latched and not s.stop_latched):
            self.phase='blocked'
            return False
        return True

    def _rest(self,now_ns):
        r=self.runtime;o=r.last_observation
        if(o is None or not 0<=now_ns-o.sample_ns<=r.timing_limits['start_gap_ns']
                or not np.isfinite(o.qpos).all()
                or np.max(abs(o.arm_velocity))>r.profile.raw['stationary_velocity_rad_s']
                or np.max(abs(o.arm_acceleration))>r.profile.raw['stationary_acceleration_rad_s2']):
            return False
        neck=getattr(r,'neck',None)
        if neck is not None and not neck.at_rest(now_ns):return False
        return all(reference.mode=='hold'and np.max(abs(reference.state.velocity))<=1e-12
                   and np.max(abs(reference.state.acceleration))<=1e-12
                   for reference in r.references.values())

    def advance_rest(self,now_ns):
        self._owner()
        if self.phase!='waiting_rest'or not self._context(now_ns):return False
        if not self._rest(now_ns):self.quiet_since=None;self.rest_confirmed_sample=None;return False
        sample=self.runtime.last_observation.sample_ns
        if self.last_sample is not None and sample<=self.last_sample:return False
        if self.last_sample is not None and sample-self.last_sample>self.runtime.timing_limits['start_gap_ns']:
            self.quiet_since=None;self.rest_confirmed_sample=None
        self.last_sample=sample
        if self.quiet_since is None:self.quiet_since=sample
        if sample-self.quiet_since>=200_000_000:self.rest_confirmed_sample=sample;return True
        return False

    def begin_fresh_session(self,now_ns):
        self._owner()
        if(self.phase!='waiting_rest'or not self._context(now_ns)or not self._rest(now_ns)
                or self.quiet_since is None or self.rest_confirmed_sample!=self.runtime.last_observation.sample_ns
                or self.runtime.last_observation.sample_ns-self.quiet_since<200_000_000):
            return None
        r=self.runtime;s=r.supervisor
        if not r.validator.static_clearance(r.last_observation.qpos)[0]:
            self.phase='blocked';return None
        # All execution is at measured rest. Retire numerical input/history,
        # old path certificates and source contexts, preserving plant/qpos,
        # held joint references, Stop, model, limits and monotonic job serials.
        for history in r._source_histories.values():history.reset()
        r._reference_paths.clear();r.certificate=None
        for side in r.references:
            r.committed_sources[side]=None;r.last_submitted[side]=None
        self.new_clock='data-clock-'+uuid4().hex
        self.new_session='data-session-'+uuid4().hex
        s.revise(now_ns,source_clock_epoch=self.new_clock)
        s.set_health(now_ns,clock_valid=False)
        if not s.connect(self.owner,self.new_session,now_ns,authenticated=True):
            self.phase='blocked';return None
        self.phase='starting'
        r._record(dict(kind='data_recovery_session',now_ns=now_ns,
            old_session=self.failure.session,new_session=self.new_session,new_source_clock=self.new_clock))
        return dict(session=self.new_session,browser_clock_epoch=self.new_clock)

    def admit_ready(self,route,view,now_ns):
        self._owner()
        if self.phase!='starting'or not self._context(now_ns):return False
        r=self.runtime;s=r.supervisor
        if(route.runtime is not r or route.health_fault is not None or not route.ready
                or route.counts['decoded']<2 or not view.ready.is_set()
                or view.process.exitcode is not None or view.encoder.process.exitcode is not None
                or s.session_epoch!=self.new_session or s.source_clock_epoch!=self.new_clock
                or not s.connected or not s.clock_valid or s.calibrated
                or any(c.grabbed or c.latest is not None for c in s.channels.values())
                or r.pending or not self._rest(now_ns)):
            return False
        if not r.validator.static_clearance(r.last_observation.qpos)[0]:
            self.phase='blocked';return False
        # Only this recognized external data outage is retired. No guard
        # counter/history is erased and Stop is never reset by reconnection.
        r._guard_latched.remove('external_health')
        r._non_timing_fault=False
        s.set_health(now_ns,healthy=True)
        self.phase='ready'
        r._record(dict(kind='data_recovered_disarmed',now_ns=now_ns,
            old_session=self.failure.session,new_session=self.new_session,stop_latched=s.stop_latched))
        return True
