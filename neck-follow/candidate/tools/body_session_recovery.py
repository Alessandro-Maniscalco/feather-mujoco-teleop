"""Owner-only complete-body recovery after a classified owned data failure.

The caller proves process/document identity. This gate never clears an unknown
fault, Stop, or physical support; it creates a disarmed session after continuous
actual rest. It does not rebuild any service or grant an operator profile.
"""
import hashlib,json,threading
from uuid import uuid4
from browser_document import BrowserRejoin
from session_recovery import DataFailure
from teleop_v2.body_runtime import BodyRuntime


class BodySessionRecovery:
    def __init__(self,runtime,failure):
        if not isinstance(runtime,BodyRuntime) or type(failure)not in(DataFailure,BrowserRejoin):
            raise ValueError('exact_body_owner_and_classified_data_failure_required')
        s=runtime.supervisor
        if failure.session!=s.session_epoch or not s.connected:
            raise ValueError('retired_session_callback')
        if runtime._guard_latched or not s.healthy:
            raise ValueError('prior_fault_cannot_be_recovered_as_data_loss')
        self.runtime,self.failure=runtime,failure;self.thread_id=threading.get_ident()
        self.phase='waiting_rest';self.deadline_ns=failure.discovered_ns+10_000_000_000
        self.owner=s.owner;self.old_clock=s.source_clock_epoch;self.new_clock=self.new_session=None
        self.quiet_since=self.quiet_simulation=None
        self.last_sample=self.last_revision=None;self.rest_confirmed=None
        self.reason=('browser_rejoin:'if type(failure)is BrowserRejoin else'owned_data:')+failure.role
        stop_before=s.stop_latched
        runtime.external_fault(self.reason,failure.discovered_ns,
            dict(role=failure.role,owned_pid=failure.owned_pid,old_session=failure.session))
        s.disconnect(failure.session,failure.discovered_ns)
        self.identities=self._identities();self.profile_hash=self._profile_hash()
        self.stop_generation=s.stop_generation
        runtime._record(dict(kind='body_data_recovery_started',now_ns=failure.discovered_ns,
            role=failure.role,owned_pid=failure.owned_pid,old_session=failure.session,stop_already_latched=stop_before))

    def _owner(self):
        if threading.get_ident()!=self.thread_id:raise RuntimeError('recovery_executor_owner_only')

    def _identities(self):
        r=self.runtime;s=r.supervisor
        base=(s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision,s.translation_gain,
            r.configuration.identity,r.model.identity,r.body_profile.identity,r.dynamics.identity,
            r.geometry.proof_identity,r.guard.identity)
        return base+((r.motion_guard.identity,r.guard_artifact_sha256)if hasattr(r,"motion_guard")else())

    def _held_state_valid(self,now_ns):
        r=self.runtime
        if hasattr(r,"motion_guard"):
            try:d=r._assess_current(now_ns)
            except (ValueError,RuntimeError):return False
            return bool(d.accepted and d.brake_valid)
        return r.validator.drift_valid(r.certificate,r.last_observation.qpos,r.body.state.position)
    def _profile_hash(self):
        return hashlib.sha256(json.dumps(self.runtime.profile.raw,sort_keys=True,
            separators=(',',':'),allow_nan=False).encode()).hexdigest()

    def _context(self,now_ns):
        r=self.runtime;s=r.supervisor
        try:unchanged=self._identities()==self.identities and self._profile_hash()==self.profile_hash
        except (ValueError,TypeError,AttributeError):unchanged=False
        expected=(self.failure.session,self.old_clock)if self.phase=='waiting_rest'else(self.new_session,self.new_clock)
        if (type(now_ns)is not int or now_ns>=self.deadline_ns or r.closed or not r.preflight_admitted or
                r._guard_latched!={self.reason}or s.healthy or not unchanged or
                s.stop_generation!=self.stop_generation or not s.stop_latched or
                (s.session_epoch,s.source_clock_epoch)!=expected or
                s.connected!=(self.phase=='starting')):
            self.phase='blocked';return False
        return True

    def _rest(self,now_ns):
        r=self.runtime;o=r.last_observation
        return bool(o is not None and 0<=now_ns-o.sample_ns<=50_000_000 and
            r.at_rest(now_ns)and r.measured_rest_since_ns is not None and
            r._rest_revision==o.revision)

    def advance_rest(self,now_ns):
        self._owner()
        if self.phase!='waiting_rest'or not self._context(now_ns):return False
        if not self._rest(now_ns):
            self.quiet_since=self.quiet_simulation=self.rest_confirmed=None;return False
        r=self.runtime;o=r.last_observation
        if self.last_sample is not None and(o.sample_ns<=self.last_sample or o.revision<=self.last_revision):return False
        if self.last_sample is not None and o.sample_ns-self.last_sample>50_000_000:
            self.quiet_since=self.quiet_simulation=self.rest_confirmed=None
        self.last_sample,self.last_revision=o.sample_ns,o.revision
        if self.quiet_since is None:
            self.quiet_since=max(o.sample_ns,self.failure.discovered_ns);self.quiet_simulation=o.simulation_time_s
        # A transient between owner polls moves the all2ms suffix forward and
        # invalidates the earlier recovery window, even if both polls are quiet.
        if r.measured_rest_since_ns>self.quiet_since:
            self.quiet_since=r.measured_rest_since_ns;self.quiet_simulation=r.measured_rest_since_simulation_s
            self.rest_confirmed=None
        if (o.sample_ns-self.quiet_since>=200_000_000 and
                o.simulation_time_s-self.quiet_simulation>=.2-1e-10):
            self.rest_confirmed=(o.sample_ns,o.revision);return True
        return False

    def begin_fresh_session(self,now_ns):
        self._owner()
        if self.phase!='waiting_rest'or not self._context(now_ns)or not self._rest(now_ns):return None
        r=self.runtime;s=r.supervisor;o=r.last_observation
        if (self.rest_confirmed!=(o.sample_ns,o.revision)or self.quiet_since is None or
                r.measured_rest_since_ns>self.quiet_since or o.sample_ns-self.quiet_since<200_000_000 or
                o.simulation_time_s-self.quiet_simulation<.2-1e-10):return None
        if not self._held_state_valid(now_ns):
            self.phase='blocked';return None
        # Preserve the already proved held reference/certificate and actual
        # plant state. Reconnection cannot silently change its nominal pose.
        if r.actions is not None:r.retire_dispatcher(r.actions)
        for history in r._source_histories.values():history.reset()
        r.head.withdraw();r.body_inputs.withdraw();r.base.withdraw();r._base_source_checked=None
        r.last_submitted={name:None for name in r.last_submitted}
        r.committed_sources={name:None for name in r.committed_sources}
        self.new_clock='data-clock-'+uuid4().hex;self.new_session='data-session-'+uuid4().hex
        try:
            s.revise(now_ns,source_clock_epoch=self.new_clock)
            s.set_health(now_ns,clock_valid=False)
            if not s.connect(self.owner,self.new_session,now_ns,authenticated=True):raise ValueError('session_refused')
        except ValueError:
            self.phase='blocked';return None
        self.phase='starting'
        r._record(dict(kind='body_data_recovery_session',now_ns=now_ns,old_session=self.failure.session,
            new_session=self.new_session,new_source_clock=self.new_clock,stop_generation=s.stop_generation))
        return dict(session=self.new_session,browser_clock_epoch=self.new_clock)

    def admit_ready(self,route,view,now_ns):
        self._owner()
        if self.phase!='starting'or not self._context(now_ns):return False
        r=self.runtime;s=r.supervisor
        if (route.runtime is not r or route.health_fault is not None or not route.ready or route.counts['decoded']<2 or
                not view.ready.is_set()or view.process.exitcode is not None or view.encoder.process.exitcode is not None or
                not s.clock_valid or s.calibrated or s.operator_enabled or r.actions is None or r.pending is not None or
                (hasattr(r,"ik_pending")and any(p is not None for p in r.ik_pending.values()))or
                r.head.latest is not None or any(c.grabbed or c.latest is not None for c in s.channels.values())or
                not self._rest(now_ns)):
            return False
        if not self._held_state_valid(now_ns):
            self.phase='blocked';return False
        r._guard_latched.remove(self.reason);s.set_health(now_ns,healthy=True)
        self.phase='ready'
        r._record(dict(kind='body_data_recovered_disarmed',now_ns=now_ns,old_session=self.failure.session,
            new_session=self.new_session,stop_latched=s.stop_latched,operator_enabled=False))
        return True
