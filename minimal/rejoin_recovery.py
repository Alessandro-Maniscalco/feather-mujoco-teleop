"""Minimal-owner browser rejoin: fence first, rebuild only after measured rest."""
import hashlib
import json
import threading
import time
from uuid import uuid4

from browser_document import BrowserRejoin
from session_recovery import DataFailure
from teleop_v2.body_inputs import BodyInputGate

def _release_clock():
    return time.monotonic_ns()


class MinimalRejoinRecovery:
    def __init__(self, runtime, failure, *, timeout_s=10):
        if type(failure) not in (BrowserRejoin, DataFailure):
            raise ValueError('typed_data_failure_required')
        if timeout_s not in (10, 30):
            raise ValueError('explicit_rejoin_timeout_required')
        s = runtime.supervisor
        if failure.session != s.session_epoch or not s.connected:
            raise ValueError('retired_session_callback')
        self.runtime, self.failure = runtime, failure
        self.thread_id = threading.get_ident()
        self.deadline_ns = failure.discovered_ns + timeout_s * 1_000_000_000
        self.owner, self.old_clock = s.owner, s.source_clock_epoch
        self.new_session = self.new_clock = None
        self._health_release_authorized = False
        self._health_release_parts = None
        self.stop_latched, self.stop_generation = s.stop_latched, s.stop_generation
        self.identities = self._identities()
        self.profile_hash = self._profile_hash()
        self.quiet_since = self.quiet_simulation = None
        self.last_sample = self.last_revision = self.rest_confirmed = None
        prior_fault = bool(runtime.faults or not s.healthy or type(failure) is DataFailure)
        if type(failure) is DataFailure:
            runtime.external_fault('owned_data:' + failure.role, failure.discovered_ns,
                dict(owned_pid=failure.owned_pid, old_session=failure.session))
        elif not prior_fault:
            s.begin_rejoin_health_fence(self, failure.discovered_ns)
        else:
            s.set_health(failure.discovered_ns, healthy=False)
        s.disconnect(failure.session, failure.discovered_ns)
        runtime.body.brake(); runtime.wheels.brake(); runtime.pending.clear()
        if runtime.operations.parking:
            runtime.operations.abort('browser_rejoin', failure.discovered_ns)
        elif runtime.operations.phase == 'enabled':
            runtime.operations.phase = 'supported_hold'
            runtime.operations.reason = 'browser_rejoin'
            runtime.operations.generation += 1
        self.phase = 'blocked' if prior_fault else 'waiting_rest'
        runtime.events.append(dict(kind='browser_rejoin_fenced', now_ns=failure.discovered_ns,
            old_session=failure.session, last_seen_ns=getattr(failure, 'last_seen_ns', None),
            requested_ns=getattr(failure, 'requested_ns', None)))

    def _owner(self):
        if threading.get_ident() != self.thread_id:
            raise RuntimeError('recovery_executor_owner_only')

    def wait_for_operator(self, now_ns, route, view):
        """A healthy, resting preview can wait for a headset within its owner lifetime."""
        self._owner()
        if (self.deadline_ns-2_000_000_000 <= now_ns < self.deadline_ns
                and route.ready and route.health_fault is None and route.counts['decoded']>=2
                and view.ready.is_set() and self._health_status_valid() and self._rest(now_ns)):
            self.deadline_ns=now_ns+30_000_000_000

    def replace_disarmed_operator(self, failure):
        """Retire an unfinished join without releasing its original health fence."""
        self._owner()
        s=self.runtime.supervisor
        if failure.session!=s.session_epoch or not self._health_status_valid():
            return False
        self.stop_latched,self.stop_generation=s.stop_latched,s.stop_generation
        self.failure,self.old_clock=failure,s.source_clock_epoch
        self.new_session=self.new_clock=None
        self.quiet_since=self.quiet_simulation=self.last_sample=self.last_revision=self.rest_confirmed=None
        self.deadline_ns=max(self.deadline_ns,failure.discovered_ns+30_000_000_000)
        s.disconnect(failure.session,failure.discovered_ns)
        self.phase='waiting_rest'
        return True

    def _identities(self):
        r = self.runtime; s = r.supervisor
        return (s.config_hash, s.model_hash, s.scene_revision, s.calibration_revision,
                s.translation_gain, r.configuration.identity, r.model.identity)

    def _profile_hash(self):
        return hashlib.sha256(json.dumps(self.runtime.profile.raw, sort_keys=True,
            separators=(',', ':'), allow_nan=False).encode()).hexdigest()

    def _stop_context_matches(self):
        """A new-session Stop may only add a latched Stop during setup."""
        s = self.runtime.supervisor
        return ((s.stop_generation == self.stop_generation and s.stop_latched is self.stop_latched) or
                (self.phase == 'starting' and s.stop_latched is True and
                 type(s.stop_generation) is int and s.stop_generation > self.stop_generation))

    def _health_status_valid(self):
        """Read-only, fail-closed classification of the sole owned rejoin fence."""
        r = self.runtime; s = r.supervisor
        return bool(type(self.failure) is BrowserRejoin and self.phase == 'starting'
            and time.monotonic_ns() < self.deadline_ns and not r.closed and not r.faults
            and s.rejoin_health_fence_matches(self) and s.connected and not s.operator_enabled
            and not s.calibrated and not r.pending
            and not any(c.grabbed or c.latest is not None for c in s.channels.values())
            and (s.session_epoch, s.source_clock_epoch) == (self.new_session, self.new_clock)
            and self._stop_context_matches()
            and self._identities() == self.identities and self._profile_hash() == self.profile_hash)

    def _health_release_permitted(self, now_ns):
        self._owner()
        return self._health_release_authorized and self.phase == 'starting' and self._context(now_ns)

    def _fresh_health_release_time(self, previous_ns):
        """Sample after slow readiness, identity and rest checks; never renew input."""
        self._owner()
        r = self.runtime; s = r.supervisor
        observed = _release_clock()
        if type(observed) is not int or observed < previous_ns or observed < s._last_now_ns:
            self.phase = 'blocked'; return None
        if not self._context(observed): return None
        observation, rest = r.last_observation, r.rest_start
        if not self._rest(observed): return None
        if self._health_release_parts is None: return None
        route, view = self._health_release_parts
        if (route.runtime is not r or route.health_fault is not None or not route.ready
                or route.counts['decoded'] < 2 or not view.ready.is_set()
                or view.process.exitcode is not None or view.encoder.process.exitcode is not None):
            return None
        if route.health_fault is not None or not route.ready:
            return None
        try:
            unchanged = self._identities() == self.identities and self._profile_hash() == self.profile_hash
        except (TypeError, ValueError, AttributeError):
            unchanged = False
        release = _release_clock()
        if type(release) is not int or release < observed or release < s._last_now_ns or release >= self.deadline_ns:
            self.phase = 'blocked'; return None
        if not unchanged or r.closed or r.faults or not s.rejoin_health_fence_matches(self) or not s.connected or s.operator_enabled or s.calibrated or not s.clock_valid or not self._stop_context_matches() or (s.session_epoch, s.source_clock_epoch) != (self.new_session, self.new_clock):
            self.phase = 'blocked'; return None
        if (r.last_observation is not observation or r.rest_start != rest or r.actions is None or r.pending
                or any(c.grabbed or c.latest is not None for c in s.channels.values())
                or not 0 <= release - observation.sample_ns <= 50_000_000):
            return None
        return release

    def _context(self, now_ns):
        r = self.runtime; s = r.supervisor
        try:
            unchanged = self._identities() == self.identities and self._profile_hash() == self.profile_hash
        except (TypeError, ValueError, AttributeError):
            unchanged = False
        expected = (self.failure.session, self.old_clock) if self.phase == 'waiting_rest' else (self.new_session, self.new_clock)
        if (type(now_ns) is not int or now_ns >= self.deadline_ns or r.closed or r.faults or s.healthy
                or not s.rejoin_health_fence_matches(self)
                or not unchanged or not self._stop_context_matches()
                or (s.session_epoch, s.source_clock_epoch) != expected
                or s.connected != (self.phase == 'starting') or s.operator_enabled):
            self.phase = 'blocked'
            return False
        return True

    def _rest(self, now_ns):
        r = self.runtime; o = r.last_observation
        return bool(o is not None and 0 <= now_ns - o.sample_ns <= 50_000_000
                    and r.rest_start is not None and r.at_rest(now_ns))

    def advance_rest(self, now_ns):
        self._owner()
        if self.phase != 'waiting_rest' or not self._context(now_ns): return False
        if not self._rest(now_ns):
            self.quiet_since = self.quiet_simulation = self.rest_confirmed = None
            return False
        r = self.runtime; o = r.last_observation
        if self.last_sample is not None and (o.sample_ns <= self.last_sample or o.revision <= self.last_revision): return False
        if self.last_sample is not None and o.sample_ns - self.last_sample > 50_000_000:
            self.quiet_since = self.quiet_simulation = self.rest_confirmed = None
        self.last_sample, self.last_revision = o.sample_ns, o.revision
        if self.quiet_since is None:
            self.quiet_since = max(o.sample_ns, self.failure.discovered_ns)
            self.quiet_simulation = o.simulation_time_s
        if r.rest_start[0] > self.quiet_since:
            self.quiet_since, self.quiet_simulation = r.rest_start
            self.rest_confirmed = None
        if o.sample_ns - self.quiet_since >= 200_000_000 and o.simulation_time_s - self.quiet_simulation >= .2 - 1e-10:
            self.rest_confirmed = (o.sample_ns, o.revision)
            return True
        return False

    def begin_fresh_session(self, now_ns):
        self._owner()
        if self.phase != 'waiting_rest' or not self._context(now_ns) or not self._rest(now_ns): return None
        r = self.runtime; s = r.supervisor; o = r.last_observation
        if (self.rest_confirmed != (o.sample_ns, o.revision) or self.quiet_since is None
                or r.rest_start[0] > self.quiet_since or o.sample_ns - self.quiet_since < 200_000_000
                or o.simulation_time_s - self.quiet_simulation < .2 - 1e-10): return None
        r.sources = {name: None for name in r.sources}
        r.arm_intents = {name: None for name in r.arm_intents}
        r.wheel_source = None; r.checked_targets.clear(); r.body_frame = None; r._park_health_origin = None
        self.new_clock = 'data-clock-' + uuid4().hex
        self.new_session = 'data-session-' + uuid4().hex
        s.revise(now_ns, source_clock_epoch=self.new_clock)
        s.set_health(now_ns, clock_valid=False)
        r.body_inputs = BodyInputGate(r.configuration.controls, self.new_clock,
            latency_profile_name=s.latency_profile.name)
        if not s.connect(self.owner, self.new_session, now_ns, authenticated=True):
            self.phase = 'blocked'; return None
        self.phase = 'starting'
        r.events.append(dict(kind='browser_rejoin_new_session', now_ns=now_ns,
            old_session=self.failure.session, new_session=self.new_session, new_source_clock=self.new_clock))
        return dict(session=self.new_session, browser_clock_epoch=self.new_clock)

    def admit_ready(self, route, view, now_ns):
        self._owner()
        if self.phase != 'starting' or not self._context(now_ns): return False
        r = self.runtime; s = r.supervisor
        if (route.runtime is not r or route.health_fault is not None or not route.ready
                or route.counts['decoded'] < 2 or not view.ready.is_set()
                or view.process.exitcode is not None or view.encoder.process.exitcode is not None
                or not s.clock_valid or s.calibrated or s.operator_enabled or r.actions is None or r.pending
                or any(c.grabbed or c.latest is not None for c in s.channels.values()) or not self._rest(now_ns)):
            return False
        if not self._context(now_ns):
            return False
        self._health_release_authorized = True
        self._health_release_parts = (route, view)
        try:
            release_ns = s.end_rejoin_health_fence(self, now_ns)
        finally:
            self._health_release_authorized = False
            self._health_release_parts = None
        if release_ns is None:
            return False
        self.phase = 'ready'
        r.events.append(dict(kind='browser_rejoin_ready_disarmed', now_ns=release_ns,
            old_session=self.failure.session, new_session=self.new_session, stop_latched=s.stop_latched))
        return True
