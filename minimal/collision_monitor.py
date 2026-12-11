"""Latest measured geometry evidence; no collision-free or rearm authority.

Owner calls submit once per nominal row, poll nonblocking, and applies Hold when
coverage.hold. horizon_ns is an ABSOLUTE local monotonic interval end. Coverage
is half-open: horizon < original sample_ns + max_age_ns. Completion never renews
it. Disabled startup keeps submitting; only canonical acknowledged Enable may
call rearm_after_enable. The selected S05 policy is sampled detection, not a collision-free guarantee.
"""
from collections import OrderedDict
from dataclasses import asdict, dataclass
import hashlib, math, time, uuid
import numpy as np
from teleop_v2.workers import Job, Result, LatestWorker
from collision import CollisionResult, ModeledCollision
from teleop_v2.contact_policy import hand_floor_enabled

MAX_AGE_NS = 120_000_000
EPOCH_ESTABLISHMENT_MAX_NS = 80_000_000
# Geometry results remain diagnostic after coverage expires. Avoid shared worker
# payload stripping hiding a sticky hazard; this grants NO motion authority.
SCHEDULER_DEADLINE_NS = (1 << 63)-1

@dataclass(frozen=True)
class Coverage:
    hold: bool
    reason: str
    revision: int | None
    sample_ns: int | None
    simulation_s: float | None
    checked_ns: int | None
    coverage_deadline_ns: int
    result: CollisionResult | None
    started_ns: int | None = None
    received_ns: int | None = None
    awaiting_new_epoch: bool = False
    epoch_establishment_deadline_ns: int = 0


def geometry_factory(configuration, model_identity):
    """Private worker builds unchanged selected geometry; never advances physics."""
    plant = configuration.plant()
    if plant.model.identity != model_identity:
        raise ValueError('collision_model_identity')
    checker = ModeledCollision(plant.model, plant.body_qids,
        allow_hand_floor_contact=hand_floor_enabled(configuration))
    return geometry_check(checker, model_identity, configuration.identity)


def geometry_check(checker, model_identity, configuration_identity, *, directional=False):
    def check(payload):
        if (payload['model_identity'] != model_identity or
                payload['configuration_identity'] != configuration_identity):
            raise ValueError('collision_configuration_identity')
        result = asdict(checker.check(payload['qpos']))
        # The shared typed serializer intentionally rejects nonfinite scalars.
        if result['margin_m'] == float('inf'):
            if not result['accepted'] or result['queries'] != 0:
                raise ValueError('invalid_infinite_collision_margin')
            result['margin_m'] = None
        return dict(snapshot=payload['snapshot'], model_identity=model_identity,
                    configuration_identity=configuration_identity, result=result)
    return sticky_checker(check, directional=directional)


def sticky_checker(compute, *, directional=False):
    """Keep first negative even when the existing outgoing latest slot replaces."""
    epoch, failure = None, None
    def check(payload):
        nonlocal epoch, failure
        if payload["monitor_epoch"] != epoch:
            epoch, failure = payload["monitor_epoch"], None
        try:
            value = compute(payload)
        except Exception as error:
            value = dict(snapshot=payload["snapshot"], model_identity=payload["model_identity"],
                configuration_identity=payload["configuration_identity"], result=asdict(
                CollisionResult(False,"collision_checker_invalid:"+type(error).__name__,"measured")))
        routine = directional and value["result"]["reason"] == "collision_threshold"
        if value["result"]["accepted"] is not True and not routine and failure is None:
            failure = dict(identity=payload["identity"], snapshot=dict(payload["snapshot"]),
                monitor_epoch=epoch, checked_ns=time.monotonic_ns(), result=value["result"])
        return dict(value, first_failure=failure)
    return check


def _integer(value):
    return type(value) is int and 0 <= value < 2**63


class CollisionMonitor:
    """Validate collision coverage against the time the owner acquired state.

    LatestWorker keeps at most one pending snapshot. A paused simulation can be
    checked synchronously by its owner. Both paths use the same evidence and
    hold rules.
    """
    def __init__(self, configuration, model_identity, nq, *, max_age_ns=MAX_AGE_NS,
                 worker=None, inline_check=None, directional=False):
        if (type(max_age_ns) is not int or not 0 < max_age_ns <= MAX_AGE_NS or
                type(nq) is not int or not 7 <= nq <= 4096 or
                type(model_identity) is not str or not 0 < len(model_identity) <= 128 or
                type(configuration.identity) is not str):
            raise ValueError('bounded_collision_monitor_configuration')
        self.model_identity, self.configuration_identity = model_identity, configuration.identity
        self.nq, self.max_age_ns = nq, max_age_ns
        self.epoch = uuid.uuid4().hex
        if inline_check is not None and (not callable(inline_check) or worker is not None):
            raise ValueError('explicit_collision_execution_mode_required')
        if type(directional) is not bool or directional and inline_check is None:
            raise ValueError('directional_collision_requires_inline_measurement')
        self.directional = directional
        self._inline_check = inline_check
        self.inline_result = None
        self.worker = worker
        if inline_check is None and worker is None:
            self.worker = LatestWorker(geometry_factory, configuration, model_identity,
                name='minimal-collision', progress_witness=True, result_timing=True)
        self.pending = OrderedDict()
        self.recent = OrderedDict()
        self.first_failure = self.previous_epoch_failure = None
        self.retired_epochs = ()
        self.awaiting_epoch_clear = False
        self.epoch_establishment_deadline_ns = 0
        self.retired_results = 0
        self.serial = 0
        self.last_submitted = None
        self.last = None
        self.hold_reason = None
        self.closed = False
        self.cleanup = None
        self.submitted = self.accepted = self.rejected = 0
        self.last_rejection = None
        self.fence_after_result = -1
        self.last_attempt = None
        self.last_submission_identity = None
        self.replacements = []
        self.replacement_count = 0

    @property
    def inline(self):
        return self._inline_check is not None

    @property
    def ready(self):
        return not self.closed and (self.worker is None or self.worker.ready.is_set() and self.worker.health.value == 1)

    def _hold(self, reason):
        self.rejected += 1
        self.awaiting_epoch_clear = False
        self.last_rejection = reason
        self.fence_after_result = self.accepted
        if self.hold_reason is None:
            self.hold_reason = reason
        return False

    def submit(self, qpos, *, sample_ns, revision, simulation_s, now_ns):
        """Copy one coherent original full qpos; callers supply acquired time."""
        if self.closed:
            return self._hold('collision_monitor_closed')
        if self.inline_result is not None:
            return self._hold('collision_result_pending')
        try:
            q = np.array(qpos, dtype=float, copy=True)
            if (not all(_integer(x) for x in (sample_ns, revision, now_ns)) or
                    sample_ns > now_ns or sample_ns > SCHEDULER_DEADLINE_NS-self.max_age_ns or
                    now_ns >= sample_ns + self.max_age_ns or
                    type(simulation_s) not in (float, int) or not math.isfinite(simulation_s) or
                    simulation_s < 0 or q.shape != (self.nq,) or not np.isfinite(q).all() or
                    abs(float(q[3:7] @ q[3:7])-1) > 1e-8):
                raise ValueError('collision_snapshot_invalid_or_stale')
            digest = hashlib.sha256(q.tobytes()).hexdigest()
            if self.last_submitted is not None:
                r, t, sim = self.last_submitted
                same_state = (self.inline and revision == r and simulation_s == sim
                    and digest == self.recent[self.last_submission_identity][1]['qpos_sha256'])
                if sample_ns <= t or (not same_state and (revision <= r or simulation_s <= sim)):
                    raise ValueError('collision_snapshot_order')
            snapshot = dict(revision=revision, sample_ns=sample_ns,
                            simulation_s=float(simulation_s), qpos_sha256=digest)
            self.serial += 1
            identity = self.epoch + ':' + str(self.serial)
            deadline = sample_ns + self.max_age_ns
            payload = dict(qpos=q, snapshot=snapshot, identity=identity, monitor_epoch=self.epoch, model_identity=self.model_identity,
                           configuration_identity=self.configuration_identity)
            incoming = getattr(self.worker, 'incoming', None)
            before = 0 if incoming is None else incoming.overwrites
            if self.worker is not None and not self.worker.submit(Job(identity, SCHEDULER_DEADLINE_NS, payload)):
                return self._hold('collision_submit_unavailable')
            after = before if incoming is None else incoming.overwrites
            if after > before:
                old = self.pending.get(self.last_submission_identity)
                self.replacement_count += after-before
                self.replacements.append(dict(total=self.replacement_count, old_identity=self.last_submission_identity,
                    new_identity=identity, old_snapshot=None if old is None else dict(old[1]), new_snapshot=dict(snapshot)))
                self.replacements = self.replacements[-64:]
            self.last_submission_identity = identity
            self.pending[identity] = (deadline, snapshot)
            self.recent[identity] = (deadline, snapshot)
            while len(self.recent) > 64:self.recent.popitem(last=False)
            while len(self.pending) > 64:
                self.pending.popitem(last=False)
            self.last_submitted = (revision, sample_ns, float(simulation_s))
            self.submitted += 1
            if self.inline:
                started = time.monotonic_ns()
                result = self._inline_check(payload)
                self.inline_result = Result(identity, SCHEDULER_DEADLINE_NS,
                    started, time.monotonic_ns(), result, None)
            return True
        except (ValueError, TypeError, OverflowError) as error:
            return self._hold(str(error)[:128] or 'collision_snapshot_invalid')

    def _accept(self, value, now_ns):
        if type(value) is not Result:
            return self._hold('collision_result_malformed')
        if type(value.identity) is str and value.identity.split(':')[0] in self.retired_epochs:
            self.retired_results += 1
            return False
        known = self.pending.pop(value.identity, None)
        if known is None:
            return self._hold('collision_result_unknown_or_replayed')
        deadline, snapshot = known
        if (not all(_integer(x) for x in (value.deadline_ns, value.started_ns, value.finished_ns)) or
                value.deadline_ns != SCHEDULER_DEADLINE_NS or
                not snapshot['sample_ns'] <= value.started_ns <= value.finished_ns <= now_ns):
            return self._hold('collision_result_time_or_deadline')
        self.last_attempt = dict(identity=value.identity, snapshot=dict(snapshot), deadline_ns=deadline,
            started_ns=value.started_ns, finished_ns=value.finished_ns, received_ns=now_ns, error=value.error,
            scheduler_deadline_ns=value.deadline_ns)
        # Diagnostic metadata never participates in result/coverage admission.
        self.last_attempt['passive_timing']=None
        try:
            observation=getattr(self.worker,'last_result_timing',None)
            required=('identity','deadline_ns','started_ns','finished_ns','serial','worker_received_ns','worker_decoded_ns',
                'owner_received_ns','snapshot_started_ns','snapshot_finished_ns','publication_started_ns','publication_finished_ns',
                'compute_thread_cpu_ns','compute_process_cpu_ns','publication_thread_cpu_ns','publication_process_cpu_ns')
            if (type(observation)is dict and set(observation)==set(required)
                    and all(type(v)is int and 0<=v<1<<63 for k,v in observation.items()if k!='identity')
                    and (observation['identity'],observation['deadline_ns'],observation['started_ns'],observation['finished_ns'])
                        ==(value.identity,value.deadline_ns,value.started_ns,value.finished_ns)
                    and value.finished_ns<=observation['publication_started_ns']<=observation['publication_finished_ns']<=observation['owner_received_ns']<=now_ns):
                self.last_attempt['passive_timing']=dict(observation,owner_accepted_ns=now_ns)
        except Exception:pass
        if value.error is not None:
            if value.error in ('expired_before_work', 'expired_during_work'):
                return self._hold('collision_coverage_stale')
            return self._hold('collision_worker_error:' + str(value.error)[:160])
        p = value.payload
        if (type(p) is not dict or p.get('snapshot') != snapshot or
                p.get('model_identity') != self.model_identity or
                p.get('configuration_identity') != self.configuration_identity):
            return self._hold('collision_result_identity')
        if self.last is not None:
            prior = self.last['snapshot']
            # Inline mode may remeasure an unchanged, paused simulation. A
            # different state at the same physics revision is never admitted.
            same_state = (self.inline and snapshot['revision'] == prior['revision']
                and snapshot['qpos_sha256'] == prior['qpos_sha256'])
            if snapshot['sample_ns'] <= prior['sample_ns'] or (not same_state and snapshot['revision'] <= prior['revision']):
                return self._hold('collision_result_order')
        try:
            d = p['result']
            if type(d) is not dict:
                raise ValueError()
            result = CollisionResult(**d)
            valid = (type(result.accepted) is bool and type(result.reason) is str and
                     0 < len(result.reason) <= 256 and result.snapshot == 'measured' and
                     _integer(result.elapsed_ns) and type(result.queries) is int and
                     0 <= result.queries <= 100_000)
            margin = result.margin_m
            finite = type(margin) in (float, int) and math.isfinite(margin)
            if result.accepted:
                valid = valid and result.reason == 'clear' and result.pair is None and (
                    (finite and margin >= 0) or (margin is None and result.queries == 0))
            elif result.reason == 'collision_threshold':
                valid = valid and type(result.pair) is tuple and len(result.pair) == 2 and all(
                    type(x) is int and x >= 0 for x in result.pair) and finite and margin < 0
            else:
                valid = valid and result.reason.startswith('collision_checker_invalid:')
            if not valid:
                raise ValueError()
        except (KeyError, TypeError, ValueError, OverflowError):
            return self._hold('collision_result_malformed')
        failure = p.get('first_failure')
        if failure is not None:
            try:
                original = self.recent.get(failure['identity'])
                # Preserve the already validated first cause after ordinary
                # bounded submission history ages out during disabled Hold.
                if original is None and self.first_failure == failure:
                    original = (failure['snapshot']['sample_ns']+self.max_age_ns, failure['snapshot'])
                fr = CollisionResult(**failure['result'])
                if (original is None or failure['snapshot'] != original[1] or
                        failure['monitor_epoch'] != self.epoch or
                        not _integer(failure['checked_ns']) or
                        not original[1]['sample_ns'] <= failure['checked_ns'] <= value.finished_ns or
                        fr.accepted is not False or fr.snapshot != 'measured' or
                        not (fr.reason == 'collision_threshold' and type(fr.pair) is tuple and
                             len(fr.pair)==2 and all(type(x) is int and x>=0 for x in fr.pair) and
                             type(fr.margin_m) in (float,int) and math.isfinite(fr.margin_m) and fr.margin_m<0 or
                             fr.reason.startswith('collision_checker_invalid:'))):
                    raise ValueError()
                if self.first_failure is not None and failure != self.first_failure:
                    raise ValueError()
            except (KeyError, TypeError, ValueError):
                return self._hold('collision_sticky_failure_identity')
            self.first_failure = failure
            # Latch before admitting current B, so fresh B can support deliberate
            # Enable while A remains the original failure; it never rearms itself.
            self._hold(fr.reason)
        self.last_attempt['result'] = asdict(result)
        self.last = dict(identity=value.identity, snapshot=snapshot, result=result, started_ns=value.started_ns,
                         finished_ns=value.finished_ns, received_ns=now_ns, deadline_ns=deadline)
        self.accepted += 1
        if not result.accepted and not (self.directional and result.reason == 'collision_threshold'):
            return self._hold(result.reason)
        if now_ns >= deadline:
            return self._hold('collision_coverage_stale')
        if self.awaiting_epoch_clear and now_ns >= self.epoch_establishment_deadline_ns:
            return self._hold('collision_coverage_unavailable')
        self.awaiting_epoch_clear = False
        return True

    def poll(self, now_ns=None, *, horizon_ns=None, lookahead_ns=None):
        """An absolute horizon or bounded real-clock lookahead keeps original expiry."""
        real_clock = now_ns is None
        relative = lookahead_ns is not None
        if relative and (not real_clock or horizon_ns is not None or
                         not _integer(lookahead_ns) or lookahead_ns > 2_000_000):
            self._hold('collision_horizon_invalid')
            return self.coverage()
        if real_clock: now_ns = time.monotonic_ns()
        horizon_ns = (now_ns + lookahead_ns if relative else
                      now_ns if horizon_ns is None else horizon_ns)
        if not all(_integer(x) for x in (now_ns, horizon_ns)) or horizon_ns < now_ns:
            self._hold('collision_horizon_invalid')
            return self.coverage()
        elif self.closed:
            self._hold('collision_monitor_closed')
        elif self.worker is not None and (self.worker.health.value < 0 or not self.worker.process.is_alive()):
            self._hold('collision_worker_unavailable')
        else:
            try:
                if self.worker is None:
                    value, self.inline_result = self.inline_result, None
                else:
                    value = self.worker.poll()
                if real_clock:
                    # A result may finish between call entry and transport read.
                    # Its actual receipt time validates that result; original
                    # measured coverage is still unchanged.
                    now_ns = time.monotonic_ns()
                    horizon_ns = now_ns + lookahead_ns if relative else max(horizon_ns, now_ns)
                    if not _integer(horizon_ns):
                        self._hold('collision_horizon_invalid')
                        return self.coverage()
                if value is not None:
                    self._accept(value, now_ns)
            except Exception as error:
                self._hold('collision_poll_invalid:' + type(error).__name__)
        if self.last is None:
            if not self.awaiting_epoch_clear or horizon_ns >= self.epoch_establishment_deadline_ns:
                self._hold('collision_coverage_unavailable')
        elif horizon_ns >= self.last['deadline_ns']:
            self._hold('collision_coverage_stale')
        return self.coverage()

    def coverage(self):
        last = self.last
        snap = {} if last is None else last['snapshot']
        reason = ('collision_new_epoch_pending' if self.awaiting_epoch_clear else
                  'collision_coverage_unavailable' if last is None else last['result'].reason)
        return Coverage(self.hold_reason is not None or last is None,
            self.hold_reason or reason,
            snap.get('revision'), snap.get('sample_ns'), snap.get('simulation_s'),
            None if last is None else last['finished_ns'], 0 if last is None else last['deadline_ns'],
            None if last is None else last['result'], None if last is None else last['started_ns'],
            None if last is None else last['received_ns'], self.awaiting_epoch_clear, self.epoch_establishment_deadline_ns)

    def evidence(self):
        """Small independent-reader join metadata; never qpos/reference authority.

        Existing physics originals supply qpos by revision/hash. Replacement
        history is bounded64; cumulative totals expose any truncated history.
        Owner serializes this on its existing collision_sample event boundary.
        """
        from copy import deepcopy
        return deepcopy(dict(model_identity=self.model_identity,
            configuration_identity=self.configuration_identity, monitor_epoch=self.epoch,
            max_coverage_age_ns=self.max_age_ns, latest_attempt=self.last_attempt,
            first_failure=self.first_failure, previous_epoch_failure=self.previous_epoch_failure,
            retired_results=self.retired_results, awaiting_epoch_clear=self.awaiting_epoch_clear,
            epoch_establishment_deadline_ns=self.epoch_establishment_deadline_ns,
            latest_checked=None if self.last is None else dict(identity=self.last['identity'],
                snapshot=self.last['snapshot'], started_ns=self.last['started_ns'],
                finished_ns=self.last['finished_ns'], received_ns=self.last['received_ns'],
                coverage_deadline_ns=self.last['deadline_ns'], result=asdict(self.last['result'])),
            submitted=self.submitted, accepted=self.accepted, rejected=self.rejected,
            replacement_count=self.replacement_count, replacements=self.replacements,
            outgoing_replacements=0 if self.worker is None else self.worker.output_drops.value,
            latched_reason=self.hold_reason, last_rejection=self.last_rejection))

    def rearm_after_enable(self, now_ns=None):
        """Caller has a fresh canonical Enable ACK; never clear alone."""
        return self._rearm(now_ns)

    def rearm_after_recovery_release(self, now_ns=None):
        """Owner validated fresh physical Y release and current clear geometry.

        Retire the override's sticky hazards; new-epoch measured clear is still
        required before ordinary pursuit. This cannot Enable or restore grabs.
        """
        real_clock=now_ns is None
        self.poll(None if real_clock else now_ns)
        if real_clock:now_ns=time.monotonic_ns()
        # The trusted owner has just checked its current coherent geometry.
        # Retire preceding overlap/age latches, never checker/protocol faults.
        allowed=(None,'collision_threshold','collision_coverage_stale','collision_coverage_unavailable')
        failed=self.first_failure
        if (not _integer(now_ns) or not self.ready or self.hold_reason not in allowed or self.last_rejection not in allowed or
                failed is not None and failed['result']['reason']!='collision_threshold'):
            return False
        self._start_epoch(now_ns)
        return True

    def _rearm(self, now_ns=None):
        real_clock = now_ns is None
        if real_clock: now_ns = time.monotonic_ns()
        c = self.poll(None if real_clock else now_ns)
        received_now = time.monotonic_ns() if real_clock else now_ns
        if (self.closed or not self.ready or self.accepted <= self.fence_after_result or
                c.result is None or not c.result.accepted or
                not _integer(now_ns) or not c.sample_ns <= received_now < c.coverage_deadline_ns):
            return False
        self._start_epoch(now_ns)
        return True

    def _start_epoch(self, now_ns):
        self.previous_epoch_failure = self.first_failure
        self.first_failure = None
        self.retired_epochs = (self.retired_epochs + (self.epoch,))[-4:]
        self.epoch = uuid.uuid4().hex
        self.pending.clear()
        self.inline_result = None
        self.last = None
        self.hold_reason = None
        self.awaiting_epoch_clear = True
        self.epoch_establishment_deadline_ns = now_ns + min(self.max_age_ns, EPOCH_ESTABLISHMENT_MAX_NS)

    def close(self, timeout_s=.2):
        if self.cleanup is None:
            self.closed = True
            self.cleanup = dict(inline=True) if self.worker is None else self.worker.close(timeout_s)
            self.pending.clear()
        return self.cleanup

    def __enter__(self):return self
    def __exit__(self, *_):self.close()
