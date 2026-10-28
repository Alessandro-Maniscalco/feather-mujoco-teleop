"""Bounded worker processes isolate native/GIL computation from the executor.

Results are proposals with unchanged IDs and deadlines. The executor must still
check source/session/grab/model/coupled-scene identity and proof at commit.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math
from functools import lru_cache
import multiprocessing as mp
import pickle
import sys
from queue import Empty, Full
import time
from typing import Any

import numpy as np

from .shared_slot import LatestSharedSlot, AtomicValue, SharedFlag
from .worker_liveness import OwnedLeader

MAX_MESSAGE_BYTES = 1_048_576


@dataclass(frozen=True)
class Job:
    identity: str
    deadline_ns: int
    payload: Any


@dataclass(frozen=True)
class Result:
    identity: str
    deadline_ns: int
    started_ns: int
    finished_ns: int
    payload: Any
    error: str | None


@dataclass(frozen=True, slots=True)
class DeferredResult:
    """Small trusted-process header; payload decoding grants no authority.

    The original, strictly snapshotted Result bytes remain immutable. An owner
    can discard an obsolete result without allocating its numerical graph.
    """
    identity: str
    deadline_ns: int
    started_ns: int
    finished_ns: int
    error: str | None
    encoded: bytes

    @classmethod
    def from_envelope(cls, envelope):
        if type(envelope) is not tuple or len(envelope) != 6:
            raise ValueError("invalid_result_envelope")
        identity, deadline, started, finished, error, encoded = envelope
        if (type(identity) is not str or not 0 < len(identity) <= 256 or
            any(type(value) is not int or not 0 <= value < 1 << 63 for value in (deadline, started, finished)) or
            started > finished or (error is not None and (type(error) is not str or len(error) > 512)) or
            type(encoded) is not bytes or not 0 < len(encoded) <= MAX_MESSAGE_BYTES):
            raise ValueError("invalid_result_envelope")
        return cls(*envelope)

    def materialize(self):
        result = pickle.loads(self.encoded)
        if (type(result) is not Result or
            (result.identity, result.deadline_ns, result.started_ns, result.finished_ns, result.error) !=
            (self.identity, self.deadline_ns, self.started_ns, self.finished_ns, self.error)):
            raise ValueError("result_header_mismatch")
        return result


def _visit_snapshot(item, allowed, budget, depth=0, memo=None):
    """Module recursion avoids a self-referential closure on every snapshot."""
    if memo is None: memo = {}
    budget[1] -= 1
    if depth > 32 or budget[1] < 0:
        raise ValueError("worker_structure_limit")
    kind = type(item)
    height = 0
    if item is None or kind is bool:
        budget[0] -= 8
    elif kind is int:
        if item.bit_length() > 256:
            raise ValueError("worker_integer_limit")
        budget[0] -= 32
    elif kind in (float, np.float64):
        # Exact NumPy scalar class produced by analytic brake coefficients.
        # Do not admit numeric subclasses with custom pickle reducers.
        if not math.isfinite(item):
            raise ValueError("worker_nonfinite_scalar")
        budget[0] -= 8
    elif kind in (str, bytes):
        budget[0] -= len(item.encode() if kind is str else item)
    elif kind in (list, tuple):
        if len(item) > 65_536:
            raise ValueError("worker_sequence_limit")
        for child in item:
            height = max(height, 1 + _visit_snapshot(child, allowed, budget, depth+1, memo))
    elif kind is dict:
        if len(item) > 65_536 or any(type(key) is not str for key in item):
            raise ValueError("worker_dictionary_limit")
        for key, child in item.items():
            height = max(height, 1 + _visit_snapshot(key, allowed, budget, depth+1, memo))
            height = max(height, 1 + _visit_snapshot(child, allowed, budget, depth+1, memo))
    elif kind is np.ndarray:
        if item.dtype.kind not in "biuf" or item.nbytes > MAX_MESSAGE_BYTES or not np.isfinite(item).all():
            raise ValueError("worker_array_limit")
        budget[0] -= item.nbytes
    elif kind in allowed:
        # Coupled GroupPlans share the complete polynomial and certificate.
        # Validate each identical dataclass graph once per snapshot, charging
        # the SAME expanded byte/node/depth budget on every repeated edge.
        cached = memo.get(id(item))
        if cached is not None:
            byte_cost, child_nodes, height = cached
            budget[0] -= byte_cost
            budget[1] -= child_nodes
            if depth + height > 32 or budget[1] < 0:
                raise ValueError("worker_structure_limit")
        else:
            before = tuple(budget)
            descriptors = fields(item)
            if set(vars(item))!={descriptor.name for descriptor in descriptors}:
                raise ValueError('worker_dataclass_instance_fields')
            for descriptor in descriptors:
                height = max(height, 1 + _visit_snapshot(
                    getattr(item, descriptor.name), allowed, budget, depth+1, memo))
            memo[id(item)] = (before[0]-budget[0], before[1]-budget[1], height)
    else:
        raise ValueError("unsupported_worker_payload")
    if budget[0] < 0:
        raise ValueError("worker_message_limit")
    return height


def _snapshot(value) -> bytes:
    """Own-process typed snapshot before queue publication, never wire pickle.

    Reject arbitrary objects/custom serializers. Internal numerical result
    dataclasses and plain numeric arrays are permitted with explicit bounds.
    """
    budget = [MAX_MESSAGE_BYTES, 65_536]
    # Exact loaded class identities: matching a caller-supplied __module__ and
    # __name__ alone must never admit an arbitrary pickle reducer.
    allowed = {Job, Result}
    for module_name, names in {
        "teleop_v2.model": ("IKResult",),
        "teleop_v2.mapping": ("Pose",),
        "teleop_v2.domain": ("Intent", "SourceTime", "GenerationStamp", "PresentedFrame", "FrameReference"),
        "teleop_v2.motion": ("JointState", "PolynomialPhase", "PolynomialTrajectory"),
        "teleop_v2.planner": ("PathCertificate",),
        "teleop_v2.runtime": ("ReferenceContext",),
        "teleop_v2.body_groups": ("BodyReferenceContext", "GroupPlan"),
        "teleop_v2.body_batch": ("GroupTarget",),
        "teleop_v2.wheel_references": ("WheelSnapshot",),
        "teleop_v2.body_drive": ("WheelPlan",),
    }.items():
        module = sys.modules.get(module_name)
        allowed.update(getattr(module, name) for name in names if module is not None and hasattr(module, name))

    _visit_snapshot(value, allowed, budget)
    encoded = pickle.dumps(value, protocol=5)
    if len(encoded) > MAX_MESSAGE_BYTES:
        raise ValueError("worker_message_limit")
    return encoded


def _latest(slot, item, drops=None):
    previous = slot.overwrites
    try:
        slot.put_nowait(item)
    except Full:
        if drops is not None:
            drops.value += 1
        return False
    if drops is not None:
        drops.value += slot.overwrites-previous
    return True


def _attempt_diagnostics(payload, deadline_ns):
    """Bounded internal trace only; never a result, proof or input authority."""
    if type(payload)is not dict or 'attempts'not in payload:
        return dict(schema='worker-attempts-v1',status='not_provided',rows=[])
    rows=payload['attempts']
    keys={'divisor','head_velocity_scale','started_ns','generation_finished_ns',
          'finished_ns','deadline_ns','proof_queries','reason'}
    if type(rows)not in(list,tuple)or len(rows)>8:
        return dict(schema='worker-attempts-v1',status='invalid',reason='attempt_count_or_type',rows=[])
    result=[]
    for row in rows:
        if (type(row)is not dict or set(row)!=keys or
                any(type(row[k])is not int or not 0<=row[k]<(1<<63)for k in
                    ('started_ns','generation_finished_ns','finished_ns','deadline_ns','proof_queries','divisor'))or
                row['divisor']not in(1,2,4,8)or
                type(row['head_velocity_scale'])not in(int,float)or row['head_velocity_scale']not in(.75,1.)or
                not row['started_ns']<=row['generation_finished_ns']<=row['finished_ns']or
                not row['started_ns']<=row['deadline_ns']<=deadline_ns or
                type(row['reason'])is not str or not 0<len(row['reason'])<=128 or
                any(not 32<=ord(c)<127 for c in row['reason'])):
            return dict(schema='worker-attempts-v1',status='invalid',reason='attempt_fields',rows=[])
        result.append(dict(row))
    return dict(schema='worker-attempts-v1',status='retained',rows=result)


@lru_cache(maxsize=1)
def _processor_reader():
    try:
        import ctypes
        function=ctypes.CDLL(None).sched_getcpu
        function.argtypes=[];function.restype=ctypes.c_int
        return function
    except (AttributeError,OSError):
        return None


def _processor():
    """Owned-thread location observation; absence remains explicit metadata."""
    reader=_processor_reader()
    if reader is None:return None
    try:
        number=reader()
    except (OSError,ValueError,RuntimeError):
        return None
    return number if type(number)is int and 0<=number<4096 else None


def _run(factory, factory_args, incoming, outgoing, ready, stop, health, initialization_error, output_drops, archive=None, progress=None, shutdown_times=None):
    try:
        try:
            compute = factory(*factory_args)
        except Exception as error:
            initialization_error.value = (type(error).__name__ + ":" + str(error))[:500].encode()[:500]
            health.value = -1
            ready.set()
            return
        health.value = 1
        ready.set()
        serial = 0
        while not stop.is_set():
            try:
                raw_job = incoming.get(timeout=.02)
            except Empty:
                continue
            serial += 1
            received_ns = time.monotonic_ns()
            decode_cpu = time.thread_time_ns() if archive is not None else 0
            job = pickle.loads(raw_job)
            decoded_ns = time.monotonic_ns()
            if progress is not None:
                witness = {"identity":job.identity,"serial":serial,"received_ns":received_ns,
                    "decoded_ns":decoded_ns,"deadline_ns":job.deadline_ns,"started_ns":None,
                    "finished_ns":None,"published":None,"job_archived":None,"result_archived":None}
                def mark(stage):
                    try:progress.put_nowait(dict(witness,stage=stage,at_ns=time.monotonic_ns()))
                    except Exception:pass  # Optional observation cannot fail the worker.
                mark("job_received")
            timing = {}
            if archive is not None:
                timing = {"received_ns":received_ns,"decoded_ns":decoded_ns,
                          "decode_thread_cpu_ns":time.thread_time_ns()-decode_cpu}
                capture_cpu = time.thread_time_ns()
                job_archived = archive.offer(serial,"job",raw_job,dict(timing,identity=job.identity,deadline_ns=job.deadline_ns))
                timing.update(job_archive_offer_end_ns=time.monotonic_ns(),
                              job_archive_thread_cpu_ns=time.thread_time_ns()-capture_cpu)
                if progress is not None:
                    witness["job_archived"] = job_archived
            start_cpu=_processor()if archive is not None else None
            started = time.monotonic_ns()
            if progress is not None:
                witness["started_ns"] = started
                mark("compute_started")
            compute_cpu = time.thread_time_ns() if archive is not None else _observation_clock(time.thread_time_ns) if progress is not None else 0
            compute_process_cpu = _observation_clock(time.process_time_ns) if progress is not None else 0
            if started >= job.deadline_ns:
                payload,error,finished=None,"expired_before_work",started
            else:
                try:
                    payload, error = compute(job.payload), None
                except Exception as exception:
                    payload, error = None, type(exception).__name__ + ":" + str(exception)[:256]
                finished = time.monotonic_ns()
            finish_cpu=_processor()if archive is not None else None
            if progress is not None:
                witness["finished_ns"] = finished
                witness["compute_thread_cpu_ns"] = _observation_cpu_delta(compute_cpu,time.thread_time_ns)
                witness["compute_process_cpu_ns"] = _observation_cpu_delta(compute_process_cpu,time.process_time_ns)
                mark("compute_finished")
            if archive is not None:
                timing.update(started_ns=started,finished_ns=finished,
                    compute_thread_cpu_ns=time.thread_time_ns()-compute_cpu,
                    stages=dict(getattr(compute,"stage_times",{})) if error!="expired_before_work" else {},
                    compute_start_cpu=start_cpu,compute_finish_cpu=finish_cpu,
                    attempts_before_expiry=_attempt_diagnostics(payload,job.deadline_ns))
            if finished >= job.deadline_ns:
                payload, error = None, "expired_before_work" if error=="expired_before_work" else "expired_during_work"
            snapshot_start = time.monotonic_ns()
            snapshot_cpu = time.thread_time_ns() if archive is not None else 0
            try:
                result = Result(job.identity, job.deadline_ns, started, finished, payload, error)
                encoded = _snapshot(result)
            except (TypeError, ValueError, RecursionError, OverflowError) as error:
                result = Result(job.identity, job.deadline_ns, started, finished, None,
                                "invalid_result:" + type(error).__name__)
                encoded = _snapshot(result)
            publish_start = time.monotonic_ns()
            publish_cpu = time.thread_time_ns() if archive is not None else _observation_clock(time.thread_time_ns) if progress is not None else 0
            publish_process_cpu = _observation_clock(time.process_time_ns) if progress is not None else 0
            if progress is not None:
                witness.update(snapshot_started_ns=snapshot_start,snapshot_finished_ns=publish_start,
                    publication_started_ns=publish_start,result_error=result.error)
                mark("publication_started")
            published = _latest(outgoing, (result.identity, result.deadline_ns, result.started_ns,
                                          result.finished_ns, result.error, encoded), output_drops)
            if progress is not None:
                witness["publication_finished_ns"] = time.monotonic_ns()
                witness["publication_thread_cpu_ns"] = _observation_cpu_delta(publish_cpu,time.thread_time_ns)
                witness["publication_process_cpu_ns"] = _observation_cpu_delta(publish_process_cpu,time.process_time_ns)
                witness["published"] = published
                mark("publication_completed")
            if archive is not None:
                timing.update(snapshot_started_ns=snapshot_start,snapshot_finished_ns=publish_start,
                    snapshot_thread_cpu_ns=publish_cpu-snapshot_cpu,
                    publication_started_ns=publish_start,publication_finished_ns=time.monotonic_ns(),
                    publication_thread_cpu_ns=time.thread_time_ns()-publish_cpu,published=published)
                result_archived = archive.offer(serial,"result",encoded,dict(timing,identity=job.identity,deadline_ns=job.deadline_ns))
                if progress is not None:
                    witness["result_archived"] = result_archived
                    mark("result_archive_completed")
        if shutdown_times is not None:
            shutdown_times[0].value = time.monotonic_ns()
    except BaseException:
        health.value = -1
        raise
    finally:
        if shutdown_times is not None:
            shutdown_times[1].value = time.monotonic_ns()
        outgoing.cancel_join_thread()
        if archive is not None:
            archive.close_producer()
        if shutdown_times is not None:
            shutdown_times[2].value = time.monotonic_ns()


def _observation_clock(clock):
    try:return clock()
    except Exception:return None


def _observation_cpu_delta(start,clock):
    end=_observation_clock(clock)
    return end-start if type(start)is int and type(end)is int and end>=start else None


def _publication_observation(witness,result,received_ns):
    """One non-authoritative exact-result join. Missing/overwritten/torn stays None."""
    try:
        if (type(witness)is not dict or len(witness)>24 or witness.get('stage')not in ('publication_completed','result_archive_completed')
                or witness.get('published')is not True or 'result_error'not in witness or witness['result_error']!=result.error
                or (witness.get('identity'),witness.get('deadline_ns'),witness.get('started_ns'),witness.get('finished_ns'))
                    !=(result.identity,result.deadline_ns,result.started_ns,result.finished_ns)):
            return None
        names=('received_ns','decoded_ns','started_ns','finished_ns','snapshot_started_ns','snapshot_finished_ns',
            'publication_started_ns','publication_finished_ns')
        times=[witness.get(k)for k in names]+[received_ns]
        cpus=('compute_thread_cpu_ns','compute_process_cpu_ns','publication_thread_cpu_ns','publication_process_cpu_ns')
        if (any(type(x)is not int or not 0<=x<1<<63 for x in times)
                or any(b<a for a,b in zip(times,times[1:]))
                or type(witness.get('serial'))is not int or witness['serial']<=0
                or any(type(witness.get(k))is not int or not 0<=witness[k]<1<<63 for k in cpus)):
            return None
        return dict(identity=result.identity,deadline_ns=result.deadline_ns,started_ns=result.started_ns,
            finished_ns=result.finished_ns,serial=witness['serial'],worker_received_ns=witness['received_ns'],
            worker_decoded_ns=witness['decoded_ns'],owner_received_ns=received_ns,
            **{k:witness[k]for k in names[4:]+cpus})
    except Exception:return None


class LatestWorker:
    def __init__(self, factory, *factory_args, name="teleop-v2-planner", archive_dir=None, archive_options=None, progress_witness=False, result_timing=False):
        from .lifetime import ensure_owned_scope, register_owned_child
        ensure_owned_scope()
        if type(result_timing) is not bool or (result_timing and not progress_witness):
            raise ValueError("result_timing_requires_progress_witness")
        self.result_timing = result_timing
        if type(progress_witness) is not bool:
            raise ValueError("explicit_boolean_progress_witness_required")
        context = mp.get_context("spawn")
        slots=[]
        self.archive=self.process=self.leader=None
        self._cleanup=None
        try:
            self.incoming = LatestSharedSlot(capacity=MAX_MESSAGE_BYTES+256);slots.append(self.incoming)
            self.outgoing = LatestSharedSlot(capacity=MAX_MESSAGE_BYTES+2048);slots.append(self.outgoing)
            self.ready = SharedFlag()
            self.stop = SharedFlag()
            self.health = AtomicValue(0)
            self.initialization_error = context.RawArray("c", 512)
            self.output_drops = AtomicValue(0)
            # Single child writer; observations only, never exit/health authority.
            self.shutdown_times = tuple(AtomicValue(0) for _ in range(3))
            self.dropped = 0
            self.last_submission_timing = None
            self.last_submission_error = None
            self.last_result_timing = None
            self.progress = LatestSharedSlot(capacity=4096) if progress_witness else None
            if self.progress is not None:slots.append(self.progress)
            if archive_dir is not None:
                from .worker_archive import WorkerArchive
                self.archive = WorkerArchive(archive_dir,**(archive_options or {}))
                self.accepted = self.archive.accepted_publisher()
                self.accepted_serial = 0
                self.last_accepted_identity = None
            self.process = context.Process(target=_run,
                args=(factory, factory_args, self.incoming, self.outgoing, self.ready, self.stop,
                      self.health, self.initialization_error, self.output_drops,
                      None if self.archive is None else self.archive.publisher(), self.progress, self.shutdown_times), name=name)
            self.process.start()
            register_owned_child(self.process, "planner-left" if name.endswith("-left") else "planner-right" if name.endswith("-right") else "planner")
            self.leader = OwnedLeader(self.process)
        except BaseException:
            if self.process is not None and self.process.pid is not None:
                self.stop.set();self.process.join(.1)
                if self.process.is_alive():self.process.kill();self.process.join(1)
            if self.archive is not None:self.archive.close()
            if self.leader is not None:self.leader.close()
            for slot in slots:slot.close()
            raise

    def submit(self, job: Job) -> bool:
        self.last_submission_timing = None
        self.last_submission_error = None
        entry_ns = time.monotonic_ns() if self.archive is not None else 0
        entry_cpu = time.thread_time_ns() if self.archive is not None else 0
        if not self.leader.available() or not self.process.is_alive() or self.stop.is_set():
            self.last_submission_error = 'owned_worker_unavailable'
            return False
        try:
            if type(job) is not Job or not isinstance(job.identity, str) or not 0 < len(job.identity) <= 256 or type(job.deadline_ns) is not int or not 0 <= job.deadline_ns < 1 << 63:
                raise ValueError("invalid_job_identity")
            identity, deadline = job.identity, job.deadline_ns
            snapshot_ns = time.monotonic_ns() if self.archive is not None else 0
            snapshot_cpu = time.thread_time_ns() if self.archive is not None else 0
            encoded = _snapshot(job)
            snapshot_end_ns = time.monotonic_ns() if self.archive is not None else 0
            snapshot_end_cpu = time.thread_time_ns() if self.archive is not None else 0
        except (TypeError, ValueError, RecursionError, OverflowError)as error:
            self.last_submission_error = ('worker_snapshot:'+str(error))[:256]
            self.dropped += 1
            return False
        previous = self.incoming.overwrites
        version = self.incoming._load(0) if self.archive is not None else 0
        publication_ns = time.monotonic_ns() if self.archive is not None else 0
        publication_cpu = time.thread_time_ns() if self.archive is not None else 0
        accepted = _latest(self.incoming, encoded)
        if not accepted:self.last_submission_error='incoming_slot_unavailable'
        publication_returned_ns = time.monotonic_ns() if self.archive is not None else 0
        publication_returned_cpu = time.thread_time_ns() if self.archive is not None else 0
        overwrite_total = self.incoming.overwrites
        self.dropped += (not accepted) + overwrite_total-previous
        if self.archive is not None:
            journal_ns=time.monotonic_ns();journal_cpu=time.thread_time_ns()
            recorded=None
            if accepted:
                self.accepted_serial+=1
                recorded=self.accepted.offer(self.accepted_serial,'accepted_job',encoded,
                    {'identity':identity,'deadline_ns':deadline,'publication_started_ns':publication_ns,
                     'publication_returned_ns':publication_returned_ns,'slot_version':self.incoming._load(0),
                     'previous_version':version,'previous_identity':self.last_accepted_identity,
                     'replaced_before_ack':overwrite_total-previous==1,'overwrite_total':overwrite_total})
                self.last_accepted_identity=identity
            self.last_submission_timing = {"entry_ns":entry_ns,"publication_started_ns":publication_ns,
                "publication_returned_ns":publication_returned_ns,"preparation_thread_cpu_ns":publication_cpu-entry_cpu,
                "snapshot_started_ns":snapshot_ns,"snapshot_finished_ns":snapshot_end_ns,
                "snapshot_thread_cpu_ns":snapshot_end_cpu-snapshot_cpu,
                "publication_thread_cpu_ns":publication_returned_cpu-publication_cpu,
                "accepted_journal_started_ns":journal_ns,"accepted_journal_finished_ns":time.monotonic_ns(),
                "accepted_journal_thread_cpu_ns":time.thread_time_ns()-journal_cpu,
                "accepted_journal_offered":recorded,"return_ns":time.monotonic_ns()}
        return accepted

    def poll(self) -> Result | None:
        deferred = self.poll_deferred()
        return None if deferred is None else deferred.materialize()

    def poll_deferred(self) -> DeferredResult | None:
        self.last_result_timing = None
        try:
            envelope=self.outgoing.get_nowait()
            received_ns=time.monotonic_ns() if getattr(self,"result_timing",False) else 0
            result=DeferredResult.from_envelope(envelope)
        except Empty:
            return None
        if getattr(self,"result_timing",False):
            try:self.last_result_timing=_publication_observation(self.progress.get_nowait(),result,received_ns)
            except Exception:pass
        return result

    def close(self, timeout_s=.2) -> dict:
        if self._cleanup is not None:return self._cleanup
        close_started_ns = time.monotonic_ns()
        stop_was_set = self.stop.is_set()
        self.stop.set()
        stop_published_ns = time.monotonic_ns()
        self.process.join(timeout_s)
        initial_join_finished_ns = time.monotonic_ns()
        forced = self.process.is_alive()
        if forced:
            self.process.terminate()
            self.process.join(.05)
            if self.process.is_alive():
                self.process.kill()  # A SIGSTOPped owned child cannot handle TERM.
                self.process.join(.2)
        final_overwrites=self.incoming.overwrites
        try:
            for queue in (self.incoming, self.outgoing):
                queue.cancel_join_thread()
                queue.close()
            if self.progress is not None:self.progress.close()
            self._cleanup={"exit_code": self.process.exitcode, "forced": forced, "dropped": self.dropped,
                "output_drops": self.output_drops.value, "health": self.health.value,
                "archive": {"enabled":False} if self.archive is None else self.archive.close(input_overwrites=final_overwrites),
                "initialization_error": self.initialization_error.value.decode(errors="replace"),
                "shutdown": dict(close_started_ns=close_started_ns, stop_was_set=stop_was_set,
                    stop_published_ns=stop_published_ns, initial_join_timeout_s=timeout_s,
                    initial_join_finished_ns=initial_join_finished_ns,
                    stop_observed_ns=self.shutdown_times[0].value,
                    worker_finally_started_ns=self.shutdown_times[1].value,
                    worker_finally_finished_ns=self.shutdown_times[2].value,
                    close_finished_ns=0)}
            return self._cleanup
        finally:
            self.leader.close()
            if self._cleanup is not None:
                self._cleanup["shutdown"]["close_finished_ns"] = time.monotonic_ns()


def arm_solver_factory(side):
    """Heavy imports and model construction occur exclusively in this worker."""
    import numpy as np
    import pinocchio as pin
    from .model import RobotModel, ArmIK
    solver = ArmIK(RobotModel())

    def solve(payload):
        matrix = np.asarray(payload["goal_base"], dtype=float)
        if matrix.shape != (4, 4) or not np.array_equal(matrix[3], [0, 0, 0, 1]):
            raise ValueError("invalid_homogeneous_goal")
        goal = pin.SE3(matrix[:3, :3], matrix[:3, 3])
        return solver.solve(payload["qpos"], {side: goal}, active_sides=(side,),
                            deadline_ns=payload["deadline_ns"])
    return solve
