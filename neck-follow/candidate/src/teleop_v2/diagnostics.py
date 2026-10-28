"""Bounded evidence capture in a separate process; never a control dependency.

The durable queue requests analysis. Dispatch and human review are separate from
capture, and this module cannot alter the supervisor or plant.
"""

from __future__ import annotations

from collections import deque
from functools import lru_cache
import hashlib
import json
import multiprocessing as mp
from pathlib import Path
from queue import Empty, Full
import re
import time
import uuid

from .evidence import atomic_json, canonical, digest
from .shared_slot import AtomicValue, SharedFlag

SECRET_KEY = re.compile(r"password|secret|credential|authorization|access_token|api_key", re.I)


@lru_cache(maxsize=1024)
def _secret_key(value):
    return bool(SECRET_KEY.search(value))


def sanitized(value, _depth=0, _budget=None):
    _budget = [4096] if _budget is None else _budget
    _budget[0] -= 1
    if _depth > 32 or _budget[0] < 0:
        raise ValueError("diagnostic_structure_limit")
    if type(value) in (int, float, bool, type(None)):
        return value
    if isinstance(value, dict):
        if len(value) > 4096 or any(not isinstance(k, str) or len(k) > 256 for k in value):
            raise ValueError("diagnostic_key_limit")
        return {k: "[REDACTED]" if (_secret_key(k) if type(k) is str else SECRET_KEY.search(k)) else sanitized(v, _depth+1, _budget)
                for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        if len(value) > 4096:
            raise ValueError("diagnostic_sequence_limit")
        # Owned numeric evidence vectors need the same scalar values and
        # budgets, without a second Python call for every numeric element.
        if type(value) in (list, tuple) and all(type(v) in (int, float, bool, type(None)) for v in value):
            if value and _depth >= 32:
                _budget[0] -= 1
                raise ValueError("diagnostic_structure_limit")
            if _budget[0] < len(value):
                _budget[0] = -1
                raise ValueError("diagnostic_structure_limit")
            _budget[0] -= len(value)
            return list(value)
        return [sanitized(v, _depth+1, _budget) for v in value]
    if isinstance(value, str):
        if len(value) > 4096:
            raise ValueError("diagnostic_string_limit")
        return value if type(value) is str and "bearer" not in value.lower() else re.sub(r"(?i)(Bearer\s+)[A-Za-z0-9._~-]+", r"\1[REDACTED]", value)
    if value is None or isinstance(value, (int, float, bool)):
        return value
    raise ValueError("non_json_diagnostic_value")


def _render_register(directory: Path, incidents: dict):
    lines = ["# Fault register", "", "Analysis completion never implies human review or motion permission.", "",
             "| Fault ID | Review | Fault | Count | Evidence | Analysis | Fix outcome |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for ident, item in sorted(incidents.items()):
        title = item["fault"].replace("|", "/").replace("\n", " ")[:120]
        lines.append(f"| {ident} | {item['review_status']} | {title} | {item['count']} | "
                     f"[incident](incidents/{ident}.json) | queued | unresolved |")
    temporary = directory / "FAULTS.md.pending"
    temporary.write_text("\n".join(lines) + "\n")
    temporary.replace(directory / "FAULTS.md")


def _writer(directory, normal, critical, health, closing, expected_events, expected_faults,
            processed_events, processed_faults, durable_faults, pending_tails, *,
            max_events, max_incidents, max_faults, write_delay_s):
    directory = Path(directory)
    incidents = {}
    active_tails = {}
    history = deque(maxlen=64)
    count = 0
    try:
        (directory / "incidents").mkdir(parents=True, exist_ok=True)
        (directory / "analysis-queue").mkdir(exist_ok=True)
        for path in (directory / "incidents").glob("*.json"):
            item = json.loads(path.read_text())
            if "review_status" in item:
                incidents[item["id"]] = item
        fault_count = len(list((directory / "incidents").glob("*-capture-*.json")))
        if (directory / "events.jsonl").exists():
            with (directory / "events.jsonl").open("rb") as existing:
                count = sum(1 for _ in existing)
        health.value = 1
        def seal_tail(ident, missing_events):
            incident = incidents[ident]
            tail = {"id": ident, "capture_revision": incident["count"], "post": incident["post"],
                    "complete": missing_events == 0, "missing_events": missing_events}
            tail_path = directory / "incidents" / f"{ident}-tail-{incident['count']}.json"
            if not tail_path.exists():
                atomic_json(tail_path, tail)
            task_path = directory / "analysis-queue" / f"{ident}.json"
            if task_path.exists():
                task = json.loads(task_path.read_text())
                task.update(tail_evidence=str(tail_path.relative_to(directory)), tail_sha256=digest(tail_path))
                atomic_json(task_path, task)

        with (directory / "events.jsonl").open("ab", buffering=0) as stream:
            while True:
                if closing.is_set() and processed_events.value >= expected_events.value and processed_faults.value >= expected_faults.value:
                    break
                try:
                    message = critical.get_nowait()
                except Empty:
                    try:
                        message = normal.get(timeout=0.02)
                    except Empty:
                        continue
                message = json.loads(message)
                if write_delay_s:
                    time.sleep(write_delay_s)
                if message["type"] == "event":
                    event = message["event"]
                    if count < max_events:
                        stream.write(canonical(event) + b"\n")
                        count += 1
                    else:
                        health.value = 2  # explicit retention exhausted
                    history.append((message['serial'], event))
                    for ident in list(active_tails):
                        remaining, after_serial = active_tails[ident]
                        if message["serial"] <= after_serial:
                            continue
                        incident = incidents[ident]
                        incident["post"].append(event)
                        incident["post"] = incident["post"][-8:]
                        active_tails[ident] = (remaining-1, after_serial)
                        atomic_json(directory / "incidents" / f"{ident}.json", incident)
                        if remaining <= 1:
                            # Publish the immutable tail while the simulation
                            # continues, allowing independent automatic analysis.
                            seal_tail(ident, 0)
                            del active_tails[ident]
                    processed_events.value += 1
                    pending_tails.value = len(active_tails)
                else:
                    if fault_count >= max_faults:
                        health.value = 2
                        processed_faults.value += 1
                        continue
                    fault_count += 1
                    key = message["key"]
                    ident = next((i for i, x in incidents.items() if x["coalesce_key"] == key), None)
                    if ident is None:
                        if len(incidents) >= max_incidents:
                            health.value = 2
                            processed_faults.value += 1
                            continue
                        ident = message["id"]
                        incident = {"schema": 1, "id": ident, "fault": message["fault"],
                                    "coalesce_key": key, "review_status": "Needs review", "review_history": [],
                                    "analysis_status": "queued", "fix_outcome": "unresolved", "count": 0,
                                    "occurrences": [], "pre": message["pre"], "post": [],
                                    "trigger": message["trigger"], "capture_drops": message["capture_drops"]}
                        incidents[ident] = incident
                    incident = incidents[ident]
                    if ident in active_tails:
                        # A recurrence has its own capture. Preserve the prior
                        # partial tail before starting a new revision.
                        seal_tail(ident, active_tails[ident][0])
                    incident["count"] += 1
                    incident["latest_trigger"] = message["trigger"]
                    # Separate queues can deliver normal events before their
                    # earlier fault bundle. Recover the original serial tail,
                    # rather than waiting for eight additional later events.
                    after = message['after_serial']
                    post = [(serial,event) for serial,event in history if serial>after][:8]
                    if any(serial!=after+index+1 for index,(serial,_) in enumerate(post)):
                        raise ValueError('fault_tail_history_gap')
                    incident["post"] = [event for _,event in post]
                    incident["review_status"] = "Needs review"
                    incident["occurrences"].append(message["trigger"])
                    if len(incident["occurrences"]) > 32:
                        incident["occurrences"].pop(0)
                        incident["occurrences_truncated"] = True
                        health.value = 2
                    incident["capture_drops"] = max(incident["capture_drops"], message["capture_drops"])
                    incident_path = directory / "incidents" / f"{ident}.json"
                    atomic_json(incident_path, incident)
                    # Seal exact pre-guard evidence independently of the evolving tail.
                    bundle = directory / "incidents" / f"{ident}-capture-{incident['count']}.json"
                    atomic_json(bundle, message)
                    atomic_json(directory / "analysis-queue" / f"{ident}.json",
                                {"id": ident, "status": "queued", "attempts": 0,
                                 "evidence": str(bundle.relative_to(directory)), "sha256": digest(bundle),
                                 "review_status": "Needs review", "runtime_mutation_allowed": False})
                    if len(post)==8:
                        seal_tail(ident,0)
                        active_tails.pop(ident,None)
                    else:
                        active_tails[ident] = (8-len(post), message["after_serial"])
                    _render_register(directory, incidents)
                    durable_faults.value += 1
                    processed_faults.value += 1
                    pending_tails.value = len(active_tails)
        # Tail availability is a distinct completeness dimension. A shutdown
        # cannot invent the eight post-trigger observations that never arrived.
        for ident, incident in incidents.items():
            if incident["count"]:
                seal_tail(ident, active_tails.get(ident, (0, 0))[0])
    except BaseException as error:
        health.value = -1
        try:
            atomic_json(directory / "writer-failure.json", {"error": type(error).__name__, "detail": str(error)[:512]})
        except OSError:
            pass


class TraceSink:
    """512 bounded normal records, 8 reserved fault bundles, 32-record prehistory.

    Capacity exhaustion loses evidence, never motion deadlines. Callers inspect
    health/drops and must mark qualification incomplete when evidence is lost.
    """

    def __init__(self, directory: Path, *, normal_capacity=512, max_events=16_384,
                 max_incidents=128, max_faults=512, write_delay_s=0):
        from .lifetime import ensure_owned_scope, register_owned_child
        ensure_owned_scope()
        context = mp.get_context("spawn")
        self.normal = context.Queue(maxsize=normal_capacity)
        self.critical = context.Queue(maxsize=8)
        self.health = AtomicValue(0)
        self.closing = SharedFlag()
        self.expected_events = AtomicValue(0)
        self.expected_faults = AtomicValue(0)
        self.processed_events = AtomicValue(0)
        self.processed_faults = AtomicValue(0)
        self.durable_faults = AtomicValue(0)
        self.pending_tails = AtomicValue(0)
        self.accepted_events = self.accepted_faults = 0
        self.event_serial = 0
        self._closed = False
        self.drops = 0
        self.pre = deque(maxlen=32)
        self.process = context.Process(target=_writer,
            args=(str(directory), self.normal, self.critical, self.health, self.closing,
                  self.expected_events, self.expected_faults, self.processed_events, self.processed_faults,
                  self.durable_faults, self.pending_tails),
            kwargs={"max_events": max_events, "max_incidents": max_incidents,
                    "max_faults": max_faults, "write_delay_s": write_delay_s},
            name="teleop-v2-evidence")
        self.process.start()
        register_owned_child(self.process, "diagnostics")

    def prepare_feeders(self, *, disarmed):
        # Explicit CPython queue startup, no fake event or fault publication.
        # The managed owner invokes this before affinity/cookie admission.
        import os, threading, sys
        from .lifetime import ensure_owned_scope
        scope=ensure_owned_scope()
        if (disarmed is not True or scope is None or scope.owner_pid!=os.getpid()
                or threading.get_native_id()!=os.getpid() or self._closed
                or sys.implementation.name!='cpython' or sys.version_info[:2]!=(3,12)
                or self.accepted_events or self.accepted_faults):
            raise RuntimeError('disarmed_managed_feeder_preparation_required')
        for channel in (self.normal,self.critical):
            if channel._thread is None:channel._start_thread()
            if not channel._thread.is_alive():raise RuntimeError('incident_feeder_startup')
        return tuple(channel._thread.native_id for channel in (self.normal,self.critical))

    def record(self, event: dict) -> bool:
        try:
            if self._closed or self.health.value < 0:
                raise ValueError("writer_unavailable")
            clean = sanitized(event)
            encoded = canonical(clean)
        except (TypeError, ValueError, RecursionError, OverflowError):
            self.drops += 1
            return False
        if len(encoded) > 4096:
            self.drops += 1
            return False
        self.pre.append(clean)
        self.event_serial += 1
        try:
            # `encoded` is already bounded canonical JSON. Compose the fixed
            # envelope in canonical key order instead of traversing/encoding
            # the entire event a second time on the owner thread.
            self.normal.put_nowait(b'{"event":' + encoded + b',"serial":' +
                                   str(self.event_serial).encode("ascii") + b',"type":"event"}')
            self.accepted_events += 1
            return True
        except Full:
            self.drops += 1
            return False

    def fault(self, fault: str, trigger: dict, *, epoch: str, material_identity: str) -> bool:
        try:
            if self._closed or self.health.value < 0:
                raise ValueError("writer_unavailable")
            if any(not isinstance(v, str) or not v or len(v) > 256 for v in (fault, epoch, material_identity)):
                raise ValueError("fault_identity_limit")
            clean = sanitized(trigger)
            if len(canonical(clean)) > 4096:
                raise ValueError("fault_size_limit")
            key = hashlib.sha256(canonical([fault, epoch, material_identity])).hexdigest()
            message = {"type": "fault", "id": uuid.uuid4().hex, "key": key, "fault": fault,
                       "trigger": clean, "pre": list(self.pre), "capture_drops": self.drops,
                       "after_serial": self.event_serial}
            encoded = canonical(message)
        except (TypeError, ValueError, RecursionError, OverflowError):
            self.drops += 1
            return False
        try:
            self.critical.put_nowait(encoded)
            self.accepted_faults += 1
            return True
        except Full:
            self.drops += 1
            return False

    def close(self, timeout_s=2.0) -> dict:
        self._closed = True
        self.expected_events.value = self.accepted_events
        self.expected_faults.value = self.accepted_faults
        self.closing.set()
        self.process.join(timeout_s)
        forced = self.process.is_alive()
        if forced:
            self.process.terminate()
            self.process.join(.05)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(.2)
        for queue in (self.normal, self.critical):
            queue.cancel_join_thread()
            queue.close()
        return {"exit_code": self.process.exitcode, "forced": forced,
                "capture_drops": self.drops, "writer_health": self.health.value,
                "accepted_events": self.accepted_events, "processed_events": self.processed_events.value,
                "accepted_faults": self.accepted_faults, "durable_faults": self.durable_faults.value,
                "pending_tails": self.pending_tails.value,
                "capture_complete": (not forced and self.health.value == 1 and self.drops == 0 and
                                     self.accepted_events == self.processed_events.value and
                                     self.accepted_faults == self.durable_faults.value and self.pending_tails.value == 0)}
