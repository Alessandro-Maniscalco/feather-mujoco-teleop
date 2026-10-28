"""Optional placement experiment, never an actuator scheduling policy.

Only the current managed candidate cgroup is admitted. Boundary censuses cannot
observe a thread that is both born and exits between them; no exclusive CPU or
continuous thread-placement guarantee follows from this experiment.
"""
from __future__ import annotations

import multiprocessing.resource_tracker as resource_tracker
import os
import subprocess
from pathlib import Path
import threading
import time

from teleop_v2.lifetime import ensure_owned_scope

MAX_PROCESSES = 64
MAX_THREADS = 512
INHERITED_THREADS_MODE = "split-owner-core-inherited-threads"
MAX_CENSUS_ATTEMPTS = 4


class AuxiliaryCensusRace(RuntimeError):
    """A thread vanished while its unchanged attributed process stayed alive."""


def cpu_list(text):
    result = set()
    if len(text) > 16384:
        raise ValueError("bounded CPU list required")
    for part in text.strip().split(","):
        limits = part.split("-")
        if len(limits) not in (1, 2) or not all(v.isdecimal() for v in limits):
            raise ValueError("invalid CPU list")
        first, last = int(limits[0]), int(limits[-1])
        if not 0 <= first <= last < 4096:
            raise ValueError("invalid CPU range")
        result.update(range(first, last + 1))
    return result


def _stat(path):
    fields = path.read_text().rsplit(")", 1)[1].split()
    return {"ppid": int(fields[1]), "start_ticks": int(fields[19])}


def _group(pid):
    entries = (Path("/proc") / str(pid) / "cgroup").read_text().splitlines()
    values = [line[3:] for line in entries if line.startswith("0::")]
    if len(values) != 1:
        raise RuntimeError("unified candidate cgroup required")
    return values[0]


def _key(task):
    return task["pid"], task["process_start_ticks"], task["tid"], task["start_ticks"]


class OwnedThreads:
    """Read numeric identities only; never inspect process command/env content."""
    def __init__(self):
        scope = ensure_owned_scope()
        if scope is None or scope.owner_pid != os.getpid() or threading.get_native_id() != os.getpid():
            raise RuntimeError("affinity experiment requires managed owner main thread")
        self.scope = scope
        self.owner_pid = os.getpid()
        self.cgroup = scope.cgroup

    def census(self):
        if _group(self.owner_pid) != self.cgroup:
            raise RuntimeError("owner cgroup changed")
        roles = {self.owner_pid: "actuator-owner"}
        retired = []
        registrations = {row['pid']: row for row in self.scope.registrations}
        for role, process in self.scope.children:
            if process.pid in roles:
                raise RuntimeError("duplicate registered process identity")
            registration = registrations[process.pid]
            code = process.poll() if isinstance(process, subprocess.Popen) else process.exitcode
            path = Path('/proc') / str(process.pid)
            if code is not None:
                # A known terminal handle plus its original registration is
                # required. A reused numeric PID never authorizes omission.
                if path.exists() and _stat(path/'stat')['start_ticks'] != registration['start_ticks']:
                    raise RuntimeError('retired process identity reused')
                retired.append(dict(registration, exit_code=code))
                continue
            if _stat(path/'stat')['start_ticks'] != registration['start_ticks']:
                raise RuntimeError('registered process identity changed')
            roles[process.pid] = role
        tracker = resource_tracker._resource_tracker._pid
        if tracker is not None:
            roles[tracker] = "multiprocessing-resource-tracker"
        group_path = Path("/sys/fs/cgroup") / self.cgroup.lstrip("/")
        with (group_path / "cgroup.procs").open() as stream:
            raw = stream.read(16385)
        if len(raw) > 16384:
            raise RuntimeError("bounded candidate process census exceeded")
        pids = sorted({int(v) for v in raw.split()})
        if not 0 < len(pids) <= MAX_PROCESSES or set(pids) != roles.keys():
            raise RuntimeError("unattributed candidate process")
        tasks = []
        processes = []
        for pid in pids:
            directory = Path("/proc") / str(pid)
            process = _stat(directory / "stat")
            if pid != self.owner_pid and process["ppid"] != self.owner_pid:
                raise RuntimeError("candidate process is not a registered direct child")
            if _group(pid) != self.cgroup or directory.stat().st_uid != os.getuid():
                raise RuntimeError("candidate process ownership changed")
            tids = []
            for path in (directory / "task").iterdir():
                if len(tasks) + len(tids) >= MAX_THREADS:
                    raise RuntimeError("bounded candidate thread census exceeded")
                tids.append(int(path.name))
            tids.sort()
            processes.append({"pid": pid, "role": roles[pid], **process,
                              'registration': registrations.get(pid)})
            for tid in tids:
                task_path = directory / "task" / str(tid)
                try:
                    status = dict(line.split(":", 1) for line in (task_path / "status").read_text().splitlines())
                    if int(status["Tgid"]) != pid or {int(v) for v in status["Uid"].split()} != {os.getuid()}:
                        raise RuntimeError("thread group or UID mismatch")
                    task = {"pid": pid, "process_start_ticks": process["start_ticks"],
                            "tid": tid, "start_ticks": _stat(task_path / "stat")["start_ticks"],
                            "role": roles[pid], "allowed": sorted(os.sched_getaffinity(tid))}
                    self.verify(task)
                except (FileNotFoundError, ProcessLookupError):
                    # A /proc directory listing is not an atomic snapshot.
                    # Only a departed auxiliary thread permits a read retry;
                    # process/owner loss, identity reuse and changed masks do
                    # not. Restart the whole census rather than omitting it.
                    if pid == self.owner_pid or tid == pid or task_path.exists():
                        raise
                    if (_stat(directory / "stat") != process or _group(pid) != self.cgroup
                            or directory.stat().st_uid != os.getuid()):
                        raise RuntimeError("process identity changed during thread census")
                    raise AuxiliaryCensusRace(f"auxiliary thread exited:{pid}:{tid}") from None
                tasks.append(task)
        return {"at_ns": time.monotonic_ns(), "owner_pid": self.owner_pid,
                "cgroup": self.cgroup, "processes": processes, "tasks": tasks,
                'retired_processes': retired}

    def _verify_process(self, task):
        directory = Path("/proc") / str(task["pid"])
        process = _stat(directory / "stat")
        if (process["start_ticks"] != task["process_start_ticks"]
                or _group(task["pid"]) != self.cgroup or directory.stat().st_uid != os.getuid()):
            raise RuntimeError("process identity, ownership or cgroup changed")
        if task["pid"] != self.owner_pid and process["ppid"] != self.owner_pid:
            raise RuntimeError("process parent changed")

    def task_exited(self, task):
        """Prove absence; a missing read alone never establishes an exit."""
        directory = Path("/proc") / str(task["pid"])
        try:
            self._verify_process(task)
        except (FileNotFoundError, ProcessLookupError):
            if directory.exists():
                raise RuntimeError("process identity unavailable") from None
            registrations = [row for row in self.scope.registrations
                             if row['pid'] == task['pid'] and row['start_ticks'] == task['process_start_ticks']]
            children = [process for _, process in self.scope.children if process.pid == task['pid']]
            if len(registrations) != 1 or len(children) != 1:
                raise RuntimeError("unproven process exit") from None
            process = children[0]
            code = process.poll() if isinstance(process, subprocess.Popen) else process.exitcode
            if type(code) is not int or directory.exists():
                raise RuntimeError("unproven process exit") from None
            return True
        try:
            self.verify(task)
        except (FileNotFoundError, ProcessLookupError):
            path = directory / "task" / str(task["tid"])
            if task['tid'] == task['pid'] or path.exists():
                raise RuntimeError("thread identity unavailable") from None
            self._verify_process(task)
            if path.exists():
                self.verify(task)
                return False
            return True
        return False

    def verify(self, task):
        self._verify_process(task)
        path = Path("/proc") / str(task["pid"]) / "task" / str(task["tid"])
        if path.stat().st_uid != os.getuid() or _stat(path / "stat")["start_ticks"] != task["start_ticks"]:
            raise RuntimeError("thread identity changed")

    def set_mask(self, task, mask, expected):
        # Linux6.8 has no pidfd sched_setaffinity API. Identity is checked on
        # both sides; any observed thread churn fails this comparison. This
        # is a cooperative owned-workload experiment, not a hostile TID-reuse
        # isolation boundary.
        self.verify(task)
        if set(os.sched_getaffinity(task["tid"])) != set(expected):
            raise RuntimeError("thread affinity changed before operation")
        os.sched_setaffinity(task["tid"], mask)
        self.verify(task)
        if set(os.sched_getaffinity(task["tid"])) != set(mask):
            raise RuntimeError("thread affinity write did not take effect")

    def get_mask(self, task):
        self.verify(task)
        result = sorted(os.sched_getaffinity(task["tid"]))
        self.verify(task)
        return result

    def topology(self, cpus):
        rows = {}
        online = cpu_list(Path("/sys/devices/system/cpu/online").read_text())
        if not cpus <= online:
            raise RuntimeError("allowed CPU is not online")
        for cpu in sorted(cpus):
            path = Path("/sys/devices/system/cpu") / ("cpu" + str(cpu)) / "topology"
            rows[cpu] = {"package": int((path / "physical_package_id").read_text()),
                         "core": int((path / "core_id").read_text()),
                         "siblings": sorted(cpu_list((path / "thread_siblings_list").read_text()))}
            if cpu not in rows[cpu]["siblings"]:
                raise RuntimeError("inconsistent physical CPU topology")
        for cpu, row in rows.items():
            for sibling in set(row["siblings"]) & cpus:
                other = rows[sibling]
                if (other["package"], other["core"], other["siblings"]) != (row["package"], row["core"], row["siblings"]):
                    raise RuntimeError("inconsistent SMT topology")
        return rows


def make_plan(census, topology, mode, owner_cpu=None):
    if mode not in ("natural", "split-owner-core", INHERITED_THREADS_MODE):
        raise ValueError("explicit qualification mode required")
    if owner_cpu is not None and (type(owner_cpu) is not int or owner_cpu < 0):
        raise ValueError("finite integer CPU identity required")
    tasks = census["tasks"]
    owner = next((t for t in tasks if t["tid"] == t["pid"] == census["owner_pid"]), None)
    if owner is None:
        raise RuntimeError("owner main thread absent")
    if owner_cpu is None:
        owner_cpu = min(owner["allowed"])
    if owner_cpu not in owner["allowed"] or owner_cpu not in topology:
        raise RuntimeError("selected owner CPU outside prior allowed mask")
    siblings = set(topology[owner_cpu]["siblings"])
    plan = []
    for task in tasks:
        prior = set(task["allowed"])
        mask = prior if mode == "natural" else ({owner_cpu} if task is owner else prior - siblings)
        if not mask or not mask <= prior:
            raise RuntimeError("no permitted auxiliary CPU outside owner's SMT core")
        plan.append({**task, "target": sorted(mask)})
    # Change the owner main thread last, preserving auxiliary work placement.
    plan.sort(key=lambda task: task["tid"] == census["owner_pid"])
    return {"owner_cpu": owner_cpu, "reserved_smt_cpus": sorted(siblings), "tasks": plan}


class QualificationAffinity:
    def __init__(self, mode, owner_cpu=None, *, backend=None, recovery_thread_id=None):
        self.mode = mode
        self.owner_cpu = owner_cpu
        self.recovery_thread_id = recovery_thread_id
        self.backend = OwnedThreads() if backend is None else backend
        self.applied = []
        self.closed = False
        self.started = False
        self.end_captured = False
        self.receipt = {"mode": mode, "qualification_only": True, "exclusive_cpu": False,
            "limits": ["Other processes retain their original unrestricted masks.",
                       "Boundary census cannot observe transient threads born and exited mid-run.",
                       "Identity checks bracket numeric-TID affinity writes; no hostile TID-reuse guarantee.",
                       "No frequency, governor, priority, deadline, or host cgroup setting is changed."],
            "errors": [], "operations": [], "restoration": []}

    def _census(self):
        for attempt in range(MAX_CENSUS_ATTEMPTS):
            try:
                return self.backend.census()
            except AuxiliaryCensusRace as exception:
                if self.mode != INHERITED_THREADS_MODE or attempt == MAX_CENSUS_ATTEMPTS - 1:
                    raise
                self.receipt.setdefault("census_retries", []).append(str(exception))

    def apply(self, *, disarmed):
        if self.started or self.closed:
            raise RuntimeError("single qualification placement lifecycle required")
        if disarmed is not True:
            raise RuntimeError("affinity experiment may only begin disarmed")
        self.started = True
        try:
            before = self._census()
            cpus = set().union(*(set(task["allowed"]) for task in before["tasks"]))
            topology = self.backend.topology(cpus)
            plan = make_plan(before, topology, self.mode, self.owner_cpu)
            if self.recovery_thread_id is not None:
                workers = [task for task in plan['tasks'] if task['pid']==before['owner_pid']
                           and task['tid']==self.recovery_thread_id and task['tid']!=task['pid']]
                if self.mode != INHERITED_THREADS_MODE or len(workers)!=1:
                    raise RuntimeError('pre_admission_recovery_thread_required')
                self.receipt['recovery_thread'] = workers[0]
            self.receipt.update(before=before, topology=topology, plan=plan,
                                started_ns=time.monotonic_ns(), disarmed_at_apply=True)
            for task in plan["tasks"]:
                if task["target"] == task["allowed"]:
                    continue
                # Track before writing so a successful syscall followed by a
                # failed verification still triggers exact owned rollback.
                self.applied.append(task)
                try:
                    self.backend.set_mask(task, set(task["target"]), task["allowed"])
                except (FileNotFoundError, ProcessLookupError):
                    if (self.mode != INHERITED_THREADS_MODE or task['pid'] == before['owner_pid']
                            or task['tid'] == task['pid'] or not self.backend.task_exited(task)):
                        raise
                    # The syscall may have completed before exit. Retain the
                    # task for rollback and do not claim a verified write.
                    self.receipt.setdefault('startup_exited_auxiliary_threads', []).append(
                        {**task, 'write_outcome': 'unknown', 'task_exit_proven': True})
                    continue
                self.receipt["operations"].append({"pid": task["pid"], "tid": task["tid"],
                                                   "mask": task["target"]})
            after = self._census()
            self._verify_census(after, startup=True)
            self.receipt["applied"] = after
        except Exception as exception:
            self.receipt["errors"].append("apply:" + type(exception).__name__ + ":" + str(exception)[:240])
            self.close()
            raise
        return self.receipt

    def _verify_census(self, census, *, end=False, startup=False):
        planned = {_key(task): task for task in self.receipt["plan"]["tasks"]}
        current = {_key(task): task for task in census["tasks"]}
        if (end or startup) and self.mode == INHERITED_THREADS_MODE:
            if startup and ({key for key, row in planned.items() if row['pid'] == row['tid']}
                            != {key for key, row in current.items() if row['pid'] == row['tid']}):
                raise RuntimeError("candidate process census changed during placement")
            self._verify_auxiliary_threads(planned, current, census)
            return
        if current.keys() != planned.keys():
            raise RuntimeError("candidate task census changed")
        if any(current[key]["allowed"] != task["target"] for key, task in planned.items()):
            raise RuntimeError("candidate affinity changed")

    def _verify_auxiliary_threads(self, planned, current, census):
        """Allow thread churn only inside the same already attributed auxiliaries.

        No new process, owner thread, expanded mask or ambiguous restoration
        mask is admitted. This observes the two boundaries, not transient
        threads that both start and exit in between.
        """
        owner_pid = census['owner_pid']
        process_key = lambda task: (task["pid"], task["process_start_ticks"])
        mains_before = {key for key, task in planned.items() if task["pid"] == task["tid"]}
        mains_now = {key for key, task in current.items() if task["pid"] == task["tid"]}
        new_processes = {}
        if mains_before != mains_now:
            worker = self.receipt.get('recovery_thread')
            if worker is None:raise RuntimeError('candidate process census changed')
            retired_processes = {(row['pid'],row['start_ticks']) for row in census.get('retired_processes',[])
                                 if type(row.get('exit_code')) is int}
            if any((key[0],key[1]) not in retired_processes for key in mains_before-mains_now):
                raise RuntimeError('unproven retired process')
            for process in census['processes']:
                if any(key[0]==process['pid'] and key[1]==process['start_ticks'] for key in mains_before):continue
                registration=process.get('registration')
                if (registration is None or registration['pid']!=process['pid']
                        or registration['start_ticks']!=process['start_ticks']
                        or registration['role']!=process['role']
                        or process['role'] not in ('renderer','native-server','native-transport','operator-rgb-view','operator-rgb-encoder')
                        or (registration['spawner_tid'],registration['spawner_start_ticks'])!=(worker['tid'],worker['start_ticks'])
                        or registration['registered_ns'] < self.receipt['started_ns']):
                    raise RuntimeError('unproven recovery process birth')
                new_processes[(process['pid'],process['start_ticks'])]=process
            if {process_key(task) for key,task in current.items() if key in mains_now-mains_before}!=new_processes.keys():
                raise RuntimeError('incomplete recovery process attribution')
        retired = [task for key, task in planned.items() if key not in current]
        if any(task["pid"] == owner_pid for task in retired):
            raise RuntimeError("owner thread census changed")
        if any(current[key]["allowed"] != task["target"]
               for key, task in planned.items() if key in current):
            raise RuntimeError("candidate affinity changed")
        additions = []
        for key, task in current.items():
            if key in planned:
                continue
            if task["pid"] == owner_pid:
                raise RuntimeError("new owner thread not admitted")
            if process_key(task) in new_processes:
                # Born under the pre-admission auxiliary worker's placement.
                # No settings on this task were written by this experiment.
                if task['allowed']!=self.receipt['recovery_thread']['target']:
                    raise RuntimeError('recovery process inherited affinity changed')
                from teleop_v2.core_scheduling import cookie
                if isinstance(self.backend,OwnedThreads) and cookie(task['tid'])!=0:
                    raise RuntimeError('recovery process inherited cookie changed')
                continue
            relatives = [row for row in planned.values() if process_key(row) == process_key(task)]
            priors = {tuple(row["allowed"]) for row in relatives}
            targets = {tuple(row["target"]) for row in relatives}
            if len(priors) != 1 or len(targets) != 1:
                raise RuntimeError("ambiguous inherited auxiliary mask")
            target = next(iter(targets))
            if tuple(task["allowed"]) != target:
                raise RuntimeError("inherited auxiliary affinity changed")
            additions.append({**task, "allowed": list(next(iter(priors))), "target": list(target)})
        # Track all verified new tasks before restoration, with their exact
        # numeric identity. No affinity writes occur during this census.
        tracked = {_key(task) for task in self.applied}
        self.applied.extend(task for task in additions if _key(task) not in tracked)
        self.receipt["inherited_auxiliary_threads"] = additions
        self.receipt["retired_auxiliary_threads"] = retired
        self.receipt['verified_recovery_processes'] = list(new_processes.values())
        self.receipt['verified_retired_processes'] = census.get('retired_processes',[])
        self.receipt["thread_churn_scope"] = "Known auxiliary processes, exact inherited masks, boundary observation only"

    def capture_end(self):
        """One boundary census before source stop; contains no scheduling writes."""
        if self.end_captured:
            return self.receipt
        self.end_captured = True
        started = time.monotonic_ns()
        if self.started and "plan" in self.receipt:
            try:
                end = self._census()
                self.receipt["end"] = end
                self._verify_census(end, end=True)
            except Exception as exception:
                self.receipt["errors"].append("end:" + type(exception).__name__ + ":" + str(exception)[:240])
        self.receipt["end_census_wall_ns"] = time.monotonic_ns() - started
        return self.receipt

    def close(self):
        if self.closed:
            return self.receipt
        self.closed = True
        self.capture_end()
        for task in reversed(self.applied):
            row = {"pid": task["pid"], "tid": task["tid"], "start_ticks": task["start_ticks"]}
            try:
                self.backend.verify(task)
                # Restore the exact original mask even if another owned
                # component changed its mask; record the mismatch above.
                current = self.backend.get_mask(task)
                self.backend.set_mask(task, set(task["allowed"]), current)
                row.update(status="restored", mask=task["allowed"])
            except (FileNotFoundError, ProcessLookupError) as exception:
                try:
                    if not self.backend.task_exited(task):
                        raise RuntimeError("unproven task disappearance")
                    row["status"] = "owned_task_exited_no_mask_remaining"
                except Exception as proof_error:
                    row.update(status="failed", error=type(proof_error).__name__ + ":" + str(proof_error)[:240])
            except Exception as exception:
                row.update(status="failed", error=type(exception).__name__ + ":" + str(exception)[:240])
            if row['status'] == 'failed':
                self.receipt["errors"].append("restore:" + row["error"])
            self.receipt["restoration"].append(row)
        self.receipt.update(closed_ns=time.monotonic_ns(), valid=self.started and not self.receipt["errors"],
                            masks_restored=all(row["status"] != "failed" for row in self.receipt["restoration"]))
        return self.receipt
