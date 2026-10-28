"""Placement boundaries without touching unrelated processes or host settings."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from qualification_affinity import QualificationAffinity, OwnedThreads, cpu_list, make_plan
from teleop_v2.lifetime import service_command


def test_inherited_census_restarts_after_attributed_thread_exit_before_any_write():
    from qualification_affinity import AuxiliaryCensusRace, INHERITED_THREADS_MODE
    backend = FakeThreads()
    census = backend.census
    calls = 0
    def racing_census():
        nonlocal calls
        calls += 1
        if calls <= 2:
            assert not backend.calls
            raise AuxiliaryCensusRace("auxiliary thread exited:20:21")
        return census()
    backend.census = racing_census
    placement = QualificationAffinity(INHERITED_THREADS_MODE, backend=backend)
    placement.apply(disarmed=True)
    receipt = placement.close()
    assert receipt['valid'] and receipt['masks_restored']
    assert len(receipt['census_retries']) == 2


@pytest.mark.parametrize('mode', ['natural', 'split-owner-core', 'split-owner-core-inherited-threads'])
@pytest.mark.parametrize('error', [FileNotFoundError, ProcessLookupError, RuntimeError])
def test_unclassified_census_failure_never_retries_or_writes(mode, error):
    backend = FakeThreads()
    calls = 0
    def failed_census():
        nonlocal calls
        calls += 1
        raise error('unproven process/owner loss or identity change')
    backend.census = failed_census
    placement = QualificationAffinity(mode, backend=backend)
    with pytest.raises(error):
        placement.apply(disarmed=True)
    assert calls == 1 and not backend.calls and not placement.close()['valid']


def test_census_churn_is_bounded_and_old_strict_mode_still_rejects_it():
    from qualification_affinity import AuxiliaryCensusRace, INHERITED_THREADS_MODE, MAX_CENSUS_ATTEMPTS
    for mode, expected in [('split-owner-core', 1), (INHERITED_THREADS_MODE, MAX_CENSUS_ATTEMPTS)]:
        backend = FakeThreads()
        calls = 0
        def racing_census():
            nonlocal calls
            calls += 1
            raise AuxiliaryCensusRace('auxiliary thread exited:20:21')
        backend.census = racing_census
        placement = QualificationAffinity(mode, backend=backend)
        with pytest.raises(AuxiliaryCensusRace):
            placement.apply(disarmed=True)
        assert calls == expected and not backend.calls and not placement.close()['valid']


class FakeThreads:
    def __init__(self):
        self.tasks = [dict(pid=10, process_start_ticks=100, tid=10, start_ticks=100, role="owner", allowed=[0,1,2,3]),
                      dict(pid=10, process_start_ticks=100, tid=11, start_ticks=101, role="owner", allowed=[0,1,2,3]),
                      dict(pid=20, process_start_ticks=200, tid=20, start_ticks=200, role="child", allowed=[1,2,3])]
        self.calls = []
        self.fail_after_write = False

    def census(self):
        return dict(owner_pid=10, cgroup="/test-owned", tasks=copy.deepcopy(self.tasks), processes=[])

    def topology(self, cpus):
        return {cpu: dict(package=0, core=cpu % 2, siblings=[cpu % 2, cpu % 2 + 2]) for cpu in cpus}

    def verify(self, task):
        found = next((t for t in self.tasks if t["tid"] == task["tid"]), None)
        if found is None:
            raise ProcessLookupError("owned task exited")
        if any(found[k] != task[k] for k in ("pid", "process_start_ticks", "start_ticks")):
            raise RuntimeError("identity changed")

    def task_exited(self, task):
        if not any(row['tid'] == task['tid'] for row in self.tasks):
            return True  # Fake backend supplies a confirmed terminal identity.
        self.verify(task)
        return False

    def get_mask(self, task):
        self.verify(task)
        return next(t["allowed"] for t in self.tasks if t["tid"] == task["tid"])

    def set_mask(self, task, mask, expected):
        self.verify(task)
        found = next(t for t in self.tasks if t["tid"] == task["tid"])
        assert found["allowed"] == list(expected)
        found["allowed"] = sorted(mask)
        self.calls.append((task["tid"], sorted(mask)))
        if self.fail_after_write:
            self.fail_after_write = False
            raise RuntimeError("failed verification after successful write")


def test_natural_control_does_not_write_any_mask():
    backend = FakeThreads()
    affinity = QualificationAffinity("natural", backend=backend)
    affinity.apply(disarmed=True)
    affinity.capture_end()
    receipt = affinity.close()
    assert receipt["valid"] and receipt["masks_restored"] and not backend.calls


def test_split_owner_core_excludes_sibling_and_never_expands_auxiliary_masks():
    backend = FakeThreads()
    original = backend.census()
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    affinity.apply(disarmed=True)
    assert backend.calls == [(11,[1,3]), (20,[1,3]), (10,[0])]
    assert affinity.receipt["plan"]["reserved_smt_cpus"] == [0,2]
    receipt = affinity.close()
    assert receipt["valid"] and receipt["masks_restored"]
    assert backend.census() == original
    assert affinity.close() is receipt


@pytest.mark.parametrize("disarmed", [False, None, 1])
def test_armed_or_unproven_state_never_changes_masks(disarmed):
    backend = FakeThreads()
    with pytest.raises(RuntimeError, match="disarmed"):
        QualificationAffinity("split-owner-core", backend=backend).apply(disarmed=disarmed)
    assert not backend.calls


@pytest.mark.parametrize("cpu", [True, -1, 2.0, "2"])
def test_invalid_cpu_identity_rejected(cpu):
    backend = FakeThreads()
    with pytest.raises(ValueError):
        make_plan(backend.census(), backend.topology({0,1,2,3}), "split-owner-core", cpu)
    assert not backend.calls


def test_auxiliary_with_only_reserved_core_fails_before_any_write():
    backend = FakeThreads()
    backend.tasks[-1]["allowed"] = [0,2]
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    with pytest.raises(RuntimeError, match="no permitted auxiliary CPU"):
        affinity.apply(disarmed=True)
    assert not backend.calls and not affinity.close()["valid"]


def test_successful_write_followed_by_failure_is_rolled_back():
    backend = FakeThreads()
    original = backend.census()
    backend.fail_after_write = True
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    with pytest.raises(RuntimeError, match="after successful write"):
        affinity.apply(disarmed=True)
    assert backend.census() == original
    assert affinity.close()["masks_restored"] and not affinity.close()["valid"]


def test_new_thread_invalidates_comparison_without_touching_unknown_mask():
    backend = FakeThreads()
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    affinity.apply(disarmed=True)
    unknown = dict(backend.tasks[-1], tid=21, start_ticks=201)
    backend.tasks.append(unknown)
    receipt = affinity.close()
    assert not receipt["valid"] and receipt["masks_restored"]
    assert all(tid != 21 for tid, _ in backend.calls)


def test_explicit_inherited_mode_restores_attributed_new_auxiliary_thread():
    from qualification_affinity import INHERITED_THREADS_MODE
    backend = FakeThreads()
    affinity = QualificationAffinity(INHERITED_THREADS_MODE, backend=backend)
    affinity.apply(disarmed=True)
    backend.tasks.append(dict(backend.tasks[-1], tid=21, start_ticks=201))
    receipt = affinity.close()
    assert receipt['valid'] and receipt['masks_restored']
    assert len(receipt['inherited_auxiliary_threads']) == 1
    assert backend.tasks[-1]['allowed'] == [1, 2, 3]


@pytest.mark.parametrize('change', ['owner_thread', 'expanded_mask', 'new_process', 'reused_main'])
def test_inherited_mode_rejects_unproven_thread_or_process_placement(change):
    from qualification_affinity import INHERITED_THREADS_MODE
    backend = FakeThreads()
    affinity = QualificationAffinity(INHERITED_THREADS_MODE, backend=backend)
    affinity.apply(disarmed=True)
    extra = dict(backend.tasks[-1], tid=21, start_ticks=201)
    if change == 'owner_thread':
        extra = dict(backend.tasks[0], tid=12, start_ticks=102)
    elif change == 'expanded_mask':
        extra['allowed'] = [0, 1, 2, 3]
    elif change == 'new_process':
        extra.update(pid=30, tid=30, process_start_ticks=300, start_ticks=300)
    else:
        backend.tasks[-1]['process_start_ticks'] += 1
    backend.tasks.append(extra)
    receipt = affinity.close()
    assert not receipt['valid']
    assert all(tid != extra['tid'] for tid, _ in backend.calls)


def test_inherited_mode_observes_retired_auxiliary_thread_without_new_process():
    from qualification_affinity import INHERITED_THREADS_MODE
    backend = FakeThreads()
    backend.tasks.append(dict(backend.tasks[-1], tid=21, start_ticks=201))
    affinity = QualificationAffinity(INHERITED_THREADS_MODE, backend=backend)
    affinity.apply(disarmed=True)
    backend.tasks.pop()
    receipt = affinity.close()
    assert receipt['valid'] and receipt['masks_restored']
    assert len(receipt['retired_auxiliary_threads']) == 1


def test_inherited_mode_rejects_ambiguous_original_auxiliary_masks():
    from qualification_affinity import INHERITED_THREADS_MODE
    backend = FakeThreads()
    backend.tasks.append(dict(backend.tasks[-1], tid=21, start_ticks=201, allowed=[0, 1, 3]))
    affinity = QualificationAffinity(INHERITED_THREADS_MODE, backend=backend)
    affinity.apply(disarmed=True)
    backend.tasks.append(dict(backend.tasks[-1], tid=22, start_ticks=202))
    receipt = affinity.close()
    assert not receipt['valid']
    assert all(tid != 22 for tid, _ in backend.calls)


def test_reused_numeric_tid_is_not_restored():
    backend = FakeThreads()
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    affinity.apply(disarmed=True)
    affinity.capture_end()
    backend.tasks[-1]["start_ticks"] += 1
    calls_before = len(backend.calls)
    receipt = affinity.close()
    assert not receipt["valid"] and not receipt["masks_restored"]
    assert all(tid != 20 for tid, _ in backend.calls[calls_before:])


def test_owned_exit_after_end_census_has_no_live_mask_to_restore():
    backend = FakeThreads()
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    affinity.apply(disarmed=True)
    affinity.capture_end()
    backend.tasks.pop()
    receipt = affinity.close()
    assert receipt["valid"] and receipt["masks_restored"]
    assert next(row for row in receipt["restoration"] if row["tid"] == 20)["status"] == "owned_task_exited_no_mask_remaining"


def test_mask_changed_during_window_is_failure_but_original_is_restored():
    backend = FakeThreads()
    original = backend.census()
    affinity = QualificationAffinity("split-owner-core", backend=backend)
    affinity.apply(disarmed=True)
    backend.tasks[-1]["allowed"] = [1]
    receipt = affinity.close()
    assert not receipt["valid"] and receipt["masks_restored"]
    assert backend.census() == original


def test_unmanaged_owner_is_rejected_without_affinity_syscall(monkeypatch):
    monkeypatch.delenv("TELEOP_V2_LIFETIME_TOKEN", raising=False)
    called = []
    monkeypatch.setattr(os, "sched_setaffinity", lambda *args: called.append(args))
    with pytest.raises(RuntimeError, match="managed owner"):
        OwnedThreads()
    assert not called


@pytest.mark.parametrize("value", ["", "1--2", "3-1", "4096", "x", "0,1;"])
def test_bad_cpu_topology_list_is_rejected(value):
    with pytest.raises(ValueError):
        cpu_list(value)


@pytest.mark.parametrize("mode,registered", [("natural", True), ("split-owner-core", True), ("split-owner-core", False)])
def test_real_owned_threads_exact_masks_restore_and_outside_parent_unchanged(tmp_path, mode, registered):
    outside = set(os.sched_getaffinity(0))
    script = tmp_path / "placement.py"
    script.write_text('''
import json,os,subprocess,sys,threading
from pathlib import Path
sys.path.insert(0,sys.argv[3])
from teleop_v2.lifetime import ensure_owned_scope,register_owned_child
from qualification_affinity import QualificationAffinity
scope=ensure_owned_scope()
stop=threading.Event();ready=threading.Event()
def auxiliary():ready.set();stop.wait(10)
thread=threading.Thread(target=auxiliary);thread.start();ready.wait(2)
child=subprocess.Popen([sys.executable,'-u','-c','import time;print("ready",flush=True);time.sleep(10)'],stdout=subprocess.PIPE)
registered=sys.argv[4]=='registered'
if registered:register_owned_child(child,'affinity-fixture')
assert child.stdout.readline()==b'ready\\n'
experiment=QualificationAffinity(sys.argv[2])
original=set(os.sched_getaffinity(0));child_original=set(os.sched_getaffinity(child.pid))
try:
    if registered:
        experiment.apply(disarmed=True)
        experiment.capture_end()
    else:
        try:experiment.apply(disarmed=True)
        except RuntimeError as error:assert str(error)=='unattributed candidate process'
        else:raise AssertionError('unregistered process admitted')
finally:
    receipt=experiment.close()
    assert set(os.sched_getaffinity(0))==original
    assert set(os.sched_getaffinity(child.pid))==child_original
    stop.set();thread.join(2)
    child.terminate();child.wait(2);child.stdout.close()
Path(sys.argv[1],'placement.json').write_text(json.dumps(receipt))
assert receipt['valid']==registered and receipt['masks_restored'],receipt['errors']
''')
    command = service_command([sys.executable, str(script), str(tmp_path), mode, str(ROOT / "tools"), "registered" if registered else "unregistered"], tmp_path, max_runtime_s=15)
    invoker = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    identity = json.loads((tmp_path / "service-command.json").read_text())
    try:
        stdout, stderr = invoker.communicate(timeout=10)
        assert invoker.returncode == 0, (stdout.decode(), stderr.decode(), (tmp_path / "owner.stderr").read_text() if (tmp_path / "owner.stderr").exists() else "")
        receipt = json.loads((tmp_path / "placement.json").read_text())
        assert receipt["valid"] == registered and receipt["masks_restored"]
        if registered:
            assert len(receipt["before"]["tasks"]) >= 3
        else:
            assert "before" not in receipt and not receipt["operations"]
        assert all(row["status"] == "restored" for row in receipt["restoration"])
        assert (bool(receipt["operations"])) == (mode == "split-owner-core" and registered)
        assert set(os.sched_getaffinity(0)) == outside
        assert json.loads((tmp_path / "manager-cleanup.json").read_text())["shared_cleanup_complete"]
    finally:
        if invoker.poll() is None:
            subprocess.run(["systemctl", "--user", "stop", identity["unit"]], capture_output=True, timeout=5)
            invoker.communicate(timeout=3)

@pytest.mark.parametrize('mutation',[None,'spawner','role','time','mask','missing_retirement','missing_registration'])
def test_declared_recovery_worker_admits_only_exact_owned_process_births(mutation):
    backend=FakeThreads()
    affinity=QualificationAffinity('split-owner-core-inherited-threads',backend=backend,recovery_thread_id=11)
    affinity.apply(disarmed=True)
    backend.tasks=[task for task in backend.tasks if task['pid']!=20]
    new=dict(pid=30,process_start_ticks=300,tid=30,start_ticks=300,role='renderer',allowed=[1,3])
    backend.tasks.append(new)
    registration=dict(pid=30,start_ticks=300,role='renderer',spawner_tid=11,spawner_start_ticks=101,
                      registered_ns=affinity.receipt['started_ns']+1)
    process=dict(pid=30,start_ticks=300,role='renderer',registration=registration)
    retired=[dict(pid=20,start_ticks=200,exit_code=-9)]
    if mutation=='spawner':registration['spawner_start_ticks']+=1
    if mutation=='role':process['role']=registration['role']='unknown'
    if mutation=='time':registration['registered_ns']=0
    if mutation=='mask':new['allowed']=[0,1,3]
    if mutation=='missing_retirement':retired=[]
    if mutation=='missing_registration':process['registration']=None
    original_census=backend.census
    def census():
        value=original_census();value.update(processes=[process],retired_processes=retired);return value
    backend.census=census
    receipt=affinity.close()
    assert receipt['valid']==(mutation is None)
    assert receipt['masks_restored'] and all(tid!=30 for tid,_ in backend.calls)
    if mutation is None:assert len(receipt['verified_recovery_processes'])==1
