"""Independent adversarial checks of evidence and worker contract boundaries."""
from pathlib import Path
import json
import os
import signal
import sys
import threading
import time

import pytest

from teleop_v2.diagnostics import TraceSink
from teleop_v2.evidence import Trial, verify_trial
from teleop_v2.workers import Job, LatestWorker


def _trial(tmp_path):
    return Trial(tmp_path, "review-trial", route="isolated-test", substitutions=["fake inputs"])


@pytest.mark.parametrize("files", ([], 17, None))
def test_malformed_integrity_schema_is_result_not_uncaught_exception(tmp_path, files):
    (tmp_path / "integrity.json").write_text(json.dumps({"schema": 1, "files": files}))
    result = verify_trial(tmp_path)
    assert result["verdict"] in ("Fail", "Incomplete")


def test_unlisted_evidence_file_is_visible_to_integrity_verifier(tmp_path):
    trial = _trial(tmp_path)
    trial.seal({"verdict": "Pass"})
    (trial.path / "unlisted-required-trace.jsonl").write_text('{"event":"not-covered"}\n')
    result = verify_trial(trial.path)
    assert result["verdict"] in ("Fail", "Incomplete")


def test_sealed_trial_cannot_be_rewritten(tmp_path):
    trial = _trial(tmp_path)
    trial.seal({"verdict": "Fail", "reason": "original failure"})
    original = (trial.path / "result.json").read_bytes()
    with pytest.raises((ValueError, FileExistsError, RuntimeError)):
        trial.seal({"verdict": "Pass"})
    assert (trial.path / "result.json").read_bytes() == original


def test_repeated_run_stem_cannot_overwrite_failed_stdout(tmp_path):
    trial = _trial(tmp_path)
    trial.run([sys.executable, "-c", "print('original');raise SystemExit(2)"], stem="attempt")
    original = (trial.path / "attempt.stdout").read_bytes()
    with pytest.raises((ValueError, FileExistsError, RuntimeError)):
        trial.run([sys.executable, "-c", "print('replacement')"], stem="attempt")
    assert (trial.path / "attempt.stdout").read_bytes() == original


def test_non_json_diagnostic_is_drop_not_executor_exception(tmp_path):
    sink = TraceSink(tmp_path)
    try:
        assert sink.record({"unsupported": object()}) is False
        assert sink.drops == 1
    finally:
        sink.close()


def test_nonfinite_fault_is_drop_not_executor_exception(tmp_path):
    sink = TraceSink(tmp_path)
    try:
        assert sink.fault("nan-test", {"q": float("nan")}, epoch="1", material_identity="a") is False
        assert sink.drops == 1
    finally:
        sink.close()


def _alive(pid):
    path = Path(f"/proc/{pid}/stat")
    return path.exists() and path.read_text().split()[2] != "Z"


def test_timed_out_trial_cleans_only_its_owned_descendants(tmp_path):
    trial = _trial(tmp_path)
    child_path = tmp_path / "owned-child.pid"
    code = ("import subprocess,sys,time,pathlib;"
            "p=subprocess.Popen([sys.executable,'-c','import time;time.sleep(30)']);"
            f"pathlib.Path({str(child_path)!r}).write_text(str(p.pid));"
            "time.sleep(30)")
    child_pid = None
    try:
        result = trial.run([sys.executable, "-c", code], timeout_s=.3)
        assert result["timed_out"]
        child_pid = int(child_path.read_text())
        deadline = time.monotonic()+1
        while _alive(child_pid) and time.monotonic() < deadline:
            time.sleep(.01)
        assert not _alive(child_pid), "owned descendant survived trial timeout"
    finally:
        # Cleanup applies only to the exact PID created by this test's child.
        if child_pid is None and child_path.exists():
            child_pid = int(child_path.read_text())
        if child_pid is not None and _alive(child_pid):
            os.kill(child_pid, signal.SIGKILL)


_pickle_started = threading.Event()
_pickle_release = threading.Event()


class FeederGate:
    """Delay queue feeder before it serializes the following mutable field."""
    def __reduce__(self):
        _pickle_started.set()
        if not _pickle_release.wait(2):
            raise RuntimeError("pickle gate timeout")
        return int, (0,)


def _echo_factory():
    return lambda payload: payload["goal"]


def test_worker_rejects_unsupported_payload_or_snapshots_before_return():
    _pickle_started.clear()
    _pickle_release.clear()
    worker = LatestWorker(_echo_factory)
    try:
        assert worker.ready.wait(3)
        payload = {"gate": FeederGate(), "goal": [1., 2., 3.]}
        # A bounded typed worker may reject custom serialization entirely.
        accepted = worker.submit(Job("immutable", time.monotonic_ns()+5_000_000_000, payload))
        if not accepted:
            return
        assert _pickle_started.wait(1)
        payload["goal"][0] = 999.
        _pickle_release.set()
        result = None
        deadline = time.monotonic()+3
        while result is None and time.monotonic() < deadline:
            result = worker.poll()
            time.sleep(.005)
        assert result is not None
        assert result.payload == [1., 2., 3.], "queued mutable goal changed after submission"
    finally:
        _pickle_release.set()
        worker.close()


def test_ordinary_worker_payload_is_copied_before_submit_returns():
    worker = LatestWorker(_echo_factory)
    try:
        assert worker.ready.wait(3)
        payload = {"goal": [1., 2., 3.]}
        assert worker.submit(Job("plain-snapshot", time.monotonic_ns()+3_000_000_000, payload))
        payload["goal"][0] = 999.
        result = None
        deadline = time.monotonic()+2
        while result is None and time.monotonic() < deadline:
            result = worker.poll()
            time.sleep(.005)
        assert result is not None and result.payload == [1., 2., 3.]
    finally:
        worker.close()


def _failed_factory():
    raise RuntimeError("deliberate factory failure")


def test_worker_factory_failure_is_observable_without_waiting_forever():
    worker = LatestWorker(_failed_factory)
    try:
        assert worker.ready.wait(3)
        assert worker.health.value == -1
        assert b"deliberate factory failure" in worker.initialization_error.value
    finally:
        outcome = worker.close()
    assert outcome["health"] == -1


def test_worker_output_replacement_is_counted():
    worker = LatestWorker(_echo_factory)
    try:
        assert worker.ready.wait(3)
        for index in range(5):
            assert worker.submit(Job(str(index), time.monotonic_ns()+3_000_000_000, {"goal": [index]}))
            time.sleep(.03)
        assert worker.output_drops.value > 0
    finally:
        worker.close()


def test_close_acknowledges_every_accepted_critical_bundle(tmp_path):
    sink = TraceSink(tmp_path)
    assert sink.fault("first", {"trip_ns": 1}, epoch="e", material_identity="a")
    assert sink.fault("second", {"trip_ns": 2}, epoch="e", material_identity="a")
    outcome = sink.close()
    assert outcome["accepted_faults"] == outcome["durable_faults"] == 2
    assert len(list((tmp_path / "incidents").glob("*-capture-*.json"))) == 2
    assert not outcome["capture_complete"]  # No post-trigger tail was produced.


def test_queued_pretrigger_events_cannot_masquerade_as_post_fault_tail(tmp_path):
    sink = TraceSink(tmp_path)
    # Worker startup makes both channels pending. Fault priority must not turn
    # these pre-trigger samples into eight post-trigger observations.
    for index in range(8):
        assert sink.record({"event_ns": index})
    assert sink.fault("after-eight", {"trip_ns": 100}, epoch="e", material_identity="a")
    outcome = sink.close()
    assert not outcome["capture_complete"]
    tails = list((tmp_path / "incidents").glob("*-tail-*.json"))
    assert len(tails) == 1
    tail = json.loads(tails[0].read_text())
    assert tail["post"] == [] and tail["missing_events"] == 8


def test_shutdown_timeout_reports_undurable_critical_evidence(tmp_path):
    sink = TraceSink(tmp_path, write_delay_s=.5)
    assert sink.fault("slow", {"trip_ns": 1}, epoch="e", material_identity="a")
    result = sink.close(timeout_s=.01)
    assert result["forced"] and not result["capture_complete"]
    assert result["accepted_faults"] > result["durable_faults"]


def test_paused_diagnostic_writer_cannot_block_record_fault_or_close(tmp_path):
    sink = TraceSink(tmp_path)
    try:
        deadline = time.monotonic()+3
        while sink.health.value == 0 and time.monotonic() < deadline:
            time.sleep(.002)
        assert sink.health.value == 1
        os.kill(sink.process.pid, signal.SIGSTOP)
        started = time.monotonic()
        for index in range(100):
            assert sink.record({"kind":"paused-writer", "index":index})
        assert sink.fault("paused-writer", {"trip":1}, epoch="e", material_identity="m")
        assert time.monotonic()-started < .1
        outcome = sink.close(timeout_s=.01)
        assert time.monotonic()-started < .5
        assert outcome["forced"] and not outcome["capture_complete"]
        assert not sink.process.is_alive()
    finally:
        if sink.process.is_alive():
            sink.process.kill()
            sink.process.join(1)
