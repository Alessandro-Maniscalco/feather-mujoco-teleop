import hashlib
import importlib
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "qualification"))
dispatch = importlib.import_module("analysis_dispatch")


def trial_fixture(tmp_path):
    trial = tmp_path / "trial"
    queue = trial / "diagnostics/analysis-queue"
    queue.mkdir(parents=True)
    capture = trial / "diagnostics/incidents/capture.json"
    capture.parent.mkdir()
    capture.write_text(json.dumps({"fault": "synthetic", "trigger": {"api_key": "synthetic-secret", "value": 11}}))
    source_name = dispatch.SOURCE_FILES[0]
    source = trial / "source" / source_name
    source.parent.mkdir(parents=True)
    source.write_text("# synthetic matching source\n")
    (trial / "manifest.json").write_text(json.dumps({"files": {source_name: dispatch.sha(source.read_bytes())},
                                                  "source_sha256": "d" * 64}))
    task = {"id": "a" * 32, "evidence": "incidents/capture.json", "sha256": dispatch.sha(capture.read_bytes()),
            "review_status": "Needs review", "runtime_mutation_allowed": False}
    (queue / (task["id"] + ".json")).write_text(json.dumps(task))
    return trial, task


def fake_model(monkeypatch, *, mutate=None):
    calls = []

    def make_command(attempt, bundle, identity, **kwargs):
        (attempt / "host-source-hashes.json").write_text("{}")
        (attempt / "configuration-hashes.json").write_text("{}")
        data = (bundle / "capture.json").read_bytes()
        report = {"schema": 1, **{key: identity[key] for key in ("incident_id", "capture_sha256", "bundle_sha256")},
                  "review_status": "Needs review", "runtime_mutation_allowed": False,
                  "conclusion": "cause_unknown", "facts": [{"statement": "A synthetic fault is present.",
                  "evidence": [{"file": "capture.json", "start_line": 1, "end_line": len(data.splitlines()),
                                "sha256": dispatch.sha(data)}]}], "timeline": [], "hypotheses": [],
                  "missing_evidence": ["Runtime timing trace"], "suggested_reproductions": [], "proposed_changes": []}
        if mutate:
            mutate(report)
        (attempt / "unvalidated-report.json").write_text(json.dumps(report))
        calls.append(attempt)
        return []

    monkeypatch.setattr(dispatch, "make_command", make_command)
    monkeypatch.setattr(dispatch, "collect", lambda *args: {"exit_code": 0, "termination": None})
    return calls


def test_snapshot_redacts_values_and_requires_matching_source(tmp_path):
    trial, task = trial_fixture(tmp_path)
    identity, files = dispatch.prepare_bundle(trial, task["id"] + ".json", tmp_path / "bundle")
    assert b"synthetic-secret" not in files["capture.json"]
    assert identity["capture_sha256"] == task["sha256"]
    assert len(identity["missing_evidence"]) == len(dispatch.SOURCE_FILES)
    source = trial / "source" / dispatch.SOURCE_FILES[0]
    source.write_text("changed source\n")
    with pytest.raises(ValueError, match="source hash"):
        dispatch.prepare_bundle(trial, task["id"] + ".json", tmp_path / "corrupt-bundle")


def test_queue_dispatch_persists_report_without_mutating_originals(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    before = {str(p.relative_to(trial)): p.read_bytes() for p in trial.rglob("*") if p.is_file()}
    calls = fake_model(monkeypatch)
    output = tmp_path / "analysis"
    states = dispatch.dispatch_once(trial, output)
    assert states[0]["status"] == "completed"
    assert states[0]["review_status"] == "Needs review"
    assert states[0]["runtime_mutation_allowed"] is False
    assert dispatch.dispatch_once(trial, output) == []
    assert len(calls) == 1
    assert before == {str(p.relative_to(trial)): p.read_bytes() for p in trial.rglob("*") if p.is_file()}
    (output / states[0]["report"]).write_text("corrupt")
    with pytest.raises(ValueError, match="report integrity"):
        dispatch.dispatch_once(trial, output)


def test_malicious_report_retries_are_bounded_and_never_reviewed(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    calls = fake_model(monkeypatch, mutate=lambda report: report.update(review_status="Reviewed"))
    output = tmp_path / "analysis"
    for attempt in (1, 2):
        state = dispatch.dispatch_once(trial, output)[0]
        assert state["status"] == "failed" and state["attempts"] == attempt
        assert state["review_status"] == "Needs review"
    assert dispatch.dispatch_once(trial, output) == []
    assert len(calls) == 2
    assert len(list(output.glob("*/attempt-*/attempt-result.json"))) == 2
    assert not list(output.glob("*/attempt-*/validated-report.json"))


def test_restart_after_analyzing_state_uses_new_attempt(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    output = tmp_path / "analysis"
    job = output / (task["id"] + "-" + task["sha256"])
    (job / "attempt-1").mkdir(parents=True)
    state = {"incident_id": task["id"], "capture_sha256": task["sha256"], "attempts": 1,
             "status": "analyzing", "review_status": "Needs review", "runtime_mutation_allowed": False}
    dispatch.write_json(job / "state.json", state)
    # A previous interrupted atomic write cannot block the next owned write.
    (job / "state.json.pending").write_text("partial")
    calls = fake_model(monkeypatch)
    assert dispatch.dispatch_once(trial, output)[0]["attempts"] == 2
    assert calls[0].name == "attempt-2"
    assert (job / "attempt-1").exists()


def test_source_symlink_rejected_before_model_or_copy(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    source = trial / "source" / dispatch.SOURCE_FILES[0]
    outside = tmp_path / "outside"
    outside.write_bytes(source.read_bytes())
    source.unlink()
    source.symlink_to(outside)
    calls = fake_model(monkeypatch)
    state = dispatch.dispatch_once(trial, tmp_path / "analysis")[0]
    assert state["status"] == "failed"
    assert calls == []


def test_corrupt_capture_never_reaches_model(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    (trial / "diagnostics/incidents/capture.json").write_text("{}")
    calls = fake_model(monkeypatch)
    result = dispatch.dispatch_once(trial, tmp_path / "analysis")
    assert result[0]["status"] == "failed"
    assert "capture hash" in result[0]["failure"]
    assert calls == []


def test_automatic_watch_waits_for_durable_tail_then_dispatches(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    calls = fake_model(monkeypatch)
    output = tmp_path / "analysis"
    sleeps = []

    def publish_tail(delay):
        assert not calls
        sleeps.append(delay)
        tail = trial / "diagnostics/incidents/tail.json"
        tail.write_text(json.dumps({"complete": True, "post": [{"value": 12}]}))
        task.update(tail_evidence="incidents/tail.json", tail_sha256=dispatch.sha(tail.read_bytes()))
        dispatch.write_json(trial / "diagnostics/analysis-queue" / (task["id"] + ".json"), task)

    monkeypatch.setattr(dispatch.time, "sleep", publish_tail)
    receipt = dispatch.watch(trial, output, duration_s=2, max_jobs=1)
    assert receipt["status"] == "finished" and receipt["polls"] == 2
    assert receipt["jobs"][0]["status"] == "completed"
    assert len(calls) == len(sleeps) == 1
    assert (calls[0] / "bundle/tail.json").exists()
    assert receipt["review_status"] == "Needs review"


def test_watch_malformed_queue_records_failure_without_model(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    calls = fake_model(monkeypatch)
    (trial / "diagnostics/analysis-queue" / (task["id"] + ".json")).write_text("{" * 5000)
    output = tmp_path / "analysis"
    receipt = dispatch.watch(trial, output, duration_s=1)
    assert receipt["status"] == "failed" and receipt["jobs"] == [] and calls == []
    assert json.loads((output / "watch-result.json").read_text())["status"] == "failed"


def test_second_watcher_cannot_overwrite_first_watcher_receipt(tmp_path):
    trial, _ = trial_fixture(tmp_path)
    output = tmp_path / "analysis"
    output.mkdir()
    (output / "watch-result.json").write_text("original receipt")
    with (output / ".watcher.lock").open("a") as lock:
        dispatch.fcntl.flock(lock, dispatch.fcntl.LOCK_EX | dispatch.fcntl.LOCK_NB)
        with pytest.raises(BlockingIOError):
            dispatch.watch(trial, output, duration_s=1)
    assert (output / "watch-result.json").read_text() == "original receipt"


def test_recurrence_during_copy_keeps_selected_capture_and_tail(tmp_path, monkeypatch):
    trial, task = trial_fixture(tmp_path)
    tail = trial / "diagnostics/incidents/tail.json"
    tail.write_text('{"complete":true,"post":[{"value":12}]}')
    task.update(tail_evidence="incidents/tail.json", tail_sha256=dispatch.sha(tail.read_bytes()))
    task_path = trial / "diagnostics/analysis-queue" / (task["id"] + ".json")
    dispatch.write_json(task_path, task)
    calls = fake_model(monkeypatch)
    original = dispatch.prepare_bundle
    replacement = dict(task)
    capture = trial / "diagnostics/incidents/recurrence.json"
    capture.write_text('{"fault":"recurrence","trigger":{"value":99}}')
    replacement.update(evidence="incidents/recurrence.json", sha256=dispatch.sha(capture.read_bytes()))
    replacement.pop("tail_evidence")
    replacement.pop("tail_sha256")

    def replace_then_copy(*args, **kwargs):
        dispatch.write_json(task_path, replacement)
        return original(*args, **kwargs)

    monkeypatch.setattr(dispatch, "prepare_bundle", replace_then_copy)
    output = tmp_path / "analysis"
    state = dispatch.dispatch_once(trial, output, require_tail=True)[0]
    assert state["status"] == "completed" and state["capture_sha256"] == task["sha256"]
    report = json.loads((output / state["report"]).read_text())
    assert report["capture_sha256"] == task["sha256"]
    assert (calls[0] / "bundle/tail.json").exists()
    assert json.loads((calls[0] / "bundle/capture.json").read_text())["trigger"]["value"] == 11
    assert dispatch.dispatch_once(trial, output, require_tail=True) == []
    row = json.loads((output / "register.json").read_text())["incidents"][0]
    assert row["capture_sha256"] == replacement["sha256"]
    assert row["analysis_status"] == "queued" and row["review_status"] == "Needs review"


@pytest.mark.parametrize("raw", (b'{"id":1,"id":2}', b'{"value":NaN}', b'[' * 2000 + b']' * 2000))
def test_ambiguous_nonfinite_or_deep_queue_fails_before_inference(tmp_path, monkeypatch, raw):
    trial, task = trial_fixture(tmp_path)
    (trial / "diagnostics/analysis-queue" / (task["id"] + ".json")).write_bytes(raw)
    calls = fake_model(monkeypatch)
    result = dispatch.watch(trial, tmp_path / "analysis", duration_s=1)
    assert result["status"] == "failed" and not result["jobs"] and not calls


def test_invalid_manifest_shape_persists_failed_attempt(tmp_path, monkeypatch):
    trial, _ = trial_fixture(tmp_path)
    (trial / "manifest.json").write_text('{"files":[],"source_sha256":"invalid"}')
    calls = fake_model(monkeypatch)
    result = dispatch.dispatch_once(trial, tmp_path / "analysis")
    assert result[0]["status"] == "failed" and "source manifest" in result[0]["failure"]
    assert not calls


def test_watch_selects_exact_new_fault_and_preserves_startup_backlog(tmp_path, monkeypatch):
    trial, startup = trial_fixture(tmp_path)
    calls = fake_model(monkeypatch)
    tail = trial / "diagnostics/incidents/tail.json"
    tail.write_text('{"complete":true,"post":[{}]}')
    startup.update(tail_evidence="incidents/tail.json", tail_sha256=dispatch.sha(tail.read_bytes()))
    queue = trial / "diagnostics/analysis-queue"
    dispatch.write_json(queue / (startup["id"] + ".json"), startup)
    before = (queue / (startup["id"] + ".json")).read_bytes()
    selected = dict(startup, id="b" * 32, evidence="incidents/selected.json")
    selection = {"fault": "external_health", "cause": "native_route:transport"}

    def publish_selected(_):
        assert not calls
        capture = trial / "diagnostics/incidents/selected.json"
        capture.write_text(json.dumps({"fault": "external_health", "trigger": {"cause": "native_route:transport"}}))
        selected["sha256"] = dispatch.sha(capture.read_bytes())
        dispatch.write_json(queue / (selected["id"] + ".json"), selected)

    monkeypatch.setattr(dispatch.time, "sleep", publish_selected)
    output = tmp_path / "analysis"
    result = dispatch.watch(trial, output, duration_s=1, max_jobs=1, selection=selection)
    assert result["polls"] == 2 and result["selection"] == selection
    assert len(calls) == len(result["jobs"]) == 1
    assert result["jobs"][0]["incident_id"] == selected["id"]
    assert result["jobs"][0]["capture_sha256"] == selected["sha256"]
    assert (queue / (startup["id"] + ".json")).read_bytes() == before
    assert not (output / (startup["id"] + "-" + startup["sha256"])).exists()
    rows = json.loads((output / "register.json").read_text())["incidents"]
    assert len(rows) == 2
    assert next(row for row in rows if row["incident_id"] == startup["id"])["analysis_status"] == "queued"


def test_selection_checks_capture_hash_before_skipping_or_inference(tmp_path, monkeypatch):
    trial, _ = trial_fixture(tmp_path)
    (trial / "diagnostics/incidents/capture.json").write_text('{"fault":"other"}')
    calls = fake_model(monkeypatch)
    with pytest.raises(ValueError, match="capture hash"):
        dispatch.dispatch_once(trial, tmp_path / "analysis", selection={"fault": "external_health"})
    assert not calls


@pytest.mark.parametrize("selection", ({}, {"cause": "x"}, {"fault": "x", "unknown": "y"},
                                       {"fault": ""}, {"fault": "x" * 257}, {"fault": 1}))
def test_dispatch_scope_is_bounded_trusted_input(tmp_path, selection):
    with pytest.raises(ValueError, match="selection bounds"):
        dispatch.dispatch_once(tmp_path / "trial", tmp_path / "analysis", selection=selection)
    assert not (tmp_path / "analysis").exists()


def test_empty_watch_cannot_report_successful_analysis_cli_exit(tmp_path, monkeypatch):
    trial, _ = trial_fixture(tmp_path)
    monkeypatch.setattr(dispatch, "ROOT", tmp_path)
    monkeypatch.setattr(sys, "argv", ["analysis_dispatch.py", "--trial", str(trial),
        "--output", str(tmp_path / "analysis"), "--watch-seconds", "0.01", "--fault-kind", "absent"])
    assert dispatch.main() == 1


def test_watch_can_start_before_runtime_creates_queue(tmp_path, monkeypatch):
    trial = tmp_path / "trial"
    calls = fake_model(monkeypatch)
    published = []
    def publish_queue(_):
        created, task = trial_fixture(tmp_path)
        assert created == trial and not calls
        tail = trial / "diagnostics/incidents/tail.json"
        tail.write_text('{"complete":true,"post":[{}]}')
        task.update(tail_evidence="incidents/tail.json", tail_sha256=dispatch.sha(tail.read_bytes()))
        dispatch.write_json(trial / "diagnostics/analysis-queue" / (task["id"] + ".json"), task)
        published.append(task)
    monkeypatch.setattr(dispatch.time, "sleep", publish_queue)
    result = dispatch.watch(trial, tmp_path / "analysis", duration_s=1, max_jobs=1)
    assert result["status"] == "finished" and len(result["jobs"]) == 1
    assert len(published) == len(calls) == 1
    assert result["polls"] == 2


@pytest.mark.parametrize("kind", ("file", "symlink"))
def test_watch_rejects_non_directory_queue_before_dispatch(tmp_path, monkeypatch, kind):
    trial = tmp_path / "trial"
    queue = trial / "diagnostics/analysis-queue"
    queue.parent.mkdir(parents=True)
    if kind == "file":
        queue.write_text("not a queue")
    else:
        outside = tmp_path / "outside"
        outside.mkdir()
        queue.symlink_to(outside, target_is_directory=True)
    calls = fake_model(monkeypatch)
    result = dispatch.watch(trial, tmp_path / "analysis", duration_s=1)
    assert result["status"] == "failed" and "real directory" in result["failure"]
    assert not result["queue_ready"] and not calls


def test_watch_fails_if_an_admitted_queue_disappears(tmp_path, monkeypatch):
    trial, _ = trial_fixture(tmp_path)
    queue = trial / "diagnostics/analysis-queue"
    calls = fake_model(monkeypatch)
    def remove_queue(_):
        queue.rename(queue.with_name("removed-queue"))
    monkeypatch.setattr(dispatch.time, "sleep", remove_queue)
    result = dispatch.watch(trial, tmp_path / "analysis", duration_s=1)
    assert result["status"] == "failed" and "FileNotFoundError" in result["failure"]
    assert result["queue_ready"] and result["polls"] == 1 and not calls
