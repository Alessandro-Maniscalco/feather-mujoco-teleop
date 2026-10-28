import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "qualification"))
import analysis_dispatch as dispatch
import analysis_register as register
from test_analysis_dispatch import trial_fixture, fake_model


def test_analysis_completion_never_marks_reviewed(tmp_path, monkeypatch):
    trial, _ = trial_fixture(tmp_path)
    fake_model(monkeypatch)
    output = tmp_path / "analysis"
    dispatch.dispatch_once(trial, output)
    row = register.render_register(trial, output)[0]
    assert row["analysis_status"] == "completed"
    assert row["review_status"] == "Needs review" and row["reviewer"] is None
    assert row["fix_outcome"] == "unresolved"
    assert not (output / "human-reviews").exists()


def test_named_human_review_history_and_recurrence_are_separate(tmp_path):
    trial, task = trial_fixture(tmp_path)
    output = tmp_path / "analysis"
    args = dict(incident_id=task["id"], capture_sha256=task["sha256"], reviewer="Test reviewer",
                note="Synthetic human review fixture", fix_outcome="unresolved")
    register.record_human_review(trial, output, **args)
    row = register.render_register(trial, output)[0]
    assert row["review_status"] == "Reviewed" and row["fix_outcome"] == "unresolved"
    assert row["analysis_status"] == "queued" and not row["runtime_mutation_allowed"]
    capture = trial / "diagnostics/incidents/capture.json"
    capture.write_text('{"fault":"recurrence","value":2}')
    task["sha256"] = dispatch.sha(capture.read_bytes())
    dispatch.write_json(trial / "diagnostics/analysis-queue" / (task["id"] + ".json"), task)
    row = register.render_register(trial, output)[0]
    assert row["review_status"] == "Needs review" and row["review_history_entries"] == 1
    with pytest.raises(ValueError, match="capture changed"):
        register.record_human_review(trial, output, **args)
    args.update(capture_sha256=task["sha256"], review_status="Needs review")
    register.record_human_review(trial, output, **args)
    assert len(register._history(output)[0]) == 2


def test_interrupted_register_render_recovers_from_durable_reviews(tmp_path):
    trial, task = trial_fixture(tmp_path)
    output = tmp_path / "analysis"
    register.record_human_review(trial, output, incident_id=task["id"], capture_sha256=task["sha256"],
        reviewer="Test reviewer", note="Synthetic fixture", fix_outcome="tested only")
    (output / "FAULTS.md.pending").write_text("interrupted")
    (output / "register.json").write_text("interrupted")
    rows = register.render_register(trial, output)
    assert rows[0]["review_status"] == "Reviewed"
    assert json.loads((output / "register.json").read_text())["incidents"] == rows
    assert "interrupted" not in (output / "FAULTS.md").read_text()


def test_modified_review_chain_fails_closed(tmp_path):
    trial, task = trial_fixture(tmp_path)
    output = tmp_path / "analysis"
    args = dict(incident_id=task["id"], capture_sha256=task["sha256"], reviewer="Test reviewer",
                note="Synthetic fixture", fix_outcome="unresolved")
    register.record_human_review(trial, output, **args)
    register.record_human_review(trial, output, **args)
    first = output / "human-reviews/0001.json"
    first.write_text(first.read_text().replace("Synthetic fixture", "Altered fixture"))
    with pytest.raises(ValueError, match="review chain"):
        register.render_register(trial, output)
