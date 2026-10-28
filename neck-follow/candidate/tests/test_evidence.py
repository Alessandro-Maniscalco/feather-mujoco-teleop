import json
import hashlib
from pathlib import Path

import pytest

from teleop_v2.evidence import Trial, verify_trial, source_manifest


def prepare(tmp_path):
    (tmp_path / "src").mkdir()
    (tmp_path / "src" / "control.py").write_text("source = 1\n")
    return Trial(tmp_path, "test", route="offline", substitutions=["no headset"])


def test_T29_corrupt_and_missing_evidence_cannot_pass(tmp_path):
    trial = prepare(tmp_path)
    trial.seal({"verdict": "Pass", "behavior": "Pass", "usability": "Incomplete"})
    assert verify_trial(trial.path)["verdict"] == "Pass"
    (trial.path / "result.json").write_text('{"verdict":"Pass"}')
    assert "corrupt:result.json" in verify_trial(trial.path)["errors"]
    (trial.path / "manifest.json").unlink()
    assert "missing:manifest.json" in verify_trial(trial.path)["errors"]


def test_T23_dirty_source_during_trial_is_incomplete(tmp_path):
    trial = prepare(tmp_path)
    (tmp_path / "src" / "control.py").write_text("source = 2\n")
    assert trial.seal({"verdict": "Pass"})["verdict"] == "Incomplete"
    with pytest.raises(FileExistsError):
        Trial(tmp_path, "test", route="offline", substitutions=[])


def test_T29_unindexed_required_record_and_path_escape_rejected(tmp_path):
    trial = prepare(tmp_path)
    trial.seal({"verdict": "Fail"})
    index = json.loads((trial.path / "integrity.json").read_text())
    del index["files"]["manifest.json"]
    index["files"]["../../outside"] = "fake"
    (trial.path / "integrity.json").write_text(json.dumps(index))
    errors = verify_trial(trial.path)["errors"]
    assert "missing_required:manifest.json" in errors
    assert "invalid_path:../../outside" in errors


def test_native_runtime_artifact_mutation_is_not_an_exact_trial(tmp_path):
    build = tmp_path / "qualification" / "build"
    build.mkdir(parents=True)
    library = build / "candidate.so"
    library.write_bytes(b"original compiled bytes")
    trial = Trial(tmp_path, "native-change", route="fixture", substitutions=[])
    assert trial.manifest["runtime_artifacts"]["qualification/build/candidate.so"]
    library.write_bytes(b"replaced compiled bytes")
    result = trial.seal({"verdict":"Pass"})
    assert not result["source_changed_during_trial"]
    assert result["runtime_artifacts_changed_during_trial"]
    assert result["verdict"] == "Incomplete"
    assert result["reason"] == "runtime_artifacts_changed_during_trial"


@pytest.mark.parametrize("relative,executable", [
    ("qualification/consumed_helper.py", False),
    ("qualification/fixtures/original-state.json", False),
    ("qualification/build/provider-catalog.json", False),
    ("qualification/build/analysis_sandbox", True),
])
def test_consumed_qualification_dependencies_are_pinned(tmp_path, relative, executable):
    dependency = tmp_path / relative
    dependency.parent.mkdir(parents=True)
    dependency.write_bytes(b"original")
    if executable:
        dependency.chmod(0o700)
    trial = Trial(tmp_path, "dependency-change", route="fixture", substitutions=[])
    dependency.write_bytes(b"changed")
    result = trial.seal({"verdict": "Pass"})
    assert result["verdict"] == "Incomplete"
    assert result["runtime_artifacts_changed_during_trial"] is executable
    assert result["source_changed_during_trial"] is not executable


def catalog(tmp_path, name="evidence/sealed/used.py"):
    source = tmp_path / name
    source.parent.mkdir(parents=True, exist_ok=True)
    source.write_bytes(b"original")
    qualification = tmp_path / "qualification"
    qualification.mkdir(exist_ok=True)
    index = qualification / "test-inputs.json"
    index.write_text(json.dumps({name: hashlib.sha256(source.read_bytes()).hexdigest()}))
    return source, index


@pytest.mark.parametrize("remove", [False, True])
def test_exact_declared_baseline_input_change_cannot_pass(tmp_path, remove):
    source, index = catalog(tmp_path)
    trial = Trial(tmp_path, "baseline-change", route="fixture", substitutions=[])
    if remove:
        source.unlink()
    else:
        source.write_bytes(b"replaced baseline")
    assert trial.seal({"verdict": "Pass"})["verdict"] == "Incomplete"
    with pytest.raises(ValueError, match="declared_test_input_mismatch"):
        Trial(tmp_path, "bad-start", route="fixture", substitutions=[])


def test_trial_outputs_and_bytecode_are_not_recursive_dependencies(tmp_path):
    source, _ = catalog(tmp_path)
    initial = source_manifest(tmp_path)
    for name in ("qualification/evidence/new-run/result.json", "evidence/new-run/config.json",
                 "qualification/__pycache__/helper.pyc"):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("not a declared dependency")
    assert source_manifest(tmp_path)["source_sha256"] == initial["source_sha256"]


def test_preview_source_and_lock_are_pinned_but_local_keys_and_installed_packages_are_not_copied(tmp_path):
    public = tmp_path / 'operator/preview/public/main.js'
    public.parent.mkdir(parents=True)
    public.write_text('preview source')
    lock = public.parent.parent / 'package-lock.json'
    lock.write_text('pinned package metadata')
    before = source_manifest(tmp_path)
    for name in ('operator/preview/.local/tls-key.pem', 'operator/preview/node_modules/example/index.js',
                 'operator/preview/private.key', 'operator/preview/certificate.pem'):
        target=tmp_path/name;target.parent.mkdir(parents=True,exist_ok=True)
        target.write_text('local test-only value, not exportable source')
    after = source_manifest(tmp_path)
    assert after['files']==before['files']
    assert set(after['files'])=={'operator/preview/public/main.js','operator/preview/package-lock.json'}
    public.write_text('changed preview source')
    assert source_manifest(tmp_path)['source_sha256']!=before['source_sha256']


@pytest.mark.parametrize("name", ["../outside", "/outside", "src/private", "evidence/../outside"])
def test_declared_input_cannot_expand_snapshot_scope(tmp_path, name):
    _, index = catalog(tmp_path)
    index.write_text(json.dumps({name: "a" * 64}))
    with pytest.raises(ValueError, match="invalid_test_input_path_or_hash"):
        source_manifest(tmp_path)


def test_declared_input_never_follows_a_symlink(tmp_path):
    source, _ = catalog(tmp_path)
    target = tmp_path / "unrelated"
    source.rename(target)
    source.symlink_to(target)
    with pytest.raises(ValueError, match="symlink_test_input"):
        source_manifest(tmp_path)
