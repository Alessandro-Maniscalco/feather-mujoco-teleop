"""Only exact finite declarations can select larger evidence caps."""
from pathlib import Path
from types import SimpleNamespace
import hashlib
import json
from unittest.mock import patch

import pytest
import attended
import route_endurance
import preview
from route_endurance import moving_retention, attended_diagnostic_retention

PROFILE = Path(__file__).with_name("attended-diagnostic-retention.json")


def moving_args(tmp_path):
    path = tmp_path / "moving-retention.json"
    path.write_text(json.dumps(moving_retention()))
    return SimpleNamespace(seconds=240, attended=True, record_qualification=True,
        course=tmp_path / "course.json", output=tmp_path / "out",
        qualification_retention=path,
        qualification_retention_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def diagnostic_args():
    return SimpleNamespace(seconds=240, attended=True, record_qualification=False,
        course=None, output=Path("/candidate/out"), parent_unit=None,
        qualification_retention=None, qualification_retention_sha256=None,
        attended_diagnostic_retention=PROFILE,
        attended_diagnostic_retention_sha256=hashlib.sha256(PROFILE.read_bytes()).hexdigest())


def test_exact_qualification_retention_stays_forwarded_and_finite(tmp_path):
    a = moving_args(tmp_path)
    assert attended.retention_budget(a) == moving_retention()
    for command in (
        attended.parent_command(a, Path("/candidate"), Path("/preview.py"), "parent"),
        attended.owner_arguments(a, Path("/candidate"), Path("/preview.py")),
    ):
        assert command[command.index("--qualification-retention") + 1] == str(a.qualification_retention)
        assert command[command.index("--qualification-retention-sha256") + 1] == a.qualification_retention_sha256


@pytest.mark.parametrize("field,value", [
    ("seconds", 7200), ("attended", False), ("record_qualification", False),
    ("qualification_retention_sha256", None),
])
def test_qualification_retention_rejects_undeclared_duration_or_mode(tmp_path, field, value):
    a = moving_args(tmp_path)
    setattr(a, field, value)
    with pytest.raises(ValueError):
        attended.retention_budget(a)


def test_no_qualification_selection_keeps_default_and_wrong_hash_fails(tmp_path):
    assert attended.retention_budget(SimpleNamespace()) is None
    a = moving_args(tmp_path)
    a.qualification_retention_sha256 = "a" * 64
    with pytest.raises(ValueError):
        attended.retention_budget(a)


def test_exact_attended_diagnostic_profile_is_forwarded_and_reports_cap():
    a = diagnostic_args()
    profile = attended.attended_diagnostic_retention_budget(a)
    assert profile == attended_diagnostic_retention()
    assert route_endurance.attended_diagnostic_storage_bytes(profile) == 432 * 1024**2
    assert attended.attended_diagnostic_retention_identity(a, profile) == {
        "path": str(PROFILE.resolve()),
        "sha256": a.attended_diagnostic_retention_sha256,
        "schema": profile["schema"],
        "session_seconds": 240,
        "declared_cap_bytes": 432 * 1024**2,
        "reserve_bytes": 8 * 1024**3,
        "safety_bytes": 16 * 1024**2,
    }
    for command in (
        attended.parent_command(a, Path("/candidate"), Path("/preview.py"), "parent"),
        attended.owner_arguments(a, Path("/candidate"), Path("/preview.py")),
    ):
        assert command[command.index("--attended-diagnostic-retention") + 1] == str(PROFILE.resolve())
        assert command[command.index("--attended-diagnostic-retention-sha256") + 1] == a.attended_diagnostic_retention_sha256


@pytest.mark.parametrize("field,value", [
    ("seconds", 239), ("seconds", 241), ("attended", False),
    ("record_qualification", True), ("attended_diagnostic_retention_sha256", None),
    ("attended_diagnostic_retention", None),
])
def test_attended_diagnostic_rejects_wrong_duration_mode_or_missing_pin(field, value):
    a = diagnostic_args()
    setattr(a, field, value)
    with pytest.raises(ValueError):
        attended.attended_diagnostic_retention_budget(a)


def test_attended_diagnostic_rejects_wrong_hash_changed_profile_and_mixed_profile(tmp_path):
    a = diagnostic_args()
    a.attended_diagnostic_retention_sha256 = "b" * 64
    with pytest.raises(ValueError):
        attended.attended_diagnostic_retention_budget(a)

    changed = tmp_path / "changed-retention.json"
    value = attended_diagnostic_retention()
    value["journals_quota_bytes"] //= 2
    changed.write_text(json.dumps(value))
    a = diagnostic_args()
    a.attended_diagnostic_retention = changed
    a.attended_diagnostic_retention_sha256 = hashlib.sha256(changed.read_bytes()).hexdigest()
    with pytest.raises(ValueError):
        attended.attended_diagnostic_retention_budget(a)

    a = diagnostic_args()
    a.qualification_retention = tmp_path / "qualification.json"
    a.qualification_retention_sha256 = "c" * 64
    with pytest.raises(ValueError):
        attended.attended_diagnostic_retention_budget(a)


def test_storage_preflight_requires_reserve_plus_declared_caps_and_safety(tmp_path, monkeypatch):
    cap = route_endurance.attended_diagnostic_storage_bytes(attended_diagnostic_retention())
    required = 8 * 1024**3 + cap + 16 * 1024**2
    checked=[]
    monkeypatch.setattr(route_endurance.shutil, "disk_usage",
        lambda path: checked.append(Path(path)) or SimpleNamespace(free=required))
    receipt = route_endurance.storage_preflight(tmp_path, cap)
    assert receipt["retained_additional_bytes"] == cap
    absent=tmp_path/'not-created'/'session'
    route_endurance.storage_preflight(absent,cap)
    assert checked == [tmp_path,tmp_path]
    monkeypatch.setattr(route_endurance.shutil, "disk_usage",
        lambda _: SimpleNamespace(free=required - 1))
    with pytest.raises(ValueError):
        route_endurance.storage_preflight(tmp_path, cap)


def test_attended_launch_preflights_exact_diagnostic_cap_without_launching_owner(tmp_path, monkeypatch):
    a = diagnostic_args()
    a.output = tmp_path / "session" / "runtime"
    a.retention_budget = attended.attended_diagnostic_retention_budget(a)
    calls = []
    def preflight(parent,cap):
        assert not Path(parent).exists()
        calls.append((Path(parent),cap))
    monkeypatch.setattr(route_endurance, "storage_preflight",
        preflight)
    with patch.object(attended.subprocess, "run", return_value=SimpleNamespace(returncode=0)) as run:
        assert attended.launch(a, Path("/candidate"), Path("/preview.py")) == 0
    assert run.call_count == 1
    assert calls == [(a.output.resolve().parent, 432 * 1024**2)]
    assert a.output.resolve().parent.is_dir()


def test_parent_unit_continuation_rejects_insufficient_disk_before_creating_output_or_service(tmp_path, monkeypatch):
    a = diagnostic_args()
    a.parent_unit = "teleop-v2-operator-parent-test.service"
    a.output = tmp_path / "not-created" / "runtime"
    a.retention_budget = attended.attended_diagnostic_retention_budget(a)
    cap = route_endurance.attended_diagnostic_storage_bytes(a.retention_budget)
    required = 8 * 1024**3 + cap + 16 * 1024**2
    checked=[]
    def insufficient(path):
        checked.append(Path(path))
        return SimpleNamespace(free=required-1)
    monkeypatch.setattr(route_endurance.shutil, "disk_usage", insufficient)
    with patch.object(attended.subprocess, "run") as run:
        with pytest.raises(ValueError,match="8 GiB reserve plus declared retained evidence and safety"):
            attended.launch(a,Path("/candidate"),Path("/preview.py"))
    assert checked == [tmp_path]
    assert not a.output.exists()
    assert not a.output.parent.exists()
    run.assert_not_called()


def test_recording_uses_profile_owner_and_journal_caps_without_changing_defaults():
    profile=attended_diagnostic_retention()
    assert preview.recording_quota_bytes(profile) == (256*1024**2,128*1024**2)
    assert preview.recording_quota_bytes(None) == (64*1024**2,64*1024**2)
