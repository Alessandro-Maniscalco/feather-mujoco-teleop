from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import hashlib,json
import pytest
import attended,route_endurance,preview

def test_long_session_is_finite_and_preserves_fresh_authority_boundary(tmp_path):
    p=Path(__file__).with_name("attended-diagnostic-retention-900.json")
    a=SimpleNamespace(seconds=900,attended=True,record_qualification=False,parent_unit=None,output=tmp_path/"runtime",attended_diagnostic_retention=p,attended_diagnostic_retention_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
    budget=attended.attended_diagnostic_retention_budget(a)
    assert budget["session_seconds"]==900
    assert route_endurance.attended_diagnostic_storage_bytes(budget)==1680*1024**2
    assert preview.recording_quota_bytes(budget)==(1024**3,512*1024**2)
    cmd=attended.parent_command(a,Path("/candidate"),Path("/preview.py"),"parent")
    assert "--property=RuntimeMaxSec=945s" in cmd
    assert cmd[cmd.index("--seconds")+1]=="900"
    assert not any("enable" in x.lower() for x in cmd)
    a.seconds=240
    with pytest.raises(ValueError): attended.attended_diagnostic_retention_budget(a)

def test_no_arbitrary_or_infinite_lifetime_and_underfunded_start(tmp_path,monkeypatch):
    for duration in (0,239,241,899,901,1800,True):
        with pytest.raises(ValueError): route_endurance.attended_diagnostic_retention(duration)
    value=route_endurance.attended_diagnostic_retention(900)
    cap=route_endurance.attended_diagnostic_storage_bytes(value)
    monkeypatch.setattr(route_endurance.shutil,"disk_usage",lambda _:SimpleNamespace(free=8*1024**3+cap+16*1024**2-1))
    with pytest.raises(ValueError): route_endurance.storage_preflight(tmp_path,cap)
    value["journals_quota_bytes"]//=4
    with pytest.raises(ValueError): route_endurance.attended_diagnostic_storage_bytes(value)
