"""Actual fresh trusted children must preserve source-only Python execution."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "qualification"))
import analysis_dispatch as dispatch
import probe_analysis_mcp as probe


@pytest.fixture
def copied_broker(tmp_path):
    root=tmp_path/"fresh-owned-source"
    qualification=root/"qualification";qualification.mkdir(parents=True)
    for name in ("analysis_mcp.py","probe_analysis_sandbox.py"):
        (qualification/name).write_bytes((ROOT/"qualification"/name).read_bytes())
    bundle=tmp_path/"bundle";bundle.mkdir()
    data=b"owned source-only child evidence\n"
    (bundle/"event").write_bytes(data)
    (bundle/"manifest.json").write_text(json.dumps({"files":{"event":hashlib.sha256(data).hexdigest()}}))
    launcher=ROOT/"qualification/build/analysis_sandbox"
    return root,bundle,tmp_path/"calls",launcher,hashlib.sha256(launcher.read_bytes()).hexdigest()


def cache_files(root):
    return list(root.rglob("*.pyc"))+list(root.rglob("*.pyo"))


def test_original_missing_child_flag_reproduces_cache_with_sanitized_environment(copied_broker):
    root,bundle,work,launcher,digest=copied_broker
    assert sys.dont_write_bytecode
    command=[sys.executable,str(root/"qualification/analysis_mcp.py"),"--bundle",str(bundle),
             "--work",str(work),"--launcher",str(launcher),"--launcher-sha256",digest]
    result=subprocess.run(command,input=b'{"jsonrpc":"2.0","id":1,"method":"ping"}\n',
        capture_output=True,env={"PATH":"/usr/bin","LANG":"C.UTF-8"},timeout=3)
    assert result.returncode==0 and json.loads(result.stdout)["result"]=={}
    assert [f.name for f in cache_files(root)]==["probe_analysis_sandbox.cpython-312.pyc"]


def test_actual_broker_keeps_sanitized_environment_and_writes_no_owned_cache(copied_broker,monkeypatch):
    root,bundle,work,launcher,digest=copied_broker
    monkeypatch.setattr(probe,"ROOT",root)
    broker=probe.Broker(bundle,work,launcher,digest)
    try:
        assert broker.request("initialize")["result"]["serverInfo"]["name"]=="restricted-analysis-evidence"
        tools=broker.request("tools/list")["result"]["tools"]
        assert [x["name"] for x in tools]==["inspect_evidence"]
        assert broker.request("ping")["result"]=={}
        command=Path(f"/proc/{broker.child.pid}/cmdline").read_bytes().split(b"\0")
        environment=dict(item.split(b"=",1) for item in Path(f"/proc/{broker.child.pid}/environ").read_bytes().split(b"\0") if b"=" in item)
        assert command[1]==b"-B"
        assert environment=={b"PATH":b"/usr/bin",b"LANG":b"C.UTF-8"}
        assert not cache_files(root)
    finally:
        receipt=broker.close()
    assert receipt["exit_code"]==0 and not receipt["forced"]
    assert not cache_files(root)


@pytest.mark.parametrize("malformed",[b"null",b'{"jsonrpc":"2.0","id":2,"method":"tools/call","params":null}'])
def test_direct_sanitized_protocol_child_no_cache_and_failure_stays_bounded(copied_broker,malformed):
    root,bundle,work,launcher,digest=copied_broker
    command=[sys.executable,"-B",str(root/"qualification/analysis_mcp.py"),"--bundle",str(bundle),
             "--work",str(work),"--launcher",str(launcher),"--launcher-sha256",digest]
    result=subprocess.run(command,input=malformed+b'\n{"jsonrpc":"2.0","id":3,"method":"ping"}\n',
        capture_output=True,env={"PATH":"/usr/bin","LANG":"C.UTF-8"},timeout=3)
    replies=[json.loads(x) for x in result.stdout.splitlines()]
    assert result.returncode==0 and result.stderr==b""
    assert len(replies)==2 and "error" in replies[0] and replies[1]=={"jsonrpc":"2.0","id":3,"result":{}}
    assert not cache_files(root)


def test_dispatch_builds_source_only_broker_without_changing_its_restrictions(tmp_path,monkeypatch):
    executable="/usr/bin/true"
    monkeypatch.setattr(dispatch.shutil,"which",lambda name:executable)
    monkeypatch.setattr(dispatch.subprocess,"run",lambda *a,**kw:SimpleNamespace(stdout="codex-cli 0.159.0\n"))
    attempt=tmp_path/"attempt";attempt.mkdir()
    bundle=tmp_path/"bundle";bundle.mkdir()
    identity={"incident_id":"a"*32,"capture_sha256":"b"*64,"bundle_sha256":"c"*64}
    command=dispatch.make_command(attempt,bundle,identity)
    settings={}
    for i,value in enumerate(command[:-1]):
        if value=="-c" and "=" in command[i+1]:
            key,raw=command[i+1].split("=",1);settings[key]=json.loads(raw)
    args=settings["mcp_servers.analysis.args"]
    assert args[:2]==["-B",str(ROOT/"qualification/analysis_mcp.py")]
    assert "--require-session-parent" in args and "--budget-file" in args
    assert settings["mcp_servers.analysis.enabled_tools"]==["inspect_evidence"]
    assert settings["mcp_servers.analysis.required"] is True
    assert settings["mcp_servers.analysis.tool_timeout_sec"]==6
    assert settings["web_search"]=="disabled"
