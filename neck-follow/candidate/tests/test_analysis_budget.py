"""Shared admission across real brokers, with stopped counter owner."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'qualification'))
from analysis_mcp import CallBudget
from probe_analysis_mcp import Broker


@pytest.fixture
def setup(tmp_path):
    bundle=tmp_path/'bundle';bundle.mkdir()
    raw=b'owned synthetic data\n';(bundle/'event').write_bytes(raw)
    (bundle/'manifest.json').write_text(json.dumps({'files':{'event':hashlib.sha256(raw).hexdigest()}}))
    counter=tmp_path/'counter';counter.write_bytes(b'0\n');counter.chmod(0o600)
    launcher=ROOT/'qualification/build/analysis_sandbox'
    return tmp_path,bundle,counter,launcher,hashlib.sha256(launcher.read_bytes()).hexdigest()


def test_two_real_brokers_share_sixteen_calls_and_count_invalid_arguments(setup):
    root,bundle,counter,launcher,digest=setup
    brokers=[Broker(bundle,root/str(i),launcher,digest,counter) for i in range(2)]
    try:
        for broker in brokers:broker.request('initialize')
        for i in range(16):
            if i%3==0:
                result=brokers[i%2].request('tools/call',{'name':'inspect_evidence','arguments':[]})
                assert 'error' in result
            else:
                assert brokers[i%2].call("print('admitted')")['stdout']=='admitted\n'
        assert counter.read_bytes()==b'16\n'
        for broker in brokers:
            result=broker.call("print('must not execute')")
            assert 'budget exhausted' in result['error']['message']
            assert broker.request('ping')['result']=={}
        assert counter.read_bytes()==b'16\n'
    finally:
        receipts=[broker.close() for broker in brokers]
    assert all(r['exit_code']==0 and not r['forced'] for r in receipts)


def test_owned_stopped_budget_lock_owner_cannot_block_broker(setup):
    root,bundle,counter,launcher,digest=setup
    holder=subprocess.Popen([sys.executable,'-c',
        "import fcntl,sys,time; f=open(sys.argv[1],'r+'); fcntl.flock(f,fcntl.LOCK_EX); print('locked',flush=True); time.sleep(30)",
        str(counter)],stdout=subprocess.PIPE)
    broker=Broker(bundle,root/'work',launcher,digest,counter)
    try:
        assert holder.stdout.readline()==b'locked\n'
        os.kill(holder.pid,signal.SIGSTOP)
        start=time.monotonic()
        result=broker.call("print('must not run')")
        assert time.monotonic()-start<.5
        assert 'budget busy' in result['error']['message'] and counter.read_bytes()==b'0\n'
        os.kill(holder.pid,signal.SIGKILL);holder.wait(1)
        assert broker.call("print('admitted after owner died')")['exit_code']==0
        assert counter.read_bytes()==b'1\n'
        # A model tool cannot access its host admission counter.
        result=broker.call(f"import pathlib;print(pathlib.Path({str(counter)!r}).read_text())")
        assert result['exit_code']!=0 and 'PermissionError' in result['stderr']
    finally:
        if holder.poll() is None:holder.kill();holder.wait(1)
        holder.stdout.close();receipt=broker.close()
    assert receipt['exit_code']==0


def test_malformed_envelopes_consume_shared_admission_before_any_tool(setup):
    root,bundle,counter,launcher,digest=setup
    broker=Broker(bundle,root/'work',launcher,digest,counter)
    command=broker.child.args;broker.close()
    messages=[b'null',b'{',b'{"jsonrpc":"2.0","method":"tools/call","id":{},"params":{}}',
        b'{"jsonrpc":"2.0","method":"tools/call","id":2,"params":null}',
        b'{"jsonrpc":"2.0","method":"initialize","id":3,"params":null}']
    result=subprocess.run(command,input=b'\n'.join(messages)+b'\n',capture_output=True,timeout=5)
    assert result.returncode==0 and len(result.stdout.splitlines())==len(messages)
    assert counter.read_bytes()==b'5\n'


def test_local_budget_and_invalid_file_boundaries_fail_closed(setup):
    root,bundle,counter,launcher,digest=setup
    budget=CallBudget()
    for _ in range(16):budget.admit()
    with pytest.raises(ValueError,match='exhausted'):budget.admit()
    for raw in (b'',b'-1\n',b'00\n',b'0',b'123\n',b'x'*33):
        counter.write_bytes(raw)
        with pytest.raises(ValueError):CallBudget(counter).admit()
    counter.write_bytes(b'0\n')
    for mode in (0o644,0o700):
        counter.chmod(mode)
        with pytest.raises(ValueError,match='private'):CallBudget(counter).admit()
    link=root/'link';link.symlink_to(counter)
    with pytest.raises(OSError):CallBudget(link).admit()
