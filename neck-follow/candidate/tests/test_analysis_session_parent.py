"""CLI-specific broker ancestry must fail closed before tool registration."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'qualification'))
import analysis_mcp


def test_real_wrong_session_parent_exits_before_registration(tmp_path):
    bundle=tmp_path/'bundle';bundle.mkdir()
    raw=b'owned evidence\n';(bundle/'event').write_bytes(raw)
    (bundle/'manifest.json').write_text(json.dumps({'files':{'event':hashlib.sha256(raw).hexdigest()}}))
    launcher=ROOT/'qualification/build/analysis_sandbox'
    command=[sys.executable,'-B',str(ROOT/'qualification/analysis_mcp.py'),'--bundle',str(bundle),
        '--work',str(tmp_path/'calls'),'--launcher',str(launcher),
        '--launcher-sha256',hashlib.sha256(launcher.read_bytes()).hexdigest(),'--require-session-parent']
    result=subprocess.run(command,input=b'{"jsonrpc":"2.0","id":1,"method":"initialize"}\n',
        capture_output=True,start_new_session=True,timeout=3)
    assert result.returncode!=0 and result.stdout==b''
    assert b'qualified CLI session-leader parent required' in result.stderr
    assert not (tmp_path/'calls').exists()


@pytest.mark.parametrize('initial_parent', (1,987))
def test_parent_gone_before_guard_fails_without_installing_or_exposing_tools(monkeypatch,initial_parent):
    monkeypatch.setattr(analysis_mcp.os,'getsid',lambda _:123)
    monkeypatch.setattr(analysis_mcp.os,'getppid',lambda:initial_parent)
    monkeypatch.setattr(analysis_mcp.ctypes,'CDLL',lambda *args,**kwargs:pytest.fail('guard admitted wrong parent'))
    with pytest.raises(RuntimeError,match='session-leader parent'):analysis_mcp.require_session_parent()


def test_parent_death_during_guard_installation_fails_closed(monkeypatch):
    parents=iter((123,987));closed=[]
    monkeypatch.setattr(analysis_mcp.os,'getsid',lambda _:123)
    monkeypatch.setattr(analysis_mcp.os,'getpid',lambda:456)
    monkeypatch.setattr(analysis_mcp.os,'getpgrp',lambda:456)
    monkeypatch.setattr(analysis_mcp.os,'getppid',lambda:next(parents))
    monkeypatch.setattr(analysis_mcp.os,'pidfd_open',lambda *args:10)
    monkeypatch.setattr(analysis_mcp.os,'pipe2',lambda *args:(11,12))
    monkeypatch.setattr(analysis_mcp.os,'close',closed.append)
    monkeypatch.setattr(analysis_mcp.os,'fork',lambda:pytest.fail('guardian admitted changed parent'))
    with pytest.raises(RuntimeError,match='parent changed'):analysis_mcp.require_session_parent()
    assert closed==[10,11,12]


def test_shared_broker_group_fails_before_pidfd_or_fork(monkeypatch):
    monkeypatch.setattr(analysis_mcp.os,'getsid',lambda _:123)
    monkeypatch.setattr(analysis_mcp.os,'getppid',lambda:123)
    monkeypatch.setattr(analysis_mcp.os,'getpid',lambda:456)
    monkeypatch.setattr(analysis_mcp.os,'getpgrp',lambda:123)
    monkeypatch.setattr(analysis_mcp.os,'pidfd_open',lambda *args:pytest.fail('shared group admitted'))
    with pytest.raises(RuntimeError,match='dedicated broker process group'):analysis_mcp.require_session_parent()



def test_retired_cli_creator_thread_does_not_kill_broker_and_cli_death_does(tmp_path):
    # Dedicated subprocess is the subreaper; pytest never changes host/session
    # ancestry, and every signalled/reaped PID was created by this fixture.
    inner = r"""
import json,os,subprocess,sys,threading,time
state={}
def launch():
    code='import sys,time,json,os;sys.path.insert(0,sys.argv[1]);from analysis_mcp import require_session_parent;g=require_session_parent();print(json.dumps({"broker":os.getpid(),"guardian":g}),flush=True);time.sleep(20)'
    child=subprocess.Popen([sys.executable,'-B','-c',code,sys.argv[1]],stdout=subprocess.PIPE,stderr=subprocess.PIPE,process_group=0,text=True)
    state['child']=child;state['receipt']=json.loads(child.stdout.readline());state['tid']=threading.get_native_id()
t=threading.Thread(target=launch);t.start();t.join();time.sleep(.1)
print(json.dumps({**state['receipt'],'child_exit':state['child'].poll(),'creator_gone':not os.path.exists('/proc/%s/task/%s'%(os.getpid(),state['tid']))}),flush=True)
sys.stdin.readline()
"""
    outer = r"""
import ctypes,json,os,signal,subprocess,sys,time
ctypes.CDLL(None).prctl(36,1,0,0,0)
parent=subprocess.Popen([sys.executable,'-c',sys.argv[1],sys.argv[2]],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,start_new_session=True)
receipt=json.loads(parent.stdout.readline());pids=[receipt['broker'],receipt['guardian']]
os.kill(receipt['broker'],signal.SIGSTOP)
os.kill(parent.pid,signal.SIGKILL);parent.wait(timeout=2)
deadline=time.monotonic()+2;reaped=[]
while time.monotonic()<deadline:
    for pid in pids:
        try:
            found,status=os.waitpid(pid,os.WNOHANG)
            if found:reaped.append(pid)
        except ChildProcessError:pass
    if all(not os.path.exists('/proc/'+str(pid)) for pid in pids):break
    time.sleep(.005)
receipt['all_gone']=all(not os.path.exists('/proc/'+str(pid)) for pid in pids);receipt['reaped']=reaped
for pid in pids:
    if os.path.exists('/proc/'+str(pid)):
        os.kill(pid,signal.SIGKILL)
        try:os.waitpid(pid,0)
        except ChildProcessError:pass
print(json.dumps(receipt))
"""
    result=subprocess.run([sys.executable,'-c',outer,inner,str(ROOT/'qualification')],capture_output=True,text=True,timeout=8)
    assert result.returncode==0,result.stderr
    receipt=json.loads(result.stdout)
    assert receipt['creator_gone'] and receipt['child_exit'] is None
    assert receipt['all_gone'] and set(receipt['reaped'])=={receipt['broker'],receipt['guardian']}
