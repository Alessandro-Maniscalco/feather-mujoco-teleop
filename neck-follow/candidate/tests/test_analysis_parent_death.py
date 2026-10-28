"""A dead trusted broker cannot leave an owned sleeping tool behind."""
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT=Path(__file__).resolve().parents[1]

SUPERVISOR=r'''
import ctypes,hashlib,json,os,pathlib,signal,subprocess,sys,time
root,work,mode=pathlib.Path(sys.argv[1]),pathlib.Path(sys.argv[2]),sys.argv[3]
assert ctypes.CDLL(None,use_errno=True).prctl(36,1,0,0,0)==0
bundle=work/'bundle';bundle.mkdir()
data=b'owned synthetic evidence\n';(bundle/'event').write_bytes(data)
(bundle/'manifest.json').write_text(json.dumps({'files':{'event':hashlib.sha256(data).hexdigest()}}))
launcher=root/'qualification/build/analysis_sandbox'
command=[sys.executable,'-B',str(root/'qualification/analysis_mcp.py'),'--bundle',str(bundle),
 '--work',str(work/'calls'),'--launcher',str(launcher),'--launcher-sha256',hashlib.sha256(launcher.read_bytes()).hexdigest()]
broker=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
tool=None;reaped=False
try:
 message={'jsonrpc':'2.0','id':1,'method':'tools/call','params':{'name':'inspect_evidence','arguments':{'code':'import time;time.sleep(30)'}}}
 broker.stdin.write(json.dumps(message).encode()+b'\n');broker.stdin.flush()
 deadline=time.monotonic()+3
 while time.monotonic()<deadline:
  children=pathlib.Path(f'/proc/{broker.pid}/task/{broker.pid}/children').read_text().split()
  if children:tool=int(children[0]);break
  time.sleep(.002)
 assert tool is not None
 time.sleep(.05)
 same_group=os.getpgid(tool)==os.getpgid(broker.pid)
 if mode=='group':os.killpg(broker.pid,signal.SIGKILL)
 else:os.kill(broker.pid,signal.SIGKILL)
 broker.wait(1)
 deadline=time.monotonic()+1
 while time.monotonic()<deadline:
  found,_=os.waitpid(tool,os.WNOHANG)
  if found==tool:reaped=True;break
  time.sleep(.002)
 print(json.dumps({'same_group':same_group,'reaped':reaped,
  'proc_removed':not pathlib.Path(f'/proc/{tool}').exists()}))
finally:
 if broker.poll() is None:os.killpg(broker.pid,signal.SIGKILL);broker.wait()
 if tool is not None and not reaped:
  try:os.kill(tool,signal.SIGKILL)
  except ProcessLookupError:pass
  try:os.waitpid(tool,0)
  except ChildProcessError:pass
 broker.stdin.close();broker.stdout.close();broker.stderr.close()
'''


@pytest.mark.parametrize('mode',('broker','group'))
def test_broker_or_group_death_terminates_and_reaps_sleeping_tool(tmp_path,mode):
    result=subprocess.run([sys.executable,'-c',SUPERVISOR,str(ROOT),str(tmp_path),mode],
        capture_output=True,timeout=8,check=True)
    assert json.loads(result.stdout)=={'same_group':True,'reaped':True,'proc_removed':True}


@pytest.mark.parametrize('identity',(None,'0','1','invalid'))
def test_missing_or_invalid_expected_parent_fails_before_tool_code(tmp_path,identity):
    (tmp_path/'tool.py').write_text("print('UNTRUSTED_CODE_RAN')")
    environment={'PATH':'/usr/bin','LANG':'C.UTF-8'}
    if identity is not None:environment['TELEOP_ANALYSIS_PARENT_PID']=identity
    result=subprocess.run([str(ROOT/'qualification/build/analysis_sandbox'),str(tmp_path)],
        stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=environment,timeout=2)
    assert result.returncode==125 and result.stdout==b''
    assert b'Trusted tool parent identity required' in result.stderr
