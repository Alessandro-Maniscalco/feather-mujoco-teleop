"""Real sandbox forensic receipts survive fake output, denial and timeout."""
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'qualification'))
from analysis_mcp import inspect_evidence
from probe_analysis_sandbox import bounded_run


@pytest.mark.parametrize('code',[
    "import json,time;time.sleep(.03);print(json.dumps({'host_timing':{'started_ns':0,'pid':1}}))",
    "import pathlib;pathlib.Path('../forged-start.json').write_text('fake')",
    "while True: print('x'*4096,flush=True)",
])
def test_actual_host_receipts_are_independent_of_tool_output_and_writes(tmp_path,code):
    launcher=ROOT/'qualification/build/analysis_sandbox'
    before=time.monotonic_ns()
    result=inspect_evidence({'code':code},{'evidence.json':b'{}'},launcher,
                            hashlib.sha256(launcher.read_bytes()).hexdigest(),tmp_path)
    after=time.monotonic_ns()
    starts=list(tmp_path.glob('*-start.json'));ends=list(tmp_path.glob('*-end.json'))
    assert len(starts)==len(ends)==1
    start=json.loads(starts[0].read_text());end=json.loads(ends[0].read_text())
    timing=result['host_timing']
    assert before<=timing['started_ns']<timing['ended_ns']<=after
    assert start['host_timing']['tool']==timing['tool']==end['host_timing']['tool']
    assert timing['tool']['parent_pid']==os.getpid() and timing['tool']['pid']>1
    assert timing['tool']['start_ticks']>0
    assert timing['collector_thread_cpu_ns']>0
    assert timing['reaped_children_user_cpu_s']>=0 and timing['reaped_children_system_cpu_s']>=0
    assert start['code_sha256']==hashlib.sha256(code.encode()).hexdigest()
    assert end['host_timing']==timing
    assert all(p.stat().st_size<=4096 for p in (*starts,*ends))
    assert len(list(tmp_path.iterdir()))==2
    if 'forged-start' in code:assert result['exit_code']!=0 and 'PermissionError' in result['stderr']
    if 'while True' in code:assert result['termination']=='output_limit'


def test_timeout_has_completed_host_interval_and_start_receipt(tmp_path):
    (tmp_path/'tool.py').write_text('import time;time.sleep(30)\n')
    starts=[]
    result=bounded_run(ROOT/'qualification/build/analysis_sandbox',tmp_path,timeout_s=.08,on_start=starts.append)
    assert result['termination']=='wall_timeout' and result['exit_code']<0
    assert len(starts)==1 and starts[0]['started_ns']==result['host_timing']['started_ns']
    assert result['host_timing']['ended_ns']>starts[0]['started_ns']
