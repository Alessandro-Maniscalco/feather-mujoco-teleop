"""Real stdio lifecycle and Unicode output bounds; no model inference."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'qualification'))
from analysis_mcp import MAX_RESPONSE_BYTES, _response_line
from probe_analysis_mcp import Broker


@pytest.fixture
def broker_paths(tmp_path):
    bundle=tmp_path/'bundle';bundle.mkdir()
    raw=b'{"synthetic":true}\n';(bundle/'event.json').write_bytes(raw)
    (bundle/'manifest.json').write_text(json.dumps({'files':{'event.json':hashlib.sha256(raw).hexdigest()}}))
    launcher=ROOT/'qualification/build/analysis_sandbox'
    return bundle,tmp_path/'work',launcher,hashlib.sha256(launcher.read_bytes()).hexdigest()


@pytest.mark.parametrize('malformed',[
    b'null', b'[]', b'1', b'"text"', b'{', b'\xff', b'['*1200+b']'*1200,
    b'{"jsonrpc":"2.0","id":2,"method":"tools/call","params":null}',
    b'{"jsonrpc":"2.0","id":2,"method":"tools/call","params":[]}',
    b'{"jsonrpc":"2.0","id":{},"method":"ping"}',
    b'{"jsonrpc":"2.0","id":true,"method":"ping"}',
    b'{"jsonrpc":"2.0","id":2,"id":3,"method":"ping"}',
    b'{"jsonrpc":"2.0","id":2,"method":"ping","params":{"value":NaN}}',
])
def test_malformed_envelope_returns_bounded_error_and_next_request_still_works(broker_paths,malformed):
    bundle,work,launcher,digest=broker_paths
    command=[sys.executable,'-B',str(ROOT/'qualification/analysis_mcp.py'),'--bundle',str(bundle),
             '--work',str(work),'--launcher',str(launcher),'--launcher-sha256',digest]
    messages=malformed+b'\n'+b'{"jsonrpc":"2.0","id":4,"method":"ping"}\n'
    result=subprocess.run(command,input=messages,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
        env={'PATH':'/usr/bin','LANG':'C.UTF-8'},timeout=5,check=False)
    assert result.returncode==0 and result.stderr==b''
    replies=[json.loads(line) for line in result.stdout.splitlines()]
    assert len(replies)==2 and 'error' in replies[0]
    assert replies[1]=={'jsonrpc':'2.0','id':4,'result':{}}
    assert len(result.stdout)<1024


@pytest.mark.parametrize('code',[
    "import os;os.write(1,b'\\xff'*60000)",
    "import os;os.write(1,b'\\xff'*20000);os.write(2,b'\\xff'*20000)",
    "import os;os.write(1,b'\\0'*60000)",
])
def test_raw_decoded_and_serialized_output_have_distinct_enforced_bounds(broker_paths,code):
    broker=Broker(*broker_paths)
    try:
        broker.request('initialize')
        response=broker.request('tools/call',{'name':'inspect_evidence','arguments':{'code':code}})
        result=json.loads(response['result']['content'][0]['text'])
        raw=sum(result['raw_output_bytes'].values())
        decoded=sum(len(result[key].encode()) for key in ('stdout','stderr'))
        assert raw<=65536 and decoded<=65536
        assert result['decoded_output_utf8_bytes']==decoded
        assert result['serialized_output_utf8_bytes']==len(json.dumps(
            {key:result[key] for key in ('stdout','stderr')},separators=(',',':')).encode())
        assert len(json.dumps(response,separators=(',',':')).encode())<=MAX_RESPONSE_BYTES
        if 'xff' in code:
            assert result['output_truncated'] and result['termination']=='decoded_output_limit'
            assert response['result']['isError']
        else:
            assert not result['output_truncated'] and not response['result']['isError']
        assert broker.call("print('alive')")['stdout']=='alive\n'
    finally:
        receipt=broker.close()
    assert receipt['exit_code']==0 and not receipt['forced']


def test_serialized_response_fails_closed_at_its_independent_bound():
    result=json.loads(_response_line({'jsonrpc':'2.0','id':7,'result':'\0'*MAX_RESPONSE_BYTES}))
    assert result['id']==7 and result['error']['code']==-32001
