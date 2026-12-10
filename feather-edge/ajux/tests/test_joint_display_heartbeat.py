"""Execute actual UI script with blocked state replies, without robot access."""
import importlib.util
import shutil
import subprocess
from pathlib import Path
import pytest


def test_heartbeat_survives_blocked_state_and_stops_when_hidden():
    node=shutil.which('node')
    if not node:pytest.skip('Node unavailable')
    root=Path(__file__).parents[2]
    spec=importlib.util.spec_from_file_location('display',root/'handoff/start_joint_check.py')
    display=importlib.util.module_from_spec(spec);spec.loader.exec_module(display)
    script=display.HTML.split('<script>')[1].split('</script>')[0].replace('__TOKEN__','"fake-test-token"')
    harness=r'''
const vm=require('node:vm'),assert=require('node:assert/strict');
const intervals=[],timers=[],pulses=[];let stateRequests=0;
const dom=new Proxy({}, {get:(o,k)=>o[k]??(o[k]={textContent:'',disabled:false,replaceChildren(){},appendChild(){}})});
const context={window:{addEventListener(){}},document:{hidden:false,getElementById:k=>dom[k],addEventListener(){},createElement:()=>({})},
 fetch:async path=>{if(path==='/heartbeat'){pulses.push(Date.now());return {ok:true}}
 if(path==='/state'){stateRequests++;return new Promise(()=>{})}return {ok:true}},
 setInterval:(fn,ms)=>{const t=setInterval(fn,ms);timers.push(t);intervals.push(fn);return t}};
vm.runInNewContext(SCRIPT,context);
setTimeout(()=>{try{
 assert.equal(stateRequests,1);assert.ok(pulses.length>=4,'State wait suppressed heartbeats');
 assert.ok(Math.max(...pulses.slice(1).map((t,i)=>t-pulses[i]))<200);
 const count=pulses.length;context.document.hidden=true;
 setTimeout(()=>{try{assert.equal(pulses.length,count);console.log('Independent heartbeat verified through blocked state; hidden page stops pulses')}catch(e){console.error(e);process.exitCode=1}finally{timers.forEach(clearInterval)}},170);
}catch(e){console.error(e);process.exitCode=1;timers.forEach(clearInterval)}},330);
'''.replace('SCRIPT',repr(script))
    result=subprocess.run([node,'-e',harness],capture_output=True,text=True,timeout=5)
    assert result.returncode==0,result.stderr
