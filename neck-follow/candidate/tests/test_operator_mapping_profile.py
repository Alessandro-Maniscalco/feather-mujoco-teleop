"""Mapping/cadence configuration is disarmed, hashed and copied across bootstrap."""
import json,time
from types import SimpleNamespace
import pytest
from teleop_v2.model import SimulationProfile
from teleop_v2.runtime import SimulationRuntime

@pytest.mark.parametrize('field,value',(
    ('operator_state_heartbeat_ns',True),('operator_state_heartbeat_ns',50_000_001),
    ('operator_state_heartbeat_ns','25000000'),('operator_attachment_m',[0.,0.]),
    ('operator_attachment_m',[0.,True,0.]),('operator_attachment_m',[0.,float('nan'),0.]),
))
def test_invalid_operator_configuration_rejects_at_profile_admission(tmp_path,field,value):
    raw=dict(SimulationProfile.load().raw,**{field:value});path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(path)

def test_server_profile_identity_and_bootstrap_bind_original_heartbeat_and_attachment(tmp_path):
    import sys
    from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
    from browser_actions import BrowserActions
    hashes=[]
    for heartbeat,offset in ((50_000_000,[0.,0.,0.]),(25_000_000,[.08,.01,-.02])):
        raw=dict(SimulationProfile.load().raw,operator_state_heartbeat_ns=heartbeat,operator_attachment_m=offset)
        path=tmp_path/(str(heartbeat)+'.json');path.write_text(json.dumps(raw))
        runtime=SimulationRuntime(profile_path=path,workers=False)
        try:
            assert runtime.supervisor.connect('operator','session',time.monotonic_ns(),authenticated=True)
            actions=BrowserActions(runtime,SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='camera-profile'))))
            assert actions.bootstrap['state_heartbeat_ns']==str(heartbeat)
            assert actions.bootstrap['attachment']==offset and actions.bootstrap['translation_gain']==2
            hashes.append(actions.bootstrap['stamp']['config_hash'])
            runtime.profile.raw['operator_attachment_m'][0]=99.
            assert actions.bootstrap['attachment']==offset
        finally:runtime.close()
    assert hashes[0]!=hashes[1]
