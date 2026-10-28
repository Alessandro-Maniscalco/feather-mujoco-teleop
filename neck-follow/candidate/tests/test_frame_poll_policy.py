"""Profile admission and actual BrowserActions bootstrap import; no simulator loop."""
from pathlib import Path
from types import SimpleNamespace
import json
import sys
import pytest
from teleop_v2.model import SimulationProfile
from test_candidate_runtime import rig

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from browser_actions import BrowserActions

POLICY='distinct_packet_no_idle_v1'

@pytest.mark.parametrize('value',[None,True,False,0,1,'','unknown',[],{}])
def test_unknown_explicit_frame_poll_policy_rejects_during_profile_admission(tmp_path,value):
    raw=dict(SimulationProfile.load().raw,operator_frame_poll_policy=value)
    path=tmp_path/'invalid.json';path.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='explicit_frame_poll_policy_required'):
        SimulationProfile.load(path)

@pytest.mark.parametrize('selected',[False,True,'distinct_frame_long_poll40_v1'])
def test_imported_browser_actions_bootstrap_carries_only_explicit_validated_policy(tmp_path,selected):
    raw=dict(SimulationProfile.load().raw)
    if selected:raw['operator_frame_poll_policy']=POLICY if selected is True else selected
    path=tmp_path/'valid.json';path.write_text(json.dumps(raw))
    profile=SimulationProfile.load(path)
    runtime,_=rig();runtime.profile=profile
    route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')))
    before={name:(c.grabbed,c.generation)for name,c in runtime.supervisor.channels.items()}
    actions=BrowserActions(runtime,route)
    if selected:assert actions.bootstrap['frame_poll_policy']==(POLICY if selected is True else selected)
    else:assert 'frame_poll_policy'not in actions.bootstrap
    # The reused deterministic rig starts acquired; constructing a media
    # bootstrap must neither acquire, release nor change an existing grab.
    assert {name:(c.grabbed,c.generation)for name,c in runtime.supervisor.channels.items()}==before

@pytest.mark.parametrize('value',[None,True,1,'unknown'])
def test_bootstrap_constructor_rejects_invalid_policy_even_if_profile_loader_is_bypassed(value):
    runtime,_=rig();runtime.profile.raw['operator_frame_poll_policy']=value
    route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')))
    with pytest.raises(ValueError,match='explicit_frame_poll_policy_required'):
        BrowserActions(runtime,route)
