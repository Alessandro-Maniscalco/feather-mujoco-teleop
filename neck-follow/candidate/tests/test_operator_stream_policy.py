"""Prospective transport profile/bootstrap parity; no owner loop or native link."""
from pathlib import Path
from types import SimpleNamespace
import json,sys
import pytest
from teleop_v2.model import SimulationProfile
from test_candidate_runtime import rig
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from browser_actions import BrowserActions
PROFILES=Path(__file__).resolve().parents[1]/'profiles'
OLD='normal-teleop-owner40-work45-ceiling55-wheel-reaction-v1-prospective.json'
NEW='normal-teleop-owner40-work45-ceiling55-wheel-reaction-ordered-stream-v1-prospective.json'
POLICY='ordered-websocket-v1'

def test_new_profile_preserves_every_numeric_limit_and_old_default():
 old=json.loads((PROFILES/OLD).read_text());new=json.loads((PROFILES/NEW).read_text())
 assert 'operator_ordinary_transport_policy'not in old
 assert new.pop('operator_ordinary_transport_policy')==POLICY
 assert new.pop('identity')==old.pop('identity')+'-ordered-stream-v1'
 assert new.pop('name')==old.pop('name')+'-ordered-stream-v1'
 assert new==old
 SimulationProfile.load(PROFILES/NEW)

@pytest.mark.parametrize('selected',[False,True])
def test_bootstrap_selects_only_explicit_policy_and_preserves_grab_authority(selected):
 runtime,_=rig();runtime.profile=SimulationProfile.load(PROFILES/(NEW if selected else OLD))
 before={side:(c.grabbed,c.generation)for side,c in runtime.supervisor.channels.items()}
 route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')))
 actions=BrowserActions(runtime,route)
 assert actions.bootstrap.get('ordinary_transport_policy')==(POLICY if selected else None)
 assert {side:(c.grabbed,c.generation)for side,c in runtime.supervisor.channels.items()}==before

@pytest.mark.parametrize('value',[None,True,1,'unknown',[],{}])
def test_unknown_explicit_transport_rejected_before_publication(value):
 runtime,_=rig();runtime.profile.raw['operator_ordinary_transport_policy']=value
 route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='profile')))
 with pytest.raises(ValueError,match='explicit_ordinary_transport_policy_required'):BrowserActions(runtime,route)
