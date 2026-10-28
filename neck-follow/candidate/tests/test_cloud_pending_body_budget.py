"""Selected cloud allowance, real bootstrap and unchanged original limits."""
import json
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from teleop_v2.model import SimulationProfile
from teleop_v2.domain import Supervisor, INPUT_LIFETIME_NS
from teleop_v2.actions import ActionDispatcher
from test_cloud_state25_profile import BrowserActions, CLOUD, ROOT

def bootstrap(profile):
 s=Supervisor(robot_id='sim',config_hash='c',model_hash='m',source_clock_epoch='xr',plant_clock_epoch='p',resolve_capture=lambda _:None,require_enable=True,initial_alignment_policy=profile.raw.get('initial_alignment_policy'))
 assert s.connect('operator','s',1000000000,authenticated=True)
 runtime=NS(profile=profile,supervisor=s,body_control_api='teleop-body-v1',configuration=NS(arm_control_policy='ik_position_v1',controls=NS(binding='direct-stick-robot-relative-v1')),dispatcher=lambda selection:ActionDispatcher(s,select=selection))
 return BrowserActions(runtime,NS(render=NS(profile=NS(identity='camera')))).bootstrap,s

def test_only_selected_cloud_profile_enables_budget_and_bootstrap_stays_disabled():
 p=SimulationProfile.load(CLOUD);b,s=bootstrap(p)
 assert p.raw['operator_pending_body_bytes']==b['pending_body_bytes']==131072
 assert not s.operator_enabled and not any(c.grabbed for c in s.channels.values())
 assert INPUT_LIFETIME_NS==200000000 and p.raw['max_pursuit_s']==.2
 assert p.raw['max_feedback_age_s']==.25 and p.raw['max_video_age_s']==.5
 for path in (ROOT/'profiles').glob('*.json'):
  if path!=CLOUD:assert 'operator_pending_body_bytes' not in json.loads(path.read_text())
 raw=dict(p.raw);raw.pop('operator_pending_body_bytes');b,s=bootstrap(NS(raw=raw))
 assert 'pending_body_bytes' not in b and not s.operator_enabled

@pytest.mark.parametrize('field,value',[('operator_pending_body_bytes',v)for v in [True,False,None,'131072',131072.0,65536,131071,131073,262136]]+[('operator_ordinary_transport_policy',None),('operator_frame_transport_policy',None)])
def test_invalid_or_noncloud_capability_rejects_at_profile_and_real_bootstrap(tmp_path,field,value):
 raw=dict(SimulationProfile.load(CLOUD).raw);raw[field]=value
 path=tmp_path/'bad.json';path.write_text(json.dumps(raw))
 with pytest.raises(ValueError):SimulationProfile.load(path)
 with pytest.raises(ValueError):bootstrap(NS(raw=raw))
