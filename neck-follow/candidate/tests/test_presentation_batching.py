"""Explicit current cloud display selection; no runtime or motion construction."""
import json
from pathlib import Path
import pytest
from teleop_v2.model import SimulationProfile
ROOT=Path(__file__).resolve().parents[1]
CLOUD=ROOT/'profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json'
POLICY='latest_presented_with_genuine_input_v1'
def test_selected_cloud_keeps_original_limits_and_routes():
 p=SimulationProfile.load(CLOUD);assert p.raw['operator_presentation_publication_policy']==POLICY
 assert p.raw['operator_state_heartbeat_ns']==25000000
 assert p.raw['max_pursuit_s']==.2 and p.raw['max_feedback_age_s']==.25 and p.raw['max_video_age_s']==.5
 assert p.raw['operator_stream_startup_timeout_ms']==350
 assert p.raw['operator_ack_return_policy']=='ordered-stream-receipts-v1'
 assert p.raw['operator_control_delivery_policy']=='owned_native_control_v1'
@pytest.mark.parametrize('value',[None,True,0,'unknown'])
def test_unknown_policy_remains_invalid(tmp_path,value):
 raw=json.loads(CLOUD.read_text());raw['operator_presentation_publication_policy']=value
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='presentation_publication'):SimulationProfile.load(p)
@pytest.mark.parametrize('value',[None,'changed_frame_immediate_v2',POLICY])
def test_absent_and_legacy_explicit_policy_remain_supported(tmp_path,value):
 raw=json.loads(CLOUD.read_text())
 if value is None:raw.pop('operator_presentation_publication_policy')
 else:raw['operator_presentation_publication_policy']=value
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw));assert SimulationProfile.load(p)
def test_actual_bootstrap_passes_selected_policy(monkeypatch):
 from types import SimpleNamespace as NS
 import sys
 monkeypatch.syspath_prepend(str(ROOT/'tools'))
 from browser_actions import BrowserActions
 from test_enable_health_handoff import Replay
 p=SimulationProfile.load(CLOUD);r=Replay(initial_alignment_policy='enable_reserved_revision_exact500ms_v1')
 runtime=NS(profile=p,supervisor=r.s,body_control_api='teleop-body-v1',configuration=NS(arm_control_policy='ik_position_v1',controls=NS(binding='direct-stick-robot-relative-v1')),dispatcher=lambda _:r.d)
 b=BrowserActions(runtime,NS(render=NS(profile=NS(identity='camera'))))
 assert b.bootstrap['presentation_publication_policy']==POLICY
