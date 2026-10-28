"""Only the explicit policy and its existing handoff dependencies are accepted."""
import json
from pathlib import Path
import pytest
from teleop_v2.model import SimulationProfile
PROFILE=Path(__file__).resolve().parents[1]/"profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json"
POLICY="local_capture_original_action_bound_v1"

def test_explicit_selection_and_legacy_absence(tmp_path):
    raw=json.loads(PROFILE.read_text());raw.pop("park_presentation_deadline_policy",None)
    p=tmp_path/"profile.json";p.write_text(json.dumps(raw))
    assert "park_presentation_deadline_policy"not in SimulationProfile.load(p).raw
    raw["park_presentation_deadline_policy"]=POLICY
    raw["park_presentation_continuity_policy"]="captured_global_identity_original_freshness_v1"
    p.write_text(json.dumps(raw));assert SimulationProfile.load(p).raw["park_presentation_deadline_policy"]==POLICY

@pytest.mark.parametrize("value",[None,False,True,0,1,[],{},"unknown"])
def test_invalid_policy_fails_closed(tmp_path,value):
    raw=json.loads(PROFILE.read_text());raw["park_presentation_deadline_policy"]=value
    p=tmp_path/"profile.json";p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match="explicit_park_presentation_deadline_policy_required"):SimulationProfile.load(p)

@pytest.mark.parametrize("missing",["park_health_continuity_policy","park_presentation_continuity_policy"])
def test_existing_handoff_selection_is_required(tmp_path,missing):
    raw=json.loads(PROFILE.read_text());raw["park_presentation_deadline_policy"]=POLICY
    raw["park_presentation_continuity_policy"]="captured_global_identity_original_freshness_v1"
    raw.pop(missing);p=tmp_path/"profile.json";p.write_text(json.dumps(raw))
    with pytest.raises(ValueError):SimulationProfile.load(p)
