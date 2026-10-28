"""The prospective viewing policy is opt-in and requires existing park health."""
import json
from pathlib import Path
import pytest
from teleop_v2.model import SimulationProfile
PROFILE=Path(__file__).resolve().parents[1]/"profiles/normal-teleop-owner40-work50-ceiling65-cloudpush-startup350-v1-prospective.json"
POLICY="captured_global_identity_original_freshness_v1"

def test_legacy_absence_and_selected_profile_are_explicit(tmp_path):
    raw=json.loads(PROFILE.read_text());raw.pop("park_presentation_continuity_policy",None)
    legacy=tmp_path/"legacy.json";legacy.write_text(json.dumps(raw))
    assert "park_presentation_continuity_policy" not in SimulationProfile.load(legacy).raw
    raw["park_presentation_continuity_policy"]=POLICY;p=tmp_path/"selected.json";p.write_text(json.dumps(raw))
    assert SimulationProfile.load(p).raw["park_presentation_continuity_policy"]==POLICY

@pytest.mark.parametrize("value",[None,True,False,0,1,"unknown",[],{},POLICY+"wrong"])
def test_malformed_or_unknown_presentation_policy_fails_closed(tmp_path,value):
    raw=json.loads(PROFILE.read_text());raw["park_presentation_continuity_policy"]=value
    p=tmp_path/"bad.json";p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match="explicit_park_presentation_continuity_policy_required"):SimulationProfile.load(p)

def test_selected_policy_requires_existing_health_capture(tmp_path):
    raw=json.loads(PROFILE.read_text());raw.pop("park_health_continuity_policy");raw["park_presentation_continuity_policy"]=POLICY
    p=tmp_path/"missing-health.json";p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match="explicit_park_presentation_continuity_policy_required"):SimulationProfile.load(p)
