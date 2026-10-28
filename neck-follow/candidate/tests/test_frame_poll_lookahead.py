"""Exact profile/bootstrap selection only; no owner loop or network."""
from pathlib import Path
from types import SimpleNamespace
import json
import pytest
from teleop_v2.model import SimulationProfile
from test_candidate_runtime import rig
from browser_actions import BrowserActions
POLICY = "distinct_frame_long_poll40_lookahead1_v1"
PROFILES = Path(__file__).resolve().parents[1] / "profiles"
@pytest.mark.parametrize("stem", ["normal-teleop", "local-image"])
def test_successor_changes_only_explicit_poll_policy(stem):
    old = PROFILES / (stem + "-owner40-owned-geometry-idle-cycle16-v1-prospective.json")
    new = PROFILES / (stem + "-owner40-owned-geometry-lookahead1-v1-prospective.json")
    assert new.read_bytes() == old.read_bytes().replace(b'distinct_frame_long_poll40_idle_cycle16_v1', POLICY.encode())
    profile = SimulationProfile.load(new)
    runtime, _ = rig()
    runtime.profile = profile
    before = {side: (c.grabbed, c.generation) for side, c in runtime.supervisor.channels.items()}
    route = SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity="profile")))
    assert BrowserActions(runtime, route).bootstrap["frame_poll_policy"] == POLICY
    assert {side: (c.grabbed, c.generation) for side, c in runtime.supervisor.channels.items()} == before
@pytest.mark.parametrize("value", [POLICY+"x"])
def test_invalid_policy_rejected_in_loader_and_bypassed_bootstrap(tmp_path, value):
    raw = dict(SimulationProfile.load().raw, operator_frame_poll_policy=value)
    path = tmp_path / "invalid.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="explicit_frame_poll_policy_required"):
        SimulationProfile.load(path)
    runtime, _ = rig()
    runtime.profile.raw["operator_frame_poll_policy"] = value
    route = SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity="profile")))
    with pytest.raises(ValueError, match="explicit_frame_poll_policy_required"):
        BrowserActions(runtime, route)
def test_image_profile_keeps_exact_image_only_delta():
    def load(stem):
        return json.loads((PROFILES / (stem + "-owner40-owned-geometry-lookahead1-v1-prospective.json")).read_text())
    normal, image = load("normal-teleop"), load("local-image")
    chart = image.pop("operator_image_detail")
    assert chart == json.loads((PROFILES / "local-image-owner40-owned-geometry-idle-cycle16-v1-prospective.json").read_text())["operator_image_detail"]
    assert normal == image
