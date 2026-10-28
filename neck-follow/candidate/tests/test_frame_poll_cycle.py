"""Admission/bootstrap and exact normal/image successor delta; no owner loop."""
from pathlib import Path
from types import SimpleNamespace
import json
import pytest
from teleop_v2.model import SimulationProfile
from test_candidate_runtime import rig
from browser_actions import BrowserActions

POLICY = "distinct_frame_long_poll40_idle_cycle16_v1"
ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / "profiles"

@pytest.mark.parametrize("stem", ["normal-teleop", "local-image"])
def test_named_successor_changes_only_explicit_poll_policy(stem):
    old = PROFILES / (stem + "-owner40-owned-geometry-v1-prospective.json")
    new = PROFILES / (stem + "-owner40-owned-geometry-idle-cycle16-v1-prospective.json")
    assert new.read_bytes() == old.read_bytes().replace(
        b'"operator_frame_poll_policy": "distinct_frame_long_poll40_v1"',
        b'"operator_frame_poll_policy": "distinct_frame_long_poll40_idle_cycle16_v1"')
    profile = SimulationProfile.load(new)
    assert profile.raw["operator_frame_poll_policy"] == POLICY
    runtime, _ = rig()
    runtime.profile = profile
    before = {side: (c.grabbed, c.generation) for side, c in runtime.supervisor.channels.items()}
    route = SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity="profile")))
    actions = BrowserActions(runtime, route)
    assert actions.bootstrap["frame_poll_policy"] == POLICY
    assert {side: (c.grabbed, c.generation) for side, c in runtime.supervisor.channels.items()} == before

def test_new_image_profile_retains_exact_motor_off_chart_delta():
    def read(stem):
        return json.loads((PROFILES / (stem + "-owner40-owned-geometry-idle-cycle16-v1-prospective.json")).read_text())
    normal, image = read("normal-teleop"), read("local-image")
    chart = image.pop("operator_image_detail")
    old_chart = json.loads((PROFILES / "local-image-owner40-owned-geometry-v1-prospective.json").read_text())["operator_image_detail"]
    assert chart == old_chart
    assert normal == image

@pytest.mark.parametrize("value", [POLICY + "x", "distinct_frame_long_poll40_idle_cycle0_v1", "", None, True, 40, [], {}])
def test_invalid_successors_rejected_in_loader_and_bypassed_bootstrap(tmp_path, value):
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
