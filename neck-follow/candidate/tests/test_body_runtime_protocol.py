"""A standalone owner retains body controls and the existing native input lane."""
from types import SimpleNamespace
import pytest
from teleop_v2.body_runtime_protocol import BODY_CONTROL_API, is_body_runtime
from teleop_v2.loopback import NATIVE_ACTION_FRAME_POLICY
from test_ingress_history import setup
from browser_actions import BrowserActions
from native_route import action_handoff_for


@pytest.mark.parametrize("binding", ["direct-stick-r3-robot-relative-v1", "direct-stick-robot-relative-v1"])
def test_standalone_owner_uses_body_dispatch_and_publishes_existing_controls(binding):
    rig, *_ = setup()
    selected = []
    dispatcher = object()
    runtime = SimpleNamespace(
        body_control_api=BODY_CONTROL_API, supervisor=rig.s,
        profile=SimpleNamespace(raw={"operator_selection_policy":"direct_proximity_v1"}),
        configuration=SimpleNamespace(arm_control_policy="ik_position_v1",
            controls=SimpleNamespace(binding=binding)),
        dispatcher=lambda selection: selected.append(selection) or dispatcher)
    route = SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity="camera")))
    enabled_before = rig.s.operator_enabled
    actions = BrowserActions(runtime, route)
    assert actions.dispatcher is dispatcher and selected == [actions.selection]
    assert actions.bootstrap["requires_enable"] is True
    assert actions.bootstrap["feedback_schema"] == "operator-feedback-v2"
    assert actions.bootstrap["body_controls"] == binding
    assert actions.bootstrap["view_placement_policy"] == "gravity-centered-capture-v1"
    assert action_handoff_for(runtime) == NATIVE_ACTION_FRAME_POLICY
    assert rig.s.operator_enabled is enabled_before


@pytest.mark.parametrize("marker", [True, 1, "unknown", {}, []])
def test_unknown_body_interface_cannot_silently_fall_back_to_arm_only(marker):
    runtime = SimpleNamespace(body_control_api=marker)
    with pytest.raises(ValueError, match="unsupported_body_control_api"):
        action_handoff_for(runtime)


def test_arm_only_object_retains_its_existing_route():
    runtime = SimpleNamespace()
    assert not is_body_runtime(runtime)
    assert action_handoff_for(runtime) is None
