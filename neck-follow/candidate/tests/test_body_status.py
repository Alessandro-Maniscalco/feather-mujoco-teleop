"""Complete-body presentation of independent braking, separate from authority."""
from types import SimpleNamespace
import pytest
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.domain import MotionMode
from test_domain import Rig


def owner(rig, auxiliary="hold"):
    runtime = BodyRuntime.__new__(BodyRuntime)
    runtime.supervisor = rig.s
    runtime.plant = SimpleNamespace(support_enabled=True)
    runtime.operations = SimpleNamespace(parking=False, phase="enabled")
    names = {MotionMode.ACTIVE: "pursuit", MotionMode.BRAKING: "braking", MotionMode.HOLDING: "hold"}
    runtime.body = SimpleNamespace(mode=lambda name: names[rig.s.channels[name].mode] if name in rig.s.channels else auxiliary if name == "head" else "hold")
    runtime.wheels = SimpleNamespace(reference=SimpleNamespace(mode="hold"))
    rig.s.auxiliary_motion_mode = runtime._motion_mode
    return runtime


@pytest.mark.parametrize("continuing", ["left", "right", "head", None])
def test_normal_arm_release_does_not_claim_a_global_stop(continuing):
    rig = Rig()
    released = "right" if continuing == "left" else "left"
    rig.active(released)
    if continuing in ("left", "right"):
        rig.active(continuing)
    runtime = owner(rig, "pursuit" if continuing == "head" else "hold")
    assert rig.s.grip(released, False, "operator", rig.s.session_epoch, rig.now)
    assert rig.s.channels[released].mode == MotionMode.BRAKING
    assert not rig.s.stop_latched
    assert runtime.status_label == ("Active" if continuing else "Holding")
    # Reading the label neither changes the finite brake nor restores a grab.
    assert rig.s.channels[released].mode == MotionMode.BRAKING
    assert not rig.s.channels[released].grabbed


def test_stop_still_reports_stopping_then_only_measured_rest_reports_stopped():
    rig = Rig(); rig.active()
    runtime = owner(rig)
    rig.s.button_b(True, "operator", rig.s.session_epoch, rig.now)
    assert runtime.status_label == "Stopping"
    rig.refresh(); rig.rest()
    assert runtime.status_label == "Stopped"


@pytest.mark.parametrize("state,expected", [("disconnected", "Disconnected"), ("fault", "Fault"), ("focus", "Holding"), ("parking", "Parking"), ("disabled", "Holding")])
def test_global_lifecycle_precedes_independent_group_activity(state, expected):
    rig = Rig(); rig.active(); runtime = owner(rig, "pursuit")
    if state == "disconnected": rig.s.connected = False
    elif state == "fault": rig.s.healthy = False
    elif state == "focus": rig.s.focused = False
    elif state == "parking": runtime.operations.parking = True
    elif state == "disabled": rig.s.operator_enabled = False
    assert runtime.status_label == expected



def test_pending_reset_remains_resuming_and_restores_no_motion():
    rig = Rig(); runtime = owner(rig)
    rig.stop_and_rest()
    assert rig.reset_gesture() is not None
    assert runtime.status_label == "Resuming"
    assert rig.s.stop_latched
    assert not any(c.grabbed for c in rig.s.channels.values())



def test_invalid_clock_cannot_report_active_during_independent_braking():
    rig = Rig(); rig.active("left"); rig.active("right")
    runtime = owner(rig)
    rig.s.grip("left", False, "operator", rig.s.session_epoch, rig.now)
    rig.s.clock_valid = False
    assert runtime.status_label == "Stopping"  # Preserve prior global expiry status.

def test_retained_support_without_operator_permission_is_holding_not_motor_off():
    rig=Rig();runtime=owner(rig)
    rig.s.operator_enabled=False
    assert runtime.plant.support_enabled
    assert runtime.status_label=='Holding'
    assert not rig.s.operator_enabled and runtime.plant.support_enabled
