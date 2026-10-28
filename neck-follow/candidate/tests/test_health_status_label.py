"""R28: lost viewing/clock authority is Hold; genuine health faults stay Fault."""
import pytest
from test_domain import Rig
from teleop_v2.domain import MotionMode

@pytest.mark.parametrize('field', ['focused', 'clock_valid'])
@pytest.mark.parametrize('calibrated', [False, True])
def test_settled_authority_loss_reports_hold_without_granting_motion(field, calibrated):
    r = Rig(); r.s.calibrated = calibrated
    r.s.set_health(r.now, **{field: False})
    stamps = {side: r.s.stamp(side) for side in r.s.channels}
    assert r.s.status_label == 'Holding'
    assert r.s.healthy and not getattr(r.s, field)
    assert not r.s.calibrate('operator', r.s.session_epoch, r.now)
    assert all(not c.grabbed and c.mode == MotionMode.HOLDING for c in r.s.channels.values())
    assert stamps == {side: r.s.stamp(side) for side in r.s.channels}

@pytest.mark.parametrize('field', ['focused', 'clock_valid'])
def test_fault_and_stop_priority_survive_authority_loss(field):
    r = Rig(); r.s.set_health(r.now, healthy=False, **{field: False})
    assert r.s.status_label == 'Fault'
    r.s.button_b(True, 'operator', r.s.session_epoch, r.now)
    assert r.s.status_label == 'Stopping'
    r.refresh(frame=False)
    if field == 'clock_valid':
        assert not r.s.mark_rest('left', r.seq['left'], r.now, braking_reference_complete=True)
        assert r.s.status_label == 'Stopping'
        r.s.set_health(r.now, clock_valid=True)
        r.refresh(frame=False)
    r.rest()
    assert r.s.status_label == 'Stopped' 
