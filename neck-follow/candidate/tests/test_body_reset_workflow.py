"""Stop/reset cannot require first performing an Enable that Stop forbids."""
from test_body_runtime import configuration,OwnerRig,inputs


def test_stop_before_first_enable_can_reset_with_fresh_health_rest_and_neutral_inputs(configuration):
    rig=OwnerRig(configuration)
    try:
        rig.advance(20)
        assert not rig.s.operator_enabled and not rig.s.calibrated
        assert rig.state('b',True).accepted
        rig.advance(10);assert rig.state('b',False).accepted
        rig.advance(5)
        assert rig.s.stop_latched and rig.runtime.at_rest(rig.now)
        ack=rig.state('b',True)
        assert ack.accepted,ack
        for _ in range(75):
            rig.advance();assert rig.state('b',True).accepted
        ack=rig.state('b',False)
        assert ack.accepted and ack.reason=='reset_acknowledged',ack
        assert not rig.s.stop_latched and not rig.s.operator_enabled and not rig.s.calibrated
        assert not rig.runtime.plant.support_enabled and rig.runtime.stats['commits']==0
        # Reset's new calibration revision retires the old health leases.
        stale=rig.state('y',False)
        assert not stale.accepted and stale.reason=='y_authority_unavailable'
        assert not rig.s.operator_enabled and not rig.runtime.plant.support_enabled
        rig.advance()  # Acquire and acknowledge health in the new revision.
        # Reset grants no support/motion. A separate fresh Y is still needed.
        assert rig.state('y',False).accepted
        assert rig.state('y',True).reason=='enable_acknowledged'
        assert rig.s.operator_enabled and not rig.s.calibrated
    finally:rig.close()
