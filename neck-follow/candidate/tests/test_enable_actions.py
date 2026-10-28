"""Original JSON -> authenticated owner -> Y gesture -> authoritative ACK.

Virtual observations/support confirmation, not a MuJoCo park qualification.
"""
import pytest
from teleop_v2.actions import ActionDispatcher, encode_ack, decode_ack
from teleop_v2.domain import MS
from test_actions import ActionRig


class OperationRig(ActionRig):
    def __init__(self, support=True):
        super().__init__(require_enable=True)
        self.support = support
        self.requests = []
        self.dispatcher = ActionDispatcher(self.s, select=lambda *args: None,
                                           operation_handler=self.operation)
        self.heartbeat_inputs()

    def operation(self, request, now_ns):
        self.requests.append(request)
        if request.kind == 'enable':
            return self.s.enable_operation('operator', self.s.session_epoch,
                                            now_ns, support_enabled=self.support)
        return self.s.disable_operation('operator', self.s.session_epoch, now_ns)

    def pulse(self, pressed, milliseconds=50):
        self.refresh(self.now + milliseconds * MS)
        # The independently ticking owner expires leases before this fixture
        # constructs packets stamped with the resulting current authority.
        self.dispatcher.tick(self.now)
        self.rest()
        self.heartbeat_inputs()
        return self.state('y', pressed)

    def enable(self):
        assert self.pulse(False).accepted
        ack = self.pulse(True)
        assert ack.accepted and ack.reason == 'enable_acknowledged'
        assert self.s.operator_enabled and not self.s.calibrated
        return ack


def test_disabled_start_requires_a_release_and_fresh_enable_with_support_ack():
    r = OperationRig()
    assert not r.s.operator_enabled
    for _ in range(70):
        assert r.pulse(True).reason == 'y_disabled'
    assert not r.requests
    ack = r.enable()
    assert decode_ack(encode_ack(ack)) == ack
    assert all(not c.grabbed and c.latest is None and c.anchor is None
               for c in r.s.channels.values())


def test_enable_press_cannot_disable_and_disable_release_cannot_enable():
    r = OperationRig()
    r.enable()
    for _ in range(70):
        assert r.pulse(True).reason == 'y_enabled'
    assert len(r.requests) == 1
    r.pulse(False)
    assert r.pulse(True).reason == 'y_enabled'
    for _ in range(59):
        assert r.pulse(True).reason == 'y_enabled'
    ack = r.pulse(True)
    assert ack.accepted and ack.reason == 'disable_requested'
    assert [x.kind for x in r.requests] == ['enable', 'disable']
    assert not r.s.operator_enabled
    for _ in range(10):
        assert r.pulse(True).reason == 'y_disabled'
    r.pulse(False)
    assert not r.s.operator_enabled


def test_missing_actuator_support_confirmation_never_acknowledges_enable():
    r = OperationRig(support=False)
    r.pulse(False)
    ack = r.pulse(True)
    assert not ack.accepted and ack.reason == 'enable_rejected'
    assert not r.s.operator_enabled
    r.support = True
    for _ in range(70):
        r.pulse(True)
    assert not r.s.operator_enabled  # no delayed automatic retry
    r.enable()


@pytest.mark.parametrize('fault', ['focus', 'tracking', 'source_gap', 'short_hold'])
def test_interrupted_disable_hold_requires_a_new_release_and_press(fault):
    r = OperationRig()
    r.enable()
    r.pulse(False)
    r.pulse(True)
    for _ in range(58):
        r.pulse(True)
    if fault == 'source_gap':
        r.pulse(True, milliseconds=200)
    elif fault == 'short_hold':
        r.pulse(False)
    else:
        r.refresh(r.now + MS)
        r.state('focus' if fault == 'focus' else 'tracking', False,
                'global' if fault == 'focus' else 'left')
    for _ in range(70):
        r.pulse(True)
    # For short_hold the repeated true samples are a genuinely NEW physical
    # press, and may complete its own hold; the old press never carries over.
    if fault != 'short_hold':
        assert [x.kind for x in r.requests] == ['enable']
        assert r.s.operator_enabled
    else:
        assert r.requests[-1].edge_original_ns > r.requests[0].edge_original_ns


def test_stop_wins_over_y_and_y_cannot_clear_its_latch():
    r = OperationRig()
    r.pulse(False)
    assert r.state('b', True).accepted
    for _ in range(70):
        ack = r.pulse(True)
        assert not ack.accepted
    assert r.s.stop_latched and not r.s.operator_enabled
    assert not r.requests


def test_wrong_operator_cannot_enable_or_renew_y_continuity():
    r = OperationRig()
    r.pulse(False)
    r.refresh(r.now + MS)
    action = r.action('y', pressed=True, edge_generation=1, edge_source_ns=r.now)
    assert r.send(action, authenticated_participant='unrelated') is None
    assert not r.s.operator_enabled and not r.requests


def test_legacy_profile_explicitly_rejects_new_enable_capability():
    r = ActionRig()
    ack = r.state('y', False)
    assert not ack.accepted and ack.reason == 'enable_workflow_unavailable'


@pytest.mark.parametrize('kind,channel', [('focus', 'global'), ('tracking', 'left')])
def test_coalesced_loss_and_recovery_cannot_preserve_disable_hold(kind, channel):
    r = OperationRig()
    r.enable()
    r.pulse(False)
    r.pulse(True)
    for _ in range(58):
        r.pulse(True)
    r.refresh(r.now + MS)
    previous = r.states[(kind, channel)]
    edge = previous[1] + 2
    # One cumulative current-true packet proves an intervening loss.
    ack = r.send(r.action(kind, channel, pressed=True,
                         edge_generation=edge, edge_source_ns=r.now))
    assert ack.accepted
    r.states[(kind, channel)] = (True, edge, r.now)
    for _ in range(70):
        r.pulse(True)
    assert [x.kind for x in r.requests] == ['enable']
    assert r.s.operator_enabled
