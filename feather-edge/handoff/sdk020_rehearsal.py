"""Executable fake SDK owner, not a robot driver or physical motion approval."""
from __future__ import annotations
import dataclasses
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

base = Path(__file__).resolve().parents[1]
for candidate in (base / 'ajux/src', base / 'src'):
    if candidate.exists():
        sys.path.insert(0, str(candidate))
from feather_teleop_ajux.sdk020_bridge import (
    ClockMapping, ExecutionLimits, SDK020FeedbackReader, SDK020JointBridge,
    ValidatedSegment, digest,
)
from feather_teleop_ajux.site_contract import JointMap, SiteProfile


class FakeTelemetry:
    def __init__(self, position):
        self.values = dict(p=position, v=0., t=0.)
        self.stamps = dict(p=100000., v=100000., t=100000.)  # fake milliseconds

    def get_latest_value(self, param):
        return self.values[param]

    def get_latest_timestamp(self, param):
        return self.stamps[param]


class FakeOwner:
    """Synthetic owner with a writer-shared lock and independent expiry record."""
    def __init__(self):
        names = ['Sp', 'Sr', 'Sw', 'Ep', 'Ww', 'Wr', 'Wp']
        joints = tuple(JointMap(n + letter, f'fake_{side}_{i}', side,
                               1 if side == 'left' else -1, .1 if i == 0 else 0.,
                               -1., 1., .5, 2., 20., 10.)
                       for side, letter in [('left', 'L'), ('right', 'R')]
                       for i, n in enumerate(names))
        self.profile = SiteProfile('0.2.0', '0' * 64, joints, .25, .002,
                                   maximum_field_skew_s=.005, maximum_joint_skew_s=.01)
        self.motors = {j.motor: SimpleNamespace(telemetry=FakeTelemetry(j.to_motor(0.))) for j in joints}
        self.lock = threading.Lock()  # deliberately not reentrant
        self.now = 100.01
        self.observed = dict(enabled=True, gravity_enabled=True, physical_stop=False,
                             faults=(), control_modes=dict(left='targets', right='targets'))
        self.writes, self.stops = [], []
        self.armed_expiry = None
        self.prepare_fault = None
        self.write_fault = self.stop_fault = False
        self.limits = ExecutionLimits(.075, .175, .02, .08, .01)  # fixture, not hardware defaults
        parameters = {k: dict(position='p', velocity='v', effort='t') for k in self.motors}
        self.reader = SDK020FeedbackReader(self.profile, self.motors, parameters,
                                           ClockMapping(.001, 0., .001), self.lock,
                                           lambda: self.observed)

    def advance(self, seconds, refresh=True):
        with self.lock:
            self.now += seconds
            if refresh:
                for motor in self.motors.values():
                    motor.telemetry.stamps = dict.fromkeys(('p', 'v', 't'), self.now * 1000.)
            # Synthetic owner-side expiry works even without application's tick().
            if self.armed_expiry is not None and self.now >= self.armed_expiry:
                self.bounded_stop('owner_source_expiry')

    def prepare(self, parameters, feedback, deadline, limits):
        # This toy predicate is ONLY a fault-injection fixture, not real collision checking.
        if self.prepare_fault == 'collision':
            raise ValueError('Synthetic forbidden path')
        receipt = ValidatedSegment(digest(parameters), feedback.sequence, 'a' * 64,
                                   min(deadline, self.now + .05), .03, .005, .01)
        if self.prepare_fault == 'mutation':
            parameters['positions'][next(iter(parameters['positions']))] += .1
        elif self.prepare_fault == 'hash':
            receipt = dataclasses.replace(receipt, parameters_sha256='b' * 64)
        elif self.prepare_fault == 'state':
            receipt = dataclasses.replace(receipt, feedback_sequence=feedback.sequence - 1)
        elif self.prepare_fault == 'build':
            receipt = dataclasses.replace(receipt, sdk_source_sha256='b' * 64)
        elif self.prepare_fault == 'travel':
            receipt = dataclasses.replace(receipt, wrist_travel_m=.021)
        elif self.prepare_fault == 'rotation':
            receipt = dataclasses.replace(receipt, wrist_rotation_rad=.09)
        elif self.prepare_fault == 'stop_budget':
            receipt = dataclasses.replace(receipt, stopping_s=.176)
        elif self.prepare_fault == 'expired':
            receipt = dataclasses.replace(receipt, deadline_s=self.now)
        elif self.prepare_fault == 'slow':
            self.now += .251
        self.armed_expiry = receipt.deadline_s
        return receipt

    def set_targets(self, **kwargs):
        self.writes.append(json.loads(json.dumps(kwargs)))
        if self.write_fault:
            raise OSError('Synthetic partial write failure')

    def bounded_stop(self, reason):
        self.stops.append(reason)
        self.armed_expiry = None
        if self.stop_fault:
            raise OSError('Synthetic stop failure')

    def bridge(self):
        return SDK020JointBridge(self.reader, self, sdk_version='0.2.0', sdk_source_sha256='a'*64,
                                 limits=self.limits, prepare=self.prepare,
                                 bounded_stop=self.bounded_stop, clock=lambda: self.now)

    def goals(self, value=.01):
        return {j.name: value for j in self.profile.joints}


def run():
    owner = FakeOwner()
    bridge = owner.bridge()
    checks = []
    try:
        bridge.bind_session('fake-session')
        bridge.start_watchdog()
        bridge.submit('fake-session', 1, owner.goals(), owner.now + .1)
        p = owner.writes[-1]
        assert len(p['positions']) == 14
        assert abs(p['positions']['fake_left_0'] - .11) < 1e-12
        assert abs(p['positions']['fake_right_0'] - .09) < 1e-12
        assert all(x == 0 for x in p['additional_torques'].values())
        assert 'kps' not in p and 'kds' not in p
        checks.append('both-arm SDK parameter mapping, one gravity owner, gains preserved')
        owner.advance(.051)
        assert 'owner_source_expiry' in owner.stops
        bridge.tick()
        assert not bridge.state()['active']
        checks.append('independent owner expiry and application hold')
        owner.advance(.01)
        bridge.submit('fake-session', 2, owner.goals(.02), owner.now + .1)
        bridge.stop('disconnect')
        assert owner.stops[-1] == 'disconnect'
        checks.append('latest fresh target after hold, disconnect stop')
        owner.advance(.3, refresh=False)
        try:
            bridge.submit('fake-session', 3, owner.goals(), owner.now + .1)
        except ValueError:
            checks.append('cached encoder values expire despite new reader frames')
        else:
            raise AssertionError('stale measurements accepted')
        return dict(scope='Injected fake SDK 0.2.0 API rehearsal, no SDK import/hardware/network',
                    execution_authorized=False, checks=checks, events=bridge.events,
                    state=bridge.state(), sdk_calls=len(owner.writes))
    finally:
        bridge.close()


if __name__ == '__main__':
    print(json.dumps(run(), indent=2))
