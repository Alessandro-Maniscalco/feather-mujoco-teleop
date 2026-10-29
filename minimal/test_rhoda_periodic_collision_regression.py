"""Regression: gate-less Rhoda interval checks must not bind pursuit to a hazard/stale sample.

rhoda_readback is imported from PYTHONPATH (checkout minimal/ or the patched copy first).
S05: ordinary pursuit needs clear coverage strictly younger than 120 ms from original acquisition;
missing evidence (async monitor samples without their collision_gate originals) is never a pass.
"""
import numpy as np
import pytest
import rhoda_readback
from rhoda_readback import interval_checks


def fixture(*, accepted=True, age_ns=42_000_000, monitor_sample=False, phase='enabled', supported=True):
    sample_ns = 1_000_000_000
    fence = sample_ns + age_ns - 2_000_000
    acquired = fence + 2_000_000
    src = dict(original_ns=fence - 10_000_000, earliest_ns=fence - 10_000_000,
               latest_ns=fence - 10_000_000, proof_expires_ns=fence + 1_000_000_000)
    pursuit = dict(group='left', mode='pursuit', source=src, deadline_ns=src['earliest_ns'] + 200_000_000)
    row = dict(physics_revision=2, original_ns=acquired, authority=[pursuit], operation={'phase': phase},
               flags={'owner_support_enabled': supported}, owner_cycle_index=7)
    event = dict(kind='minimal_collision_sample', revision=1, sample_ns=sample_ns, checked_ns=fence,
                 result=dict(accepted=accepted, reason='clear' if accepted else 'collision_threshold',
                             snapshot='measured'))
    if monitor_sample:
        event.update(coverage=dict(hold=not accepted), monitor=dict(monitor_epoch='e'))
    return [row], [np.array([1, sample_ns, fence, 2, acquired])], [event]


def binding(*args, **kwargs):
    return interval_checks(*fixture(*args, **kwargs))[0]['periodic_collision_original_sample_binding']


def test_clear_fresh_gateless_pursuit_still_binds():
    assert binding() is True


def test_hazard_sample_never_binds_ordinary_pursuit():
    assert binding(accepted=False) is False


@pytest.mark.parametrize('age_ns,expected', [(119_999_999, True), (120_000_000, False), (200_000_000, False)])
def test_gateless_pursuit_coverage_strictly_younger_than_120ms(age_ns, expected):
    assert binding(age_ns=age_ns) is expected


def test_async_monitor_samples_without_gate_originals_are_missing_evidence():
    assert binding(monitor_sample=True) is False


def test_supported_hold_after_hazard_without_pursuit_still_binds():
    rows, boundaries, events = fixture(accepted=False)
    rows[0]['authority'][0]['mode'] = 'hold'
    assert interval_checks(rows, boundaries, events)[0]['periodic_collision_original_sample_binding'] is True


def test_no_supported_cycle_is_never_vacuous_pass():
    assert binding(supported=False) is False
