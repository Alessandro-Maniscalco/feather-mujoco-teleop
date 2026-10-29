"""Programme failures keep existing braking and leave bounded diagnostics."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
import pytest
from native_execution import NativeExecution, GROUPS, NAMES, IX


def executor(group, stage):
    refs = [SimpleNamespace(mode='hold', deadline_ns=2_000_000_000) for _ in range(6)]
    refs[group].mode = 'pursuit'
    body = SimpleNamespace(_refs=dict(zip(GROUPS, refs)), _revisions=dict.fromkeys(GROUPS, 0))
    wheels = SimpleNamespace(reference=refs[5], revision=0)
    def brake(name):
        refs[NAMES.index(name)].mode = 'braking'
        body._revisions[name] += 1
    body.brake = Mock(side_effect=brake)
    wheels.brake = Mock(side_effect=lambda: setattr(refs[5], 'mode', 'braking'))
    previous, source = object(), object()
    rt = SimpleNamespace(body=body, wheels=wheels, plant=None, collision_recovery=False,
        supervisor=SimpleNamespace(stop_latched=False), operations=SimpleNamespace(parking=False),
        sources=dict.fromkeys(GROUPS, source), wheel_source=source,
        budgets=dict.fromkeys(GROUPS, 400_000_000), wheel_budget=400_000_000,
        events=deque(maxlen=256))
    lib = SimpleNamespace(driver_generation=Mock(return_value=7),
        driver_install=Mock(return_value=1 if stage == 'install' else 0), driver_health=Mock())
    native = NativeExecution.__new__(NativeExecution)
    native.rt, native.driver = rt, SimpleNamespace(ctx=None, lib=lib, signal=Mock())
    native.sent, native.sources, native.sequence = [None]*6, [previous]*6, 0
    native.feedback = lambda: (np.full(6, 3_000_000_000, dtype=np.int64), 3_000_000_000)
    def export(ref, index):
        if stage == 'export': raise ValueError('injected_export_failure')
        return np.zeros((len(np.arange(23)[IX[index]]), 64))
    native.export = export
    return native, refs, previous, source


@pytest.mark.parametrize('group', [0, 5])
@pytest.mark.parametrize('stage', ['export', 'install'])
def test_rejected_programme_brakes_and_records_original_attempt(group, stage):
    native, refs, previous, source = executor(group, stage)
    native.flush()
    assert refs[group].mode == 'braking'
    assert len(native.rt.events) == 1
    event = native.rt.events[0]
    assert event['kind'] == 'native_programme_rejected'
    assert (event['group'], event['stage'], event['sequence']) == (NAMES[group], stage, 1)
    assert event['deadline_ns'] == 2_000_000_000 and event['now_ns'] > 0
    if stage == 'install':
        assert event['rejected'] == 1 and event['meta'][0:2] == (2_000_000_000, 400_000_000)
        assert native.sources[group] is previous
    else:
        assert event['error'] == 'ValueError' and not native.driver.lib.driver_install.called


def test_successful_programme_creates_no_failure_event():
    native, refs, previous, source = executor(0, 'success')
    native.flush()
    assert refs[0].mode == 'pursuit' and not native.rt.events
    assert native.sources[0] is source
