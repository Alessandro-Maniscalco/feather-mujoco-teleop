"""Minimal rejoin fences with an actual simulated owner and synthetic input."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'neck-follow/candidate/tools'))
from browser_document import BrowserRejoin
from fault_probes import enabled_probe
from rejoin_recovery import MinimalRejoinRecovery
from session_recovery import DataFailure
from teleop_v2.body_inputs import BodyControls
from teleop_v2.domain import SourceTime


def notice(runtime):
    now = time.monotonic_ns()
    return BrowserRejoin(runtime.supervisor.session_epoch, 123, now,
        'a' * 32, 'b' * 32, now - 600_000_000, now - 100_000_000)


def retire(runtime):
    runtime.retire_dispatcher(runtime.actions)


def reach_rest(probe, gate):
    for _ in range(50):
        probe.cycle(health=False)
        if gate.advance_rest(time.monotonic_ns()): return
    pytest.fail('measured_rest_not_reached')


@pytest.mark.parametrize('stop_first', [False, True])
def test_rejoin_fences_old_authority_and_builds_fresh_disarmed_session(stop_first):
    with enabled_probe() as p:
        r = p.rt; s = r.supervisor
        old = p.target('left'); p.target('right')
        old_session, old_clock = s.session_epoch, s.source_clock_epoch
        generations = {side: c.generation for side, c in s.channels.items()}
        if stop_first: assert p.fixture.state('b', True).accepted
        stop_generation = s.stop_generation
        before = r.last_observation.simulation_time_s
        gate = MinimalRejoinRecovery(r, notice(r)); retire(r)
        assert not s.connected and not s.operator_enabled and not s.calibrated and not s.healthy
        assert r.plant.support_enabled and not r.faults
        assert all(not c.grabbed and c.latest is None and c.generation > generations[side]
                   for side, c in s.channels.items())
        assert not s.submit_intent(old, time.monotonic_ns())
        reach_rest(p, gate)
        context = gate.begin_fresh_session(time.monotonic_ns())
        assert context and s.connected and not s.operator_enabled and not s.clock_valid
        assert s.session_epoch != old_session and s.source_clock_epoch != old_clock
        assert r.body_inputs.clock_epoch == s.source_clock_epoch
        now = time.monotonic_ns()
        controls = BodyControls((0., 0.), (0., 0.), False, False)
        args = dict(context=r._body_context(), base_ready=False, torso_ready=False)
        assert not r.body_inputs.update(controls, SourceTime(old_clock, now, now, now + 1_000_000_000), 1, now, **args)
        assert r.body_inputs.update(controls, SourceTime(s.source_clock_epoch, now, now, now + 1_000_000_000), 1, now, **args)
        assert s.stop_latched == stop_first and s.stop_generation == stop_generation
        assert r.last_observation.simulation_time_s > before and r.plant.support_enabled
        assert not s.submit_intent(old, time.monotonic_ns())
        r.dispatcher(lambda *a: None)
        s.set_health(time.monotonic_ns(), clock_valid=True)
        route = NS(runtime=r, health_fault=None, ready=True, counts={'decoded': 2})
        view = NS(ready=NS(is_set=lambda: True), process=NS(exitcode=None), encoder=NS(process=NS(exitcode=None)))
        assert gate.admit_ready(route, view, time.monotonic_ns())
        assert s.healthy and not s.operator_enabled and not s.calibrated
        assert all(not c.grabbed and c.latest is None for c in s.channels.values())
        assert s.disconnect(s.session_epoch, time.monotonic_ns())
        assert not s.connect('operator', old_session, time.monotonic_ns(), authenticated=True)


@pytest.mark.parametrize('failure', ['prior_fault', 'new_fault', 'deadline', 'stop_change', 'owned_death'])
def test_rejoin_blocks_faults_deadline_and_stop_changes(failure):
    with enabled_probe() as p:
        r = p.rt; now = time.monotonic_ns()
        if failure == 'prior_fault': r.external_fault('prior', now)
        event = DataFailure('operator', r.supervisor.session_epoch, 123, time.monotonic_ns()) if failure == 'owned_death' else notice(r)
        gate = MinimalRejoinRecovery(r, event); retire(r)
        if failure == 'new_fault': r.external_fault('new', time.monotonic_ns())
        if failure == 'deadline': gate.deadline_ns = time.monotonic_ns()
        if failure == 'stop_change': r.supervisor.stop_generation += 1
        assert not gate.advance_rest(time.monotonic_ns())
        assert gate.phase == 'blocked' and not r.supervisor.healthy
        if failure in ('prior_fault', 'new_fault', 'owned_death'): assert r.faults


def test_block_disconnects_before_dispatcher_retirement():
    from session_data import SessionData
    r = NS(supervisor=NS(healthy=True, connected=True, session_epoch='new'))
    def fault(reason, now): r.supervisor.healthy = False
    def disconnect(session, now):
        assert session == 'new'; r.supervisor.connected = False
    r.external_fault = fault; r.supervisor.disconnect = disconnect
    route = NS(retired=False)
    def retire():
        assert not r.supervisor.connected and not r.supervisor.healthy and route.retired
    session = SessionData.__new__(SessionData)
    session.phase = 'starting'; session._record = lambda *a, **kw: None
    session.runtime = r; session.route = route; session.actions = NS(retire=retire)
    session.disconnect_on_block = True
    session._block('test')
    assert session.phase == 'blocked' and route.retired


def test_substep_notice_fences_before_pumping_an_old_route():
    import threading
    from session_data import SessionData
    session = SessionData.__new__(SessionData)
    session.owner_thread = threading.get_ident(); session.closed = False; session.phase = 'active'
    event = object(); seen = []
    session._document_notice = lambda now: event
    session.watch = NS(death=lambda: None)
    session._begin = lambda actual: seen.append(actual)
    session.route = NS(poll=lambda *a, **kw: pytest.fail('retired route pumped'))
    session.poll_preview_health(time.monotonic_ns())
    assert seen == [event]


def test_cleanup_continues_after_watch_and_request_close_failures():
    import threading
    from session_data import SessionData
    completed = []
    def fail(): raise RuntimeError('injected cleanup failure')
    class History(list):
        def receipt(self): return {}
    session = SessionData.__new__(SessionData)
    session.owner_thread = threading.get_ident(); session.closed = False; session.disconnect_on_block = True
    session.watch = NS(close=fail)
    transport = NS(request_close=fail, wait_close=lambda **kw: completed.append('wait'))
    session.route = NS(transport=transport, close=lambda: completed.append('route'))
    session.view = NS(close=lambda: completed.append('view'))
    session.view_start = session.builder = session.retired = None
    session.data_executor = NS(close=lambda: completed.append('executor'))
    session.rows = History()
    result = session.close()
    assert result['watch']['cleanup_error_type'] == 'RuntimeError'
    assert result['request_close']['cleanup_error_type'] == 'RuntimeError'
    assert completed == ['wait', 'view', 'route', 'executor']


def test_session_start_failure_closes_the_owned_watch(monkeypatch, tmp_path):
    import session_data
    class Route: pass
    class Actions: pass
    class View: pass
    r = NS(); route = Route(); route.runtime = r
    route.camera_mount = None; route.render = NS(profile=None)
    route.transport = NS(video_max_bitrate=3_000_000)
    actions = Actions(); actions.runtime = r; actions.route = route
    closed = []
    monkeypatch.setattr(session_data, 'NativeRoute', Route)
    monkeypatch.setattr(session_data, 'BrowserActions', Actions)
    monkeypatch.setattr(session_data, 'OperatorView', View)
    monkeypatch.setattr(session_data, 'client_identity', lambda assets: None)
    monkeypatch.setattr(session_data, 'OwnedDataWatch', lambda *a: NS(close=lambda: closed.append(True)))
    def fail(): raise RuntimeError('executor_start_failure')
    monkeypatch.setattr(session_data, 'DataExecutor', fail)
    with pytest.raises(RuntimeError, match='executor_start_failure'):
        session_data.SessionData(r, route, actions, View(), tmp_path, {})
    assert closed == [True]
