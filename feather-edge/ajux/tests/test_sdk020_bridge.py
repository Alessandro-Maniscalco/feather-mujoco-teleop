"""Qualification of adapter behavior against an injected owner, never hardware."""
import dataclasses
import importlib.util
from pathlib import Path
import pytest

spec = importlib.util.spec_from_file_location('sdk020_rehearsal', Path(__file__).parents[2]/'handoff/sdk020_rehearsal.py')
fixture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)
from feather_teleop_ajux.sdk020_bridge import ClockMapping, ExecutionLimits, SDK020FeedbackReader, SDK020JointBridge


@pytest.fixture
def rig():
    owner = fixture.FakeOwner()
    bridge = owner.bridge()
    bridge.bind_session('operator')
    bridge.start_watchdog()
    yield owner, bridge
    bridge.close()


def submit(owner, bridge, sequence=1, goals=None, deadline=None, session='operator'):
    bridge.submit(session, sequence, owner.goals() if goals is None else goals,
                  owner.now+.1 if deadline is None else deadline)


def test_rehearsal():
    assert len(fixture.run()['checks']) == 4


def test_no_sdk_import_lifecycle_or_enable_on_attachment(monkeypatch):
    import builtins
    original = builtins.__import__
    def guard(name, *args, **kwargs):
        if name.startswith('feathersdk'):
            raise AssertionError('Hardware SDK imported')
        return original(name, *args, **kwargs)
    monkeypatch.setattr(builtins, '__import__', guard)
    owner = fixture.FakeOwner()
    bridge = owner.bridge()
    assert len(bridge.observe()) == 14 and not owner.writes and not owner.stops
    bridge.close()


def test_watchdog_is_mandatory():
    owner=fixture.FakeOwner();bridge=owner.bridge();bridge.bind_session('operator')
    try:
        with pytest.raises(RuntimeError, match='watchdog'):submit(owner, bridge)
        assert not owner.writes
    finally:bridge.close()


def test_both_arm_mapping_and_feedback_units(rig):
    owner, bridge = rig
    submit(owner, bridge)
    write = owner.writes[-1]
    assert len(write['positions']) == 14
    assert write['positions']['fake_left_0'] == pytest.approx(.11)
    assert write['positions']['fake_right_0'] == pytest.approx(.09)
    assert all(v == 0 for v in write['additional_torques'].values())
    assert 'kps' not in write and 'kds' not in write
    assert all(v == .5 for v in write['max_velocities'].values())
    assert all(v == 0. for v in bridge.state()['joints'].values() for v in [v['position_rad']])


@pytest.mark.parametrize('fault', ['collision','mutation','hash','state','build','travel','rotation','stop_budget','expired','slow'])
def test_exact_path_receipt_faults_block_writes(rig, fault):
    owner, bridge = rig
    owner.prepare_fault = fault
    with pytest.raises(ValueError):submit(owner, bridge)
    assert not owner.writes and not bridge.state()['active']


@pytest.mark.parametrize('fault', ['position','velocity','effort','stale_field','missing','nan','future','forged_cache'])
def test_bad_encoder_frame_stops_previous_motion(rig, fault):
    owner, bridge = rig
    submit(owner, bridge)
    motor = next(iter(owner.motors.values())).telemetry
    if fault == 'position':motor.values['p'] = 10.
    elif fault == 'velocity':motor.values['v'] = .51
    elif fault == 'effort':motor.values['t'] = 10.1
    elif fault == 'stale_field':motor.stamps['t'] = 99000.
    elif fault == 'missing':del motor.values['t']
    elif fault == 'nan':motor.values['p'] = float('nan')
    elif fault == 'future':motor.stamps['p'] = 101000.
    else: motor.values['p'] += .001
    with pytest.raises((ValueError, KeyError)):bridge.observe()
    assert owner.stops == ['feedback_rejected'] and not bridge.state()['active']
    assert not bridge.state()['motion_ready']


@pytest.mark.parametrize('change', [dict(enabled=False),dict(gravity_enabled=False),dict(physical_stop=True),
    dict(faults=('motor_overtemp',)),dict(control_modes=dict(left='impedance',right='targets'))])
def test_observed_modes_inhibit_motion(rig, change):
    owner, bridge = rig
    submit(owner, bridge)
    owner.observed.update(change)
    bridge.observe()
    assert owner.stops == ['feedback_inhibited']
    with pytest.raises(ValueError):submit(owner, bridge, 2)


def test_source_deadline_and_owner_expiry(rig):
    owner, bridge = rig
    submit(owner, bridge)
    owner.advance(.051)
    assert owner.stops == ['owner_source_expiry']  # no app tick required
    bridge.tick()
    assert not bridge.state()['active']


@pytest.mark.parametrize('gap', [.075,.100,.500,1.99,2.00])
def test_gap_brakes_without_waiting_for_selection_timeout(rig, gap):
    owner, bridge = rig
    submit(owner, bridge)
    owner.armed_expiry = None  # separately exercise application watchdog fallback
    owner.advance(gap)
    bridge.tick()
    assert owner.stops == ['source_expiry'] and not bridge.state()['active']


def test_shorter_input_gap_than_segment_expiry(rig):
    owner, bridge = rig
    bridge.limits = dataclasses.replace(owner.limits, input_gap_s=.02)
    submit(owner, bridge)
    owner.advance(.021)
    bridge.tick()
    assert owner.stops == ['input_gap']


def test_partial_target_write_failure_requests_stop(rig):
    owner, bridge = rig
    owner.write_fault = True
    with pytest.raises(OSError):submit(owner, bridge)
    assert len(owner.writes) == 1 and owner.stops == ['command_rejected_or_write_failed']


def test_stop_failure_latches_and_cannot_be_cleared_by_new_session(rig):
    owner, bridge = rig
    submit(owner, bridge)
    owner.stop_fault = True
    with pytest.raises(RuntimeError, match='outcome unknown'):bridge.stop()
    assert bridge.state()['fault'] == 'bounded_stop_failed'
    with pytest.raises(RuntimeError):bridge.bind_session('new-operator')
    with pytest.raises(RuntimeError):submit(owner, bridge, 2)


def test_session_change_stops_and_rejects_old_packets(rig):
    owner, bridge = rig
    submit(owner, bridge)
    bridge.bind_session('new-operator')
    assert owner.stops == ['session_change']
    with pytest.raises(ValueError):submit(owner, bridge, 2)
    submit(owner, bridge, session='new-operator')
    with pytest.raises(ValueError):submit(owner, bridge, session='new-operator')


def test_latest_goal_after_hold_not_replay_of_old_joint_target(rig):
    owner, bridge = rig
    submit(owner, bridge)
    bridge.stop('feedback_hold')
    submit(owner, bridge, 2, owner.goals(.02))
    assert owner.writes[-1]['positions']['fake_left_1'] == .02
    assert len(owner.writes) == 2


def test_close_stops_and_prevents_reuse(rig):
    owner, bridge = rig
    submit(owner, bridge)
    bridge.close()
    assert owner.stops == ['application_shutdown'] and not bridge._thread.is_alive()
    with pytest.raises(RuntimeError):submit(owner, bridge, 2)


@pytest.mark.parametrize('deadline', [100.01,100.00,100.261,float('nan')])
def test_expired_or_extended_deadlines_cannot_start(rig, deadline):
    owner, bridge = rig
    with pytest.raises(ValueError):submit(owner, bridge, deadline=deadline)
    assert not owner.writes


@pytest.mark.parametrize('version', ['0.1.7','2.0','0.2.1'])
def test_sdk_version_is_not_guessed(version):
    owner = fixture.FakeOwner()
    with pytest.raises(ValueError):
        SDK020JointBridge(owner.reader, owner, sdk_version=version, sdk_source_sha256='a'*64,
                         limits=owner.limits, prepare=owner.prepare, bounded_stop=owner.bounded_stop)


def test_no_simulation_speed_defaults():
    for field, value in [('input_gap_s',1.),('stopping_s',1.),('wrist_travel_m',1.),('wrist_rotation_rad',1.),('poll_s',1.)]:
        with pytest.raises(ValueError):dataclasses.replace(fixture.FakeOwner().limits, **{field:value})
    with pytest.raises(ValueError):ClockMapping(0.,0.,0.)


def test_missing_motor_binding_fails_before_reads():
    owner = fixture.FakeOwner()
    with pytest.raises(ValueError):
        SDK020FeedbackReader(owner.profile, {}, {}, owner.reader.clock, owner.lock, lambda:owner.observed)


def test_invalid_clock_still_requests_stop_without_logging_masking_it(rig):
    owner, bridge = rig
    submit(owner, bridge)
    owner.now = float('nan')
    with pytest.raises(ValueError):bridge.observe()
    assert owner.stops == ['feedback_rejected'] and not bridge._active
    assert bridge.events[-1]['diagnostic_clock_fallback'] is True


def test_async_stop_cannot_be_mistaken_for_success(rig):
    owner, bridge = rig
    submit(owner, bridge)
    async def invalid_stop(reason):pass
    bridge.bounded_stop = invalid_stop
    with pytest.raises(RuntimeError, match='outcome unknown'):bridge.stop()
    assert bridge.state()['fault'] == 'bounded_stop_failed'


def test_async_target_api_cannot_be_mistaken_for_sdk_success(rig):
    owner, bridge = rig
    async def invalid_target(**kwargs):pass
    owner.set_targets = invalid_target
    with pytest.raises(TypeError):submit(owner, bridge)
    assert owner.stops == ['command_rejected_or_write_failed']


def test_clock_provider_exception_cannot_prevent_stop(rig):
    owner, bridge = rig
    submit(owner, bridge)
    def bad_clock():raise OSError('Synthetic clock failure')
    bridge.clock = bad_clock
    with pytest.raises(OSError):bridge.observe()
    assert owner.stops == ['feedback_rejected'] and not bridge._active


def test_new_position_time_cannot_hide_changed_cached_velocity(rig):
    owner,bridge=rig
    submit(owner,bridge)
    motor=next(iter(owner.motors.values())).telemetry
    motor.values['v']+=.001
    motor.stamps['p']+=1.
    motor.stamps['t']+=1.
    with pytest.raises(ValueError,match='Cached velocity'):
        bridge.observe()
    assert owner.stops==['feedback_rejected'] and not bridge._active


@pytest.mark.parametrize('phase',['readiness','watchdog_deadline'])
def test_clock_exception_after_successful_feedback_still_stops(rig,phase):
    owner,bridge=rig
    submit(owner,bridge)
    # Isolate the phase deterministically from the background watchdog schedule.
    bridge._stop_event.set();bridge._thread.join(timeout=1.)
    calls=0
    def fail_at_phase():
        nonlocal calls
        calls+=1
        if calls==(2 if phase=='readiness' else 4):
            raise OSError('Synthetic clock phase failure')
        return owner.now
    bridge.clock=fail_at_phase
    if phase=='readiness':
        with pytest.raises(OSError):bridge.observe()
    else:bridge.tick()
    assert not bridge._active and len(owner.stops)==1


def test_evolving_source_clock_is_locked_atomic_and_does_not_retimestamp_samples():
    owner=fixture.FakeOwner();bounds=[.001];calls=[]
    def mapping():
        assert owner.lock.locked()
        calls.append(bounds[0])
        return ClockMapping(.001,0.,bounds[0])
    reader=SDK020FeedbackReader(owner.profile,owner.motors,owner.reader.parameters,mapping,
                               owner.lock,lambda:owner.observed)
    first=reader.read();bounds[0]=.0018;second=reader.read()
    assert calls==[.001,.001,.0018]  # one call per complete snapshot
    assert second.uncertainty_s==.0018
    assert dict(first.samples)==dict(second.samples)


@pytest.mark.parametrize('fault',['uncertainty','provider','units','epoch','invalid'])
def test_native_clock_change_stops_existing_targets(rig,fault):
    owner,bridge=rig;submit(owner,bridge)
    def mapping():
        if fault=='provider':raise OSError('Lost atomic clock export')
        if fault=='invalid':return True
        return ClockMapping(.002 if fault=='units' else .001,
                            1. if fault=='epoch' else 0.,.003 if fault=='uncertainty' else .001)
    bridge.reader._clock_provider=mapping
    with pytest.raises((ValueError,OSError,TypeError)):bridge.observe()
    assert owner.stops==['feedback_rejected'] and not bridge._active


def test_async_source_mapping_is_rejected_without_execution():
    owner=fixture.FakeOwner()
    async def mapping():raise AssertionError('Coroutine must not run')
    with pytest.raises(TypeError,match='synchronously'):
        SDK020FeedbackReader(owner.profile,owner.motors,owner.reader.parameters,mapping,
                             owner.lock,lambda:owner.observed)
