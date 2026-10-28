"""Prevent a stationary or unauthenticated run from passing motion fault checks."""
import importlib.util
from pathlib import Path

_spec = importlib.util.spec_from_file_location("runtime_oracles", Path(__file__).parents[1]/"tools/runtime_oracles.py")
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
integration_oracles = _module.integration_oracles


def row(t, mode="hold", speed=0., source=None):
    return {"elapsed_s":t, "time_ns":int(t*1e9), "modes":dict(left=mode,right=mode),
            "position":[0.]*14, "reference":[0.]*14, "reference_velocity":[speed]*14, "velocity":[speed]*14,
            "acceleration":[0.]*14, "committed_sources":dict(left=source,right=source),
            "executor_call_wall_ns":1, "executor_thread_cpu_ns":1, "scheduler_lateness_ns":0}


PROFILE = dict(stationary_velocity_rad_s=.002, stationary_acceleration_rad_s2=.05)


def test_still_fixture_cannot_pass_active_fault_or_source_checks():
    checks, _ = integration_oracles([row(t) for t in (1.1,1.21,1.41,1.6,5.2,5.4,6.8)], [], PROFILE)
    assert not checks["left_source_loss_exercised_while_moving"]
    assert not checks["presentation_freeze_exercised_while_moving"]
    assert not checks["right_continues_after_left_expiry"]
    assert not checks["committed_original_source_expiry"]


def test_expiry_uses_source_interval_not_proof_deadline():
    source = dict(earliest_ns=1_000_000_000, original_ns=1_010_000_000)
    checks, _ = integration_oracles([row(1.2,"pursuit",.01,source)], [], PROFILE)
    assert not checks["committed_original_source_expiry"]
    checks, _ = integration_oracles([row(1.199999999,"pursuit",.01,source)], [], PROFILE)
    assert checks["committed_original_source_expiry"]


def test_motion_before_fault_and_measured_rest_are_separate():
    moving = row(_module.SCHEDULE["video_freeze"]-.1,"pursuit",.01)
    rest_reference_only = row(_module.SCHEDULE["video_freeze"]+1.)
    rest_reference_only["velocity"] = [.03]*14
    checks, _ = integration_oracles([moving,rest_reference_only], [], PROFILE)
    assert checks["presentation_freeze_exercised_while_moving"]
    assert not checks["presentation_freeze_reached_measured_rest"]


def test_missing_source_in_one_pursuit_row_never_disappears_from_denominator():
    source = dict(earliest_ns=1_000_000_000)
    checks, _ = integration_oracles([row(1.1,"pursuit",.01,source),row(1.11,"pursuit",.01)], [], PROFILE)
    assert not checks["committed_original_source_expiry"]
