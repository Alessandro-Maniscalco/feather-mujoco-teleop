"""Native response witnesses; geometry correctness is tested independently."""
import time
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
from test_runtime import rig, target
from collision import CollisionResult
from collision_monitor import Coverage
from teleop_v2.mapping import Pose, matrix_quaternion


def moving_pair(rt, f):
    f.acquire()
    target(rt, f, 'left')
    target(rt, f, 'right')
    for _ in range(3):
        start = time.monotonic()
        f.health()
        rt.step()
        time.sleep(max(0, .04 - (time.monotonic() - start)))
    assert np.linalg.norm(rt.last_observation.arm_velocity) > .01


def test_owner_visible_rejected_target_ends_native_pursuit_and_decelerates(rig, monkeypatch):
    rt, f = rig
    moving_pair(rt, f)
    old = rt.supervisor.channels['left'].latest
    p, r = rt.last_observation.wrist_in_base('left')
    now = time.monotonic_ns()
    bad = replace(old, sequence=old.sequence + 1, source=f.proof.map(now, now),
                  goal=Pose(tuple(p + [.21, 0, 0]), matrix_quaternion(r)))
    rt.supervisor.channels['left'].latest = bad
    monkeypatch.setattr(rt, 'workers', {'left': SimpleNamespace(poll=lambda: None, submit=lambda job: False)})
    initial = np.linalg.norm(rt.last_observation.arm_velocity[:7])
    rows = []
    for _ in range(3):
        f.health()
        rt.step(sink=lambda o, g, *_: rows.append((o, g, rt.last_applied_interval)))
    assert any(e.get('reason') == 'target_pose_jump' for e in rt.events)
    assert rows and all(g.accepted for _, g, _ in rows) and not rt.faults
    assert all(next(a for a in b['axes'] if a[0] == 'left')[1] != 'pursuit'
               for _, _, b in rows)
    assert next(a for a in rows[0][2]['axes'] if a[0] == 'right')[1] == 'pursuit'
    assert min(np.linalg.norm(o.original.arm_velocity[:7]) for o, _, _ in rows) < initial
    assert rt.plant.support_enabled


def test_negative_monitor_route_brakes_native_and_clear_does_not_rearm(rig):
    rt, f = rig
    moving_pair(rt, f)
    o = rt.last_observation
    # Deliberately inject a typed negative monitor result to test routing only.
    # This is not a claim that this moving configuration geometrically collides.
    # Real selected-model/environment/interarm detection has separate controls.
    hazard = CollisionResult(False, 'collision_threshold', 'measured', (1, 2), -.001)
    coverage = Coverage(True, 'collision_threshold', o.revision, o.sample_ns,
                        o.simulation_time_s, time.monotonic_ns(),
                        o.sample_ns + 80_000_000, hazard)
    monitor = SimpleNamespace(accepted=1, ready=True,
        submit=lambda *a, **kw: True, poll=lambda **kw: coverage,
        evidence=lambda: {'fault_injection': 'synthetic negative; routing only'},
        close=lambda: {'closed': True})
    rt.collision_monitor = monitor
    initial = np.linalg.norm(o.arm_velocity)
    rows = []
    for _ in range(3):
        f.health()
        rt.step(sink=lambda o, g, *_: rows.append((o, g, rt.last_applied_interval)))
    assert rt.collision_hold.reason == 'collision_threshold'
    assert not rt.supervisor.operator_enabled and rt.plant.support_enabled
    assert all(g.accepted for _, g, _ in rows) and not rt.faults
    assert all(all(a[1] != 'pursuit' for a in b['axes']) for _, _, b in rows)
    assert min(np.linalg.norm(o.original.arm_velocity) for o, _, _ in rows) < initial
    coverage = replace(coverage, hold=False, reason='clear',
                       result=CollisionResult(True, 'clear', 'measured'))
    f.health()
    rt.step()
    assert rt.collision_hold is not None and not rt.supervisor.operator_enabled
    assert f.state('b', True).accepted and rt.supervisor.stop_latched
