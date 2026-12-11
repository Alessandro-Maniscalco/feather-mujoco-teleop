"""Opt-in practice scene uses real MuJoCo support and pad contacts."""
from pathlib import Path
import time

import mujoco
import numpy as np
import pinocchio as pin
import pytest
import ruckig

from adb_wifi_preview import prepare
from collision import ModeledCollision
from handoff_practice import observe_prop
from native_driver.sdk import Driver
from runtime import configuration
from teleop_v2.contact_policy import robot_self_pairs
from teleop_v2.ik_targets import ArmTargetCollision
from teleop_v2.model import ArmIK


@pytest.fixture
def practice(tmp_path):
    root = Path(__file__).resolve().parents[1]
    source = root / 'local-model/configuration.json'
    if not source.is_file():
        pytest.skip('generated Linear 4310 model is required for the practice scene')
    prepare(source, tmp_path, handoff_practice=True)
    config = configuration(root / 'neck-follow/candidate', tmp_path / 'adb-wifi-configuration.json')
    original = configuration(root / 'neck-follow/candidate', source).load()[1]
    return config.plant(), original


def test_practice_baton_is_supported_with_stock_jaw_contacts(practice):
    plant, original = practice
    model, data = plant.model.mj, plant.data
    lift = plant.limits.names.index('TwC')
    assert original.motion_velocity[lift] == .18
    assert original.reference_velocity[lift] == .02
    np.testing.assert_array_equal(plant.limits.motion_velocity, original.motion_velocity)
    np.testing.assert_array_equal(plant.limits.reference_velocity, original.reference_velocity)
    np.testing.assert_array_equal(plant.limits.lower, original.lower)
    np.testing.assert_array_equal(plant.limits.upper, original.upper)
    assert model.geom('handoff_pedestal').priority[0] == 0
    prop = model.geom('handoff_baton_contact').id
    assert model.joint('handoff_baton_free').type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert not plant.model.flat_floor_invariance
    assert not data.eq_active[model.equality('handoff_left_grasp').id]
    assert not data.eq_active[model.equality('handoff_right_grasp').id]
    assert not any('practice_pad' in model.geom(i).name for i in range(model.ngeom))
    for side in ('left', 'right'):
        for jaw in ('left', 'right'):
            body = model.body(f'tool_{side}_tip_{jaw}').id
            geoms = np.flatnonzero(model.geom_bodyid == body)
            assert any(model.geom_contype[geom] & model.geom_conaffinity[prop] for geom in geoms)
    for _ in range(100):
        mujoco.mj_step(model, data)
    state = observe_prop(plant, prop)
    assert state['contacts'] == ['handoff_pedestal']
    assert .52 < state['position_m'][2] < .54
    check = ModeledCollision(plant.model, plant.body_qids, allow_hand_floor_contact=True)
    assert check.check(data.qpos).accepted
    assert len(check.first) and robot_self_pairs(model, check.first, check.second).all()
    assert prop not in check.first and prop not in check.second


def test_practice_right_jaw_can_press_floor_and_retreat(practice):
    plant, _ = practice
    robot, data = plant.model, plant.data
    model = robot.mj
    floor = model.geom('floor').id
    lift = plant.body_dofs[16]
    targets = ArmIK(robot, position_validator=ArmTargetCollision(robot, allow_hand_floor_contact=True),
                    posture_preference=True)
    downward = np.diag([1., -1., -1.])

    def solve(qpos, side, point):
        goals = {side: pin.SE3(downward, np.asarray(point))}
        result = targets.solve(qpos, goals, active_sides=(side,))
        if not result.converged:
            result = targets.solve(qpos, goals, active_sides=(side,), position_only=True)
        assert result.converged, result.reason
        return result.positions

    qpos = data.qpos.copy()
    qpos[plant.body_qids[16]] = -.568
    qpos[robot.qpos_ids] = solve(qpos, 'left', [.28, .39, .18])
    qpos[robot.qpos_ids] = solve(qpos, 'right', [.33, -.37, .075])
    data.qpos[:] = qpos
    data.qvel[:] = 0.
    mujoco.mj_forward(model, data)
    # Seed the measured starting pose for this contact test only.
    plant._body_hold = qpos[plant.body_qids].copy()
    plant._set_support(True)
    checker = ModeledCollision(robot, plant.body_qids, allow_hand_floor_contact=True)
    driver = Driver(plant, collision=False, input_lifetime_ns=400_000_000,
                    initial_positions=np.r_[qpos[plant.body_qids], qpos[plant.wheel_qids]])
    otg = ruckig.Ruckig(7, .002)
    sequence = 0
    peak = 0.

    def jaw_on_floor():
        for contact in data.contact:
            first, second = contact.geom
            if contact.dist <= 0 and floor in (first, second):
                other = second if first == floor else first
                if model.body(model.geom_bodyid[other]).name.startswith('tool_right'):
                    return True
        return False

    def drive(point, batches):
        nonlocal sequence, peak
        target = solve(data.qpos, 'right', point)[7:14]
        contact_batches = 0
        for _ in range(batches):
            params = ruckig.InputParameter(7)
            params.current_position = driver.state[0, 7:14]
            params.current_velocity = driver.state[1, 7:14]
            params.current_acceleration = driver.state[2, 7:14]
            params.target_position = target
            params.max_velocity = plant.limits.reference_velocity[7:14]
            params.max_acceleration = plant.limits.reference_acceleration[7:14]
            params.max_jerk = plant.limits.reference_jerk[7:14]
            trajectory = ruckig.Trajectory(7)
            assert otg.calculate(params, trajectory) in (ruckig.Result.Working, ruckig.Result.Finished)
            program = np.zeros((23, 64))
            for axis, profile in enumerate(trajectory.profiles[0], start=7):
                phases = [(t, profile.brake.p[i], profile.brake.v[i], profile.brake.a[i], profile.brake.j[i])
                          for i, t in enumerate(profile.brake.t) if t]
                phases.extend(zip(profile.t, profile.p, profile.v, profile.a, profile.j))
                program[axis, :5] = [len(phases), trajectory.duration, profile.pf, profile.vf, profile.af]
                for index, phase in enumerate(phases):
                    program[axis, 5 + 5*index:10 + 5*index] = phase
            deadline = time.monotonic_ns() + 250_000_000
            sequence += 1
            metadata = np.zeros(37, dtype=np.int64)
            metadata[6:12] = [deadline, 250_000_000, deadline,
                              driver.lib.driver_generation(driver.ctx, 1), sequence, 0]
            metadata[36] = deadline
            driver.set_collision_coverage(deadline)
            assert driver.lib.driver_install(driver.ctx, program.ctypes.data, metadata.ctypes.data, 2) == 0
            row = driver.run()
            assert row['fault'] == 0
            peak = max(peak, float(np.max(np.abs(row['raw'][:, 73 + model.nq + lift]))))
            contact_batches += jaw_on_floor()
        return contact_batches

    try:
        driver.configure_directional_collision(checker.first, checker.second)
        assert drive([.33, -.37, -.038], 48) > 0
        drive([.33, -.37, .12], 44)
        assert not jaw_on_floor()
        assert .03 < peak < plant.limits.motion_velocity[16]
    finally:
        driver.close()


def test_existing_wifi_preview_gets_shared_lift_limit_without_practice_scene(tmp_path):
    root = Path(__file__).resolve().parents[1]
    source = root / 'local-model/configuration.json'
    if not source.is_file():
        pytest.skip('generated Linear 4310 model is required for the Wi-Fi preview')
    prepare(source, tmp_path)
    candidate = root / 'neck-follow/candidate'
    normal = configuration(candidate, tmp_path / 'adb-wifi-configuration.json').load()[1]
    default = configuration(candidate).load()[1]
    lift = default.names.index('TwC')
    assert normal.motion_velocity[lift] == default.motion_velocity[lift] == .18
    assert normal.reference_velocity[lift] == default.reference_velocity[lift] == .02
