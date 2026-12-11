"""The simulator rejects a penetrating reference and permits immediate retreat."""
import ctypes as ct
import time

import mujoco
import numpy as np
import pytest

from native_driver.sdk import prepare


@pytest.mark.parametrize('start_in_contact', [False, True])
def test_native_directional_sim_guard_keeps_peer_and_allows_retreat(start_in_contact):
    bodies = []
    motors = []
    for axis in range(23):
        pos = '-.10 0 0' if axis == 0 else '.10 0 0' if axis == 7 else f'{axis + 1} 0 0'
        joint_axis = '1 0 0' if axis == 0 else '0 1 0'
        contacts = 1 if axis in (0, 7) else 0
        bodies.append(f'<body pos="{pos}"><joint name="j{axis}" type="slide" axis="{joint_axis}" '
                      f'range="-.5 .5"/><geom name="sphere{axis}" type="sphere" size=".04" mass="1" '
                      f'contype="{contacts}" conaffinity="{contacts}"/></body>')
        motors.append(f'<position joint="j{axis}" kp="12" kv="1" ctrlrange="-.5 .5"/>')
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option integrator="implicitfast" timestep=".002" gravity="0 0 0"/>'
        '<worldbody><body pos="0 0 -5"><freejoint/><geom size=".04" mass="1" contype="0" conaffinity="0"/>'
        '<site size=".01"/></body>' + ''.join(bodies) + '</worldbody><actuator>' + ''.join(motors) + '</actuator></mujoco>')
    data = mujoco.MjData(model)
    left_id = model.joint('j0').qposadr[0]
    data.qpos[left_id] = .124 if start_in_contact else .117
    mujoco.mj_forward(model, data)
    assert bool(data.ncon and data.contact[0].dist < 0) == start_in_contact

    lib = prepare()
    pointer = ct.c_void_p
    lib.driver_create.argtypes = [pointer, pointer, pointer, pointer, ct.c_int64]
    lib.driver_create.restype = pointer
    lib.driver_configure_directional_collision.argtypes = [pointer, pointer, ct.c_int]
    lib.driver_install.argtypes = [pointer, pointer, pointer, ct.c_uint]
    lib.driver_run.argtypes = [pointer, ct.c_int, pointer, pointer, ct.c_int, ct.c_uint, ct.c_int, ct.c_int]
    lib.driver_destroy.argtypes = [pointer]
    lib.driver_fault.argtypes = [pointer]
    ids = np.r_[model.jnt_qposadr[1:], model.jnt_dofadr[1:], np.arange(model.nu)].astype(np.int32)
    caps = np.tile([-.5, .5, 3., 5., 10., 100., 100., 12., 1.], (23, 1))
    owner = lib.driver_create(model._address, data._address, ids.ctypes.data, caps.ctypes.data, 200_000_000)
    assert owner
    try:
        selected_pair = np.array([model.geom('sphere0').id, model.geom('sphere7').id], dtype=np.int32)
        assert lib.driver_configure_directional_collision(owner, selected_pair.ctypes.data, 1)
        # The first retreat in the overlapping case still touches the peer.
        targets = (.135, .122, .10) if start_in_contact else (.135, .10)
        for sequence, left in enumerate(targets, 1):
            right = .010
            program = np.zeros((23, 64))
            program[0, 2] = left
            program[7, 2] = right
            metadata = np.zeros(37, dtype=np.int64)
            deadline = time.monotonic_ns() + 100_000_000
            metadata[:12] = [deadline, 100_000_000, deadline, 0, sequence, 0] * 2
            metadata[36] = deadline
            assert lib.driver_install(owner, program.ctypes.data, metadata.ctypes.data, 3) == 0
            result = np.zeros(73 + model.nq + 3 * model.nv + model.nu + 36)
            stamps = np.zeros(166, dtype=np.int64)
            position = float(data.qpos[left_id])
            assert lib.driver_run(owner, 1, result.ctypes.data, stamps.ctypes.data, -1, 0, 0, 0) == 1
            assert lib.driver_fault(owner) == 0 and stamps[4] == 0
            assert result[4 + 7] == pytest.approx(right)
            assert result[4] == pytest.approx(position if sequence == 1 else left)
    finally:
        lib.driver_destroy(owner)


@pytest.mark.parametrize('configured_stand', ['impact', 'distant'])
def test_practice_stand_dissipates_impact_without_masking_other_overspeed(configured_stand):
    moving = []
    actuators = []
    for axis in range(23):
        pos = '-.10 0 0' if axis == 0 else f'{axis + 1} 0 0'
        contact = int(axis == 0)
        moving.append(f'<body pos="{pos}"><joint name="j{axis}" type="slide" axis="1 0 0" '
                      f'range="-.5 .5"/><geom type="sphere" size=".04" mass="1" '
                      f'contype="{contact}" conaffinity="{contact}"/></body>')
        actuators.append(f'<position joint="j{axis}" kp="12" kv="1" ctrlrange="-.5 .5"/>')
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option integrator="implicitfast" timestep=".002" gravity="0 0 0"/>'
        '<worldbody><body name="robot"><freejoint/><geom pos="0 0 -5" size=".2" '
        'mass="1000" contype="0" conaffinity="0"/><site size=".01"/>' +
        ''.join(moving) + '</body><body name="impact" pos=".10 0 0">'
        '<geom size=".04" solref=".004 1" priority="2"/></body>'
        '<body name="distant" pos="0 5 0"><geom size=".04"/></body></worldbody>'
        '<actuator>' + ''.join(actuators) + '</actuator></mujoco>')
    data = mujoco.MjData(model)
    axis = model.joint('j0')
    data.qpos[axis.qposadr[0]] = .137
    data.qvel[axis.dofadr[0]] = .05
    mujoco.mj_forward(model, data)
    assert data.ncon and data.contact[0].dist < 0

    lib = prepare()
    pointer = ct.c_void_p
    lib.driver_create.argtypes = [pointer, pointer, pointer, pointer, ct.c_int64]
    lib.driver_create.restype = pointer
    lib.driver_configure_directional_collision.argtypes = [pointer, pointer, ct.c_int]
    lib.driver_configure_practice_stand.argtypes = [pointer, ct.c_int, ct.c_int]
    lib.driver_stand_impact_limits.argtypes = [pointer]
    lib.driver_stand_impact_limits.restype = ct.c_uint64
    lib.driver_run.argtypes = [pointer, ct.c_int, pointer, pointer, ct.c_int, ct.c_uint, ct.c_int, ct.c_int]
    lib.driver_destroy.argtypes = [pointer]
    lib.driver_fault.argtypes = [pointer]
    ids = np.r_[model.jnt_qposadr[1:], model.jnt_dofadr[1:], np.arange(model.nu)].astype(np.int32)
    caps = np.tile([-.5, .5, 3., 5., 10., .20, 100., 12., 1.], (23, 1))
    owner = lib.driver_create(model._address, data._address, ids.ctypes.data, caps.ctypes.data, 200_000_000)
    assert owner
    try:
        # This does not compare the stand and robot in the directional guard.
        pairs = np.array([1, 2], dtype=np.int32)
        assert lib.driver_configure_directional_collision(owner, pairs.ctypes.data, 1)
        assert lib.driver_configure_practice_stand(owner, model.body(configured_stand).id, model.body('robot').id)
        result = np.zeros(73 + model.nq + 3 * model.nv + model.nu + 36)
        stamps = np.zeros(166, dtype=np.int64)
        assert lib.driver_run(owner, 1, result.ctypes.data, stamps.ctypes.data, -1, 0, 0, 0) == 1
        speed = abs(data.qvel[axis.dofadr[0]])
        if configured_stand == 'impact':
            assert lib.driver_stand_impact_limits(owner) == 1
            assert speed == pytest.approx(.20)
            assert lib.driver_fault(owner) == 0 and stamps[4] == 0
        else:
            assert lib.driver_stand_impact_limits(owner) == 0
            assert speed > .20
            assert lib.driver_fault(owner) & 4 and stamps[4] == 1
    finally:
        lib.driver_destroy(owner)
