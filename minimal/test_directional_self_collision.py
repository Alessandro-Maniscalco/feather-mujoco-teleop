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


@pytest.mark.parametrize('project,overrun,expected_fault', [
    (False, .0002, True), (True, .0002, False), (True, .04, True),
])
def test_preview_joint_stop_settles_only_small_travel_overruns(project, overrun, expected_fault):
    links = ''.join(f'<body pos="{axis} 0 0"><joint name="j{axis}" type="slide" range="-.5 .5"/>'
                    '<geom size=".04" mass="1"/></body>' for axis in range(23))
    actuators = ''.join(f'<position joint="j{axis}" kp="12" kv="1" ctrlrange="-.5 .5"/>'
                        for axis in range(23))
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option integrator="implicitfast" timestep=".002" gravity="0 0 0"/>'
        '<worldbody><body pos="0 0 -5"><freejoint/><geom size=".04" mass="1"/>'
        '<site size=".01"/></body>' + links + '</worldbody><actuator>' + actuators + '</actuator></mujoco>')
    data = mujoco.MjData(model)
    axis = model.joint('j0')
    data.qpos[axis.qposadr[0]] = .5 + overrun
    data.qvel[axis.dofadr[0]] = .06
    mujoco.mj_forward(model, data)

    ptr = ct.c_void_p
    lib = prepare()
    lib.driver_create.argtypes = [ptr, ptr, ptr, ptr, ct.c_int64]
    lib.driver_create.restype = ptr
    lib.driver_destroy.argtypes = [ptr]
    lib.driver_sync.argtypes = [ptr, ptr, ct.c_int64]
    lib.driver_enable_preview_joint_stops.argtypes = [ptr]
    lib.driver_run.argtypes = [ptr, ct.c_int, ptr, ptr, ct.c_int, ct.c_uint, ct.c_int, ct.c_int]
    lib.driver_fault.argtypes = [ptr]
    ids = np.r_[model.jnt_qposadr[1:], model.jnt_dofadr[1:], np.arange(model.nu)].astype(np.int32)
    caps = np.tile([-.49, .49, 3., 5., 10., 100., 100., 12., 1.], (23, 1))
    owner = lib.driver_create(model._address, data._address, ids.ctypes.data, caps.ctypes.data, 200_000_000)
    assert owner
    try:
        state = np.zeros((3, 23))
        state[0, 0] = .49
        lib.driver_sync(owner, state.ctypes.data, 0)
        if project:
            lib.driver_enable_preview_joint_stops(owner)
        result = np.zeros(73 + model.nq + 3 * model.nv + model.nu + 36)
        stamps = np.zeros(166, dtype=np.int64)
        assert lib.driver_run(owner, 1, result.ctypes.data, stamps.ctypes.data, -1, 0, 0, 0) == 1
        if expected_fault:
            assert lib.driver_fault(owner) & 2
        else:
            assert lib.driver_fault(owner) == 0
            assert data.qpos[axis.qposadr[0]] == .5 and data.qvel[axis.dofadr[0]] <= 0.
    finally:
        lib.driver_destroy(owner)
