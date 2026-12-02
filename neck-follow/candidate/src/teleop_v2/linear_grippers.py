"""Identify the two modeled Linear 4310 grippers and their four servos."""
import mujoco
import numpy as np

POLICY = 'i2rt-linear-4310-trigger-v1'
SIDES = ('left', 'right')
HALF_STROKE_M = .0475


def actuator_ids(model):
    names = [f'tool_{side}_jaw_{jaw}_position' for side in SIDES for jaw in (7, 8)]
    ids = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                    for name in names], dtype=np.int32)
    if (ids < 0).all():
        return np.empty(0, dtype=np.int32)
    if (ids < 0).any():
        raise ValueError('Both complete Linear 4310 grippers are required')
    joints = model.actuator_trnid[ids, 0]
    if (not (model.jnt_type[joints] == mujoco.mjtJoint.mjJNT_SLIDE).all()
            or len(set(joints)) != 4
            or not np.array_equal(model.jnt_range[joints], [[0, HALF_STROKE_M]] * 4)
            or not np.array_equal(model.actuator_ctrlrange[ids], [[0, HALF_STROKE_M]] * 4)
            or not model.actuator_forcelimited[ids].all()
            or not np.array_equal(model.actuator_forcerange[ids], [[-2, 2]] * 4)):
        raise ValueError('Unexpected Linear 4310 jaw or actuator bounds')
    return ids
