"""Owned compilation preserves model bytes and restores compiler cache policy."""
import hashlib
import mujoco
import numpy as np
import pytest

from teleop_v2.model_compilation import compile_model


def fingerprint(model):
    data = np.empty(mujoco.mj_sizeModel(model), dtype=np.uint8)
    mujoco.mj_saveModel(model, buffer=data)
    return hashlib.sha256(data).hexdigest()


def test_owned_compilation_preserves_binary_and_forward_dynamics():
    xml = '<mujoco><worldbody><body><joint type="hinge"/><geom type="capsule" size=".03 .2"/></body></worldbody></mujoco>'
    capacity = mujoco.mj_getCacheCapacity(mujoco.mj_getCache())
    old, new = mujoco.MjModel.from_xml_string(xml), compile_model(xml)
    assert fingerprint(old) == fingerprint(new)
    assert mujoco.mj_getCacheCapacity(mujoco.mj_getCache()) == capacity
    data = [mujoco.MjData(m) for m in (old, new)]
    for model, state in zip((old, new), data):
        state.qpos[0] = .4
        mujoco.mj_forward(model, state)
    np.testing.assert_array_equal(data[0].qacc, data[1].qacc)
    np.testing.assert_array_equal(data[0].xpos, data[1].xpos)


def test_invalid_xml_restores_prior_cache_capacity():
    cache = mujoco.mj_getCache()
    capacity = mujoco.mj_getCacheCapacity(cache)
    with pytest.raises(ValueError):
        compile_model('<mujoco><broken/></mujoco>')
    assert mujoco.mj_getCacheCapacity(cache) == capacity
