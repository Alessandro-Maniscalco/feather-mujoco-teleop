"""Opt-in practice scene uses real MuJoCo support and pad contacts."""
from pathlib import Path

import mujoco
import pytest

from adb_wifi_preview import prepare
from collision import ModeledCollision
from handoff_practice import observe_prop
from runtime import configuration
from teleop_v2.contact_policy import robot_self_pairs


def test_practice_baton_is_supported_and_pad_contacts_are_declared(tmp_path):
    root = Path(__file__).resolve().parents[1]
    source = root / 'local-model/configuration.json'
    if not source.is_file():
        pytest.skip('generated Linear 4310 model is required for the practice scene')
    prepare(source, tmp_path, handoff_practice=True)
    config = configuration(root / 'neck-follow/candidate', tmp_path / 'adb-wifi-configuration.json')
    plant = config.plant()
    model, data = plant.model.mj, plant.data
    prop = model.geom('handoff_baton_contact').id
    assert model.joint('handoff_baton_free').type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert not plant.model.flat_floor_invariance
    assert not data.eq_active[model.equality('handoff_left_grasp').id]
    assert not data.eq_active[model.equality('handoff_right_grasp').id]
    pad_pairs = {frozenset((int(a), int(b))) for a, b in zip(model.pair_geom1, model.pair_geom2)}
    for side in ('left', 'right'):
        for jaw in ('left', 'right'):
            pad = model.geom(f'tool_{side}_tip_{jaw}_practice_pad').id
            assert frozenset((pad, prop)) in pad_pairs
    for _ in range(100):
        mujoco.mj_step(model, data)
    state = observe_prop(plant, prop)
    assert state['contacts'] == ['handoff_pedestal']
    assert .52 < state['position_m'][2] < .54
    check = ModeledCollision(plant.model, plant.body_qids, allow_hand_floor_contact=True)
    assert check.check(data.qpos).accepted
    assert len(check.first) and robot_self_pairs(model, check.first, check.second).all()
    assert prop not in check.first and prop not in check.second
