from pathlib import Path
from types import SimpleNamespace
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from runtime import configuration
from teleop_v2.ik_targets import ik_target_factory
from teleop_v2.mapping import Pose, matrix_quaternion


def test_4310_matches_position_when_requested_orientation_cannot_be_solved():
    root = Path(__file__).resolve().parent.parent
    config = root / 'local-model/configuration.json'
    if not config.is_file():
        pytest.skip('Generated 4310 model required')
    selected = configuration(root / 'neck-follow/candidate', config)
    plant = selected.plant()
    qpos = plant.data.qpos.copy()
    target_state = qpos.copy()
    target_state[plant.model.qpos_ids[0]] += .06
    target = plant.model.wrist_poses(target_state)['left']
    orientation = Rotation.from_rotvec([.4, 0., 0.]).as_matrix() @ target.rotation
    goal = Pose(tuple(target.translation), matrix_quaternion(orientation))
    intent = SimpleNamespace(channel='left', goal=goal)

    def solve(use_fallback):
        compute = ik_target_factory(selected, 'left', use_fallback)
        return compute(dict(intent=intent, configuration=selected.identity, qpos=qpos,
                            deadline_ns=time.monotonic_ns() + 120_000_000))

    assert solve(False)['reason'] == 'ik:unreachable_or_iteration_limit'
    result = solve(True)
    assert result['accepted'] and result['reason'] == 'ik:position_fallback'
    target_state[plant.model.qpos_ids[:7]] = result['target']
    assert np.linalg.norm(plant.model.wrist_poses(target_state)['left'].translation - goal.position) < .00011
