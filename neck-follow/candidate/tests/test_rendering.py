import time
from dataclasses import replace

import numpy as np
import pytest

from teleop_v2.domain import FrameReference
from teleop_v2.plant import MujocoPlant
from teleop_v2.rendering import RenderWorker, SceneSnapshot, StereoProfile, look_at_optical


def wait_frame(worker, seconds=20):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        frame = worker.poll()
        if frame is not None:
            return frame
        if not worker.process.is_alive():
            pytest.fail(str(worker.status()))
        time.sleep(.01)
    pytest.fail("render deadline: "+str(worker.status()))


def test_asymmetric_profile_and_snapshot_copy():
    profile = StereoProfile()
    assert profile.eye("left").cx == 170
    assert profile.eye("right").cx == 155
    assert profile.eye("right").cy == 125
    plant = MujocoPlant()
    observation = plant.observe()
    snapshot = SceneSnapshot.from_observation(observation, FrameReference("render", 1, profile.identity))
    observation.qpos[:] += 1
    assert snapshot.qpos != tuple(observation.qpos)
    assert snapshot.source.original_ns == observation.sample_ns
    matrix = np.array(look_at_optical()).reshape(4, 4)
    assert np.linalg.det(matrix[:3, :3]) == pytest.approx(1)
    assert np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3))


def test_immutable_profile_cache_and_plain_float_snapshot_preserve_exact_capture_bits():
    import pickle
    import struct
    from types import SimpleNamespace
    crop=[10,10]
    profile=StereoProfile(left_crop=crop)
    assert profile.identity=="c301ae139159f2d8804a27bd6af3ef1bb8e66f8aad3442974c3d4771331a521d"
    crop[0]=99
    assert profile.left_crop==(10,10) and profile.eye("left").cx==170
    assert pickle.loads(pickle.dumps(profile)).identity==profile.identity
    values=np.array([0.,-0.,np.nextafter(1.,2.),-np.nextafter(0.,1.)])
    wrist=np.array([0.,-0.,np.nextafter(1.,2.)])
    rotation=np.eye(3)
    observation=SimpleNamespace(sample_ns=123,model_identity="model",qpos=values,qvel=values.copy(),
        simulation_time_s=.5,wrists={side:(wrist.copy(),rotation.copy()) for side in ("left","right")})
    reference=FrameReference("frame",1,profile.identity)
    snapshot=SceneSnapshot.from_observation(observation,reference)
    assert all(type(value) is float for value in snapshot.qpos+snapshot.qvel)
    assert struct.pack("=4d",*snapshot.qpos)==values.tobytes()
    for _,position,matrix in snapshot.wrists_world:
        assert all(type(value) is float for value in position+matrix)
        assert struct.pack("=3d",*position)==wrist.tobytes()
    # A moving explicit camera is never replaced by the cached default mount.
    camera=look_at_optical((1.7,.1,1.1))
    custom=SceneSnapshot.from_observation(observation,reference,camera)
    assert custom.camera_center_world==camera!=snapshot.camera_center_world
    observation.qpos[:]=2
    observation.wrists["left"][0][:]=3
    assert snapshot.qpos!=tuple(observation.qpos) and snapshot.wrists_world[0][1]!=tuple(observation.wrists["left"][0])


def test_detached_native_render_snapshot_and_stall():
    plant = MujocoPlant()
    profile = StereoProfile()
    worker = RenderWorker(plant.model.xml, plant.model.identity, profile)
    try:
        observation = plant.observe()
        qpos = plant.data.qpos.copy()
        snapshot = SceneSnapshot.from_observation(observation, FrameReference("render", 1, profile.identity))
        worker.offer(snapshot)
        frame = wait_frame(worker)
        assert frame.capture.source == snapshot.source
        assert frame.capture.wrists_world == snapshot.wrists_world
        base=np.array(frame.capture.base_world).reshape(4,4)
        np.testing.assert_allclose(base[:3,:3],observation.base_rotation,atol=1e-12,rtol=0)
        np.testing.assert_allclose(base[:3,3],observation.base_position,atol=1e-12,rtol=0)
        assert frame.wrist_snapshot_max_error_m < 1e-10
        assert len(frame.pixels) == profile.width*2*profile.height*3
        assert np.array_equal(plant.data.qpos, qpos)
        assert frame.capture.left != frame.capture.right
        worker.stall_event.set()
        worker.offer(replace(snapshot, reference=FrameReference("render", 2, profile.identity)))
        began = time.monotonic()
        for _ in range(25):
            plant.step(observation.arm_position)
        assert plant.revision == 25
        assert time.monotonic()-began < 1
        assert worker.poll() is None
        worker.stall_event.clear()
        assert wait_frame(worker).capture.reference.frame_id == 2
    finally:
        receipt = worker.close()
    assert not receipt["alive"]
    assert not receipt["forced"]
    assert receipt["exit_code"] == 0


def test_worker_identity_rejected_before_ipc():
    plant = MujocoPlant()
    worker = RenderWorker(plant.model.xml, plant.model.identity)
    try:
        snapshot = SceneSnapshot.from_observation(plant.observe(), FrameReference("render", 1, "other"))
        with pytest.raises(ValueError):
            worker.offer(snapshot)
    finally:
        assert not worker.close(timeout_s=10)["alive"]


def test_unconsumed_render_frame_does_not_block_owned_process_exit():
    plant = MujocoPlant()
    worker = RenderWorker(plant.model.xml, plant.model.identity)
    worker.offer(SceneSnapshot.from_observation(plant.observe(), FrameReference("render", 1, worker.profile.identity)))
    deadline = time.monotonic()+20
    while worker._output.qsize() == 0 and time.monotonic() < deadline:
        time.sleep(.01)
    assert worker._output.qsize() == 1
    receipt = worker.close()
    assert not receipt["forced"]
    assert receipt["exit_code"] == 0


def test_spawn_main_imports_mujoco_before_render_target_and_restores_parent_environment():
    import os
    from pathlib import Path
    import subprocess
    import sys
    env = dict(os.environ)
    env.pop("MUJOCO_GL", None)
    result = subprocess.run([sys.executable, str(Path(__file__).resolve().parents[1]/"tools/reproduce_render_spawn.py")],
                            env=env, capture_output=True, text=True, timeout=25)
    assert result.returncode == 0, result.stdout+result.stderr
    assert '"parent_environment_restored": true' in result.stdout
