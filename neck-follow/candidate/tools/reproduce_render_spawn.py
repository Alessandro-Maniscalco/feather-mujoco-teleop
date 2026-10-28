#!/usr/bin/env python3
"""Regression: spawned __main__ imports MuJoCo before renderer target runs."""
import json
import os
import time

# Deliberately at module scope: multiprocessing reimports this before target.
from teleop_v2.runtime import SimulationRuntime
from teleop_v2.domain import FrameReference
from teleop_v2.plant import MujocoPlant
from teleop_v2.rendering import RenderWorker, SceneSnapshot


def main():
    assert "MUJOCO_GL" not in os.environ, "test parent must start without backend override"
    plant = MujocoPlant()
    worker = RenderWorker(plant.model.xml, plant.model.identity)
    frame = None
    try:
        assert "MUJOCO_GL" not in os.environ, "launch modified parent environment"
        worker.offer(SceneSnapshot.from_observation(plant.observe(), FrameReference("bootstrap", 1, worker.profile.identity)))
        deadline = time.monotonic()+15
        while time.monotonic() < deadline and worker.process.is_alive():
            frame = worker.poll()
            if frame is not None:
                break
            time.sleep(.01)
    finally:
        receipt = worker.close()
    result = {"pass": frame is not None and receipt["exit_code"] == 0 and not receipt["forced"],
              "parent_environment_restored": "MUJOCO_GL" not in os.environ, "cleanup": receipt}
    print(json.dumps(result))
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
