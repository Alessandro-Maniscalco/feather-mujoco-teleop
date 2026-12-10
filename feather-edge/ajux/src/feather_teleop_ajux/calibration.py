"""VR-to-robot hand-pose calibration.

For the MVP this stores identity transforms. When real kinematics are known,
compute and persist a 4x4 matrix per hand that maps from the Unity controller
frame into the robot hand frame.
"""

from __future__ import annotations

import numpy as np

from feather_teleop_ajux.generated.control_pb2 import Pose


class HandCalibration:
    """Transform incoming VR poses into robot-frame poses."""

    def __init__(self) -> None:
        # Identity placeholders; replace with actual calibration matrices.
        self.left_transform: np.ndarray = np.eye(4, dtype=np.float32)
        self.right_transform: np.ndarray = np.eye(4, dtype=np.float32)

    def apply(self, pose: Pose, hand: str) -> Pose:
        """Return a Pose transformed into the robot coordinate frame."""
        # Placeholder: passthrough until real robot frame is defined.
        return pose
