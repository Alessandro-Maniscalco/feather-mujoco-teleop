"""Interface between incoming VR poses and the local Feather robot control path."""

from __future__ import annotations

import abc
import logging

from feather_teleop_ajux.generated.control_pb2 import ControlMessage
from feather_teleop_ajux.generated.state_pb2 import StateMessage

logger = logging.getLogger(__name__)


class FeatherGateway(abc.ABC):
    """Abstract bridge to the robot's local control and telemetry systems."""

    @abc.abstractmethod
    def apply_control(self, msg: ControlMessage) -> None:
        """Apply a validated control message to the robot.

        Called only when control is active and enabled.
        """
        raise NotImplementedError

    @abc.abstractmethod
    def safe_stop(self) -> None:
        """Immediately stop/safe the robot."""
        raise NotImplementedError

    @abc.abstractmethod
    def get_state(self) -> StateMessage:
        """Return the current robot state to publish to the operator."""
        raise NotImplementedError


class StubGateway(FeatherGateway):
    """Development stand-in. Logs poses and never moves hardware."""

    def __init__(self, actuator_enabled: bool = False) -> None:
        self._actuator_enabled = False  # synthetic stub cannot enable physical actuators
        self._last_msg: ControlMessage | None = None

    def apply_control(self, msg: ControlMessage) -> None:
        self._last_msg = msg
        logger.info(
            "STUB control: enabled=%s left=(%.3f,%.3f,%.3f) right=(%.3f,%.3f,%.3f)",
            msg.control_enabled,
            msg.left_hand.x_m,
            msg.left_hand.y_m,
            msg.left_hand.z_m,
            msg.right_hand.x_m,
            msg.right_hand.y_m,
            msg.right_hand.z_m,
        )

    def safe_stop(self) -> None:
        logger.info("STUB safe_stop")
        self._last_msg = None

    def get_state(self) -> StateMessage:
        return StateMessage(
            robot_connected=True,
            control_active=self._last_msg.control_enabled if self._last_msg else False,
            actuator_enabled=self._actuator_enabled,
            simulation_only=True,
        )


class SDKGateway(FeatherGateway):
    """Hardware entry stays unavailable until its version/profile is qualified.

    No SDK import or robot initializer may run just because a mode was selected.
    Preparation uses injected fakes and captured feedback, never this constructor.
    """

    def __init__(self, config: dict | None = None) -> None:
        raise RuntimeError(
            "Feather hardware gateway is not qualified for the on-site SDK/profile. "
            "No hardware was initialized. Use mujoco for rehearsal; see "
            "docs/HARDWARE_ONSITE_GAMEPLAN.md."
        )

    def apply_control(self, msg: ControlMessage) -> None:
        raise RuntimeError("Hardware control unavailable")

    def safe_stop(self) -> None:
        raise RuntimeError("Hardware stop unavailable; no verified backend attached")

    def get_state(self) -> StateMessage:
        raise RuntimeError("Measured hardware feedback unavailable")


def create_gateway(mode: str, actuator_enabled: bool, *, mujoco_url: str = "ws://127.0.0.1:8793/ws", session_id: str = "") -> FeatherGateway:
    if mode == "mujoco":
        from .mujoco_gateway import MuJoCoGateway
        return MuJoCoGateway(mujoco_url, session_id)
    if mode == "sdk":
        return SDKGateway({"actuator_enabled": actuator_enabled})
    if mode == "stub":
        return StubGateway(actuator_enabled=actuator_enabled)
    raise ValueError(f"Unknown gateway mode: {mode}")
