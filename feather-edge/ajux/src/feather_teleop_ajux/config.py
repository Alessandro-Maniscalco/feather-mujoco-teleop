"""Load runtime configuration from environment variables."""

import os
from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    session_api_url: str
    robot_id: str
    robot_credential: str
    livekit_url: str

    camera_device: int
    camera_width: int
    camera_height: int
    camera_fps: float

    control_timeout_ms: float = 200.0
    actuator_enabled: bool = False
    gateway_mode: str = "stub"  # "stub" or "sdk"
    mujoco_url: str = "ws://127.0.0.1:8793/ws"


def load_config() -> Config:
    return Config(
        session_api_url=os.environ["SESSION_API_URL"],
        robot_id=os.environ["ROBOT_ID"],
        robot_credential=os.environ["ROBOT_CREDENTIAL"],
        livekit_url=os.environ["LIVEKIT_URL"],
        camera_device=int(os.getenv("CAMERA_DEVICE", "0")),
        camera_width=int(os.getenv("CAMERA_WIDTH", "1280")),
        camera_height=int(os.getenv("CAMERA_HEIGHT", "720")),
        camera_fps=float(os.getenv("CAMERA_FPS", "30.0")),
        control_timeout_ms=float(os.getenv("CONTROL_TIMEOUT_MS", "200")),
        actuator_enabled=os.getenv("ACTUATOR_ENABLED", "false").lower() == "true",
        gateway_mode=os.getenv("GATEWAY_MODE", "stub").lower(),
        mujoco_url=os.getenv("MUJOCO_URL", "ws://127.0.0.1:8793/ws"),
    )
