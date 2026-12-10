"""Fetch a LiveKit token from the cloud session API."""

import httpx

from .config import Config


async def fetch_robot_token(config: Config) -> tuple[str, str]:
    """Return (token, room_name)."""
    async with httpx.AsyncClient(timeout=30.0) as client:
        response = await client.post(
            f"{config.session_api_url}/api/session/token/robot",
            json={
                "robot_id": config.robot_id,
                "robot_credential": config.robot_credential,
            },
        )
        response.raise_for_status()
        data = response.json()
    return data["token"], data["room"]
