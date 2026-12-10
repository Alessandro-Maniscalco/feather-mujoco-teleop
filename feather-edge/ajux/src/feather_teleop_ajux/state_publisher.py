"""Publish robot.state data packets to the operator."""

from __future__ import annotations

import asyncio
import json
import logging
import time
import gzip

from livekit import rtc

from feather_teleop_ajux.control_receiver import ControlReceiver
from feather_teleop_ajux.gateway import FeatherGateway
from feather_teleop_ajux.generated.state_pb2 import StateMessage

logger = logging.getLogger(__name__)

def encode_status(state, raw, compressed=False):
    payload=compact_camera_status(raw) if state.simulation_only else raw
    if compressed and state.simulation_only:
        state.simulation_status_json=''
        encoded=payload.encode('utf-8')
        if len(encoded)>8192:raise ValueError('State expansion exceeds bound')
        state.simulation_status_gzip=gzip.compress(encoded,compresslevel=1,mtime=0)
        if state.ByteSize()>1300:raise ValueError('Compressed state exceeds lossy packet bound')
    else:
        state.simulation_status_gzip=b'';state.simulation_status_json=payload
    return state


def compact_camera_status(raw: str) -> str:
    if not raw:
        return raw
    status = json.loads(raw)
    if not status.get("camera_teleop"):
        return raw
    # Camera clients use frame-paired TCPs, not native mesh transforms.
    # Keep measured world wrists/base for grab anchoring and all UI/fault flags.
    keep = ("lease", "sequence", "server_time_s", "enabled", "calibrated", "grip_mode", "stop_latched", "reason",
            "view", "camera_control", "camera_teleop", "motion_scale", "head_command_delay_s",
            "observation_time_s", "action_ack_id", "control_generation", "client_epoch", "motion_mode", "protocol_version","torso","has_grippers")
    result = {k: status[k] for k in keep if k in status}
    result["grippers"]={side:{key:value for key,value in hand.items() if key in ('model','simulated','requested_closure','actual_closure')} for side,hand in status.get('grippers',{}).items()}
    result["hands"] = {side: {k: hand[k] for k in
                             ("position", "rotation_xyzw", "position_error_m", "orientation_error_deg", "grab_id", "recovery_scale", "clutch") if k in hand}
                       for side, hand in status.get("hands", {}).items()}
    result["scene"] = {k: status["scene"][k] for k in ("base_position", "base_rotation_xyzw") if k in status.get("scene", {})}
    result["alignment"] = {k: status["alignment"][k] for k in
                           ("head_origin", "head_rotation_xyzw", "motion_scale", "calibration_sequence") if k in (status.get("alignment") or {})}
    result["ik"] = {k: status["ik"][k] for k in ("converged", "collision_blocked", "head_blocked") if k in status.get("ik", {})}
    finite=status.get("ik",{}).get("finite_motion")
    if isinstance(finite,dict):
        result["ik"]["finite_motion"]={k:finite[k] for k in
            ("accepted","compute_limited","reason","compute_ms","bounds_backend") if k in finite}
    def rounded(value):
        if isinstance(value, float): return round(value, 6)
        if isinstance(value, dict): return {k: rounded(v) for k,v in value.items()}
        if isinstance(value, list): return [rounded(v) for v in value]
        return value
    return json.dumps(rounded(result), separators=(",", ":"))


class StatePublisher:
    def __init__(
        self,
        local_participant: rtc.LocalParticipant,
        gateway: FeatherGateway,
        control_receiver: ControlReceiver,
        session_id: str,
        interval_s: float = 0.1,
    ) -> None:
        self._participant = local_participant
        self._gateway = gateway
        self._control = control_receiver
        self._session_id = session_id
        self._interval_s = interval_s
        self._seq = 0

    async def publish_lease(self) -> None:
        state = self._gateway.get_state()
        if not state.simulation_only or not state.robot_connected:
            return
        status = json.loads(state.simulation_status_json)
        if not status.get("lease"):
            return
        # Small, independent lossy packets avoid the reliable scene/video
        # metadata queue. This forwards a robot-issued lease, never renews it.
        payload = json.dumps(dict(session_id=self._session_id,
                                  sequence=status["sequence"], server_time_s=status["server_time_s"],
                                  lease=status["lease"]),
                             separators=(",", ":")).encode()
        await self._participant.publish_data(payload, reliable=False, topic="robot.lease")

    async def run_leases(self, stop_event: asyncio.Event) -> None:
        while not stop_event.is_set():
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=self._interval_s)
            except asyncio.TimeoutError:
                pass
            if stop_event.is_set():
                break
            try:
                await self.publish_lease()
            except Exception as exc:
                logger.warning("Failed to publish robot.lease: %s", type(exc).__name__)

    async def run(self, stop_event: asyncio.Event) -> None:
        while not stop_event.is_set():
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=self._interval_s)
            except asyncio.TimeoutError:
                pass
            if stop_event.is_set():
                break

            robot_state = self._gateway.get_state()
            state = StateMessage(
                session_id=self._session_id,
                seq=self._seq,
                timestamp_ns=int(time.time_ns()),
                robot_connected=robot_state.robot_connected,
                control_active=robot_state.control_active,
                actuator_enabled=robot_state.actuator_enabled,
                battery_voltage=robot_state.battery_voltage,
                error_flags=robot_state.error_flags,
                simulation_only=robot_state.simulation_only,
            )
            self._seq += 1

            try:
                latest=getattr(getattr(self._control,'context',None),'latest_message',None)
                encode_status(state,robot_state.simulation_status_json,bool(getattr(latest,'accept_compressed_state',False)))
                await self._participant.publish_data(
                    state.SerializeToString(),
                    reliable=not robot_state.simulation_only,
                    topic="robot.state",
                )
                logger.debug("Published robot.state seq=%s", state.seq)
            except Exception as exc:
                logger.warning("Failed to publish robot.state: %s", exc)
