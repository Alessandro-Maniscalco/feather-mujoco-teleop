"""Receive and validate control messages from the operator."""

from __future__ import annotations

import asyncio
import logging
import time
import json
from dataclasses import dataclass, field

from livekit import rtc

from feather_teleop_ajux.calibration import HandCalibration
from feather_teleop_ajux.gateway import FeatherGateway
from feather_teleop_ajux.generated.control_pb2 import ControlMessage
from feather_teleop_ajux.freshness import FreshnessContract
from feather_teleop_ajux.timing import TimingTrace

logger = logging.getLogger(__name__)


@dataclass
class ControlContext:
    session_id: str = ""
    lease_id: str = ""
    last_valid_seq: int = -1
    last_valid_time: float = 0.0
    latest_message: ControlMessage | None = field(default=None, repr=False)
    control_active: bool = False


class ControlReceiver:
    """Handle incoming robot.control data packets."""

    def __init__(
        self,
        gateway: FeatherGateway,
        calibration: HandCalibration,
        timeout_ms: float,
        session_id: str,
        operator_identity: str = "operator",
    ) -> None:
        self._gateway = gateway
        self._calibration = calibration
        self._timeout_s = timeout_ms / 1000.0
        self._session_id = session_id
        self._operator_identity = operator_identity
        self._operator_sid = None
        self._ctx = ControlContext(session_id=session_id)
        self.freshness = FreshnessContract()
        self.clock_reply = None
        self._action_id = 0
        self._generation = 0
        self.trace = TimingTrace('control_receiver')
        self.ingress={};self._next_ingress=0.

    def count_ingress(self, reason):
        self.ingress[reason]=self.ingress.get(reason,0)+1
        now=time.monotonic()
        if now>=self._next_ingress:
            self.trace.record('ingress',0,counts=self.ingress.copy())
            self._next_ingress=now+2.

    def on_data_received(self, data_packet: rtc.DataPacket) -> None:
        if data_packet.topic not in ("robot.control", "robot.action", "robot.clock"):
            return
        if getattr(data_packet.participant, "identity", None) != self._operator_identity:
            return
        if self._operator_sid is not None and getattr(data_packet.participant, "sid", None) != self._operator_sid:
            return
        if data_packet.topic == 'robot.clock':
            self.count_ingress('clock_arrived')
            try:
                if len(data_packet.data)>512:return
                response=self.freshness.exchange(json.loads(data_packet.data))
                if self.clock_reply:self.clock_reply(response)
            except (ValueError,TypeError):
                pass
            return
        self.count_ingress('action_arrived' if data_packet.topic=='robot.action' else 'pose_arrived')
        try:
            msg = ControlMessage()
            msg.ParseFromString(data_packet.data)
        except Exception as exc:
            logger.warning("Failed to parse control message: %s", exc)
            return

        now = time.monotonic()

        if msg.session_id != self._session_id:
            self.count_ingress('wrong_session')
            logger.debug("Ignoring control message for wrong session: %s", msg.session_id)
            return

        modern = msg.protocol_version == 2 and getattr(self._gateway, 'simulation_only', False)
        is_action = modern and bool(msg.action)
        if modern:
            if is_action and (data_packet.topic != 'robot.action' or not msg.action_id or msg.action_id < self._action_id):
                self.count_ingress('action_order');return
            if is_action and msg.action_id <= self._gateway.action_ack():
                self.count_ingress('action_already_acked');return
            if not is_action and msg.control_generation != self._generation:
                self.count_ingress('generation_mismatch');return
            if not is_action and msg.seq <= self._ctx.last_valid_seq:
                self.count_ingress('sequence_old');return
            if is_action and msg.control_generation < self._generation:
                self.count_ingress('generation_old');return
            try:
                age_upper=self.freshness.validate(msg)
            except ValueError:
                # Authenticated Stop is fail-closed even if its timing proof expired.
                if not (is_action and msg.action=='stop' and msg.client_epoch==self.freshness.epoch):
                    self.count_ingress('freshness_rejected');return
                age_upper=0.
            if not 0. <= msg.feedback_speed_scale <= 1. or not -1. <= msg.torso_lift_axis <= 1. or not 0. <= msg.left_closure <= 1. or not 0. <= msg.right_closure <= 1.:
                self.count_ingress('invalid_axis_or_scale');return
            if is_action:
                self._action_id=msg.action_id
                self._generation=msg.control_generation
            # The loopback adapter receives the conservative expiry, not a client-provided deadline.
            self._gateway.set_source_deadline(msg.seq,now+max(0.,.25-age_upper))
            self.trace.record('receive',msg.seq,source_age_upper_s=age_upper,
                              action=msg.action,generation=msg.control_generation)
        # Legacy messages retain their old contract; actions have independent order in v2.
        elif msg.seq <= self._ctx.last_valid_seq:
            logger.debug("Stale or out-of-order control message: seq=%s", msg.seq)
            return

        # Convert sender timestamp (ns) to local monotonic estimate.
        age_s = time.time() - (msg.timestamp_ns / 1e9)
        # Large future timestamps must not bypass the age check. The simulation
        # additionally requires a fresh robot-issued lease, avoiding clock trust.
        # Simulation freshness is enforced again by its robot-issued lease and
        # monotonic sequence/sample checks. Quest and server clocks need not agree.
        if not getattr(self._gateway, "simulation_only", False) and abs(age_s) > self._timeout_s:
            logger.warning("Control message too old: %.0f ms", age_s * 1000)
            return

        self._ctx.last_valid_seq = max(self._ctx.last_valid_seq,msg.seq)
        self._ctx.last_valid_time = now
        self._ctx.latest_message = msg
        self._ctx.control_active = msg.control_enabled
        self.count_ingress('accepted')

        if getattr(self._gateway, "simulation_only", False):
            self._gateway.apply_control(msg)  # includes calibration, tracking loss and Stop
            self._ctx.control_active = self._gateway.get_state().control_active
        elif msg.control_enabled:
            self._gateway.apply_control(msg)
        else:
            self._gateway.safe_stop()

    async def watchdog(self, stop_event: asyncio.Event) -> None:
        """Periodically safe-stop if no valid control message arrives."""
        while not stop_event.is_set():
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=self._timeout_s / 2)
            except asyncio.TimeoutError:
                pass
            if stop_event.is_set():
                break
            age = time.monotonic() - self._ctx.last_valid_time
            if self._ctx.control_active and age > self._timeout_s:
                logger.warning("Control watchdog fired (no message for %.0f ms)", age * 1000)
                self._ctx.control_active = False
                self._gateway.safe_stop()

    @property
    def context(self) -> ControlContext:
        return self._ctx

    def bind_operator(self, participant) -> None:
        if participant.sid == self._operator_sid:
            return
        logger.info("New operator session; resetting sequence and calibration")
        self._gateway.safe_stop()
        self._operator_sid = participant.sid
        self._ctx = ControlContext(session_id=self._session_id)
        self.freshness = FreshnessContract()
        self._action_id = self._generation = 0
        self.ingress={};self._next_ingress=0.
        if hasattr(self._gateway, "begin_operator_session"):
            self._gateway.begin_operator_session(participant.sid)

    def disconnect_operator(self, participant) -> None:
        if participant.sid == self._operator_sid:
            self._ctx.control_active = False
            self._gateway.safe_stop()
