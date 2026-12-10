"""Strict network boundary for an injected physical owner runtime.

No SDK import, device discovery, lifecycle, camera capture or robot construction
occurs here. Only the reviewed runtime may qualify physical capabilities and
execute targets. Packet admission is not trajectory or physical acceptance.
The room adapter never forwards camera-preview packets to this boundary.
"""
from __future__ import annotations

import asyncio
import json
import math
import secrets
import time
from collections import Counter
from typing import Protocol

from .freshness import FreshnessContract
from .generated.control_pb2 import ControlMessage
from .generated.state_pb2 import StateMessage
from .runtime_diagnostics import emit
from .operator_diagnostics import OperatorDiagnostics

ROOM = "feather-carm-physical-robot"
IDENTITY = "ajux-carm-robot"
CONVENTION = "unity-left-handed-xyz-metres-xyzw-v1"
CAPABILITIES = ("owner_qualified", "path_qualified", "stop_qualified",
                "measured_feedback", "wrist_goals", "calibration", "camera_registration")
ACTIONS = frozenset(("calibrate", "calibrate_grip", "grip_prepare", "enable", "stop", "hold",
                     "release_left", "release_right"))


class PhysicalRuntime(Protocol):
    """Injected sole-owner interface. Acceptance must be bounded/nonblocking.

    accept_control keeps one latest goal, proves/installs owner-local expiry,
    and never treats a network declaration as qualified execution. snapshot
    supplies original observation times, never reader receipt times.
    """
    def begin_session(self, epoch: str) -> None: ...
    def accept_control(self, message: ControlMessage, source_deadline_s: float,
                       participant_epoch: str) -> bool: ...
    def stop(self, reason: str) -> None: ...
    def snapshot(self) -> dict: ...


class PhysicalIngress:
    MAX_PACKET = 4096

    def __init__(self, runtime: PhysicalRuntime, session_id: str = ROOM, *,
                 operator_identity: str = "operator", clock=time.monotonic):
        self.runtime, self.session_id = runtime, session_id
        self.operator_identity, self.clock = operator_identity, clock
        self.sid = None
        self.freshness = FreshnessContract(clock)
        self.sequence = self.action_id = -1
        self.action_ack = 0
        # Session selection token, not a claim that the native owner installed expiry.
        # Source expiry is independently bounded by the clock proof and runtime.
        self.lease = secrets.token_hex(16)
        self.generation = 0
        self.last_sample = -1.
        self.grabs = {"left": 0, "right": 0}
        self.retired = {"left": 0, "right": 0}
        self.grab_seen = {"left": 0., "right": 0.}
        self.counts = Counter()
        self.fault = None
        self.state_sequence = 0
        self.client_epoch = ''
        self.diagnostics = getattr(runtime,'diagnostics',None)

    def _stop(self, reason):
        emit(self,'ingress_hold',self.sequence,reason=reason)
        try:
            self.runtime.stop(reason)
        except Exception:
            self.fault = "physical_stop_failed"
            self.counts[self.fault] += 1
            raise
        for side, identity in self.grabs.items():
            self.retired[side] = max(self.retired[side], identity)
            self.grabs[side] = 0

    def bind(self, identity: str, sid: str):
        if identity != self.operator_identity or not isinstance(sid, str) or not sid:
            raise ValueError("Authenticated operator identity and SID required")
        if sid == self.sid:
            return
        self._stop("operator_session_changed")
        self.sid = sid
        self.freshness = FreshnessContract(self.clock)
        self.sequence = self.action_id = -1
        self.action_ack = 0
        # Session selection token, not a claim that the native owner installed expiry.
        # Source expiry is independently bounded by the clock proof and runtime.
        self.lease = secrets.token_hex(16)
        self.generation = 0
        self.last_sample = -1.
        self.client_epoch = ''
        self.grabs = {"left": 0, "right": 0}
        self.retired = {"left": 0, "right": 0}
        self.grab_seen = {"left": 0., "right": 0.}
        self.runtime.begin_session(sid)

    def disconnect(self, identity: str, sid: str):
        if identity == self.operator_identity and sid == self.sid:
            self._stop("operator_disconnected")
            self.sid = None
            self.freshness = FreshnessContract(self.clock)

    @staticmethod
    def _pose(pose):
        fields = (pose.x_m, pose.y_m, pose.z_m, pose.qx, pose.qy, pose.qz, pose.qw)
        if not all(math.isfinite(v) for v in fields):
            raise ValueError("Non-finite pose")
        if max(abs(v) for v in fields[:3]) > 100:
            raise ValueError("Pose outside encoding range")
        norm = sum(v*v for v in fields[3:])
        if not .98 <= norm <= 1.02:
            raise ValueError("Quaternion must be normalized XYZW")

    def _expire_grabs(self):
        now = self.clock()
        for side in ("left", "right"):
            if self.grabs[side] and now-self.grab_seen[side] >= 2.:
                self.retired[side] = max(self.retired[side], self.grabs[side])
                self.grabs[side] = 0

    def _payload(self, msg, require_goals=True):
        if msg.coordinate_frame != CONVENTION or msg.source != "quest-controller-livekit":
            raise ValueError("Unsupported source or convention")
        ranges = ((msg.feedback_speed_scale, 0, 1), (msg.motion_scale, .1, 4),
                  (msg.left_closure, 0, 1), (msg.right_closure, 0, 1),
                  (msg.torso_lift_axis, -1, 1), (msg.camera_yaw_axis, -1, 1),
                  (msg.camera_pitch_axis, -1, 1), (msg.base_forward_axis, -1, 1),
                  (msg.base_turn_axis, -1, 1))
        if any(not math.isfinite(v) or not low <= v <= high for v, low, high in ranges):
            raise ValueError("Invalid gain, axis or feedback factor")
        if require_goals and (not msg.wrist_targets_base_frame or not msg.wrist_targets_robot_frame):
            raise ValueError("Explicit measured-base wrist target convention required")
        self._expire_grabs()
        for side in ("left", "right"):
            if require_goals and getattr(msg, side+"_clutch"):
                if not getattr(msg, side+"_tracked"):
                    raise ValueError("Selected controller lacks tracking")
                self._pose(getattr(msg, side+"_wrist_target"))
                identity = getattr(msg, side+"_grab_id")
                if not identity or (identity != self.grabs[side] and identity <= self.retired[side]):
                    raise ValueError("Expired or missing grab identity")
                if identity != self.grabs[side] and identity < self.grabs[side]:
                    raise ValueError("Regressed grab identity")
        if msg.head_tracked:
            self._pose(msg.head)

    def receive(self, identity: str, sid: str, topic: str, data: bytes):
        """Return a clock response or accepted boolean. No automatic SID binding."""
        started=time.perf_counter_ns()
        emit(self,'packet_ingress',0,topic=topic,bytes=len(data),authorized_participant=bool(identity==self.operator_identity and sid==self.sid and self.sid is not None))
        if identity != self.operator_identity or sid != self.sid or self.sid is None:
            self.counts["wrong_operator"] += 1
            return False
        if topic not in ("robot.control", "robot.action", "robot.clock"):
            return False
        if len(data) > (512 if topic == "robot.clock" else self.MAX_PACKET):
            self.counts["oversize"] += 1
            return False
        try:
            if topic == "robot.clock":
                request = json.loads(data)
                if not isinstance(request, dict):
                    raise ValueError("Clock request must be object")
                return self.freshness.exchange(request)
            msg = ControlMessage()
            msg.ParseFromString(data)
            if msg.protocol_version != 2 or msg.session_id != self.session_id:
                raise ValueError("Physical protocol/session mismatch")
            action = bool(msg.action)
            if action != (topic == "robot.action") or (action and msg.action not in ACTIONS):
                raise ValueError("Invalid action lane")
            if action:
                if not msg.action_id or msg.action_id <= self.action_id or msg.control_generation <= self.generation:
                    raise ValueError("Old action/generation")
            elif msg.seq <= self.sequence or msg.control_generation != self.generation:
                raise ValueError("Old pose or wrong generation")
            # An authenticated Stop never waits for pose, tracking or timing proof.
            if action and msg.action == "stop":
                self._stop("operator_stop")
                self.action_id, self.generation = msg.action_id, msg.control_generation
                self.action_ack = msg.action_id
                self.client_epoch = msg.client_epoch
                self.counts["stop"] += 1
                return True
            if msg.lease_id != self.lease:
                raise ValueError("Wrong operator selection lease")
            age = self.freshness.validate(msg)
            emit(self,'source_admission',msg.seq,source_age_upper_s=age,
                 client_epoch=msg.client_epoch,control_generation=msg.control_generation,
                 action_id=msg.action_id,
                 sample_time_s=msg.sample_time_s,displayed_frame_id=msg.displayed_frame_id,
                 left_grab_id=msg.left_grab_id,right_grab_id=msg.right_grab_id,
                 left_tracked=msg.left_tracked,right_tracked=msg.right_tracked,
                 left_clutch=msg.left_clutch,right_clutch=msg.right_clutch)
            if msg.sample_time_s < self.last_sample:
                raise ValueError("Source sample regressed")
            if ((msg.left_clutch and not msg.left_tracked) or
                    (msg.right_clutch and not msg.right_tracked)):
                self._stop("controller_tracking_lost")
                raise ValueError("Selected controller tracking lost")
            self._payload(msg, require_goals=not action)
            if self.fault:
                raise ValueError("Physical transport fault latched")
            try:
                snapshot = self.runtime.snapshot()
            except Exception:
                self._stop("physical_feedback_read_fault")
                raise
            if not qualified(snapshot):
                raise ValueError("Physical owner not qualified")
            deadline = self.clock()+max(0., FreshnessContract.MAX_AGE-age)
            copied = ControlMessage()
            copied.CopyFrom(msg)
            try:
                accepted = self.runtime.accept_control(copied, deadline, self.sid)
            except Exception:
                self._stop("physical_owner_accept_fault")
                raise
            if type(accepted) is not bool:
                self._stop("physical_owner_missing_acceptance")
                raise ValueError("Runtime must return explicit acceptance")
            # Consume even declined packets; a rejected command cannot be replayed.
            self.sequence = max(self.sequence, msg.seq)
            self.last_sample = msg.sample_time_s
            if action:
                self.action_id = msg.action_id
                if accepted:
                    self.generation = msg.control_generation
                    self.action_ack = msg.action_id
            if accepted and action and msg.action in ("calibrate", "calibrate_grip"):
                for side in ("left", "right"):
                    self.retired[side] = max(self.retired[side], self.grabs[side])
                    self.grabs[side] = 0
            if accepted:self.client_epoch=msg.client_epoch
            if accepted and action and msg.action in ("release_left", "release_right"):
                side = msg.action.removeprefix("release_")
                self.retired[side] = max(self.retired[side], self.grabs[side])
                self.grabs[side] = 0
            if not action:
                for side in ("left", "right"):
                    current = getattr(msg, side+"_grab_id") if getattr(msg, side+"_clutch") else 0
                    if current and not accepted:
                        continue
                    if current != self.grabs[side]:
                        self.retired[side] = max(self.retired[side], self.grabs[side])
                        self.grabs[side] = current
                    if current and accepted:
                        self.grab_seen[side] = self.clock()
            self.counts["accepted" if accepted else "runtime_declined"] += 1
            emit(self,'ingress_result',msg.seq,accepted=accepted,action=msg.action,
                 source_deadline_s=deadline,processing_ms=(time.perf_counter_ns()-started)/1e6)
            return accepted
        except Exception as exc:
            self.counts["rejected_"+type(exc).__name__] += 1
            emit(self,'ingress_rejected',getattr(locals().get('msg'),'seq',0),
                 error=type(exc).__name__,processing_ms=(time.perf_counter_ns()-started)/1e6)
            # Runtime exceptions must inhibit, not silently leave the last target running.
            if not isinstance(exc, (ValueError, TypeError, json.JSONDecodeError)):
                self._stop("physical_ingress_fault")
            return False

    def state(self) -> StateMessage:
        snapshot = self.runtime.snapshot()
        if not isinstance(snapshot, dict) or snapshot.get("source_kind") != "physical_robot":
            raise ValueError("Runtime must supply typed physical robot state")
        self._expire_grabs()
        status = dict(snapshot)
        status["hands"] = {side:dict(hand, grab_id=self.grabs.get(side, 0),
                                    clutch=bool(self.grabs.get(side, 0)))
                           for side, hand in snapshot.get("hands", {}).items()}
        status.update(protocol_version=2, server_time_s=self.clock(),
                      client_epoch=self.client_epoch,
                      action_ack_id=self.action_ack, control_generation=self.generation,
                      lease=self.lease, sequence=snapshot.get("sequence", max(0, self.sequence)),
                      transport_counts=dict(self.counts))
        status["control_eligible"] = qualified(snapshot) and self.sid is not None and not self.fault
        if self.fault:
            status.update(enabled=False, reason=self.fault)
        payload = json.dumps(status, allow_nan=False, separators=(",", ":"))
        if len(payload.encode()) > 8192:
            raise ValueError("Physical state exceeds bounded payload")
        msg = StateMessage(session_id=self.session_id, seq=self.state_sequence,
            timestamp_ns=time.time_ns(), simulation_only=False,
            robot_connected=snapshot.get("robot_connected") is True,
            control_active=status.get("enabled") is True and status["control_eligible"],
            actuator_enabled=snapshot.get("actuator_enabled") is True,
            error_flags=self.fault or "", simulation_status_json=payload)
        self.state_sequence += 1
        return msg


def qualified(snapshot):
    """Explicit owner qualification, not inferred from a camera or connection."""
    if not isinstance(snapshot, dict) or snapshot.get("source_kind") != "physical_robot":
        return False
    caps = snapshot.get("capabilities", {})
    return (snapshot.get("physical_control_eligible") is True
            and isinstance(snapshot.get("runtime_epoch"), str) and bool(snapshot["runtime_epoch"])
            and isinstance(caps, dict) and caps.get("version") == 1
            and caps.get("wrist_goal_control") is True and all(caps.get(k) is True for k in CAPABILITIES)
            and snapshot.get("measured_robot_feedback_qualified") is True
            and snapshot.get("physical_extrinsics_qualified") is True)


async def publish_physical_state(ingress, participant, stop, interval_s=.05):
    """Latest-only lossy state. Publication failures terminate and stop the runtime."""
    if not .02 <= interval_s <= .1:
        raise ValueError("Bounded state publication interval required")
    try:
        while not stop.is_set():
            msg = ingress.state()
            await asyncio.wait_for(participant.publish_data(msg.SerializeToString(), reliable=False,
                                                            topic="robot.state"), .25)
            try:
                await asyncio.wait_for(stop.wait(), interval_s)
            except asyncio.TimeoutError:
                pass
    except BaseException:
        ingress._stop("physical_state_lane_failed")
        raise


class PhysicalRoomBinding:
    """Attach the injected owner to an already-authenticated dedicated room.

    Connecting credentials, camera ownership and process startup stay outside
    this class. A separate preview room is rejected, never upgraded in place.
    """
    def __init__(self, room, runtime, *, session_id=ROOM, clock=time.monotonic):
        if session_id != ROOM or getattr(room, "name", None) != ROOM:
            raise ValueError("Physical controls require their dedicated room")
        self.room = room
        self.ingress = PhysicalIngress(runtime, session_id, clock=clock)
        self.operator_diagnostics=OperatorDiagnostics(trace=self.ingress.diagnostics)
        self.stop_event = asyncio.Event()
        self.tasks = set()
        self.callbacks = {}
        self._closed = False

        def connected(participant):
            if getattr(participant, "identity", None) != self.ingress.operator_identity:
                return
            sid = getattr(participant, "sid", "")
            # Do not replace an active owner by a second participant event.
            if self.ingress.sid is not None and sid != self.ingress.sid:
                self.ingress.counts["competing_operator"] += 1
                return
            self.ingress.bind(participant.identity, sid)

        def disconnected(participant):
            self.ingress.disconnect(getattr(participant, "identity", ""),
                                    getattr(participant, "sid", ""))

        async def clock_reply(reply):
            try:
                await asyncio.wait_for(self.room.local_participant.publish_data(
                    json.dumps(reply, allow_nan=False, separators=(",", ":")).encode(),
                    reliable=False, topic="robot.clock",
                    destination_identities=[self.ingress.operator_identity]), .25)
            except Exception:
                self.ingress._stop("physical_clock_lane_failed")
                self.stop_event.set()

        def received(packet):
            if packet.topic=='operator.diagnostics':
                self.operator_diagnostics.accept(packet,self.ingress.sid)
                return
            participant = getattr(packet, "participant", None)
            result = self.ingress.receive(getattr(participant, "identity", ""),
                getattr(participant, "sid", ""), packet.topic, packet.data)
            if isinstance(result, dict):
                if len(self.tasks) >= 4:
                    self.ingress.counts["clock_backpressure"] += 1
                    return
                task = asyncio.create_task(clock_reply(result))
                self.tasks.add(task)
                task.add_done_callback(self.tasks.discard)

        def room_disconnected(*_):
            self.ingress._stop("physical_room_disconnected")
            self.ingress.sid = None
            self.stop_event.set()

        for event, callback in (("participant_connected", connected),
                ("participant_disconnected", disconnected), ("data_received", received),
                ("disconnected", room_disconnected)):
            room.on(event, callback)
            self.callbacks[event] = callback
        for participant in getattr(room, "remote_participants", {}).values():
            connected(participant)
        self.state_task = asyncio.create_task(publish_physical_state(
            self.ingress, room.local_participant, self.stop_event))

        def state_done(task):
            if not task.cancelled() and task.exception() is not None:
                self.stop_event.set()
        self.state_task.add_done_callback(state_done)

    async def close(self):
        if self._closed:
            return
        self._closed = True
        self.stop_event.set()
        original_error = None
        try:
            self.ingress._stop("physical_transport_closed")
        except BaseException as exc:
            original_error = exc
        # Stop failure is latched, but cannot skip network callback/task cleanup.
        for event, callback in self.callbacks.items():
            try:
                self.room.off(event, callback)
            except BaseException as exc:
                if original_error is None:
                    original_error = exc
        for task in self.tasks:
            task.cancel()
        self.state_task.cancel()
        try:
            await asyncio.gather(self.state_task, *self.tasks, return_exceptions=True)
        except BaseException as exc:
            if original_error is None:
                original_error = exc
        if original_error is not None:
            raise original_error
        if self.ingress.diagnostics is None:self.operator_diagnostics.close()
