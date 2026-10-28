"""Synthetic 60 Hz action source with authenticated acknowledgment admission.

The client has no Supervisor, plant, model, registry or renderer access. Its
bootstrap is an explicitly trusted session handshake. Selection rays use world
coordinates from the exact virtually presented capture; this is not a headset
selection or presentation measurement. Only accepted server acknowledgments
provide measured acquisition anchors.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, replace
from queue import Empty, Full, Queue
from threading import Event, Thread
import time
from uuid import uuid4

from teleop_v2.actions import (
    SelectionWitness, WireAction, WirePresentation, decode_ack, encode_action,
)
from teleop_v2.domain import GenerationStamp, INPUT_LIFETIME_NS
from teleop_v2.transport import _identity, _integer


STATE_KEYS = (("tracking", "left"), ("tracking", "right"),
              ("grip", "left"), ("grip", "right"), ("focus", "global"),
              ("neutral", "global"), ("b", "global"))


@dataclass(frozen=True)
class ActionBootstrap:
    robot_id: str
    participant_id: str
    executor_participant_id: str
    clock_epoch: str
    stamp: GenerationStamp
    grab_generations: tuple[int, int]

    def __post_init__(self):
        for name in ("robot_id", "participant_id", "executor_participant_id", "clock_epoch"):
            _identity(getattr(self, name), name)
        if self.clock_epoch != "local-monotonic":
            raise ValueError("scripted client requires qualified same-host monotonic clock")
        if self.stamp.grab_generation != 0 or len(self.grab_generations) != 2:
            raise ValueError("global bootstrap with both arm generations required")
        for value in self.grab_generations:
            _integer(value, "grab generation")


@dataclass(frozen=True)
class StateReceipt:
    kind: str
    channel: str
    pressed: bool
    edge_generation: int
    edge_source_ns: int
    source_ns: int


@dataclass(frozen=True)
class Acquisition:
    channel: str
    stamp: GenerationStamp
    anchor: object
    observation_sequence: int
    reference: object
    action_id: str


@dataclass(frozen=True)
class PresentationReceipt:
    presentation: WirePresentation
    source_ns: int
    ack_ns: int
    stamp: GenerationStamp


@dataclass(frozen=True)
class ActionSnapshot:
    stamp: GenerationStamp
    grab_generations: tuple[int, int]
    states: tuple[StateReceipt, ...]
    acquisitions: tuple[Acquisition, ...]
    accepted_acks: int
    rejected_acks: int
    sent: int
    dropped: int
    pending_expired: int
    revocations: tuple[int, int]
    last_reset_serial: int | None
    presentation_receipt: PresentationReceipt | None
    send_offer_rejected: int = 0
    local_command_rejected: int = 0

    def channel_stamp(self, channel):
        if channel not in ("left", "right"):
            raise ValueError("arm required")
        return replace(self.stamp, grab_generation=self.grab_generations[("left", "right").index(channel)])

    def state(self, kind, channel):
        return next((s for s in self.states if (s.kind, s.channel) == (kind, channel)), None)

    def authority(self, channel, now_ns):
        grant = next((g for g in self.acquisitions if g.channel == channel), None)
        if grant is None or grant.stamp != self.channel_stamp(channel):
            return None
        for kind, side in (("tracking", channel), ("grip", channel), ("focus", "global")):
            state = self.state(kind, side)
            if state is None or not state.pressed or not 0 <= now_ns-state.source_ns < INPUT_LIFETIME_NS:
                return None
        return grant

    def reset_inputs_ready(self, now_ns):
        for kind, channel, expected in (("neutral","global",True),("focus","global",True),
            ("tracking","left",True),("tracking","right",True),("grip","left",False),("grip","right",False)):
            receipt=self.state(kind,channel)
            if receipt is None or receipt.pressed != expected or not 0 <= now_ns-receipt.source_ns < INPUT_LIFETIME_NS:
                return False
        return True  # Client input proof only; server owns rest/health/video gates.

    def presentation_ready(self,now_ns):
        receipt=self.presentation_receipt
        return bool(receipt is not None and receipt.stamp==self.stamp and
            0<=now_ns-receipt.source_ns<INPUT_LIFETIME_NS and
            receipt.presentation.presented_ns<=now_ns<receipt.presentation.valid_until_ns)


class ScriptedActions:
    def __init__(self, bootstrap: ActionBootstrap, send, *, frequency_hz=60., autostart=True):
        if not 1 <= frequency_hz <= 120:
            raise ValueError("finite action sampling frequency required")
        self.bootstrap, self.send = bootstrap, send
        self._transport_ready=getattr(send,"ready",getattr(getattr(send,"__self__",None),"ready",None))
        self.period_ns = round(1e9/frequency_hz)
        self.commands, self.acks = Queue(maxsize=32), Queue(maxsize=128)
        self._stop_request = Queue(maxsize=1)
        self._desired = {key: (False, 0, 0) for key in STATE_KEYS}
        # One input owner publishes a new immutable snapshot reference. The
        # source thread never mutates it or waits on an input-owner lock.
        self._input_snapshot = (dict(self._desired), None)
        self._presentation = None
        self._b_event_sent = self._b_event_delivered = -1
        self._state_acks, self._acquisitions = {}, {}
        self._sequences, self._ack_sequences = {}, {}
        self._pending = OrderedDict()
        self._revocations = {"left": 0, "right": 0}
        self._pending_revocations = {}
        self._stamp, self._grabs = bootstrap.stamp, bootstrap.grab_generations
        self._accepted = self._rejected = self._sent = self._dropped = self._expired = 0
        self._send_offer_rejected=self._local_command_rejected=0
        self._command_offer_rejected=self._ack_offer_rejected=0
        self._last_reset_serial = None
        self._presentation_receipt = None
        self._last_sample_ns = -1
        self._history = []
        self.history_truncated = 0
        self.failure = None
        self.stopped = Event()
        self.thread = None
        self._publish_snapshot()
        if autostart:
            self.thread = Thread(target=self._run, name="scripted-action-source", daemon=True)
            self.thread.start()

    def _publish_snapshot(self):
        self.snapshot = ActionSnapshot(self._stamp, self._grabs, tuple(self._state_acks.values()),
            tuple(self._acquisitions.values()), self._accepted, self._rejected,
            self._sent,self._dropped,self._expired,tuple(self._revocations[c] for c in ("left","right")),
            self._last_reset_serial,self._presentation_receipt,self._send_offer_rejected,self._local_command_rejected)

    def _event(self, **row):
        if len(self._history) < 20_000:
            self._history.append(row)
        else:
            self.history_truncated += 1

    def _revoke(self, channel=None):
        for side in ((channel,) if channel is not None else ("left", "right")):
            self._revocations[side] += 1
            self._acquisitions.pop(side, None)

    def _queue(self, command, *, priority=False):
        if self.stopped.is_set():
            return False
        try:
            (self._stop_request if priority else self.commands).put_nowait(command)
            return True
        except Full:
            self._command_offer_rejected += 1
            return False

    def set_state(self, kind, channel, pressed, *, source_ns=None):
        if (kind, channel) not in STATE_KEYS or type(pressed) is not bool:
            raise ValueError("declared boolean state required")
        edge_ns = time.monotonic_ns() if source_ns is None else _integer(source_ns, "edge time")
        if self.stopped.is_set():
            return False
        states,critical_b=self._input_snapshot
        prior=states[(kind,channel)]
        if edge_ns<prior[2]:
            return False
        if pressed==prior[0]:
            return True
        updated=dict(states)
        updated[(kind,channel)]=(pressed,prior[1]+1,edge_ns)
        if kind=="b" and pressed:
            critical_b=updated[(kind,channel)]
        self._input_snapshot=(updated,critical_b)
        return True

    def set_presentation(self, shown):
        if not isinstance(shown,WirePresentation):
            raise ValueError("exact wire presentation required")
        prior=self._presentation
        if prior is not None and shown.presented_ns<prior.presented_ns:
            return False
        _integer(shown.presented_ns,"original presented time")
        _integer(shown.valid_until_ns,"presentation deadline")
        if shown.valid_until_ns<shown.presented_ns:
            raise ValueError("presentation deadline")
        if self.stopped.is_set():
            return False
        self._presentation=shown
        return True

    def request_calibrate(self, *, source_ns=None):
        return self._request("calibrate", "global", source_ns=source_ns)

    def request_stop(self, *, source_ns=None):
        return self._request("stop", "global", priority=True, source_ns=source_ns)

    def request_grab(self, channel, presentation, ray_origin, ray_direction, *, source_ns=None):
        if channel not in ("left", "right") or not isinstance(presentation, WirePresentation):
            raise ValueError("arm and exact wire presentation required")
        snapshot = self.snapshot
        grip = snapshot.state("grip",channel)
        if grip is None or not grip.pressed:
            return None
        witness = SelectionWitness(grip.edge_generation,grip.edge_source_ns,tuple(ray_origin),tuple(ray_direction),coordinate_frame="world")
        return self._request("begin_grab",channel,(presentation,witness,snapshot.revocations[("left","right").index(channel)]),source_ns=source_ns)

    def _request(self, kind, channel, payload=None, *, priority=False, source_ns=None):
        identity = uuid4().hex
        requested = time.monotonic_ns() if source_ns is None else _integer(source_ns,"request source time")
        stamp = self.snapshot.stamp if channel == "global" else self.snapshot.channel_stamp(channel)
        if kind == "begin_grab":
            shown,witness,_=payload
            # Reject malformed requests at the caller boundary, before they
            # can terminate the independent sampling thread later.
            encode_action(WireAction(kind,identity,self.bootstrap.robot_id,self.bootstrap.participant_id,
                channel,stamp,0,requested,self.bootstrap.clock_epoch,presented_frame=shown,selection=witness))
        return identity if self._queue(("action",kind,channel,identity,payload,requested,stamp),priority=priority) else None

    def offer_ack(self, event):
        """Transport adapter supplies authenticated sender separately from body."""
        if event.get("kind") != "ack" or type(event.get("data")) is not bytes:
            return False
        try:
            self.acks.put_nowait((event.get("participant_id"), event["data"]))
            return True
        except Full:
            self._ack_offer_rejected += 1
            return False

    @staticmethod
    def _stream(kind, channel):
        return ("grip" if kind == "release" else kind, channel)

    def _emit(self, kind, channel, now_ns, *, identity=None, stamp_override=None, **payload):
        stream = self._stream(kind, channel)
        sequence = self._sequences.get(stream, 0)+1
        self._sequences[stream] = sequence
        stamp = stamp_override or (self._stamp if channel == "global" else self.snapshot.channel_stamp(channel))
        action = WireAction(kind, identity or uuid4().hex, self.bootstrap.robot_id,
            self.bootstrap.participant_id, channel, stamp, sequence, now_ns,
            self.bootstrap.clock_epoch, **payload)
        raw = encode_action(action)
        if len(self._pending) >= 256:
            old, _ = self._pending.popitem(last=False)
            self._pending_revocations.pop(old, None)
            self._expired += 1
        self._pending[action.action_id] = action
        if kind == "begin_grab":
            self._pending_revocations[action.action_id] = self._revocations[channel]
        offered=self.send(raw)
        if offered:
            self._sent += 1
        else:
            self._dropped += 1
            self._send_offer_rejected += 1
            self._pending.pop(action.action_id, None)
            self._pending_revocations.pop(action.action_id, None)
        self._event(kind="sent", action_type=kind, channel=channel, action_id=action.action_id,
                    sequence=sequence, source_ns=now_ns, offered=bool(offered))

    def _receive(self, sender, raw, now_ns):
        try:
            ack = decode_ack(raw)
        except (TypeError, ValueError):
            self._rejected += 1
            return
        action = self._pending.get(ack.action_id)
        b = self.bootstrap
        if (sender != b.executor_participant_id or action is None or ack.robot_id != b.robot_id or
            ack.participant_id != b.participant_id or ack.stamp.session_epoch != b.stamp.session_epoch or
            ack.stamp.config_hash != b.stamp.config_hash or ack.stamp.model_hash != b.stamp.model_hash or
            ack.stamp.scene_revision != b.stamp.scene_revision or ack.action_type != action.action_type or
            ack.sequence != action.sequence or ack.channel != action.channel or
            not action.source_time_ns <= ack.ack_time_ns <= now_ns or
            now_ns-action.source_time_ns >= INPUT_LIFETIME_NS):
            self._rejected += 1
            return
        if ack.action_type == "begin_grab" and ack.accepted and ack.reference != action.presented_frame.reference:
            self._rejected += 1
            return
        if ack.stamp.grab_generation != (0 if ack.channel == "global" else ack.grab_generations[("left", "right").index(ack.channel)]):
            self._rejected += 1
            return
        stream = self._stream(ack.action_type, ack.channel)
        current = self._stamp
        superseded = (ack.sequence <= self._ack_sequences.get(stream, -1) or
            ack.stamp.stop_generation < current.stop_generation or
            ack.stamp.calibration_revision < current.calibration_revision or
            any(new < old for new, old in zip(ack.grab_generations, self._grabs)) or
            (ack.action_type == "begin_grab" and ack.accepted and
             self._pending_revocations.get(ack.action_id) != self._revocations[ack.channel]))
        # A fresh authenticated receipt closes its exact original request even
        # when priority dispatch has advanced authority past it. Completion is
        # separate from applying a state/grant; none of these fences is relaxed.
        self._pending.pop(ack.action_id)
        self._pending_revocations.pop(ack.action_id, None)
        self._event(kind="ack", action_type=ack.action_type, action_id=ack.action_id, channel=ack.channel,
                    accepted=ack.accepted,reason=ack.reason,ack_ns=ack.ack_time_ns,reset_serial=ack.reset_serial,
                    state_applied=not superseded)
        if action.action_type=="b" and action.pressed:
            # Receipt permits a later release; it cannot qualify reset or
            # create acquisition authority, including for an old generation.
            self._b_event_delivered=max(self._b_event_delivered,action.edge_generation)
        if superseded:
            self._rejected += 1
            return
        self._ack_sequences[stream] = ack.sequence
        self._stamp = replace(ack.stamp, grab_generation=0)
        self._grabs = ack.grab_generations
        self._acquisitions = {c:g for c,g in self._acquisitions.items()
            if g.stamp == replace(self._stamp, grab_generation=self._grabs[("left", "right").index(c)])}
        if action.action_type=="presentation":
            self._presentation_receipt=(PresentationReceipt(action.presented_frame,action.source_time_ns,
                ack.ack_time_ns,ack.stamp) if ack.accepted else None)
        if not ack.accepted:
            self._rejected += 1
            return
        self._accepted += 1
        if ack.reset_serial is not None:
            self._last_reset_serial=ack.reset_serial
        if stream in self._desired:
            desired = self._desired[stream]
            if (action.pressed, action.edge_generation, action.edge_source_ns) == desired:
                self._state_acks[stream] = StateReceipt(*stream,action.pressed,action.edge_generation,action.edge_source_ns,action.source_time_ns)
        if ack.action_type == "begin_grab":
            grip = self._desired[("grip", ack.channel)]
            if grip[0] and action.selection.grip_edge_generation == grip[1] and action.selection.grip_edge_source_ns == grip[2]:
                self._acquisitions[ack.channel] = Acquisition(ack.channel, ack.stamp, ack.anchor,
                    ack.observation_sequence, ack.reference, ack.action_id)

    def sample(self, now_ns=None):
        """Snapshot bounded inputs before reading the live acquisition clock.

        A producer may enqueue during polling. Reading time first can falsely
        classify that already received command/ACK as future. Explicit clocks
        remain available for deterministic boundary tests; no original command
        time is replaced and genuine future/expired sources still reject.
        """
        commands = []
        for incoming, limit in ((self._stop_request, 1), (self.commands, 16)):
            for _ in range(limit):
                try:
                    commands.append(incoming.get_nowait())
                except Empty:
                    break
        states, critical_b = self._input_snapshot
        shown = self._presentation
        acknowledgements = []
        for _ in range(128):
            try:
                acknowledgements.append(self.acks.get_nowait())
            except Empty:
                break
        if now_ns is None:
            now_ns = time.monotonic_ns()
        _integer(now_ns, "source sample")
        if now_ns <= self._last_sample_ns:
            raise ValueError("source samples must strictly advance")
        self._last_sample_ns = now_ns
        for key, action in tuple(self._pending.items()):
            if now_ns-action.source_time_ns >= INPUT_LIFETIME_NS:
                self._pending.pop(key)
                self._pending_revocations.pop(key, None)
                self._expired += 1
        for sender, raw in acknowledgements:
            self._receive(sender, raw, now_ns)
        for (kind,channel),current in states.items():
            prior=self._desired[(kind,channel)]
            if current==prior or current[2]>now_ns:
                continue
            pressed,edge,edge_ns=current
            gap=edge>prior[1]+1
            self._desired[(kind,channel)]=current
            self._state_acks.pop((kind,channel),None)
            if kind in ("grip","tracking") and (not pressed or gap):
                self._revoke(channel)
            if (kind=="focus" and (not pressed or gap)) or (kind=="b" and (pressed or gap)):
                self._revoke()
        self._publish_snapshot()
        emitted_b=False
        if critical_b is not None and critical_b[1]>self._b_event_sent and critical_b[2]<=now_ns:
            self._b_event_sent=critical_b[1]
            if now_ns-critical_b[2]<INPUT_LIFETIME_NS:
                # Preserve a short B tap even when it ended between source
                # samples. This event retains the original press source time.
                self._emit("b","global",critical_b[2],pressed=True,
                    edge_generation=critical_b[1],edge_source_ns=critical_b[2])
                emitted_b=True
        for (kind, channel), (pressed, edge, edge_ns) in self._desired.items():
            if kind=="b":
                if emitted_b:
                    continue
                # Keep a subsequent release behind the original press until
                # its ACK, or until that original event expires. Never mint
                # a fresh pressed sample after the input has already released.
                if (not pressed and critical_b is not None and critical_b[1]>self._b_event_delivered
                    and now_ns-critical_b[2]<INPUT_LIFETIME_NS):
                    continue
            wire_kind = "release" if kind == "grip" and not pressed else kind
            self._emit(wire_kind, channel, now_ns, pressed=pressed, edge_generation=edge, edge_source_ns=edge_ns)
        if shown is not None and shown.presented_ns<=now_ns:
            self._emit("presentation","global",now_ns,presented_frame=shown)
        for _,kind,channel,identity,payload,requested,stamp in commands:
            if not 0 <= now_ns-requested < INPUT_LIFETIME_NS:
                self._dropped += 1
                self._local_command_rejected += 1
                self._event(kind="local_reject",action_id=identity,reason="command_source_expired_or_future",
                            source_ns=requested,sample_ns=now_ns)
                continue
            if kind == "stop":
                self._revoke()
                self._emit(kind,channel,requested,identity=identity,stamp_override=stamp)
            elif kind == "begin_grab":
                pressed, edge, edge_ns = self._desired[("grip", channel)]
                state = self._state_acks.get(("grip", channel))
                if not pressed or state is None or now_ns-state.source_ns >= INPUT_LIFETIME_NS:
                    self._dropped += 1
                    self._local_command_rejected += 1
                    self._event(kind="local_reject", action_id=identity, reason="grip_not_acknowledged")
                    continue
                shown,witness,revocation = payload
                if (witness.grip_edge_generation != edge or witness.grip_edge_source_ns != edge_ns or
                    revocation != self._revocations[channel]):
                    self._dropped += 1
                    self._local_command_rejected += 1
                    self._event(kind="local_reject",action_id=identity,reason="request_edge_retired")
                    continue
                self._emit(kind,channel,requested,identity=identity,stamp_override=stamp,
                           presented_frame=shown,selection=witness)
            else:
                self._emit(kind,channel,requested,identity=identity,stamp_override=stamp)
        self._publish_snapshot()

    def _run(self):
        deadline = time.monotonic_ns()
        try:
            while not self.stopped.is_set():
                if self._transport_ready is not None and not self._transport_ready.is_set():
                    self.stopped.wait(.002)
                    continue
                self.stopped.wait(max(0., (deadline-time.monotonic_ns())/1e9))
                if self.stopped.is_set():
                    break
                self.sample()
                source_ns = self._last_sample_ns
                deadline += self.period_ns
                if source_ns-deadline > self.period_ns:
                    deadline = source_ns+self.period_ns
        except Exception as error:
            self.failure = type(error).__name__+":"+str(error)

    def request_close(self):
        """Stop sampling without joining; distinct from a protocol Stop."""
        self.stopped.set()

    def close(self):
        self.request_close()
        if self.thread is not None:
            self.thread.join(1)
        return {"alive": self.thread is not None and self.thread.is_alive(), "failure": self.failure,
                "target_hz": 1e9/self.period_ns, "snapshot": self.snapshot,
                "history": self._history, "history_truncated": self.history_truncated}
