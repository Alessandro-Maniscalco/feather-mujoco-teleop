"""Bounded authenticated control actions; source time and edge history survive transport.

Selection uses trusted cached measured geometry. The wire never supplies an
anchor, a reset grant, or a claim that numerical geometry was qualified.
"""
from __future__ import annotations

from collections import OrderedDict
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
import hashlib
import json
from typing import Callable

from .domain import FrameReference, GenerationStamp, PresentedFrame, SourceTime, Supervisor, INPUT_LIFETIME_NS, RESET_HOLD_NS
from .mapping import Pose
from .transport import ClockProof, _exact, _identity, _integer, _unique_object, _vector
from .body_inputs import BodyControls

MAX_ACTION_BYTES = 1200
ENABLE_HEALTH_POLICY = "captured_true_edges_original_200ms_fixed500ms_v1"
ENABLE_HEALTH_HANDOFF_NS = 500_000_000
ENABLE_HEALTH_STREAMS = ("focus:global", "tracking:left", "tracking:right")
ACTION_TYPES = frozenset(("release", "grip", "b", "y", "stop", "tracking", "focus", "neutral", "presentation", "calibrate", "begin_grab", "head", "body"))
BOOL_TYPES = frozenset(("release", "grip", "b", "y", "tracking", "focus", "neutral"))
STAMP_KEYS = ("session_epoch", "grab_generation", "stop_generation", "config_hash", "model_hash", "scene_revision", "calibration_revision")
ENVELOPE = {"version", "kind", "action_type", "action_id", "robot_id", "participant_id", "channel", "sequence", "source_time_ns", "clock_epoch", "payload", *STAMP_KEYS}


@dataclass(frozen=True)
class WirePresentation:
    reference: FrameReference
    presented_ns: int
    valid_until_ns: int


@dataclass(frozen=True)
class SelectionWitness:
    grip_edge_generation: int
    grip_edge_source_ns: int
    ray_origin: tuple[float, float, float]
    ray_direction: tuple[float, float, float]
    coordinate_frame: str = "world"


@dataclass(frozen=True)
class DirectSelectionWitness:
    grip_edge_generation: int
    grip_edge_source_ns: int
    point_world: tuple[float, float, float]
    coordinate_frame: str = "world"
    mode: str = "direct_proximity_v1"


@dataclass(frozen=True)
class WireAction:
    action_type: str
    action_id: str
    robot_id: str
    participant_id: str
    channel: str
    stamp: GenerationStamp
    sequence: int
    source_time_ns: int
    clock_epoch: str
    pressed: bool | None = None
    edge_generation: int | None = None
    edge_source_ns: int | None = None
    presented_frame: WirePresentation | None = None
    selection: SelectionWitness | DirectSelectionWitness | None = None
    head_orientation: tuple[float,float,float,float] | None = None
    body_controls: BodyControls | None = None


def priority_action(action: WireAction) -> bool:
    """Original Stop/B-press event, not periodic held-button lease renewal.

    Scripted/real input owners must preserve the physical press acquisition
    time in the original event's source time. Retries keep that same time and
    remain priority. Later genuinely acquired held-state samples use ordinary
    acknowledged delivery, so they cannot overwrite the original press.
    """
    return action.action_type == "stop" or (
        action.action_type == "b" and action.pressed is True and
        action.source_time_ns == action.edge_source_ns)


@dataclass(frozen=True)
class ParsedAction:
    """Strictly parsed bytes for the trusted, owned local IPC boundary only.

    Construction always validates the original external bytes. Pickling this
    immutable receipt is permitted only between owned processes; external
    packets must never be unpickled. No authority or freshness is cached here.
    """
    raw: bytes
    action: WireAction = field(init=False)
    fingerprint: str = field(init=False)

    def __post_init__(self):
        object.__setattr__(self, "action", decode_action(self.raw))
        object.__setattr__(self, "fingerprint", hashlib.sha256(self.raw).hexdigest())


def parse_action(raw: bytes) -> ParsedAction:
    return ParsedAction(raw)


@dataclass(frozen=True)
class SelectionEvidence:
    """Produced only by the trusted current measured-geometry owner."""
    anchor: Pose
    observation_sequence: int
    reference: FrameReference


@dataclass(frozen=True)
class WireAck:
    action_type: str
    action_id: str
    sequence: int
    robot_id: str
    participant_id: str
    channel: str
    accepted: bool
    reason: str
    ack_time_ns: int
    stamp: GenerationStamp
    grab_generations: tuple[int, int]
    anchor: Pose | None = None
    observation_sequence: int | None = None
    reference: FrameReference | None = None
    reset_serial: int | None = None


def _parse(raw):
    if type(raw) is not bytes or not 0 < len(raw) <= MAX_ACTION_BYTES:
        raise ValueError("action_packet_size")
    try:
        return json.loads(raw, object_pairs_hook=_unique_object,
                          parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
    except (UnicodeError, json.JSONDecodeError, RecursionError) as error:
        raise ValueError("action_json") from error


def _stamp(obj):
    for key in ("session_epoch", "config_hash", "model_hash"):
        _identity(obj[key], key)
    for key in ("grab_generation", "stop_generation", "scene_revision", "calibration_revision"):
        _integer(obj[key], key)
    return GenerationStamp(*(obj[key] for key in STAMP_KEYS))


def _frame(obj):
    _exact(obj, {"epoch", "frame_id", "profile_hash"}, "frame")
    return FrameReference(_identity(obj["epoch"], "frame_epoch"), _integer(obj["frame_id"], "frame_id"), _identity(obj["profile_hash"], "profile_hash"))


def _frame_dict(ref):
    return {"epoch":ref.epoch, "frame_id":ref.frame_id, "profile_hash":ref.profile_hash}


def decode_action(raw: bytes) -> WireAction:
    obj = _exact(_parse(raw), ENVELOPE, "action")
    if type(obj["version"]) is not int or obj["version"] != 1 or obj["kind"] != "action" or type(obj["action_type"]) is not str or obj["action_type"] not in ACTION_TYPES:
        raise ValueError("action_protocol")
    kind, channel = obj["action_type"], obj["channel"]
    if channel not in (("left", "right") if kind in ("release", "grip", "tracking", "begin_grab") else ("global",)):
        raise ValueError("action_channel")
    stamp = _stamp(obj)
    if channel == "global" and stamp.grab_generation != 0:
        raise ValueError("global_grab_generation")
    common = dict(action_type=kind, channel=channel, stamp=stamp)
    common.update({k:_identity(obj[k], k) for k in ("action_id", "robot_id", "participant_id", "clock_epoch")})
    common.update({k:_integer(obj[k], k) for k in ("sequence", "source_time_ns")})
    payload = obj["payload"]
    if kind in BOOL_TYPES:
        _exact(payload, {"pressed", "edge_generation", "edge_source_ns"}, "state")
        if type(payload["pressed"]) is not bool or (kind == "release" and payload["pressed"]):
            raise ValueError("action_state")
        edge, edge_ns = _integer(payload["edge_generation"], "edge_generation"), _integer(payload["edge_source_ns"], "edge_source_ns")
        if edge_ns > common["source_time_ns"]:
            raise ValueError("future_edge")
        return WireAction(**common, pressed=payload["pressed"], edge_generation=edge, edge_source_ns=edge_ns)
    if kind in ("begin_grab","presentation","head","body"):
        _exact(payload, {"presented_frame"} | ({"selection"} if kind=="begin_grab" else {"orientation"} if kind=='head' else {"controls"} if kind=='body' else set()), "presentation_payload")
        shown = _exact(payload["presented_frame"], {"reference", "presented_ns", "valid_until_ns"}, "presentation")
        presentation = WirePresentation(_frame(shown["reference"]), _integer(shown["presented_ns"], "presented_ns"), _integer(shown["valid_until_ns"], "valid_until_ns"))
        if presentation.valid_until_ns < presentation.presented_ns or presentation.presented_ns > common["source_time_ns"]:
            raise ValueError("presentation_time")
        if kind=="presentation":
            return WireAction(**common,presented_frame=presentation)
        if kind=='head':
            q=_vector(payload['orientation'],4,'head_orientation')
            if abs(sum(x*x for x in q)-1)>1e-6:raise ValueError('unit_head_orientation_required')
            return WireAction(**common,presented_frame=presentation,head_orientation=q)
        if kind=='body':
            controls=payload['controls']
            keys={'left_stick','right_stick','l3','r3'}
            triggers=None
            if isinstance(controls,dict) and 'triggers' in controls:
                keys.add('triggers')
                values=controls['triggers']
                if type(values) is not list or len(values)!=2:
                    raise ValueError('exact_left_right_triggers_required')
                triggers=tuple(values)
            controls=_exact(controls,keys,'body_controls')
            controls=BodyControls(_vector(controls['left_stick'],2,'left_stick'),
                _vector(controls['right_stick'],2,'right_stick'),controls['l3'],controls['r3'],triggers)
            return WireAction(**common,presented_frame=presentation,body_controls=controls)
        direct = type(payload["selection"]) is dict and payload["selection"].get("mode") == "direct_proximity_v1"
        selection = _exact(payload["selection"], {"grip_edge_generation", "grip_edge_source_ns", "coordinate_frame"} |
            ({"mode", "point_world"} if direct else {"ray_origin", "ray_direction"}), "selection")
        if selection["coordinate_frame"] != "world":
            raise ValueError("selection_coordinate_frame")
        edge = (_integer(selection["grip_edge_generation"], "grip_edge_generation"), _integer(selection["grip_edge_source_ns"], "grip_edge_source_ns"))
        if direct:
            witness = DirectSelectionWitness(*edge, _vector(selection["point_world"], 3, "point_world"))
        else:
            direction = _vector(selection["ray_direction"], 3, "ray_direction")
            if abs(sum(x*x for x in direction)-1) > 1e-6:
                raise ValueError("ray_direction_not_unit")
            witness = SelectionWitness(*edge, _vector(selection["ray_origin"],3,"ray_origin"), direction)
        if witness.grip_edge_source_ns > common["source_time_ns"]:
            raise ValueError("future_grip_edge")
        return WireAction(**common, presented_frame=presentation, selection=witness)
    _exact(payload, set(), "empty_action")
    return WireAction(**common)


def encode_action(action: WireAction) -> bytes:
    obj = {key:getattr(action, key) for key in ("action_type", "action_id", "robot_id", "participant_id", "channel", "sequence", "source_time_ns", "clock_epoch")}
    obj.update({key:getattr(action.stamp,key) for key in STAMP_KEYS}, version=1, kind="action")
    payload = {}
    if action.action_type in BOOL_TYPES:
        payload = {key:getattr(action,key) for key in ("pressed", "edge_generation", "edge_source_ns")}
    elif action.action_type in ("begin_grab","presentation","head","body"):
        shown, selection = action.presented_frame, action.selection
        payload = {"presented_frame":{"reference":_frame_dict(shown.reference),"presented_ns":shown.presented_ns,"valid_until_ns":shown.valid_until_ns}}
        if action.action_type=="begin_grab":
            fields = ("mode", "point_world") if type(selection) is DirectSelectionWitness else ("ray_origin", "ray_direction")
            payload["selection"]={key:getattr(selection,key) for key in ("grip_edge_generation", "grip_edge_source_ns", "coordinate_frame", *fields)}
        if action.action_type=='head':payload['orientation']=action.head_orientation
        if action.action_type=='body':
            if type(action.body_controls) is not BodyControls:raise ValueError('typed_body_controls_required')
            payload['controls']={key:getattr(action.body_controls,key) for key in ('left_stick','right_stick','l3','r3')}
            if action.body_controls.triggers is not None:
                payload['controls']['triggers']=action.body_controls.triggers
    obj["payload"] = payload
    raw = json.dumps(obj,separators=(",",":"),allow_nan=False).encode()
    decode_action(raw)
    return raw


def encode_ack(ack: WireAck) -> bytes:
    obj = {key:getattr(ack,key) for key in ("action_type","action_id","sequence","robot_id","participant_id","channel","accepted","reason","ack_time_ns","grab_generations","observation_sequence","reset_serial")}
    obj.update({key:getattr(ack.stamp,key) for key in STAMP_KEYS},version=1,kind="action_ack")
    obj["anchor"] = None if ack.anchor is None else {"position":ack.anchor.position,"orientation":ack.anchor.orientation}
    obj["reference"] = None if ack.reference is None else _frame_dict(ack.reference)
    raw = json.dumps(obj,separators=(",",":"),allow_nan=False).encode()
    decode_ack(raw)
    return raw


def decode_ack(raw: bytes) -> WireAck:
    keys = {"version","kind","action_type","action_id","sequence","robot_id","participant_id","channel","accepted","reason","ack_time_ns","grab_generations","observation_sequence","reset_serial","anchor","reference",*STAMP_KEYS}
    obj = _exact(_parse(raw),keys,"ack")
    if type(obj["version"]) is not int or obj["version"] != 1 or obj["kind"] != "action_ack" or type(obj["action_type"]) is not str or obj["action_type"] not in ACTION_TYPES or type(obj["accepted"]) is not bool or obj["channel"] not in ("left","right","global"):
        raise ValueError("ack_protocol")
    for key in ("action_id","robot_id","participant_id","reason"):
        _identity(obj[key],key)
    for key in ("sequence","ack_time_ns"):
        _integer(obj[key],key)
    grabs = obj["grab_generations"]
    if type(grabs) is not list or len(grabs) != 2:
        raise ValueError("ack_grabs")
    grabs = tuple(_integer(x,"grab_generation") for x in grabs)
    for key in ("observation_sequence","reset_serial"):
        if obj[key] is not None: _integer(obj[key],key)
    anchor = obj["anchor"]
    if anchor is not None:
        _exact(anchor,{"position","orientation"},"measured_anchor")
        anchor = Pose(_vector(anchor["position"],3,"anchor_position"), _vector(anchor["orientation"],4,"anchor_orientation"))
    ref = None if obj["reference"] is None else _frame(obj["reference"])
    if obj["accepted"] and obj["action_type"] == "begin_grab" and (anchor is None or ref is None or obj["observation_sequence"] is None):
        raise ValueError("grab_ack_missing_evidence")
    stamp=_stamp(obj)
    expected_grab=0 if obj["channel"]=="global" else grabs[("left","right").index(obj["channel"])]
    if stamp.grab_generation!=expected_grab:
        raise ValueError("ack_generation_inconsistent")
    expected_channels=("left","right") if obj["action_type"] in ("release","grip","tracking","begin_grab") else ("global",)
    if obj["channel"] not in expected_channels:
        raise ValueError("ack_action_channel")
    if (obj["action_type"]!="begin_grab" or not obj["accepted"]) and any(x is not None for x in (anchor,ref,obj["observation_sequence"])):
        raise ValueError("unexpected_grab_evidence")
    if obj["reset_serial"] is not None and (obj["action_type"]!="b" or obj["reason"] not in ("reset_acknowledged","reset_ack_rejected")):
        raise ValueError("unexpected_reset_evidence")
    if obj["reason"] in ("reset_acknowledged","reset_ack_rejected") and (
        obj["action_type"]!="b" or obj["reset_serial"] is None or obj["reset_serial"]<=0 or
        obj["accepted"]!=(obj["reason"]=="reset_acknowledged")):
        raise ValueError("reset_ack_missing_evidence")
    return WireAck(**{key:obj[key] for key in ("action_type","action_id","sequence","robot_id","participant_id","channel","accepted","reason","ack_time_ns","observation_sequence","reset_serial")}, stamp=stamp,grab_generations=grabs,anchor=anchor,reference=ref)


@dataclass(frozen=True)
class _Cursor:
    sequence: int
    source: SourceTime
    pressed: bool | None
    edge_generation: int | None
    edge_source_ns: int | None
    stamp: GenerationStamp


class ActionDispatcher:
    """One executor owner; transport identity is supplied out of band.

    `select` must inspect already available, trusted measured geometry and
    return immediately. It may not run a solver, renderer, network call or wait.
    Unknown/stale geometry returns None. Call tick() at each executor tick.
    """
    def __init__(self, supervisor: Supervisor, *, select: Callable, ack_capacity=128,
                 head_handler=None, operation_handler=None, body_handler=None, body_fence_handler=None, park_health_handler=None, park_presentation_handler=None, y_state_handler=None, grab_handler=None, final_transaction_handler=None,
                 physical_continuity_policy='strict_generation_v1',state_witness_policy=None,ingress_policy=None,
                 handoff_witness_policy=None,enable_health_continuity_policy=None,y_release_policy=None,y_hold_policy=None):
        if type(ack_capacity) is not int or not 1 <= ack_capacity <= 1024:
            raise ValueError("finite_ack_capacity")
        if physical_continuity_policy not in ('strict_generation_v1','same_grab_edge_v2'):
            raise ValueError('physical_continuity_policy')
        self.physical_continuity_policy=physical_continuity_policy
        if state_witness_policy not in(None,'pose_true_edge_generations_v2'):
            raise ValueError('explicit_pose_state_witness_policy_required')
        self.state_witness_policy=state_witness_policy
        if ingress_policy not in(None,'complete_owned_ingress_before_expiry_v1'):
            raise ValueError('explicit_owned_ingress_batch_policy_required')
        self.ingress_policy=ingress_policy
        if handoff_witness_policy is not None and (
                handoff_witness_policy!='overlapping_original_true_edges_v1' or
                state_witness_policy!='pose_true_edge_generations_v2' or
                ingress_policy!='complete_owned_ingress_before_expiry_v1'):
            raise ValueError('explicit_overlapping_original_handoff_policy_required')
        self.handoff_witness_policy=handoff_witness_policy
        if enable_health_continuity_policy is not None and (
                enable_health_continuity_policy!=ENABLE_HEALTH_POLICY or
                not supervisor.require_enable or handoff_witness_policy!='overlapping_original_true_edges_v1'):
            raise ValueError('explicit_enable_health_continuity_policy_required')
        self.enable_health_continuity_policy=enable_health_continuity_policy
        self._enable_health_handoff=None
        self._ingress_batch_active=False;self._ingress_batch_count=0
        self._intent_state_witnesses={}
        self._physical_grab_fences={}
        self.supervisor, self.select, self.ack_capacity = supervisor, select, ack_capacity
        if head_handler is not None and not callable(head_handler):raise ValueError('owned_head_handler_required')
        self.head_handler=head_handler
        if operation_handler is not None and (not supervisor.require_enable or not callable(operation_handler)):
            raise ValueError('explicit_owned_operation_handler_required')
        self.operation_handler = operation_handler
        if final_transaction_handler is not None and not callable(final_transaction_handler):raise ValueError("owned_final_transaction_handler_required")
        self.final_transaction_handler=final_transaction_handler
        if y_state_handler is not None and (not supervisor.require_enable or not callable(y_state_handler)):
            raise ValueError('explicit_owned_y_state_handler_required')
        self.y_state_handler=y_state_handler
        if grab_handler is not None and not callable(grab_handler):raise ValueError("owned_grab_handler_required")
        self.grab_handler=grab_handler
        if body_handler is not None and (not supervisor.require_enable or not callable(body_handler)):
            raise ValueError('explicit_owned_body_handler_required')
        self.body_handler = body_handler
        if body_fence_handler is not None and not callable(body_fence_handler):raise ValueError("callable_body_fence_required")
        self.body_fence_handler=body_fence_handler
        if (body_handler is not None and ingress_policy=='complete_owned_ingress_before_expiry_v1' and
                body_fence_handler is None):raise ValueError('owned_body_fence_required')
        if park_health_handler is not None and (not supervisor.require_enable or not callable(park_health_handler)):
            raise ValueError('explicit_owned_park_health_handler_required')
        self.park_health_handler=park_health_handler
        if park_presentation_handler is not None and (not supervisor.require_enable or not callable(park_presentation_handler)):
            raise ValueError("explicit_owned_park_presentation_handler_required")
        self.park_presentation_handler=park_presentation_handler
        from .y_gesture import YGesture, COMPLETED_RELEASE_POLICY, OWNED_DISABLE_HOLD_POLICY
        if y_release_policy is not None and (
                y_release_policy != COMPLETED_RELEASE_POLICY or not supervisor.require_enable):
            raise ValueError("explicit_completed_y_release_policy_required")
        if y_hold_policy is not None and (
                y_hold_policy != OWNED_DISABLE_HOLD_POLICY or
                y_release_policy != COMPLETED_RELEASE_POLICY or
                handoff_witness_policy != 'overlapping_original_true_edges_v1'):
            raise ValueError("explicit_owned_disable_hold_policy_required")
        self.y_hold_policy = y_hold_policy
        self.y_hold_continuity = None
        self.body_health_continuity = None
        self.y_gesture = YGesture(release_policy=y_release_policy,input_lifetime_ns=supervisor.latency_profile.input_ns)
        self._epoch = None
        self._cursors = {}
        self._leases = {}
        self._acks = OrderedDict()
        self._b_hold_source = None
        self._b_blocked = True
        self._reset_eligible_since_ns = None
        self._blocked_grip = set()
        # Production input state starts unknown. Only a fresh authenticated
        # cumulative sample can assert both sticks are neutral.
        supervisor.set_health(supervisor._last_now_ns,sticks_neutral=False)

    def _session(self):
        epoch = (self.supervisor.session_epoch, self.supervisor.source_clock_epoch)
        if self._epoch != epoch:
            self._epoch = epoch
            self._cursors.clear()
            self._leases.clear()
            self._enable_health_handoff=None
            self._intent_state_witnesses.clear()
            self._acks.clear()
            self._b_hold_source = None
            self._b_blocked = True
            self._reset_eligible_since_ns = None
            self._blocked_grip.clear()
            self._physical_grab_fences.clear()
            self.supervisor.set_health(self.supervisor._last_now_ns,sticks_neutral=False)

    @staticmethod
    def _stream(action):
        kind = "grip" if action.action_type == "release" else action.action_type
        return kind+":"+action.channel

    def _ack(self, action, now_ns, accepted, reason, *, evidence=None, reset_serial=None):
        s = self.supervisor
        stamp = s.stamp(action.channel) if action.channel in s.channels else GenerationStamp(s.session_epoch,0,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)
        return WireAck(action.action_type,action.action_id,action.sequence,s.robot_id,action.participant_id,action.channel,
            accepted,reason,now_ns,stamp,tuple(s.channels[c].generation for c in ("left","right")),
            None if evidence is None else evidence.anchor,
            None if evidence is None else evidence.observation_sequence,
            None if evidence is None else evidence.reference,reset_serial)

    def _remember(self, key, fingerprint, ack):
        self._acks[key] = (fingerprint,ack)
        self._acks.move_to_end(key)
        if len(self._acks) > self.ack_capacity:
            self._acks.popitem(last=False)
        return ack

    def _cancel_b_continuity(self):
        self._b_hold_source = None
        self._b_blocked = True
        self._reset_eligible_since_ns = None
        self.supervisor._cancel_reset()

    def _reset_eligibility(self,now_ns):
        if self._ingress_batch_active:return
        states=(("focus:global",True),("neutral:global",True),
                ("tracking:left",True),("tracking:right",True),("grip:left",False),("grip:right",False))
        if self._b_blocked or not self.supervisor._reset_gates(now_ns) or not all(self._fresh_state(stream,pressed,now_ns) for stream,pressed in states):
            self._reset_eligible_since_ns=None
            if self._b_hold_source is not None:
                self._cancel_b_continuity()
        elif self._reset_eligible_since_ns is None:
            self._reset_eligible_since_ns=now_ns

    def reset_blockers(self, now_ns):
        """Read-only explanation of current reset fences; never grants authority."""
        s=self.supervisor
        if not s.stop_latched:return ['unknown']
        try:
            if self._ingress_batch_active or type(now_ns) is not int:
                return ['unknown']
            blockers=set()
            if not s.connected or not s.healthy:blockers.add('health')
            if not (s.calibrated or s.require_enable):blockers.add('unknown')
            if not s.clock_valid:blockers.add('clock')
            if not s.focused or not self._fresh_state('focus:global',True,now_ns):blockers.add('focus')
            if not s.sticks_neutral or not self._fresh_state('neutral:global',True,now_ns):blockers.add('neutral')
            if s._video_reason(s.presentation,now_ns) is not None:blockers.add('video')
            for side,c in s.channels.items():
                if not c.tracked or not self._fresh_state('tracking:'+side,True,now_ns):blockers.add('tracking_'+side)
                if c.grip_pressed or not self._fresh_state('grip:'+side,False,now_ns):blockers.add('grip_'+side)
                if s._feedback_reason(side,now_ns) is not None:blockers.add('feedback_'+side)
                if not c.stationary:blockers.add('rest')
            if getattr(s,'auxiliary_rest_check',None) is not None and s.auxiliary_rest_check(now_ns) is not True:
                blockers.add('rest')
            # A continuing valid hold has already passed the release fence.
            if self._b_blocked or s._b_pressed and self._b_hold_source is None:
                blockers.add('b_release')
            if not s._reset_gates(now_ns) and not blockers:blockers.add('unknown')
            if not blockers and self._reset_eligible_since_ns is None:blockers.add('unknown')
            return sorted(blockers)
        except Exception:
            return ['unknown']

    def _lease_source(self,stream,cursor,now_ns,*,admitted_before=None):
        source=cursor.source
        if not cursor.pressed or not self._intent_state_witnesses:return source
        s=self.supervisor
        for side,(intent,edges,admitted_ns)in self._intent_state_witnesses.items():
            if admitted_before is not None and admitted_ns>=admitted_before:continue
            edge=edges.get(stream)
            if (edge!=(cursor.edge_generation,cursor.edge_source_ns)or
                    not s._matches_stamp(intent.stamp,side)or
                    not intent.source.valid(now_ns,s.source_clock_epoch)or
                    intent.source.upper_age(now_ns)>=self.supervisor.latency_profile.input_ns):continue
            if intent.source.original>source.original:source=intent.source
        return source

    @staticmethod
    def _original_sources_overlap(previous,current,clock_epoch,lifetime_ns=INPUT_LIFETIME_NS):
        return (current.original>previous.original and
                previous.valid(current.latest_ns,clock_epoch) and
                current.latest_ns<min(previous.earliest_ns+lifetime_ns,previous.proof_expires_ns))

    def _body_health_continuous(self,action,source,now_ns,owned_received_ns,*,enable_handoff=False):
        """Check an existing same-edge lease without renewing original time."""
        s=self.supervisor;stream=self._stream(action);old=self._leases[stream]
        raw_deadline=min(old.source.earliest_ns+s.latency_profile.input_ns,old.source.proof_expires_ns)
        valid_receipt=type(owned_received_ns) is int and 0<=owned_received_ns<=now_ns
        prior=(self._lease_source(stream,old,owned_received_ns,admitted_before=owned_received_ns)
               if valid_receipt else old.source)
        deadline=min(prior.earliest_ns+s.latency_profile.input_ns,prior.proof_expires_ns)
        cached=self._acks.get((stream,old.sequence));ack=None if cached is None else cached[1]
        stamp=old.stamp
        authority=(type(stamp) is GenerationStamp and s.connected and s.healthy and
            s.focused and s.clock_valid and (action.action_type=='focus' or s.channels[action.channel].tracked) and
            (stamp.session_epoch,stamp.stop_generation,stamp.config_hash,stamp.model_hash,stamp.scene_revision)==
            (s.session_epoch,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision) and
            (enable_handoff or stamp.calibration_revision==s.calibration_revision))
        raw_fresh=old.source.valid(now_ns,s.source_clock_epoch) and old.source.upper_age(now_ns)<s.latency_profile.input_ns
        checks=(('owned_receipt',valid_receipt),('authority',authority),
            ('prior_ack',ack is not None and ack.accepted and ack.stamp==old.stamp),
            ('prior_ack_before_receipt',valid_receipt and ack is not None and ack.ack_time_ns<owned_received_ns),
            ('receipt_before_expiry',valid_receipt and owned_received_ns<deadline),
            ('source_by_receipt',valid_receipt and source.earliest_ns<=owned_received_ns),
            ('prior_valid_at_receipt',valid_receipt and prior.valid(owned_received_ns,s.source_clock_epoch)),
            ('original_overlap',self._original_sources_overlap(prior,source,s.source_clock_epoch,s.latency_profile.input_ns)))
        failed=None if raw_fresh else next((name for name,ok in checks if not ok),None)
        channel=None if action.action_type=='focus' else ('base' if action.channel=='left' else 'torso')
        self.body_health_continuity=dict(stream=stream,raw_deadline_ns=raw_deadline,effective_deadline_ns=deadline,
            native_received_ns=owned_received_ns if type(owned_received_ns) is int and 0<=owned_received_ns<2**63 else None,prior_ack_ns=None if ack is None else ack.ack_time_ns,
            failed_check=failed,fenced_channel=('both' if channel is None else channel) if failed else None,
            raw_fresh=raw_fresh,continuous=failed is None)
        return failed is None

    def _stamp_handoff_body_fence(self,action,source,now_ns,owned_received_ns,*,enable_handoff=False):
        if (self._ingress_batch_active and self.body_fence_handler is not None and
                action.action_type in ('focus','tracking') and action.pressed is True and
                not self._body_health_continuous(action,source,now_ns,owned_received_ns,enable_handoff=enable_handoff)):
            self.body_health_continuity['fence_scope']='body_arming_only'
            self.body_fence_handler(None if action.action_type=='focus' else self.body_health_continuity['fenced_channel'],now_ns,arming_only=True)

    def _enable_health_context(self):
        s=self.supervisor
        return (s.owner,s.source_clock_epoch,s._reset_serial,s.input_loss_revision,
                tuple(s.stamp(side) for side in ('left','right')))

    def _refresh_enable_health(self,now_ns):
        handoff=self._enable_health_handoff
        if handoff is None:return
        deadline,context,captured=handoff;s=self.supervisor
        if (now_ns>=deadline or context!=self._enable_health_context() or
                not s.connected or not s.operator_enabled or s.calibrated or s.stop_latched or
                not s.healthy or not s.focused or not s.clock_valid or
                any(not c.tracked or c.grabbed or c.grip_pressed for c in s.channels.values()) or
                any(self._cursors.get('grip:'+side) is not None and self._cursors['grip:'+side].pressed
                    for side in ('left','right')) or
                any(stream not in self._cursors or
                    (self._cursors[stream].edge_generation,self._cursors[stream].edge_source_ns)!=(edge,edge_ns)
                    for stream,(_,_,edge,edge_ns) in captured.items())):
            self._enable_health_handoff=None

    def _capture_enable_health(self,prior,source,now_ns):
        if prior is None:return
        context,leases=prior;s=self.supervisor
        current=self._enable_health_context()
        if context[:4]!=current[:4]:return
        # Only this exact successful Enable's calibration/grab increments.
        if any(replace(old,grab_generation=old.grab_generation+1,
                calibration_revision=old.calibration_revision+1)!=new
                for old,new in zip(context[4],current[4])):return
        captured={}
        for stream,lease in leases.items():
            channel=stream.split(':')[1]
            old=context[4][0 if channel!='right' else 1]
            new=current[4][0 if channel!='right' else 1]
            if channel=='global':old,new=replace(old,grab_generation=0),replace(new,grab_generation=0)
            if lease is None or lease.stamp!=old or not lease.pressed:return
            captured[stream]=(old,new,lease.edge_generation,lease.edge_source_ns)
        self._enable_health_handoff=(source.earliest_ns+ENABLE_HEALTH_HANDOFF_NS,current,captured)
        self._refresh_enable_health(now_ns)

    def _enable_health_continuity(self,action,expected,source,now_ns):
        self._refresh_enable_health(now_ns)
        handoff=self._enable_health_handoff
        if (handoff is None or not self._ingress_batch_active or
                action.action_type not in ('focus','tracking') or action.pressed is not True):return False
        captured=handoff[2].get(self._stream(action));lease=self._leases.get(self._stream(action))
        if captured is None or lease is None:return False
        old,new,edge,edge_ns=captured
        if (action.stamp!=old or expected!=new or lease.stamp not in (old,new) or not lease.pressed or
                action.edge_generation!=edge or action.edge_source_ns!=edge_ns or
                lease.edge_generation!=edge or lease.edge_source_ns!=edge_ns):return False
        return ((lease.source.valid(now_ns,self.supervisor.source_clock_epoch) and
                 lease.source.upper_age(now_ns)<self.supervisor.latency_profile.input_ns) or
                self._original_sources_overlap(lease.source,source,self.supervisor.source_clock_epoch,self.supervisor.latency_profile.input_ns))

    def _same_handoff_true_edge(self,stream,cursor,intent,now_ns):
        """Fresh original evidence may bridge only an intact overlapping edge.

        A later receipt cannot revive expired authority. This path is available
        only before the single final expiry pass of one bounded owned handoff.
        Explicit loss or an earlier owner expiry already fences the grab.
        """
        s=self.supervisor;c=s.channels[intent.channel];stamp=cursor.stamp
        if (self.handoff_witness_policy!='overlapping_original_true_edges_v1' or
                not self._ingress_batch_active or not cursor.pressed or
                not c.grabbed or not c.tracked or not c.grip_pressed or c.release_required or
                not s.focused or s._common_reason()or type(stamp)is not GenerationStamp or
                (stamp.session_epoch,stamp.stop_generation,stamp.config_hash,stamp.model_hash,
                 stamp.scene_revision,stamp.calibration_revision)!=(s.session_epoch,s.stop_generation,
                 s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)or
                not intent.source.valid(now_ns,s.source_clock_epoch)or
                intent.source.upper_age(now_ns)>=self.supervisor.latency_profile.input_ns):return False
        previous=cursor.source
        # Retained admitted originals may have expired during idle wall time;
        # their fixed intervals still prove whether acquisition overlapped.
        for side,(prior,edges,_)in self._intent_state_witnesses.items():
            if (edges.get(stream)==(cursor.edge_generation,cursor.edge_source_ns)and
                    s._matches_stamp(prior.stamp,side)and prior.source.original>previous.original):
                previous=prior.source
        return self._original_sources_overlap(previous,intent.source,s.source_clock_epoch,s.latency_profile.input_ns)

    def submit_bound_intent(self,intent,binding,now_ns):
        """One owner admits a pose, then retains its exact existing TRUE edges.

        A witness is fresh acquired evidence, never a rewritten action cursor
        or permission to acquire/revive a grab. At most two original intents
        survive here; replay, expiry and all ordinary domain checks still bind.
        """
        self._session();s=self.supervisor
        valid=(self.state_witness_policy=='pose_true_edge_generations_v2'and
            type(binding)is tuple and len(binding)==3 and
            all(type(v)is int and 0<=v<2**63 for v in binding)and
            intent.channel in s.channels and s._matches_stamp(intent.stamp,intent.channel))
        streams=('tracking:'+intent.channel,'grip:'+intent.channel,'focus:global')
        edges={}
        if valid:
            for stream,generation in zip(streams,binding):
                cursor=self._leases.get(stream)
                if(cursor is None or cursor.edge_generation!=generation or
                        not(self._fresh_state(stream,True,now_ns)or
                            self._same_handoff_true_edge(stream,cursor,intent,now_ns))):
                    valid=False;break
                edges[stream]=(cursor.edge_generation,cursor.edge_source_ns)
        if not valid:
            s._time(now_ns);s._event(now_ns,'reject',intent.channel,'physical_state_binding',intent)
            return False
        if not s.submit_intent(intent,now_ns):return False
        self._intent_state_witnesses[intent.channel]=(intent,edges,now_ns)
        return True

    def _fresh_state(self,stream,pressed,now_ns):
        cursor=self._leases.get(stream)
        if cursor is None or cursor.pressed is not pressed:
            return False
        s=self.supervisor
        stamp=cursor.stamp
        source=self._lease_source(stream,cursor,now_ns)
        # Physical tracking/grip continuity survives a successful acquisition's
        # grab-generation increment. Every broader authority revision still
        # requires a newly admitted sample. Compare current fields directly;
        # constructing and replacing stamps would revalidate the same immutable
        # identities repeatedly without adding source or authority evidence.
        return (type(stamp) is GenerationStamp and
                stamp.session_epoch==s.session_epoch and stamp.stop_generation==s.stop_generation and
                stamp.config_hash==s.config_hash and stamp.model_hash==s.model_hash and
                stamp.scene_revision==s.scene_revision and stamp.calibration_revision==s.calibration_revision and
                source.valid(now_ns,s.source_clock_epoch) and source.upper_age(now_ns)<self.supervisor.latency_profile.input_ns)

    def _y_hold_original_overlap(self, action, previous, source, now_ns, owned_received_ns, eligible):
        """Only an intact admitted Disable hold can replace its original witness.

        A prior tick/loss/recovery cancellation leaves no live mode to continue.
        Native receipt and both original clock proofs remain independent gates.
        """
        g=self.y_gesture;s=self.supervisor;lease=self._leases.get('y:global')
        if self.y_hold_policy is None or previous is None or g.last is None:return False
        prior=g.last['source']
        if g._fresh(prior,now_ns):return False
        deadline=min(prior.earliest_ns+s.latency_profile.input_ns,prior.proof_expires_ns)
        checks=(('complete_owned_batch',self._ingress_batch_active),
            ('live_disable_hold',g.mode=='disable_hold' and s.operator_enabled),
            ('current_eligibility',eligible),('same_context',g.context==self._y_context()),
            ('same_original_lease',lease is not None and lease==previous and lease.source==prior),
            ('same_authority',lease is not None and lease.stamp==action.stamp),
            ('same_held_edge',action.pressed is True and g.last['pressed'] and
                action.edge_generation==g.last['generation']==previous.edge_generation and
                action.edge_source_ns==g.last['edge_original_ns']==previous.edge_source_ns),
            ('native_before_expiry',type(owned_received_ns)is int and
                0<=owned_received_ns<=now_ns and owned_received_ns<deadline),
            ('original_overlap',self._original_sources_overlap(prior,source,s.source_clock_epoch,s.latency_profile.input_ns)))
        reason=next((name for name,ok in checks if not ok),'continued')
        from dataclasses import asdict
        self.y_hold_continuity=dict(reason=reason,previous=asdict(prior),current=asdict(source),
            native_received_ns=owned_received_ns,prior_deadline_ns=deadline,
            edge_generation=action.edge_generation,edge_source_ns=action.edge_source_ns)
        return reason=='continued'

    def _operation_context(self):
        s = self.supervisor
        return (s.session_epoch, s.source_clock_epoch, s.stop_generation,
                s.config_hash, s.model_hash, s.scene_revision, s.calibration_revision)

    def _y_context(self):
        context = self._operation_context()
        if self.y_gesture.release_policy is not None:
            s = self.supervisor
            context += (s._reset_serial, s.input_loss_revision)
        return context

    def _operation_eligible(self, now_ns):
        s = self.supervisor
        return bool(s.require_enable and s.connected and not s.stop_latched and
            s.healthy and s.focused and s.clock_valid and
            all(self._fresh_state(stream, True, now_ns) for stream in
                ('focus:global', 'tracking:left', 'tracking:right')) and
            not any(s._feedback_reason(name, now_ns) for name in s.channels) and
            s._video_reason(s.presentation, now_ns) is None)

    def tick(self, now_ns):
        self._session()
        s = self.supervisor
        self._refresh_enable_health(now_ns)
        witnesses=None
        for stream, cursor in tuple(self._leases.items()):
            # Authority revisions prevent a lease granting new permission;
            # they do not fabricate a physical tracking-loss edge. Revision
            # owners already invalidate motion. Only original time expiry
            # retracts the observed physical state here.
            source=cursor.source
            if cursor.pressed and self._intent_state_witnesses:
                if witnesses is None:
                    # Within this tick, now and authority are unchanged until
                    # a lease expires. Validate each immutable witness once.
                    witnesses=tuple((intent,edges) for side,(intent,edges,_) in self._intent_state_witnesses.items()
                        if s._matches_stamp(intent.stamp,side) and intent.source.valid(now_ns,s.source_clock_epoch)
                        and intent.source.upper_age(now_ns)<self.supervisor.latency_profile.input_ns)
                for intent,edges in witnesses:
                    if edges.get(stream)==(cursor.edge_generation,cursor.edge_source_ns) and intent.source.original>source.original:
                        source=intent.source
            lifetime=self.supervisor.latency_profile.input_ns
            if source.valid(now_ns,s.source_clock_epoch) and source.upper_age(now_ns)<lifetime:
                continue
            # Expiry below can invalidate a grab/generation. Recompute before
            # the next lease; a previously valid witness cannot survive it.
            witnesses=None
            kind,channel = stream.split(":")
            if kind == "b":
                self._cancel_b_continuity()
            elif kind == "grip" and cursor.pressed:
                c = s.channels[channel]
                if c.grabbed:
                    s._brake(channel,"grip_state_expired",now_ns,invalidate=True)
            elif kind == "tracking" and s.channels[channel].tracked:
                s.set_tracking(channel,False,now_ns)
            elif kind == "focus" and s.focused:
                s.set_health(now_ns,focused=False)
            elif kind == "neutral" and s.sticks_neutral:
                s.set_health(now_ns,sticks_neutral=False)
        self._refresh_enable_health(now_ns)
        self._reset_eligibility(now_ns)
        if s.require_enable:
            # Eligibility only affects a held Y sample. Still tick context,
            # original source expiry and the gesture clock while released.
            last=self.y_gesture.last
            eligible=(last is None or not last["pressed"] or self._operation_eligible(now_ns))
            self.y_gesture.tick(now_ns, context=self._y_context(),eligible=eligible)

    def _physical_continuity(self,action,expected,source,now_ns):
        """An unchanged fresh edge across this exact successful grab only.

        The selected owned batch may replace an older heartbeat using proved
        original overlap. It never revives a prior actual expiry/loss fence,
        creates a grab or renews an executing motion source.
        """
        if (self.physical_continuity_policy!='same_grab_edge_v2' or
                action.action_type not in ('tracking','grip') or action.pressed is not True or
                self._physical_grab_fences.get(action.channel)!=(action.stamp,expected)):
            return False
        s=self.supervisor;channel=s.channels[action.channel]
        stream=self._stream(action);lease=self._leases.get(stream)
        if not (s.connected and s.operator_enabled and s.calibrated and
                s.healthy and s.focused and s.clock_valid and
                channel.grabbed and channel.tracked and channel.grip_pressed and lease is not None and
                lease.pressed is True and lease.stamp in (action.stamp,expected) and
                action.edge_generation==lease.edge_generation and action.edge_source_ns==lease.edge_source_ns):
            return False
        return (self._fresh_state(stream,True,now_ns) or
                self._ingress_batch_active and self.handoff_witness_policy=='overlapping_original_true_edges_v1' and
                self._original_sources_overlap(lease.source,source,s.source_clock_epoch,s.latency_profile.input_ns))

    def dispatch(self, raw: bytes, now_ns: int, *, authenticated_participant: str, proof: ClockProof) -> WireAck | None:
        try:
            parsed = parse_action(raw)
        except (TypeError,ValueError):
            return None
        return self.dispatch_parsed(parsed,now_ns,authenticated_participant=authenticated_participant,proof=proof)

    @contextmanager
    def ingress_batch(self,clock):
        """Admit one complete owned handoff before expiring replaced states.

        No physics runs here. Every action still checks its original clock,
        source age, order, edge and current authority; removals act immediately.
        The final expiry pass cannot be omitted, including on an exception.
        Previously fenced generations cannot acquire or revive a held grab.
        """
        if not callable(clock)or self._ingress_batch_active:
            raise ValueError('one_bounded_owned_ingress_batch_required')
        self._ingress_batch_count=0
        self._ingress_batch_active=self.ingress_policy=='complete_owned_ingress_before_expiry_v1'
        try:yield
        finally:
            self._ingress_batch_active=False
            self.tick(clock())

    def dispatch_parsed(self, parsed: ParsedAction, now_ns: int, *, authenticated_participant: str, proof: ClockProof, owned_received_ns=None) -> WireAck | None:
        """Admit an immutable strict-parse receipt from an owned local worker.

        Parsing may precede receipt by an arbitrary duration. Identity,
        current clock proof, original source age and every authority check
        remain here in the single executor owner.
        """
        self.y_hold_continuity=None
        self.body_health_continuity=None
        if self._ingress_batch_active:
            self._ingress_batch_count+=1
            if self._ingress_batch_count>64:raise ValueError('owned_ingress_batch_capacity64')
        if type(parsed) is not ParsedAction:
            return None
        action = parsed.action
        s = self.supervisor
        self._session()
        if (not s.connected or action.robot_id != s.robot_id or action.participant_id != authenticated_participant or
            action.participant_id != s.owner or action.stamp.session_epoch != s.session_epoch):
            return None
        # R19 permits only a current authenticated permission-removing Stop or
        # original B press when its clock proof or input lifetime is unusable.
        # The exception never establishes state/lease/order or reset continuity.
        def unqualified(reason):
            if priority_action(action):
                if action.clock_epoch != s.source_clock_epoch:
                    return self._ack(action,now_ns,False,'clock_epoch')
                # A lost ACK may be retried after its original proof/lifetime.
                # Return only the identical original receipt while its complete
                # post-Stop state is still current; this grants no authority.
                stream=self._stream(action)
                cached=self._acks.get((stream,action.sequence))
                if s.stop_latched and cached is not None and cached[0]==parsed.fingerprint:
                    old=cached[1]
                    current=self._ack(action,now_ns,old.accepted,old.reason)
                    cursor=self._cursors.get(stream)
                    if (old.accepted and old.reason=='stopped' and old.stamp==current.stamp and
                            old.grab_generations==current.grab_generations and
                            (cursor is None or cursor.sequence<=action.sequence)):
                        return old
                if (action.stamp.stop_generation != s.stop_generation or
                        action.stamp.config_hash != s.config_hash or action.stamp.model_hash != s.model_hash or
                        action.stamp.scene_revision != s.scene_revision):
                    if action.action_type == 'b' and s.stop_latched:
                        self._cancel_b_continuity()
                    return self._ack(action,now_ns,False,'action_generation')
            if not s.stop_latched and priority_action(action):
                self._cancel_b_continuity()
                if action.action_type == 'stop':
                    # Sequence reuse after reset must not alias the supervisor's
                    # bounded action cache from an earlier Stop generation.
                    identity=(s.session_epoch,s.source_clock_epoch,str(s.stop_generation),self._stream(action),str(action.sequence))
                    server_action_id = 'wire-r19-'+hashlib.sha256('|'.join(identity).encode()).hexdigest()
                    accepted=s.stop(server_action_id,action.participant_id,s.session_epoch,now_ns) and s.stop_latched
                else:
                    s.button_b(True,action.participant_id,s.session_epoch,now_ns)
                    accepted=s.stop_latched
                ack=self._ack(action,now_ns,accepted,'stopped' if accepted else reason)
                if accepted:
                    return self._remember((self._stream(action),action.sequence),parsed.fingerprint,ack)
                return ack
            return self._ack(action,now_ns,False,reason)

        if type(proof) is not ClockProof:
            # No unqualified request may alter an input lease.
            return unqualified("clock_proof")
        if action.clock_epoch != proof.clock_epoch or action.clock_epoch != s.source_clock_epoch:
            return unqualified("clock_epoch")
        if (s.source_clock_rate_bound_ppm is not None and
                proof.drift_ppm > s.source_clock_rate_bound_ppm):
            return unqualified('clock_rate_bound')
        try:
            source = proof.map(action.source_time_ns,now_ns)
        except ValueError:
            if not proof.established_ns <= now_ns <= proof.expires_ns:
                return unqualified("clock_proof")
            return self._ack(action,now_ns,False,"clock_proof")
        lifetime=self.supervisor.latency_profile.input_ns
        if not source.valid(now_ns,s.source_clock_epoch) or source.upper_age(now_ns) >= lifetime:
            return unqualified("action_expired")
        if not self._ingress_batch_active:self.tick(now_ns)
        stream = self._stream(action)
        key = (stream,action.sequence)
        fingerprint = parsed.fingerprint
        cached = self._acks.get(key)
        if cached is not None:
            if cached[0] != fingerprint:
                return self._ack(action,now_ns,False,"sequence_payload_conflict")
            old = cached[1]
            current = self._ack(action,now_ns,old.accepted,old.reason,evidence=None)
            latest_cursor=self._cursors.get(stream)
            if (old.stamp != current.stamp or old.grab_generations != current.grab_generations or
                latest_cursor is not None and latest_cursor.sequence>action.sequence):
                return self._ack(action,now_ns,False,"ack_superseded")
            return old
        previous = self._cursors.get(stream)
        if previous is not None and (action.sequence <= previous.sequence or source.original <= previous.source.original):
            return self._ack(action,now_ns,False,"action_reordered")
        edge_gap = False
        if action.action_type in BOOL_TYPES and previous is not None:
            if action.edge_generation < previous.edge_generation:
                return self._ack(action,now_ns,False,"edge_reordered")
            if action.edge_generation == previous.edge_generation:
                if action.pressed != previous.pressed or action.edge_source_ns != previous.edge_source_ns:
                    return self._ack(action,now_ns,False,"edge_conflict")
            else:
                edge_gap = (action.edge_generation != previous.edge_generation+1 or action.pressed == previous.pressed or action.edge_source_ns <= previous.edge_source_ns)
        cursor = _Cursor(action.sequence,source,action.pressed,action.edge_generation,action.edge_source_ns,action.stamp)
        self._cursors[stream] = cursor
        self._refresh_enable_health(now_ns)
        # Permission-removing actions remain effective if an acknowledgment
        # changed a generation in flight. Reordered states are fenced above.
        cancelling = (action.action_type == "stop" or
                      (action.action_type in BOOL_TYPES and action.pressed is False) or
                      (action.action_type == "b" and action.pressed and not s.stop_latched))
        expected = s.stamp(action.channel) if action.channel in s.channels else GenerationStamp(s.session_epoch,0,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)
        selection_frame=None
        def finish(accepted,reason,**kwargs):
            prior_lease=self._leases.get(stream)
            final_enable=accepted and reason in ('enable_acknowledged','recovery_grab_acknowledged') and self.final_transaction_handler is not None
            final_started=False
            def clear_provisional():
                self._acks.pop(key,None)
                self._enable_health_handoff=None
                if action.channel in self._physical_grab_fences:self._physical_grab_fences.pop(action.channel,None)
                if prior_lease is None:self._leases.pop(stream,None)
                else:self._leases[stream]=prior_lease
            try:
                if accepted and action.action_type in BOOL_TYPES:
                    actual=s.stamp(action.channel) if action.channel in s.channels else GenerationStamp(s.session_epoch,0,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)
                    self._leases[stream]=replace(cursor,stamp=actual)
                    if (self._enable_health_handoff is not None and stream in ENABLE_HEALTH_STREAMS and
                            action.stamp==actual):
                        self._enable_health_handoff=None
                self._refresh_enable_health(now_ns)
                self._reset_eligibility(now_ns)
                result=self._remember(key,fingerprint,self._ack(action,now_ns,accepted,reason,**kwargs))
                if final_enable:
                    final_started=True
                    committed=self.final_transaction_handler(reason,source,selection_frame)
                    if not committed:
                        clear_provisional()
                        return self._remember(key,fingerprint,self._ack(action,now_ns,False,
                            'enable_rejected' if reason=='enable_acknowledged' else 'grab_rejected'))
                return result
            except BaseException as error:
                if final_enable:
                    if not final_started:
                        try:self.final_transaction_handler(reason,source,selection_frame,False)
                        except BaseException as cleanup:
                            clear_provisional()
                            raise BaseExceptionGroup('ack_and_rollback_failed',[error,cleanup]) from error
                    clear_provisional()
                raise
        park_presentation=False
        if not cancelling and action.stamp != expected:
            if self._enable_health_continuity(action,expected,source,now_ns):
                self._stamp_handoff_body_fence(action,source,now_ns,owned_received_ns,enable_handoff=True)
                return finish(True,"enable_health_continuity")
            # Only this admitted park may retain its exact live TRUE health
            # edges across Disable. Original source/order checks still bind.
            if (action.action_type in ('focus','tracking','presentation')and
                    self.park_health_handler is not None and
                    self.park_health_handler(action,expected,source,now_ns)is True):
                if action.action_type!='presentation':return finish(True,'park_health_continuity')
                park_presentation=True
            if not park_presentation and self._physical_continuity(action,expected,source,now_ns):
                self._stamp_handoff_body_fence(action,source,now_ns,owned_received_ns)
                return finish(True,'physical_continuity')
            if action.action_type=="grip" and action.pressed:
                lease=self._leases.get(stream)
                held_continuity=(s.channels[action.channel].grabbed and lease is not None and lease.pressed and
                    lease.edge_generation==action.edge_generation and lease.edge_source_ns==action.edge_source_ns)
                if not held_continuity:
                    self._blocked_grip.add(action.channel)
            if action.action_type=="b" and action.pressed:
                self._cancel_b_continuity()
            if not park_presentation:return finish(False,"action_generation")
        server_action_id = "wire-"+hashlib.sha256((s.session_epoch+"|"+s.source_clock_epoch+"|"+stream+"|"+str(action.sequence)).encode()).hexdigest()
        kind = action.action_type
        # No new history: the existing pose witness retains its owner-admission
        # timestamp. A late TRUE cannot erase a proved physical expiry gap.
        if (self._ingress_batch_active and self.body_fence_handler is not None and
                kind in ('focus','tracking') and action.pressed is True):
            old=self._leases.get(stream)
            if (old is not None and old.pressed and
                    action.edge_generation==old.edge_generation and
                    action.edge_source_ns==old.edge_source_ns):
                continuous=self._body_health_continuous(action,source,now_ns,owned_received_ns)
                if not continuous:
                    self.body_health_continuity['fence_scope']='health_and_body'
                    if kind=='focus':s.set_health(now_ns,focused=False)
                    else:s.set_tracking(action.channel,False,now_ns)
                    self.body_fence_handler(None if kind=='focus' else self.body_health_continuity['fenced_channel'],now_ns)
        if kind == "stop":
            self._cancel_b_continuity()
            return finish(s.stop(server_action_id,action.participant_id,s.session_epoch,now_ns),"stopped")
        if kind in ("grip","release"):
            if edge_gap and self.y_gesture.release_policy is not None:
                self.y_gesture.cancel()
            if not action.pressed:
                self._blocked_grip.discard(action.channel)
            elif action.channel in self._blocked_grip:
                return finish(False,"fresh_grip_release_required")
            if edge_gap and action.pressed:
                s._brake(action.channel,"grip_edge_gap",now_ns,invalidate=True)
                return finish(False,"grip_edge_gap")
            return finish(s.grip(action.channel,action.pressed,action.participant_id,s.session_epoch,now_ns),"state_applied")
        if kind == "tracking":
            # Explicit loss cancels Y immediately even inside a complete batch.
            if not action.pressed:self.y_gesture.cancel()
            if edge_gap:
                self._cancel_b_continuity()
                self.y_gesture.cancel()
                s.set_tracking(action.channel,False,now_ns)
            s.set_tracking(action.channel,action.pressed,now_ns)
            return finish(True,"state_applied")
        if kind == "focus":
            # Explicit loss cancels Y immediately even inside a complete batch.
            if not action.pressed:self.y_gesture.cancel()
            if edge_gap:
                self._cancel_b_continuity()
                self.y_gesture.cancel()
                s.set_health(now_ns,focused=False)
            s.set_health(now_ns,focused=action.pressed)
            return finish(True,"state_applied")
        if kind == "neutral":
            if edge_gap:
                self._cancel_b_continuity()
                s.set_health(now_ns,sticks_neutral=False)
            s.set_health(now_ns,sticks_neutral=action.pressed)
            return finish(True,"state_applied")
        if kind == "presentation":
            try:
                frame=self._map_presentation(action.presented_frame,proof,now_ns)
                if self.park_presentation_handler is not None:
                    frame=self.park_presentation_handler(action,source,frame,now_ns)
                    if frame is None:return finish(False,"presentation_rejected")
            except ValueError:
                return finish(False,"presentation_clock")
            accepted=s.present(frame,action.participant_id,s.session_epoch,now_ns)
            return finish(accepted,("park_presentation_continuity" if park_presentation else "presentation_applied") if accepted else "presentation_rejected")
        if kind == "calibrate":
            if not all(self._fresh_state(stream,pressed,now_ns) for stream,pressed in (
                ("focus:global",True),("tracking:left",True),("tracking:right",True),("grip:left",False),("grip:right",False))):
                return finish(False,"calibration_input_state_missing")
            return finish(s.calibrate(action.participant_id,s.session_epoch,now_ns),"calibration_result")
        if kind == 'y':
            if self.operation_handler is None:
                return finish(False, 'enable_workflow_unavailable')
            # Observe the previous accepted lease before finish() can renew it.
            # The sole owner may revoke a held recovery; this grants no action.
            if self.y_state_handler is not None and self.y_state_handler(action,source,now_ns) is True:
                self.y_gesture.cancel()
                return finish(True,'y_recovery_modifier')
            eligible = self._operation_eligible(now_ns)
            if not s.operator_enabled:
                eligible &= all(self._fresh_state(stream, pressed, now_ns) for stream, pressed in (
                    ('neutral:global', True), ('grip:left', False), ('grip:right', False)))
            try:
                edge = proof.map(action.edge_source_ns, now_ns)
                request = self.y_gesture.update(pressed=action.pressed,
                    edge_generation=action.edge_generation, edge=edge, source=source,
                    now_ns=now_ns, context=self._y_context(),
                    enabled=s.operator_enabled, eligible=bool(eligible), continuous=not edge_gap,
                    prior_original_overlap=self._y_hold_original_overlap(
                        action,previous,source,now_ns,owned_received_ns,bool(eligible)))
            except ValueError:
                self.y_gesture.cancel()
                return finish(False, 'y_clock_or_continuity')
            if not eligible:
                return finish(False, 'y_authority_unavailable')
            if request is not None:
                # Loss/reset revision belongs to recognition, not the fixed
                # seven-field operation interface consumed by BodyOperations.
                if self.y_gesture.release_policy is not None:
                    request = replace(request, context=self._operation_context())
                # Sole-owner callback must be nonblocking. True acknowledges
                # support Enable or acceptance of a separate park request;
                # it never asserts that parking/motor disable has completed.
                prior=(self._enable_health_context(),{stream:self._leases.get(stream) for stream in ENABLE_HEALTH_STREAMS}) if (
                    request.kind=='enable' and self.enable_health_continuity_policy is not None) else None
                self._enable_health_handoff=None  # Another operation cannot inherit this handoff.
                try:
                    accepted = self.operation_handler(request, now_ns) is True
                except (ValueError, RuntimeError):
                    accepted = False
                if request.kind == 'enable':
                    accepted &= s.operator_enabled
                    if accepted:
                        try:self._capture_enable_health(prior,source,now_ns)
                        except BaseException as error:
                            self._enable_health_handoff=None
                            if self.final_transaction_handler is not None:
                                try:self.final_transaction_handler('enable_acknowledged',source,None,False)
                                except BaseException as cleanup:
                                    raise BaseExceptionGroup('enable_handoff_and_rollback_failed',[error,cleanup]) from error
                            raise
                    return finish(bool(accepted), 'enable_acknowledged' if accepted else 'enable_rejected')
                accepted &= not s.operator_enabled
                return finish(bool(accepted), 'disable_requested' if accepted else 'disable_rejected')
            return finish(True, 'y_enabled' if s.operator_enabled else 'y_disabled')
        if kind == 'body':
            if self.body_handler is None:return finish(False,'body_capability_unavailable')
            if (not s.operator_enabled or not s.calibrated or s.stop_latched or not s.healthy or
                    not s.clock_valid or not self._fresh_state('focus:global',True,now_ns)):
                return finish(False,'body_authority_unavailable')
            if any(s._feedback_reason(side,now_ns) for side in ('left','right')):
                return finish(False,'body_feedback_unavailable')
            try:frame=self._map_presentation(action.presented_frame,proof,now_ns)
            except ValueError:return finish(False,'body_presentation_clock')
            if s._video_reason(frame,now_ns):return finish(False,'body_presentation')
            ready=tuple(self._fresh_state('tracking:'+side,True,now_ns) for side in ('left','right'))
            # Reject a transient TRUE-but-stale handoff without erasing neutral.
            # Explicit FALSE still fences its own channel immediately.
            if (self._ingress_batch_active and self.body_fence_handler is not None and
                    any(not ready[i] and s.channels[side].tracked for i,side in enumerate(('left','right')))):
                for i,side in enumerate(('left','right')):
                    if not ready[i] and not s.channels[side].tracked:
                        channel=('base','torso')[i]
                        self.body_health_continuity=dict(stream='tracking:'+side,raw_deadline_ns=None,
                            effective_deadline_ns=None,native_received_ns=None,prior_ack_ns=None,
                            failed_check='explicit_tracking_loss',fenced_channel=channel,
                            raw_fresh=False,continuous=False,fence_scope='health_and_body')
                        self.body_fence_handler(channel,now_ns)
                return finish(False,'body_tracking_handoff_unready')
            # Preserve a loss/recovery even when latest-state delivery skipped
            # the intermediate false state. Tokens never come from the wire.
            focus=self._cursors['focus:global'].edge_generation
            continuity=tuple((focus,self._cursors['tracking:'+side].edge_generation
                if 'tracking:'+side in self._cursors else 0) for side in ('left','right'))
            try:accepted=self.body_handler(action,source,frame,now_ns,ready,continuity)is True
            except (ValueError,RuntimeError):accepted=False
            return finish(accepted,'body_input_accepted' if accepted else 'body_input_rejected')
        if kind == 'head':
            if self.head_handler is None:return finish(False,'head_capability_unavailable')
            if not s.operator_enabled or not s.calibrated or s.stop_latched or not s.healthy or not s.clock_valid or not self._fresh_state('focus:global',True,now_ns):
                return finish(False,'head_authority_unavailable')
            try:frame=self._map_presentation(action.presented_frame,proof,now_ns)
            except ValueError:return finish(False,'head_presentation_clock')
            if s._video_reason(frame,now_ns):return finish(False,'head_presentation')
            try:accepted=self.head_handler(action,source,frame,now_ns)is True
            except (ValueError,RuntimeError):accepted=False
            return finish(accepted,'head_input_accepted'if accepted else'head_input_rejected')
        if kind == "b":
            new_edge = previous is None or action.edge_generation != previous.edge_generation
            if edge_gap:
                self._cancel_b_continuity()
            if action.pressed:
                if not s.stop_latched:
                    self._cancel_b_continuity()
                    s.button_b(True,action.participant_id,s.session_epoch,now_ns)
                    return finish(True,"stopped")
                if self._b_blocked:
                    return finish(False,"fresh_b_release_required")
                if new_edge:
                    try:
                        edge_source = proof.map(action.edge_source_ns,now_ns)
                    except ValueError:
                        self._cancel_b_continuity()
                        return finish(False,"b_edge_clock")
                    if edge_source.upper_age(now_ns) >= s.latency_profile.input_ns:
                        self._cancel_b_continuity()
                        return finish(False,"b_edge_expired")
                    rest_bounds=[c.stationary_since_ns for c in s.channels.values()]
                    if (self._reset_eligible_since_ns is None or any(x is None for x in rest_bounds) or
                        edge_source.earliest_ns<max(self._reset_eligible_since_ns,*rest_bounds)):
                        self._cancel_b_continuity()
                        return finish(False,"b_edge_before_ready")
                    self._b_hold_source = edge_source
                s.button_b(True,action.participant_id,s.session_epoch,now_ns)
                return finish(True,"b_state_applied")
            try:
                release_source=proof.map(action.edge_source_ns,now_ns)
            except ValueError:
                release_source=None
            if (self._b_hold_source is None or release_source is None or
                release_source.earliest_ns-self._b_hold_source.latest_ns < RESET_HOLD_NS):
                s._cancel_reset()
            request = s.button_b(False,action.participant_id,s.session_epoch,now_ns)
            self._b_blocked = False
            self._b_hold_source = None
            if request is not None:
                accepted = s.acknowledge_reset(request,now_ns)
                result=finish(accepted,"reset_acknowledged" if accepted else "reset_ack_rejected",reset_serial=request.request_id)
                if accepted and result.accepted:
                    s._acknowledged_reset=(s.stop_generation,request.request_id)
                return result
            return finish(True,"b_released")
        # begin_grab carries an authenticated presentation assertion for its
        # exact capture. A newer presentation may already have arrived.
        grip = self._leases.get("grip:"+action.channel)
        witness, shown = action.selection, action.presented_frame
        if (grip is None or not grip.pressed or grip.edge_generation != witness.grip_edge_generation or
            grip.edge_source_ns != witness.grip_edge_source_ns or not self._fresh_state("grip:"+action.channel,True,now_ns)):
            return finish(False,"selection_grip_witness")
        if not self._fresh_state("tracking:"+action.channel,True,now_ns) or not self._fresh_state("focus:global",True,now_ns):
            return finish(False,"selection_input_state_missing")
        try:
            frame = self._map_presentation(shown,proof,now_ns)
        except ValueError:
            return finish(False,"selection_presentation_clock")
        if s._video_reason(frame,now_ns):
            return finish(False,"selection_presentation")
        observation = s.channels[action.channel].observation
        try:
            evidence = self.select(action.channel,witness,frame,observation,now_ns)
        except Exception:
            return finish(False,"selection_owner_failure")
        if (type(evidence) is not SelectionEvidence or type(evidence.anchor) is not Pose or observation is None or
            evidence.observation_sequence != observation.sequence or evidence.reference != frame.reference):
            return finish(False,"selection_not_qualified")
        selection_frame=frame
        recovery=False
        if self.grab_handler is not None:
            ack,recovery=self.grab_handler(action,source,evidence,server_action_id,now_ns)
        else:
            ack=s.begin_grab(action.channel,server_action_id,action.participant_id,action.stamp,evidence.anchor,
                evidence.observation_sequence,now_ns,geometry_qualified=True)
        if ack is not None:
            self._physical_grab_fences[action.channel]=(action.stamp,s.stamp(action.channel))
        return finish(ack is not None,("recovery_grab_acknowledged" if recovery else "grab_acknowledged") if ack is not None else "grab_rejected",evidence=evidence if ack is not None else None)

    @staticmethod
    def _map_presentation(shown,proof,now_ns):
        presented=proof.map(shown.presented_ns,now_ns)
        deadline=min(proof.bounds(shown.valid_until_ns,now_ns)[0],proof.expires_ns)
        return PresentedFrame(shown.reference,presented.earliest_ns,deadline)
