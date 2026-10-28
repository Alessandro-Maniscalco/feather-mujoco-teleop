"""Bounded latest notices with separate publication and read witnesses.

One writer and one reader per slot. Creator-owned committed journals survive
child death and are exported after owned shutdown. The original notice is
returned unchanged. No timestamp in this adapter grants or renews authority.
"""
from hashlib import sha256
import base64
import json
import pickle
from queue import Empty, Full
import threading
import time
from uuid import uuid4

from .shared_slot import HEADER_BYTES, LatestSharedSlot
from .journal_retention import make_journal,POLICY as STREAMED_JOURNAL_POLICY
from .transport import decode_intent, intent_from_owned_event


SCHEMA = "audited-latest-notice-v1"
STREAMED_SCHEMA='audited-latest-notice-streamed-v2'
APPROVAL_SHA256 = "1b95270d5b33c98b9772a26617fa17973fb21d057e8f9ca345ba7dae90005d69"
def notice_identity(kind, value):
    """Canonical original identity, independent of adapter arrival/read clocks."""
    if kind in ("rgb-frame","rgb-packet"):
        from .decoded_rgb import DecodedRgb, canonical
        from .encoded_rgb import EncodedRgb
        if type(value) is not (DecodedRgb if kind=='rgb-frame' else EncodedRgb):
            raise ValueError('typed_decoded_rgb_required')
        value.__post_init__()
        frame=value if kind=='rgb-frame' else value.frame
        c = frame.capture
        context = (kind, c.reference.epoch, c.reference.profile_hash, frame.width, frame.height)
        return context, c.reference.frame_id, c.source.original, sha256(canonical(value.binding_payload())).hexdigest()
    if kind in ("pose-wire", "pose-event"):
        if kind == "pose-wire":
            from .intent_window import newest
            wire = newest(value).wire
            raw = value
        else:
            wire = intent_from_owned_event(value)
            raw = value.get('original_wire_window',value['data'])
            if 'original_wire_window' in value:
                from .intent_window import decode
                originals=decode(raw)
                if originals[-1].raw!=value['data']:
                    raise ValueError('notice_original_window_latest_binding')
                retained=value.get('original_pose_history')
                from .transport import ParsedIntent
                if (type(retained) is not tuple or not 1<=len(retained)<=8 or
                        any(type(h) is not ParsedIntent for h in retained) or
                        any(not any(p.raw==h.raw for h in retained) for p in originals)):
                    raise ValueError('notice_original_window_history_binding')
            if value.get("kind") != "intent" or value.get("participant_id") != wire.participant_id:
                raise ValueError("notice_owner_binding")
        context = ("pose", wire.robot_id, wire.participant_id, wire.channel, wire.session_epoch,
                   wire.grab_generation, wire.stop_generation, wire.config_hash, wire.model_hash,
                   wire.scene_revision, wire.calibration_revision, wire.clock_epoch)
        return context, wire.sequence, wire.source_time_ns, sha256(raw).hexdigest()
    if kind != "decoded" or type(value) is not dict or value.get("kind") != "decoded":
        raise ValueError("notice_kind")
    from .domain import FrameReference
    reference = value.get("reference")
    if type(reference) is not FrameReference:
        raise ValueError("notice_capture_identity")
    for key in ("capture_ns", "decode_ns", "width", "height"):
        if type(value.get(key)) is not int or not 0 <= value[key] < (1 << 63):
            raise ValueError("notice_capture_fields")
    if value["width"] < 1 or value["height"] < 1 or value["decode_ns"] < value["capture_ns"]:
        raise ValueError("notice_capture_geometry_or_time")
    context = ("decoded", reference.epoch, reference.profile_hash, value["width"], value["height"])
    original = value["capture_ns"]
    encoded = json.dumps((context, reference.frame_id, original, value["decode_ns"]), separators=(",", ":")).encode()
    return context, reference.frame_id, original, sha256(encoded).hexdigest()


def identity_binding(identity):
    return sha256(json.dumps(identity, separators=(",", ":")).encode()).hexdigest()


def original_payload(kind, value):
    if kind in ('rgb-frame','rgb-packet'):
        return value.binding_payload()
    if kind in ("pose-wire", "pose-event"):
        return {"wire_b64":base64.b64encode(value if kind=="pose-wire" else value.get('original_wire_window',value['data'])).decode('ascii')}
    reference=value['reference']
    return {"epoch":reference.epoch,"frame_id":reference.frame_id,"profile_hash":reference.profile_hash,
        **{key:value[key] for key in ('capture_ns','decode_ns','width','height')}}


class AuditedLatestSlot(LatestSharedSlot):
    def __init__(self, endpoint, kind, capacity=4096, journal_capacity=8192):
        if endpoint not in ("send_left", "send_right", "received_left", "received_right", "decoded", "view_rgb", "view_packet"):
            raise ValueError("declared_latest_endpoint")
        expected = "rgb-packet" if endpoint == "view_packet" else "rgb-frame" if endpoint == "view_rgb" else "decoded" if endpoint == "decoded" else "pose-wire" if endpoint.startswith("send_") else "pose-event"
        if kind != expected or type(journal_capacity) is not int or not 1 <= journal_capacity <= 8192:
            raise ValueError("bounded_latest_notice_contract")
        super().__init__(capacity)
        self.slot_id = uuid4().hex
        self.producer_journal = self.consumer_journal = None
        try:
            # Retain original <=1200-byte wire packets as well as identities.
            # The finite byte pool is touched only by actual records.
            self.producer_journal = make_journal(self.slot_id+':'+endpoint+':producer',16_777_216,journal_capacity*3,
                maximum_record_bytes=8192 if kind in ('rgb-frame','rgb-packet','pose-wire','pose-event') else 2048)
            self.consumer_journal = make_journal(self.slot_id+':'+endpoint+':consumer',2_097_152,journal_capacity*2)
        except BaseException:
            if self.producer_journal is not None:self.producer_journal.close()
            super().close()
            raise
        self.endpoint, self.kind, self.journal_capacity = endpoint, kind, journal_capacity
        self._reset_roles()

    def _reset_roles(self):
        self._context_ids, self._cursors = {}, {}
        self._retired_decoded = set()
        self._current_decoded = None
        self._publication = self._attempts = self._read_count = 0
        self._writer_thread = self._reader_thread = None

    def __getstate__(self):
        return {**super().__getstate__(), "endpoint":self.endpoint, "kind":self.kind,
                "journal_capacity":self.journal_capacity, "slot_id":self.slot_id,
                "producer_journal":self.producer_journal, "consumer_journal":self.consumer_journal}

    def __setstate__(self, state):
        super().__setstate__(state)
        self.endpoint, self.kind = state["endpoint"], state["kind"]
        self.journal_capacity, self.slot_id = state["journal_capacity"], state["slot_id"]
        self.producer_journal, self.consumer_journal = state["producer_journal"], state["consumer_journal"]
        self._reset_roles()

    def _role(self, role):
        key = "_"+role+"_thread"
        current = threading.get_ident()
        previous = getattr(self, key)
        if previous is not None and previous != current:
            raise RuntimeError("single_"+role+"_required")
        setattr(self, key, current)

    def put_nowait(self, value):
        self._role("writer")
        started = time.monotonic_ns()
        identity = notice_identity(self.kind, value)
        context, sequence, original, fingerprint = identity
        if self.endpoint not in ("decoded", "view_rgb", "view_packet") and context[3] != self.endpoint.rsplit("_", 1)[1]:
            raise ValueError("notice_endpoint_channel")
        if self._load(0) != self._publication*2:
            raise RuntimeError("restarted_or_concurrent_writer_requires_new_slot")
        self._attempts += 1
        context_id = self._context_ids.get(context)
        if context_id is None:
            if len(self._context_ids) == 8192:
                self.producer_journal.append(["context_capacity", self._attempts, started])
                raise Full("notice_context_evidence_capacity")
            context_id = len(self._context_ids)
            self._context_ids[context] = context_id
            self.producer_journal.append(["context", context_id, context])
        previous = self._cursors.get(context_id)
        disposition = "published"
        if self.kind in ("decoded", "rgb-frame", "rgb-packet") and context_id in self._retired_decoded:
            disposition = "retired_stream"
        elif previous is not None:
            old_sequence, old_original, old_fingerprint = previous
            if sequence == old_sequence and original == old_original:
                disposition = ("duplicate" if self.kind == "decoded" or fingerprint == old_fingerprint
                               else "identity_conflict")
            elif sequence <= old_sequence or original <= old_original:
                disposition = "out_of_order"
        predecessor = self._publication
        # Commit original identity BEFORE touching the data slot. Parent-owned
        # storage retains this intent even if the producer dies mid-publication.
        self.producer_journal.append(["offer", self._attempts, started, context_id, sequence,
            original, fingerprint, disposition, predecessor, self._load(0), self.overwrites,
            original_payload(self.kind,value)])
        if disposition != "published":
            return
        publication = predecessor+1
        before = self.overwrites
        try:
            super().put_nowait((SCHEMA, self.slot_id, publication, identity_binding(identity), value))
        except Full:
            self.producer_journal.append(["oversize", self._attempts, time.monotonic_ns()])
            raise
        finished = time.monotonic_ns()
        self._publication = publication
        self._cursors[context_id] = (sequence, original, fingerprint)
        if self.kind in ("decoded", "rgb-frame", "rgb-packet") and context_id != self._current_decoded:
            if self._current_decoded is not None:self._retired_decoded.add(self._current_decoded)
            self._current_decoded = context_id
        self.producer_journal.append(["publish", self._attempts, publication, finished,
            self._load(0), self.overwrites-before, self.overwrites])

    def _copy_unacknowledged(self):
        """Same bounded version/copy/version protocol as LatestSharedSlot."""
        if self._closed:raise RuntimeError("shared slot closed")
        before = self._load(0)
        if before == 0 or before % 2 or before == self._load(16):raise Empty
        length = self._load(8)
        if not 0 < length <= self.capacity:raise Empty
        data = bytes(self._memory.buf[HEADER_BYTES:HEADER_BYTES+length])
        after = self._load(0)
        if before != after or after % 2:raise Empty
        envelope = pickle.loads(data)
        if (type(envelope) is not tuple or len(envelope) != 5 or envelope[:2] != (SCHEMA, self.slot_id)
                or type(envelope[2]) is not int or envelope[2]*2 != after):
            raise ValueError("notice_envelope_identity")
        _, _, publication, binding, value = envelope
        if identity_binding(notice_identity(self.kind, value)) != binding:
            raise ValueError("notice_original_identity_changed")
        return after, publication, binding, value

    def get_nowait(self):
        self._role("reader")
        started = time.monotonic_ns()
        version, publication, binding, value = self._copy_unacknowledged()
        self._read_count += 1
        # Record the exact copied identity before acknowledging the shared
        # value. A killed reader cannot erase the only identity witness.
        self.consumer_journal.append(["copy", self._read_count, publication, started,
            time.monotonic_ns(), binding])
        self._store(16, version)
        self.consumer_journal.append(["ack", self._read_count, time.monotonic_ns(), version])
        return value

    def evidence(self):
        """Final creator readback; no synthetic consume/ack is performed."""
        version, ack = self._load(0), self._load(16)
        pending = None
        if version and not version % 2 and version != ack:
            try:
                _, publication, binding, value = self._copy_unacknowledged()
                pending = {"publication":publication, "binding":binding,
                           "identity":notice_identity(self.kind, value)}
            except Empty:
                pass
        from .decoded_rgb import BROAD_APPROVAL_SHA256
        approval = BROAD_APPROVAL_SHA256 if self.kind in ('rgb-frame','rgb-packet') else APPROVAL_SHA256
        result={"schema":SCHEMA, "approval_sha256":approval, "endpoint":self.endpoint,
            "kind":self.kind, "slot_id":self.slot_id, "taken_ns":time.monotonic_ns(),
            "capacity_bytes":self.capacity, "journal_capacity":self.journal_capacity,
            "slot_version":version, "reader_ack_version":ack, "raw_overwrites":self.overwrites,
            "pending":pending, "producer":self.producer_journal.snapshot(),
            "consumer":self.consumer_journal.snapshot()}
        if getattr(self.producer_journal,'is_streamed',False):
            result.update(schema=STREAMED_SCHEMA,retention_policy=STREAMED_JOURNAL_POLICY,context_capacity=8192)
            result.pop('journal_capacity')
        return result

    def close(self):
        if self._closed:return
        for journal in (self.producer_journal, self.consumer_journal):
            if journal is not None:journal.close()
        super().close()
