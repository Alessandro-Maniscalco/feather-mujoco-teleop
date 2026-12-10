"""Bounded per-image measured registration lane, independent of robot.state.

Pixels remain on the injected camera producer's media lane. This lane carries
only RegistrationProducer receipts, never guesses camera pose or exposure time.
Construction, offer and observe perform no device or network initialization.
"""
from collections import OrderedDict, Counter
import asyncio
import copy
import json
import time

from .camera_contract import TimeInterval, finite
from .physical_registration import RegistrationProducer

TOPIC = 'robot.registration'
MAX_PACKET_BYTES = 8192


class RegistrationPublisher:
    def __init__(self, producer: RegistrationProducer, *, clock=time.monotonic, capacity=32):
        if not isinstance(producer, RegistrationProducer) or type(capacity) is not int or not 2 <= capacity <= 64:
            raise ValueError('Qualified registration producer and bounded capacity required')
        self.producer, self.clock, self.capacity = producer, clock, capacity
        self._binding=copy.deepcopy(producer.binding)
        self.pending=OrderedDict();self.ready=OrderedDict()
        self.last_id=0;self.last_capture=0.;self.closed=False
        self.counts=Counter();self.last_rejection=None;self.wake=asyncio.Event()

    @property
    def binding(self):return copy.deepcopy(self._binding)

    def cached(self, frame_id, *, now):
        if self.closed:return None
        return self.producer.cached(frame_id,now=now)

    def latest(self, *, now):
        for identity in reversed(self.producer.records):
            record=self.cached(identity,now=now)
            if record is not None:return record
        return None

    def offer(self, frame, capture_pose_interval):
        """Offer exact published pixel identity plus explicit source pose timing.

        The video must retain this frame_id/capture_time_s. No pixel buffers are
        retained here. Missing future encoder brackets defer the proof, not video.
        """
        if self.closed:raise RuntimeError('Registration lane closed')
        if not isinstance(frame,dict) or not isinstance(capture_pose_interval,TimeInterval):
            raise ValueError('Exact frame metadata and qualified exposure/readout interval required')
        data=copy.deepcopy(frame)
        encoded=json.dumps(data,allow_nan=False,separators=(',',':')).encode()
        if len(encoded)>MAX_PACKET_BYTES:raise ValueError('Frame metadata exceeds bounded packet')
        identity=data.get('frame_id');captured=finite(data.get('capture_time_s'));now=finite(self.clock())
        if type(identity) is not int or not 0 < identity < 2**32:
            raise ValueError('Positive uint32 camera identity required')
        if identity<=self.last_id or captured<=self.last_capture:
            raise ValueError('Camera restart/reordering requires a new registration epoch')
        if (not capture_pose_interval.lower<=captured<=capture_pose_interval.upper or
                capture_pose_interval.upper>now or now-capture_pose_interval.lower>.5):
            raise ValueError('Frame omits qualified timing or is future/stale')
        self.last_id,self.last_capture=identity,captured
        self.pending[identity]=(data,capture_pose_interval)
        while len(self.pending)>self.capacity:
            self.pending.popitem(last=False);self.counts['pending_capacity_drop']+=1
        self._advance()

    def observe(self, snapshot):
        """Append original complete measured joints, then join pending images."""
        if self.closed:raise RuntimeError('Registration lane closed')
        if self.producer.history:
            old=self.producer.history[-1]
            if (snapshot.runtime_epoch==old.runtime_epoch and snapshot.model_sha256==old.model_sha256
                    and snapshot.observed==old.observed and dict(snapshot.positions)==dict(old.positions)
                    and dict(snapshot.position_uncertainty)==dict(old.position_uncertainty)):
                self.counts['cached_observation']+=1
                self._advance()
                return False
        self.producer.append(snapshot)
        self._advance()
        return True

    def _advance(self):
        now=finite(self.clock())
        for identity,(frame,interval) in list(self.pending.items()):
            if now-interval.lower>.5:
                self.pending.pop(identity);self.counts['source_expired']+=1;continue
            before=any(v.observed.upper<=interval.lower for v in self.producer.history)
            after=any(v.observed.lower>=interval.upper and v.observed.upper<=now for v in self.producer.history)
            if not before or not after:
                self.counts['awaiting_measured_bracket']+=1
                continue
            try:
                record=self.producer.register(frame,interval,now=now)
                payload=json.dumps(record,allow_nan=False,separators=(',',':')).encode()
                if len(payload)>MAX_PACKET_BYTES:raise ValueError('Registration exceeds packet bound')
            except ValueError as exc:
                self.last_rejection=str(exc)[:160]
                self.counts['registration_rejected']+=1
                self.pending.pop(identity)
                continue
            self.pending.pop(identity)
            self.ready[identity]=payload
            while len(self.ready)>self.capacity:
                self.ready.popitem(last=False);self.counts['publication_capacity_drop']+=1
            self.counts['registered']+=1
            self.wake.set()

    async def run(self, participant, stop):
        """Publish each usable image proof once, with no reliable backlog."""
        if self.closed:raise RuntimeError('Registration lane closed')
        try:
            while not stop.is_set():
                self._advance()
                while self.ready and not stop.is_set():
                    identity,payload=self.ready.popitem(last=False)
                    if self.cached(identity,now=self.clock()) is None:
                        self.counts['publication_expired']+=1;continue
                    await asyncio.wait_for(participant.publish_data(payload,reliable=False,topic=TOPIC),.25)
                    self.counts['published']+=1
                self.wake.clear()
                try:
                    await asyncio.wait_for(self.wake.wait(),.05)
                except asyncio.TimeoutError:
                    pass
        finally:
            self.closed=True
            self.pending.clear();self.ready.clear();self.wake.set()

    def close(self):
        self.closed=True;self.pending.clear();self.ready.clear();self.wake.set()
