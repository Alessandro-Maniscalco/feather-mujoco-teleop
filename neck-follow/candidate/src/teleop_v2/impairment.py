"""Deterministic application-boundary impairment, never a physical WAN model.

Payload bytes, identities and original producer times are immutable. The
mapped source lower bound is supplied from qualified clock evidence, never
inferred from receipt time. Capacity exhaustion is an explicit packet drop.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import heapq
import random
from threading import Lock


MS = 1_000_000
N4_WINDOWS_MS = ((1000, 250), (2000, 500), (4000, 1000), (6000, 2000), (9000, 5000), (16000, 30000))
EDGE_AGES_MS = {"intent": (199, 200, 201), "feedback": (249, 250, 251), "video": (499, 500, 501)}


@dataclass(frozen=True)
class Envelope:
    payload: bytes
    kind: str
    channel: str
    sequence: int
    mapped_source_ns: int

    def __post_init__(self):
        if not isinstance(self.payload, bytes) or not 1 <= len(self.payload) <= 1_048_576:
            raise ValueError("bounded immutable payload bytes required")
        if self.kind not in ("intent", "feedback", "video", "action", "ack") or self.channel not in ("left", "right", "shared"):
            raise ValueError("unsupported application boundary")
        if any(type(value) is not int or value < 0 for value in (self.sequence, self.mapped_source_ns)):
            raise ValueError("invalid original identity/source time")


@dataclass(frozen=True)
class Delivery:
    envelope: Envelope
    offered_ns: int
    due_ns: int
    duplicate: bool = False


class ApplicationImpairment:
    """N0–N4 finite schedules with bounded heap and reproducible outcomes.

    N1: uniform 20–60 ms delay (40 ms center, ±20 ms), independent 1% loss.
    N2: uniform 20–150 ms; five consecutive losses per 100/link, one duplicate
        per100, and explicit long/short delay bursts causing reorder.
    N3: cycles exact conservative source ages at each selected boundary.
    N4: 250/500/1000/2000 ms stalls then5/30 s outages at declared offsets.
        Old packets retain their identity after release. Epoch fences belong
        to the receiver, not this scheduler.
    """
    def __init__(self, profile="N0", *, seed=0, start_ns=0, capacity=128, max_bytes=8_388_608):
        if profile not in ("N0", "N1", "N2", "N3", "N4"):
            raise ValueError("unsupported impairment profile")
        if any(type(v) is not int or v < 0 for v in (seed, start_ns)) or not 1 <= capacity <= 4096 or max_bytes < 1:
            raise ValueError("invalid finite impairment configuration")
        self.profile, self.seed, self.start_ns = profile, seed, start_ns
        self.capacity, self.max_bytes = capacity, max_bytes
        self._heap, self._indices, self._serial = [], {}, 0
        self._bytes = 0
        self._lock = Lock()
        self.counts = {"offered": 0, "scheduled": 0, "delivered": 0, "profile_drops": 0,
                       "capacity_drops": 0, "duplicates": 0, "peak_pending": 0, "peak_bytes": 0}

    def offer(self, envelope: Envelope, now_ns: int):
        if type(now_ns) is not int or now_ns < self.start_ns or envelope.mapped_source_ns > now_ns:
            raise ValueError("unqualified/future application source time")
        with self._lock:
            self.counts["offered"] += 1
            key = (envelope.kind, envelope.channel)
            index = self._indices.get(key, 0)
            self._indices[key] = index+1
            digest = hashlib.sha256(f"{self.seed}:{key}:{index}".encode()).digest()
            rng = random.Random(int.from_bytes(digest[:8], "big"))
            due, duplicate = now_ns, False
            if self.profile == "N1":
                if rng.random() < .01:
                    self.counts["profile_drops"] += 1
                    return False
                due += rng.randrange(20*MS, 60*MS+1)
            elif self.profile == "N2":
                if index % 100 < 5:
                    self.counts["profile_drops"] += 1
                    return False
                delay = rng.randrange(20*MS, 150*MS+1)
                if 30 <= index % 100 < 35:
                    delay = 150*MS
                elif 35 <= index % 100 < 40:
                    delay = 20*MS
                due += delay
                duplicate = index % 100 == 61
            elif self.profile == "N3" and envelope.kind in EDGE_AGES_MS:
                due = max(now_ns, envelope.mapped_source_ns+EDGE_AGES_MS[envelope.kind][index % 3]*MS)
            elif self.profile == "N4":
                elapsed = now_ns-self.start_ns
                for start_ms, duration_ms in N4_WINDOWS_MS:
                    if start_ms*MS <= elapsed < (start_ms+duration_ms)*MS:
                        due = self.start_ns+(start_ms+duration_ms)*MS
                        break
            accepted = self._enqueue(Delivery(envelope, now_ns, due))
            if duplicate:
                if self._enqueue(Delivery(envelope, now_ns, due+MS, True)):
                    self.counts["duplicates"] += 1
            return accepted

    def _enqueue(self, delivery):
        length = len(delivery.envelope.payload)
        if len(self._heap) >= self.capacity or self._bytes+length > self.max_bytes:
            self.counts["capacity_drops"] += 1
            return False
        self._serial += 1
        heapq.heappush(self._heap, (delivery.due_ns, self._serial, delivery))
        self._bytes += length
        self.counts["scheduled"] += 1
        self.counts["peak_pending"] = max(self.counts["peak_pending"], len(self._heap))
        self.counts["peak_bytes"] = max(self.counts["peak_bytes"], self._bytes)
        return True

    def drain(self, now_ns: int):
        deliveries = []
        with self._lock:
            while self._heap and self._heap[0][0] <= now_ns:
                delivery = heapq.heappop(self._heap)[2]
                self._bytes -= len(delivery.envelope.payload)
                self.counts["delivered"] += 1
                deliveries.append(delivery)
        return deliveries

    def receipt(self):
        with self._lock:
            return {"scope": "application injection only; no physical WAN equivalence", "profile": self.profile,
                    "seed": self.seed, "start_ns": self.start_ns, "capacity": self.capacity,
                    "max_bytes": self.max_bytes, "pending": len(self._heap), "pending_bytes": self._bytes,
                    "counts": dict(self.counts), "n4_windows_ms": N4_WINDOWS_MS if self.profile == "N4" else None}
