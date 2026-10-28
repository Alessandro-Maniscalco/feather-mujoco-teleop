"""Bounded FIFO from one owned producer process to one consumer thread.

Priority permission removal must not evict an accepted action or consume its
own queue. Each slot uses the qualified seqlock/atomic-copy primitive; head is
committed only after a complete immutable message, tail only after its copy.
There is no feeder thread or partial pipe message between those commits.
"""
from multiprocessing.reduction import ForkingPickler
import multiprocessing as mp
import os
import pickle
from queue import Empty, Full
import threading

from .atomic_queue import AtomicMessageTooLarge
from .shared_slot import AtomicValue, LatestSharedSlot

PRIORITY_CAPACITY = 8
MESSAGE_LIMIT = 4096


class PriorityFifo:
    def __init__(self):
        from .lifetime import ensure_owned_scope
        ensure_owned_scope()
        self.capacity = PRIORITY_CAPACITY
        self.message_limit = MESSAGE_LIMIT
        self._head = AtomicValue()
        self._tail = AtomicValue()
        self._producer_pid, self._producer_thread = AtomicValue(), AtomicValue()
        self._consumer_pid, self._consumer_thread = AtomicValue(), AtomicValue()
        self._producer_claim = mp.get_context('spawn').Lock()
        self._consumer_claim = mp.get_context('spawn').Lock()
        self._producer = self._consumer = None
        self._closed = False
        self._slots = []
        try:
            for _ in range(self.capacity):
                self._slots.append(LatestSharedSlot(self.message_limit+64))
        except BaseException:
            self.close()
            raise

    def __getstate__(self):
        state = dict(self.__dict__)
        state['_producer'] = state['_consumer'] = None
        return state

    def __setstate__(self, state):
        self.__dict__.update(state)

    def _owner(self, name):
        if self._closed:
            raise RuntimeError('priority FIFO closed')
        identity = (os.getpid(), threading.get_ident())
        previous = getattr(self, name)
        if name == '_producer':
            # put_nowait holds the nonblocking producer lock. Both gateway
            # writers may submit a valid Stop; ownership is process-scoped.
            if previous is not None and previous[0] == identity[0]:
                return
            if self._producer_pid.value == 0:
                self._producer_thread.value = identity[1]
                self._producer_pid.value = identity[0]
            if self._producer_pid.value != identity[0]:
                raise RuntimeError('priority FIFO requires one producer process')
            self._producer = identity
            return
        if previous is not None and previous != identity:
            raise RuntimeError('priority FIFO requires one producer and one consumer')
        if previous == identity:
            return
        pid, thread = getattr(self, name+'_pid'), getattr(self, name+'_thread')
        if pid.value == 0:
            claim = getattr(self, name+'_claim')
            if not claim.acquire(block=False):
                raise RuntimeError('concurrent priority FIFO owner claim')
            try:
                if pid.value == 0:
                    thread.value = identity[1]
                    pid.value = identity[0]
            finally:
                claim.release()
        if (pid.value, thread.value) != identity:
            raise RuntimeError('priority FIFO requires one producer and one consumer')
        setattr(self, name, identity)

    def put_nowait(self, value):
        if self._closed:
            raise RuntimeError('priority FIFO closed')
        frozen = bytes(ForkingPickler.dumps(value))
        if 4+len(ForkingPickler.dumps(frozen)) > self.message_limit:
            raise AtomicMessageTooLarge('priority FIFO atomic-message bound')
        if not self._producer_claim.acquire(block=False):
            raise Full
        try:
            self._owner('_producer')
            head, tail = self._head.value, self._tail.value
            if not 0 <= tail <= head < (1 << 63)-1 or head-tail > self.capacity:
                raise RuntimeError('priority FIFO counter invalid or exhausted')
            if head-tail == self.capacity:
                raise Full
            self._slots[head % self.capacity].put_nowait(frozen)
            self._head.value = head+1
        finally:
            self._producer_claim.release()

    def get_nowait(self):
        self._owner('_consumer')
        tail, head = self._tail.value, self._head.value
        if not 0 <= tail <= head < (1 << 63) or head-tail > self.capacity:
            raise RuntimeError('priority FIFO counter invalid')
        if tail == head:
            raise Empty
        frozen = self._slots[tail % self.capacity].get_nowait()
        value = pickle.loads(frozen)
        self._tail.value = tail+1
        return value

    def qsize(self):
        # Approximate while active, as with the existing pipe adapter. Never
        # used for admission or authority; each endpoint uses its own counter.
        return min(self.capacity, max(0, self._head.value-self._tail.value))

    def cancel_join_thread(self):
        pass

    def receipt(self):
        head, tail = self._head.value, self._tail.value
        if not 0 <= tail <= head < (1 << 63) or head-tail > self.capacity:
            raise RuntimeError('priority FIFO terminal counters invalid')
        return dict(implementation='bounded synchronous owned-producer shared-slot FIFO', capacity=self.capacity,
                    max_framed_bytes=self.message_limit, published=head, consumed=tail, pending=head-tail,
                    slot_overwrites=sum(slot.overwrites for slot in self._slots),
                    producer_pid=self._producer_pid.value, producer_thread=self._producer_thread.value,
                    producer_thread_mode='nonblocking serialized writers in one owned process',
                    consumer_pid=self._consumer_pid.value, consumer_thread=self._consumer_thread.value)

    def close(self):
        if self._closed:
            return
        self._closed = True
        for slot in self._slots:
            slot.close()
        self._producer_claim = self._consumer_claim = None
