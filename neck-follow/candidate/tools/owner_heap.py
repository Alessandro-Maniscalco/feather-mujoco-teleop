"""Explicit heap experiment for the dedicated qualification owner process.

Automatic cyclic collection stays enabled. Freeze only the disarmed startup
heap and retain bounded archival rows as immutable bytes until process exit.
This is neither a memory-leak proof nor a hard real-time guarantee.
"""
from collections.abc import Sequence
import gc
import pickle
import time
import sys
import os

_thread_interval_owner=None
_history_recorder=None
_history_recorder_pid=None

def configure_history_recorder(recorder):
    global _history_recorder,_history_recorder_pid
    if _history_recorder is not None:raise RuntimeError('one_owned_history_recorder_required')
    _history_recorder,_history_recorder_pid=recorder,os.getpid()


class FrozenHistory(Sequence):
    """Bounded trusted diagnostic rows, materialized only on offline reads.

    Pickle never crosses an external trust boundary. Byte and count bounds make
    exhausted retention visible without changing control or evicting evidence.
    """
    def __init__(self, *, max_records, max_record_bytes, max_total_bytes, name='history'):
        if any(type(v) is not int or v <= 0 for v in (max_records,max_record_bytes,max_total_bytes)):
            raise ValueError("positive finite archive bounds required")
        self.max_records,self.max_record_bytes,self.max_total_bytes=max_records,max_record_bytes,max_total_bytes
        self._rows=[]
        self.total_bytes=0
        self.dropped=0
        self.stream=None;self.recorder=None;self.recorded=0;self.window_replacements=0
        if _history_recorder is not None:
            if os.getpid()!=_history_recorder_pid:raise RuntimeError('history_recorder_owner_mismatch')
            self.recorder=_history_recorder
            self.stream=self.recorder.stream(name,dict(max_record_bytes=max_record_bytes,encoding='owned-pickle5'))
            self.max_records=min(max_records,64);self.max_total_bytes=min(max_total_bytes,2_097_152)

    def append(self, value):
        if self.stream is None and len(self._rows)>=self.max_records:
            self.dropped+=1
            return False
        try:
            row=pickle.dumps(value,protocol=5)
        except (TypeError,ValueError,pickle.PickleError,RecursionError):
            self.dropped+=1
            return False
        if len(row)>self.max_record_bytes or len(row)>self.max_total_bytes:
            self.dropped+=1
            return False
        if self.stream is not None:
            offered=False
            try:
                offered=self.recorder.offer(self.stream,row)
            finally:
                if offered:self.recorded+=1
                else:self.dropped+=1
                # The recent debug window is independent of recorder health.
                while self._rows and (len(self._rows)>=self.max_records or self.total_bytes+len(row)>self.max_total_bytes):
                    self.total_bytes-=len(self._rows.pop(0));self.window_replacements+=1
                self._rows.append(row);self.total_bytes+=len(row)
            return bool(offered)
        if self.total_bytes+len(row)>self.max_total_bytes:
            self.dropped+=1;return False
        self._rows.append(row)
        self.total_bytes+=len(row)
        return True

    def __len__(self):
        return len(self._rows)

    def __getitem__(self,index):
        if isinstance(index,slice):return [pickle.loads(row) for row in self._rows[index]]
        return pickle.loads(self._rows[index])

    def receipt(self):
        return {**({'stream':self.stream,'stream_offers':self.recorded,'window_replacements':self.window_replacements,
                    'complete_history':('original stream recording incomplete; this is a rolling debug window' if self.dropped else 'original stream recording; this is a rolling debug window')}if self.stream is not None else {}),
            "records":len(self),"retained_bytes":self.total_bytes,"drops":self.dropped,
            "max_records":self.max_records,"max_record_bytes":self.max_record_bytes,
            "max_total_bytes":self.max_total_bytes,"encoding":"owned internal pickle5"}


class StartupHeap:
    """One explicit lifetime in a dedicated owner process, before acquisition.

    This process-scoped policy adds to any interpreter startup frozen heap and
    never unfreezes objects owned elsewhere. Reference counting and automatic
    cyclic GC continue. The dedicated process must exit after the trial; it is
    not a reusable policy for an application sharing the Python interpreter.
    """
    def __init__(self,policy,*,thread_switch_interval_ns=None):
        if policy not in ("automatic","frozen-startup"):
            raise ValueError("unknown owner heap policy")
        if thread_switch_interval_ns is not None and(type(thread_switch_interval_ns)is not int or thread_switch_interval_ns not in(250_000,5_000_000)):
            raise ValueError('declared_owner_thread_interval_required')
        self.thread_switch_interval_ns=thread_switch_interval_ns
        self.prior_thread_interval_s=None
        self.thread_interval_active=False
        self.policy=policy
        self.active=False
        self.closed=False
        self.initial_thresholds=gc.get_threshold()
        self.initial_enabled=gc.isenabled()
        self.initial_frozen=gc.get_freeze_count()
        self.frozen_objects=0
        self.startup_collection_ns=0
        self.startup_collected=0

    def prepare(self,*,disarmed):
        global _thread_interval_owner
        if disarmed is not True or self.active or self.closed:
            raise ValueError("one disarmed startup heap preparation required")
        if self.thread_switch_interval_ns is not None and _thread_interval_owner is not None:
            raise RuntimeError('one_dedicated_interpreter_policy_required')
        if self.policy=="frozen-startup":
            if not self.initial_enabled:
                raise RuntimeError("automatically collected dedicated owner required")
            start=time.monotonic_ns()
            self.startup_collected=gc.collect()
            self.startup_collection_ns=time.monotonic_ns()-start
            gc.freeze()
            self.frozen_objects=gc.get_freeze_count()
        if self.thread_switch_interval_ns is not None:
            self.prior_thread_interval_s=sys.getswitchinterval()
            sys.setswitchinterval(self.thread_switch_interval_ns/1e9)
            self.thread_interval_active=True
            _thread_interval_owner=self
        self.active=True

    def close(self):
        global _thread_interval_owner
        if self.closed:return self.receipt()
        if self.thread_interval_active:
            if _thread_interval_owner is not self or abs(sys.getswitchinterval()-self.thread_switch_interval_ns/1e9)>1e-12:
                raise RuntimeError('owner_interpreter_policy_drift')
            # CPython exposes the integer microsecond interval as a float.
            # A getter-to-setter round trip can truncate one microsecond
            # (observed at 7ms). Select the interior of that same native tick.
            prior_us=round(self.prior_thread_interval_s*1_000_000)
            sys.setswitchinterval((prior_us+.5)/1_000_000)
            if sys.getswitchinterval()!=self.prior_thread_interval_s:
                raise RuntimeError('owner_interpreter_restore_mismatch')
            _thread_interval_owner=None
            self.thread_interval_active=False
        self.closed=True
        # Frozen startup objects intentionally live until this dedicated process
        # exits. Unfreezing here would mutate pre-existing interpreter policy.
        return self.receipt()

    def receipt(self):
        return {"thread_switch_interval_ns":self.thread_switch_interval_ns,"prior_thread_interval_s":self.prior_thread_interval_s,"thread_interval_active":self.thread_interval_active,"actual_thread_interval_s":sys.getswitchinterval(),"policy":self.policy,"prepared":self.active,"closed":self.closed,
            "startup_collected":self.startup_collected,"startup_collection_ns":self.startup_collection_ns,
            "frozen_objects":self.frozen_objects,"automatic_gc_enabled":gc.isenabled(),
            "initial_thresholds":self.initial_thresholds,"final_thresholds":gc.get_threshold(),
            "initial_frozen_objects":self.initial_frozen,"remaining_frozen_objects":gc.get_freeze_count(),
            "release_boundary":"dedicated process exit" if self.policy=="frozen-startup" else "normal GC",
            "scope":"dedicated disarmed qualification owner only; no memory/endurance qualification implied"}
