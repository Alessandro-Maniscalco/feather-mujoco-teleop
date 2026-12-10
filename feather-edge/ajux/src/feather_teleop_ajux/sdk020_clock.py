"""Source-proved native timestamp units and an atomic SDK clock-writer export.

No SDK import, construction, clock request, firmware build or hardware I/O.
Installation precedes owner construction. Existing source-hash and board-time
responses are observed; no flag can substitute for their receipt.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import functools
import gc
import hashlib
import inspect
import math
from pathlib import Path

from .sdk020_bridge import ClockMapping
from .sdk020_owner import SOURCE_HASHES,_method_origin
from .site_contract import number


CLOCK_SOURCE_HASHES={
    "comms":"231185da05af5e5f464646624329f487b3278a9e6478796e5bb3c0ba6e445d23",
    "robstride":"5570f963cc7dd08b9f64ccc3c62cd085dcaad467f695ce2753cfb35292365cdf",
    "system":"96a05a565e304d083d79bac6d7ba7a0c39c38c6aaa7a167d2bd0b1a7ebcb763f",
    "motor":"4f8636f314613f621252f0965000de1690523cad635951acecc4176e80c0aaef",
    "recompilation":"68064ea71105ee642a8b13897244d2ca54348650a4be8ec62180e86898552b48",
}


@dataclass(frozen=True)
class NativeTimestampProof:
    firmware_source_hash: str
    sources: tuple
    # These values follow the pinned C source, not guessed timestamp magnitude.
    seconds_per_unit: float=1.
    host_offset_s: float=0.

    def __post_init__(self):
        if (dict(self.sources)!=CLOCK_SOURCE_HASHES or not isinstance(self.firmware_source_hash,str)
                or not self.firmware_source_hash.isdecimal() or self.seconds_per_unit!=1. or self.host_offset_s!=0.):
            raise ValueError("Source-derived native seconds/host-frame proof required")


def prove_native_timestamp_source(sdk_root):
    root=Path(sdk_root);teensy=root/'robot/comms/teensy'
    paths=dict(comms=root/'robot/comms/comms_manager.py',
               robstride=teensy/'src/commands/robstride.c',system=teensy/'src/system.c',
               motor=root/'robot/actuators/robstride/robstride_motor.py',recompilation=teensy/'recompilation.py')
    hashes={name:hashlib.sha256(path.read_bytes()).hexdigest() for name,path in paths.items()}
    if hashes!=CLOCK_SOURCE_HASHES:
        raise ValueError("Native timestamp/clock sources differ from reviewed seconds/host-frame contract")
    # Exact read-only counterpart of the pinned SDK build hash. No compiler,
    # flash, SDK import or generated source-hash header write occurs here.
    header=teensy/'src/teensy_source_hash.h'
    files=[path for folder in (teensy/'src',teensy/'emulator') for path in folder.rglob('*')
           if path.is_file() and path.suffix in ('.h','.c','.ino') and path.resolve()!=header.resolve()]
    if not files:raise ValueError("Complete native firmware source tree required")
    source_hash=str(sum(int(hashlib.md5(path.read_bytes()).hexdigest(),16) for path in files))
    return NativeTimestampProof(source_hash,tuple(sorted(hashes.items())))


class SDK020ClockWriter:
    """Use the exact owner lock for the actual non-ACK clock writer callback.

    A block=False offset send can precede its application on the MCU. Bounds
    therefore cover both the observed old clock and proposed offset, and retain
    the prior uncertainty over the complete feedback age window. A fresh
    board-time response observes alignment; SDK's newly written low bound alone
    never rejuvenates prior samples.
    """
    def __init__(self,owner,proof:NativeTimestampProof,*,maximum_observation_age_s):
        age=number(maximum_observation_age_s)
        if not 0<age<=.250:raise ValueError("Explicit retained feedback age window required")
        if not isinstance(proof,NativeTimestampProof) or dict(proof.sources)!=CLOCK_SOURCE_HASHES:
            raise ValueError("Pinned native source-unit proof required")
        self.owner,self.proof,self.age=owner,proof,age
        self._originals=[];self._handler_type=None;self._records={};self._installed_verified=False

    def install_before_start(self,handler_type,*,comms_source_path):
        if getattr(self.owner,'_verified_sources',None)!=SOURCE_HASHES:
            raise RuntimeError("Actual source-pinned telemetry writer attachment required first")
        if hashlib.sha256(Path(comms_source_path).read_bytes()).hexdigest()!=CLOCK_SOURCE_HASHES['comms']:
            raise ValueError("Clock handler source changed")
        for name in ('_maybe_update_clock_offset','_handle_message'):
            _method_origin(handler_type,name,comms_source_path)
        if any(isinstance(obj,handler_type) for obj in gc.get_objects()):
            raise RuntimeError("Clock handler already exists; writer wrapping is not pre-start")
        # Confirm that the source-pinned telemetry writer still uses this owner.
        writers=[cls for cls,name,_ in self.owner._originals if name=='update_telemetry']
        if len(writers)!=1 or getattr(writers[0],'_quest_owner_attachment',None) is not self.owner:
            raise RuntimeError("Actual telemetry writer wrapper unavailable")
        self._attach_handler_type(handler_type)
        self._installed_verified=True

    def _entry(self,handler):
        return self._records.setdefault(id(handler),dict(handler=handler,history=deque(),readback=None,fault=None))

    def _attach_handler_type(self,handler_type):
        """Private injected-test seam, never grants a verified source mapping."""
        if self._originals or getattr(handler_type,'_quest_clock_writer',None) is not None:
            raise RuntimeError("Clock writer already attached")
        original_update=handler_type._maybe_update_clock_offset
        original_handle=handler_type._handle_message
        @functools.wraps(original_update)
        def update(handler,curr_time,sent_time,board_time_ns):
            with self.owner.lock:
                entry=self._entry(handler)
                try:
                    receive=number(curr_time);sent=number(sent_time)
                    if type(board_time_ns) is not int or board_time_ns<0 or sent>receive:
                        raise ValueError("Invalid native board-time observation")
                    before=int(handler._last_clock_sync_offset)
                    result=original_update(handler,curr_time,sent_time,board_time_ns)
                    after=int(handler._last_clock_sync_offset)
                    half=(receive-sent)/2.;mid=sent+half;board=board_time_ns*1e-9
                    error=board-mid;delta=(after-before)*1e-9
                    quantisation=(math.ulp(float(board_time_ns))*1e-9+math.ulp(board)+math.ulp(mid))
                    bound=max(abs(error),abs(error+delta))+half+quantisation
                    history=entry['history']
                    if history and receive<history[-1][0]:raise ValueError("Clock response time regressed")
                    # Keep the segment preceding the window as well: old measured
                    # fields can still carry that clock until their age expires.
                    while len(history)>1 and history[1][0]<receive-self.age:history.popleft()
                    if len(history)>=4096:raise RuntimeError("Clock history capacity exceeded age window")
                    history.append((receive,sent,bound))
                    entry['fault']=None
                    return result
                except Exception:
                    entry['fault']='native_clock_writer_failed'
                    raise
        @functools.wraps(original_handle)
        def handle(handler,msg_id,opcode,payload):
            with self.owner.lock:
                known=msg_id in handler._sent_messages
                result=original_handle(handler,msg_id,opcode,payload)
                if known and int(opcode)==6:  # source-pinned RESP_SRC_HASH
                    value=payload.decode('utf-8')
                    entry=self._entry(handler)
                    if value==self.proof.firmware_source_hash and value==handler.comms.teensy_source_hash:
                        entry['readback']=value
                    else:
                        entry['readback']=None;entry['fault']='native_firmware_source_mismatch'
                return result
        handler_type._maybe_update_clock_offset=update;handler_type._handle_message=handle
        handler_type._quest_clock_writer=self
        self._handler_type=handler_type
        self._originals=[('_maybe_update_clock_offset',original_update),('_handle_message',original_handle)]

    def mapping(self,handler,now_s,maximum_uncertainty_s):
        """Immutable source-derived seconds mapping with nonzero measured bound."""
        with self.owner.lock:
            if not self._installed_verified or getattr(self._handler_type,'_quest_clock_writer',None) is not self:
                raise RuntimeError("Exact source-pinned clock writer is not installed")
            if getattr(self.owner,'_verified_sources',None)!=SOURCE_HASHES or not self.owner._originals:
                raise RuntimeError("Owner writer transaction no longer installed")
            entry=self._records.get(id(handler))
            if (not entry or entry['fault'] or entry['readback']!=self.proof.firmware_source_hash
                    or handler.comms.teensy_source_hash!=entry['readback']):
                raise ValueError("Matched live native firmware readback required")
            if handler._clocks_have_been_synced is not True:
                raise ValueError("Native clock synchronization not completed")
            now=number(now_s);maximum=number(maximum_uncertainty_s)
            drift=number(handler.config.teensy_expected_clock_drift_ns)*1e-9
            if drift<0 or maximum<=0:raise ValueError("Invalid native clock uncertainty limit")
            history=entry['history']
            if not history or history[-1][0]>now:raise ValueError("Missing or future native clock observations")
            while len(history)>1 and history[1][0]<now-self.age:history.popleft()
            uncertainty=max(bound+max(0.,now-sent)*drift for _,sent,bound in history)
            # C F64 nanosecond-to-second conversion and host float time have
            # nonzero quantisation even in a synthetic zero-RTT case.
            uncertainty=max(uncertainty,math.ulp(now))
            if uncertainty>maximum:raise ValueError("Native observed clock bound exceeds site uncertainty")
            return ClockMapping(self.proof.seconds_per_unit,self.proof.host_offset_s,uncertainty)

    def update_reader_clock(self,reader,handler,now_s):
        """Refresh immutable mapping before a reader snapshot, under its writer lock."""
        if reader.lock is not self.owner.lock:
            raise ValueError("Feedback and native clock must share the actual owner writer transaction")
        with self.owner.lock:
            mapping=self.mapping(handler,now_s,reader.profile.maximum_clock_uncertainty_s)
            reader.clock=mapping
            return mapping
