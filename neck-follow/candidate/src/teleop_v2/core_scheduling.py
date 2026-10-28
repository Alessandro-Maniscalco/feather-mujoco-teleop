"""Reversible owner-thread SMT isolation, never motion authority.

Linux may force an incompatible sibling idle while this thread runs. No
foreign task cookie/mask/priority is written. Numeric-TID reads/writes are
bracketed by owned process identities; this is not hostile TID-reuse isolation.
"""
import ctypes
import multiprocessing as mp
import os
import threading
import time
from .lifetime import ensure_owned_scope,register_owned_child
from .shared_slot import SharedFlag
from .worker_liveness import OwnedLeader

POLICY='owner_thread_core_cookie_fifo10_v1'


def validate(raw):
    if 'owner_smt_policy'not in raw:return False
    if (raw['owner_smt_policy']!=POLICY
            or raw.get('owner_pacing_policy')not in('cpu_reserve_without_catchup_v1','cpu_reserve_burst_without_catchup_v2')
            or raw.get('owner_ipc_policy')!='shared_frames_without_owner_feeders_v1'):
        raise ValueError('explicit_owner_smt_policy_required')
    return True


def _operation(kind,pid=0,output=None):
    libc=ctypes.CDLL(None,use_errno=True)
    libc.prctl.argtypes=[ctypes.c_int,ctypes.c_ulong,ctypes.c_ulong,ctypes.c_ulong,ctypes.c_void_p]
    libc.prctl.restype=ctypes.c_int
    if libc.prctl(62,kind,pid,0,output)!=0:
        number=ctypes.get_errno();raise OSError(number,os.strerror(number))


def cookie(pid=0):
    value=ctypes.c_ulonglong();_operation(0,pid,ctypes.byref(value));return value.value


def _keep(ready,stop):
    if cookie()!=0:raise RuntimeError('fresh_default_restore_cookie_required')
    ready.set()
    while not stop.wait(.05):pass


class OwnedCoreCookie:
    def __init__(self,owner_cpu):
        if type(owner_cpu)is not int or owner_cpu<0:raise ValueError('integer_owner_cpu_required')
        self.cpu=owner_cpu;self.scope=None;self.process=None;self.leader=None
        self.active=False;self.closed=False;self.prepared=False;self.activated=False
        self.receipt=dict(policy=POLICY,errors=[],restored=False,
            scope='Owner main thread only; original0 restored from a live owned process. Kernel may force incompatible SMT sibling idle.')

    def _owner(self):
        if self.scope is None or self.scope.owner_pid!=os.getpid()or threading.get_native_id()!=os.getpid():
            raise RuntimeError('managed_owner_main_thread_required')

    def prepare(self,*,disarmed):
        if disarmed is not True or self.prepared or self.closed:raise RuntimeError('single_disarmed_cookie_preparation_required')
        self.scope=ensure_owned_scope();self._owner()
        if cookie()!=0:raise RuntimeError('fresh_default_owner_cookie_required')
        self.prepared=True;self.ready,self.stop=SharedFlag(),SharedFlag()
        self.process=mp.get_context('spawn').Process(target=_keep,args=(self.ready,self.stop),name='teleop-v2-cookie-restore')
        self.process.start();register_owned_child(self.process,'core-cookie-restore')
        self.leader=OwnedLeader(self.process)
        if not self.ready.wait(5)or not self.leader.available()or cookie(self.process.pid)!=0:
            raise RuntimeError('live_default_cookie_keeper_required')
        self.receipt.update(owner_pid=os.getpid(),keeper_pid=self.process.pid,
            keeper_identity=self.leader.identity,original_cookie=0,prepared_ns=time.monotonic_ns())

    def activate(self,*,disarmed):
        self._owner()
        if disarmed is not True or not self.prepared or self.active or self.closed:raise RuntimeError('single_disarmed_cookie_activation_required')
        if (os.sched_getscheduler(0)!=(os.SCHED_FIFO|os.SCHED_RESET_ON_FORK)
                or os.sched_getparam(0).sched_priority!=10 or os.sched_getaffinity(0)!={self.cpu}):
            raise RuntimeError('owned_fifo10_single_cpu_required')
        if not self.leader.available()or cookie(self.process.pid)!=0 or cookie()!=0:
            raise RuntimeError('unchanged_default_cookie_keeper_required')
        _operation(1);self.active=True;self.current=cookie()
        if self.current==0:raise RuntimeError('unique_owner_cookie_required')
        self.activated=True
        self.receipt.update(active_cookie=self.current,activated_ns=time.monotonic_ns())

    def healthy(self):
        if not self.active or self.closed:return False
        try:return (self.leader.available()and cookie()==self.current
            and os.sched_getaffinity(0)=={self.cpu}
            and os.sched_getscheduler(0)==(os.SCHED_FIFO|os.SCHED_RESET_ON_FORK)
            and os.sched_getparam(0).sched_priority==10)
        except OSError:return False

    def restore(self):
        if self.closed:return self.receipt
        if self.scope is None:return self.receipt
        self._owner()
        if not self.active:
            self.receipt.update(restored=cookie()==0,restored_cookie=cookie());return self.receipt
        if cookie()!=self.current:self.receipt['errors'].append('active_owner_cookie_changed')
        # Prefer the original keeper. On its injected death, another live
        # registered direct child with cookie0 can supply the same original
        # state. Reading its cookie does not change that child's settings.
        anchors=[('core-cookie-restore',self.process),*self.scope.children]
        for role,process in anchors:
            leader=None
            attempt=dict(role=role)
            try:
                if not isinstance(process,mp.process.BaseProcess):
                    attempt.update(status='unavailable',error='unsupported_non_multiprocessing_restore_anchor')
                    continue
                leader=OwnedLeader(process)
                attempt['identity']=leader.identity
                if cookie(process.pid)!=0 or not leader.available():
                    attempt['status']='not_live_default_cookie';continue
                _operation(3,process.pid)
                if not leader.available()or cookie()!=0:raise RuntimeError('cookie_restore_identity_or_value_changed')
                self.active=False
                self.receipt.update(restored=True,restored_cookie=0,restored_ns=time.monotonic_ns(),
                    restore_role=role,restore_identity=leader.identity)
                attempt['status']='restored'
                return self.receipt
            except (OSError,ValueError,RuntimeError)as error:
                attempt.update(status='unavailable',error=type(error).__name__+':'+str(error)[:160])
                continue
            finally:
                if leader is not None:leader.close()
                self.receipt.setdefault('restore_attempts',[]).append(attempt)
        self.receipt['errors'].append('no_unchanged_live_default_cookie_anchor')
        self.receipt['restored']=False
        return self.receipt

    def close(self):
        if self.closed:return self.receipt
        if self.scope is not None:
            try:self.restore()
            except (OSError,ValueError,RuntimeError)as error:self.receipt['errors'].append('restore:'+str(error))
        self.closed=True
        if self.process is not None and self.process.pid is not None:
            self.stop.set();self.process.join(.25)
            if self.process.is_alive():self.process.terminate();self.process.join(.05)
            if self.process.is_alive():self.process.kill();self.process.join(.2)
            self.receipt['keeper_exit']=self.process.exitcode
        if self.leader is not None:self.leader.close()
        self.receipt.update(closed_ns=time.monotonic_ns(),valid=self.activated and self.receipt['restored']and not self.receipt['errors'])
        return self.receipt
