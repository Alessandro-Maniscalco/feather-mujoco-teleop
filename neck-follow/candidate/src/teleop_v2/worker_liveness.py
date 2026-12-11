"""Bounded admission observation of one directly owned process leader.

The preopened descriptor binds the original procfs task identity. PF_EXITING
can precede leader/group death; a clear flag can still race a later publication.
This is not proof of whole-group death; exact accepted-job evidence is independent.
"""
import hashlib
import os
from pathlib import Path
import re
import select
import sys


PF_EXITING = 0x4
MAX_STAT_BYTES = 4096
_KERNEL_RELEASE = '6.8.0-147-generic'
_KERNEL_SIGNATURE = b'Ubuntu 6.8.0-147.147-generic 6.8.12\n'
_KERNEL_HEADER = Path('/usr/src/linux-headers-6.8.0-147-generic/include/linux/sched.h')
_HEADER_SHA256 = 'fa2ceb3a0388d0335a25e7acc56b922594589cd065e39cccd2204b5978ad6e42'
_LIVE_STATES = frozenset('RSDTtKWPI')
_KNOWN_STATES = _LIVE_STATES | {'Z', 'X', 'x'}


def _validate_kernel():
    """Startup-only binding to the host on which this flag was qualified.

    Other kernels/header packages are explicitly unsupported until qualified;
    do not silently apply a platform-specific task flag to an unknown host.
    """
    if os.uname().release != _KERNEL_RELEASE:
        raise RuntimeError('unsupported_worker_liveness_kernel')
    try:
        with Path('/proc/version_signature').open('rb') as stream:
            signature = stream.read(256)
        with _KERNEL_HEADER.open('rb') as stream:
            header = stream.read(131073)
    except OSError as error:
        raise RuntimeError('unsupported_worker_liveness_kernel_evidence') from error
    definition = re.search(rb'^#define PF_EXITING\s+(0x[0-9a-fA-F]+)\b', header, re.M)
    if (signature != _KERNEL_SIGNATURE or len(header) > 131072 or
            hashlib.sha256(header).hexdigest() != _HEADER_SHA256 or
            definition is None or int(definition[1], 16) != PF_EXITING):
        raise RuntimeError('unsupported_worker_liveness_kernel_evidence')


def _unsigned(raw):
    if not raw or len(raw) > 20 or not raw.isdigit():
        raise ValueError('invalid_leader_stat_integer')
    value = int(raw)
    if value >= 1 << 64:
        raise ValueError('invalid_leader_stat_integer')
    return value


def _parse_stat(raw):
    if (type(raw) is not bytes or not raw or len(raw) > MAX_STAT_BYTES or
            not raw.endswith(b'\n') or b'\0' in raw):
        raise ValueError('bounded_complete_leader_stat_required')
    pid, rest = raw.split(b' (', 1)
    _, fields = rest.rsplit(b') ', 1)
    fields = fields.split()
    # This exact qualified kernel exposes52fields, including pid and comm.
    if len(fields) != 50 or len(fields[0]) != 1:
        raise ValueError('invalid_leader_stat')
    state = fields[0].decode('ascii')
    if state not in _KNOWN_STATES:
        raise ValueError('unknown_leader_stat_state')
    pid, parent, start, flags = _unsigned(pid), _unsigned(fields[1]), _unsigned(fields[19]), _unsigned(fields[6])
    if not 0 < pid < 1 << 31 or parent >= 1 << 31:
        raise ValueError('invalid_leader_stat_identity')
    return pid, state, parent, start, flags


class OwnedLeader:
    """A preopened procfs identity; no path reopen or whole-group death claim."""
    def __new__(cls, process):
        if sys.platform == 'darwin':
            from .macos_preview import DarwinLeader
            return DarwinLeader(process)
        return super().__new__(cls)

    def __init__(self, process):
        if process._parent_pid != os.getpid() or not process.is_alive():
            raise ValueError('live_direct_owned_process_required')
        _validate_kernel()
        self.fd=os.open(f'/proc/{process.pid}/stat',os.O_RDONLY|os.O_CLOEXEC|os.O_NOFOLLOW)
        self.identity=None;self.closed=False
        try:
            pid,state,parent,start,flags=self.read()
            if pid!=process.pid or parent!=os.getpid() or state not in _LIVE_STATES or flags & PF_EXITING:
                raise ValueError('owned_leader_identity_mismatch')
            self.identity=(pid,parent,start)
        except BaseException:
            self.close();raise

    def read(self):
        return _parse_stat(os.pread(self.fd,MAX_STAT_BYTES+1,0))

    def available(self):
        if self.closed:return False
        try:
            pid,state,parent,start,flags=self.read()
            return (pid,parent,start)==self.identity and state in _LIVE_STATES and not flags & PF_EXITING
        except (OSError,ValueError,UnicodeError,IndexError,TypeError):return False

    def close(self):
        if not self.closed:
            self.closed=True;os.close(self.fd)



class ProcessExitWatch:
    """Kernel exit notification for the process registered at construction."""

    def __init__(self, pid):
        self.fd = None
        self.queue = None
        self.exited = False
        if sys.platform == 'darwin':
            self.queue = select.kqueue()
            try:
                event = select.kevent(pid, filter=select.KQ_FILTER_PROC,
                                      flags=select.KQ_EV_ADD | select.KQ_EV_ONESHOT,
                                      fflags=select.KQ_NOTE_EXIT)
                self.queue.control([event], 0)
            except BaseException:
                self.close()
                raise
        else:
            self.fd = os.pidfd_open(pid)

    def dead(self):
        if not self.exited:
            if self.queue is not None:
                self.exited = bool(self.queue.control(None, 1, 0))
            else:
                self.exited = bool(select.select([self.fd], [], [], 0)[0])
        return self.exited

    def close(self):
        if self.queue is not None:
            self.queue.close()
        elif self.fd is not None:
            os.close(self.fd)
