"""Process and IPC support for the native Apple Silicon simulation preview."""
import atexit
import ctypes
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import platform
import re
import stat
import subprocess
import sys
import threading
import time

SCOPE_ENV = 'FEATHER_MACOS_PREVIEW_ROOT'
SOURCE = Path(__file__).with_name('_macos_preview.c')


def require_host():
    if sys.platform != 'darwin' or platform.machine() != 'arm64':
        raise RuntimeError('native macOS preview requires Apple Silicon')


def library_path():
    digest = hashlib.sha256(SOURCE.read_bytes()).hexdigest()[:20]
    return SOURCE.parents[2] / 'build' / 'macos-preview' / f'preview-{digest}.dylib'


def build():
    require_host()
    target = library_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(f'.{os.getpid()}.tmp')
    try:
        subprocess.run(['/usr/bin/cc', '-std=c11', '-O2', '-dynamiclib',
                        str(SOURCE), '-o', str(temporary)], check=True)
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    return target


@lru_cache(maxsize=1)
def library():
    require_host()
    path = library_path()
    if not path.is_file():
        raise FileNotFoundError(f'Build native macOS preview support before launching: {path}')
    return ctypes.PyDLL(str(path))


@lru_cache(maxsize=1)
def _child_start():
    function = library().preview_child_start
    function.argtypes = [ctypes.c_int, ctypes.c_int]
    function.restype = ctypes.c_uint64
    return function


class DarwinLeader:
    """Check the original direct child's BSD start time and in-exit flag."""

    def __init__(self, process):
        self.pid = process.pid
        self.parent = os.getpid()
        self.read_start = _child_start()
        self.start = self.read_start(self.pid, self.parent)
        if not self.start:
            raise RuntimeError('live_direct_owned_process_required')

    def available(self):
        return self.start != 0 and self.start == self.read_start(self.pid, self.parent)

    def close(self):
        self.start = 0


class PreviewScope:
    """Own preview resources within the dedicated macOS process group."""

    def __init__(self, root):
        path = Path(root)
        directory = path.lstat()
        if (not stat.S_ISDIR(directory.st_mode) or directory.st_uid != os.getuid()
                or stat.S_IMODE(directory.st_mode) != 0o700):
            raise RuntimeError('private preview directory required')
        self.private_root = path
        self.owner_pid = os.getpid()
        self.children = []
        self.closed = False
        self.lock = threading.Lock()
        atexit.register(self.close)

    def register(self, process, role):
        from .lifetime import MAX_CHILDREN

        with self.lock:
            if self.closed or os.getpid() != self.owner_pid:
                raise RuntimeError('closed/non-owner preview')
            if len(self.children) >= MAX_CHILDREN:
                raise RuntimeError('finite owned child limit')
            if not re.fullmatch(r'[a-z0-9_-]{1,48}', role):
                raise ValueError('bounded child role')
            if not _child_start()(process.pid, self.owner_pid) or os.getpgid(process.pid) != self.owner_pid:
                raise RuntimeError('preview child must inherit the owned process group')
            self.children.append((role, process))

    def close(self):
        from .lifetime import _write_once

        with self.lock:
            if self.closed:
                return
            self.closed = True
            children = []
            for role, process in self.children:
                code = process.poll() if isinstance(process, subprocess.Popen) else process.exitcode
                children.append(dict(role=role, pid=process.pid, exit_code=code, alive=code is None))
            _write_once(self.private_root, 'owner-close.json',
                        dict(owner_pid=self.owner_pid, at_ns=time.monotonic_ns(),
                             registered_children=children,
                             all_registered_children_exited=all(not child['alive'] for child in children)))


_scope = None


def owned_scope():
    global _scope
    root = os.environ.get(SCOPE_ENV)
    if root is None or os.getsid(0) != os.getpid() or os.getpgrp() != os.getpid():
        return None
    if _scope is None:
        _scope = PreviewScope(root)
    if _scope.closed:
        raise RuntimeError('preview lifetime closed')
    return _scope
