#!/usr/bin/env python3
"""Matched child-only experiments for the unresolved native process-exit race."""
import argparse
import atexit
import asyncio
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))

parser = argparse.ArgumentParser()
MODES = ("public_close", "public_close_drain", "native_dispose", "process_owner", "no_logs", "no_logs_native_dispose", "single_dispose")
parser.add_argument("--child", choices=MODES)
parser.add_argument("--modes", choices=MODES, nargs="+", default=list(MODES[:3]))
parser.add_argument("--output", type=Path)
parser.add_argument("--repetitions", type=int, default=30)
args = parser.parse_args()
if args.child:
    from livekit import rtc
    from livekit.rtc import _ffi_client as ffi
    disposal_callbacks = []
    if args.child == "single_dispose":
        original_register = atexit.register
        def record_disposal(function, *a, **kw):
            if function.__name__ == "_dispose_lk_ffi":
                disposal_callbacks.append(function)
                return function
            return original_register(function, *a, **kw)
        atexit.register = record_disposal
    if args.child in ("no_logs", "no_logs_native_dispose"):
        original_loader = ffi.get_ffi_lib
        class InitWithoutLogs:
            def __init__(self, original):
                self.original = original
            @property
            def argtypes(self):
                return self.original.argtypes
            @argtypes.setter
            def argtypes(self, value):
                self.original.argtypes = value
            def __call__(self, callback, capture_logs, sdk, version):
                return self.original(callback, False, sdk, version)
        class LibraryWithoutLogs:
            def __init__(self, library):
                self.library = library
                self.livekit_ffi_initialize = InitWithoutLogs(library.livekit_ffi_initialize)
            def __getattr__(self, name):
                return getattr(self.library, name)
        ffi.get_ffi_lib = lambda: LibraryWithoutLogs(original_loader())
    if args.child == "process_owner":
        from teleop_v2.transport import NativeProcessOwner
        native_owner = NativeProcessOwner()
    source = rtc.VideoSource(16, 16)
    if args.child == "single_dispose":
        atexit.register = original_register
    if args.child in ("no_logs", "no_logs_native_dispose"):
        ffi.get_ffi_lib = original_loader
    asyncio.run(source.aclose())
    if args.child == "public_close_drain":
        time.sleep(.1)  # Diagnostic timing contrast, never a qualification fix.
    elif args.child in ("native_dispose", "no_logs_native_dispose"):
        from livekit.rtc._ffi_client import FfiClient
        # This child owns the entire native client and every resource is closed.
        # SDK's later atexit repeats disposal; this contrast tests idempotency.
        FfiClient.instance._ffi_lib.livekit_ffi_dispose()
    elif args.child == "process_owner":
        native_owner.close([])
    elif args.child == "single_dispose":
        assert len(disposal_callbacks) == 1
        disposal_callbacks[0]()
    print(json.dumps({"phase": "before_process_exit", "mode": args.child}), flush=True)
else:
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    (out/"reproducer.py").write_bytes(Path(__file__).read_bytes())
    transport_path = Path(__file__).resolve().parents[1]/"src"/"teleop_v2"/"transport.py"
    (out/"transport.py").write_bytes(transport_path.read_bytes())
    env = dict(os.environ, RUST_BACKTRACE="full", PYTHONFAULTHANDLER="1")
    rows = []
    # Counterbalance order so a changing host load does not favor one mode.
    modes = tuple(args.modes)
    for index in range(args.repetitions):
        for mode in modes[index%len(modes):]+modes[:index%len(modes)]:
            proc = subprocess.run([sys.executable, __file__, "--child", mode],
                                  capture_output=True, text=True, timeout=10, env=env)
            name = f"{mode}-{index:03d}"
            (out/f"{name}.stdout").write_text(proc.stdout)
            (out/f"{name}.stderr").write_text(proc.stderr)
            rows.append({"mode": mode, "index": index, "exit_code": proc.returncode,
                         "assertion": "AssertionError" in proc.stderr,
                         "abort": "panic" in proc.stderr or proc.returncode == -6})
    summary = {mode: {"trials": sum(row["mode"] == mode for row in rows),
                      "failures": sum(row["mode"] == mode and (row["exit_code"] != 0 or row["assertion"] or row["abort"]) for row in rows)} for mode in modes}
    result = {"summary": summary, "rows": rows,
              "reproducer_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "scope": "isolated immediate native exit, no network/plant/camera; sleep contrast is diagnostic only"}
    (out/"results.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(summary))
