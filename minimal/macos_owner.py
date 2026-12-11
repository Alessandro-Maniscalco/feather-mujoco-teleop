"""Bound an unrecorded macOS preview to a private process group and deadline."""
from contextlib import closing
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import tempfile
import time


def launch(command, output, *, max_seconds):
    from teleop_v2.macos_preview import SCOPE_ENV, require_host

    require_host()
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    stop_signal = None

    def request_stop(signum, _frame):
        nonlocal stop_signal
        stop_signal = signum

    with tempfile.TemporaryDirectory(prefix='feather-preview-') as root, closing(select.kqueue()) as queue:
        signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
        handlers = {signum: signal.signal(signum, request_stop) for signum in signals}
        try:
            owner = subprocess.Popen(command, env={**os.environ, SCOPE_ENV: root}, start_new_session=True)
            deadline = time.monotonic() + max_seconds
            timed_out = False
            exited = False
            try:
                event = select.kevent(owner.pid, filter=select.KQ_FILTER_PROC,
                                      flags=select.KQ_EV_ADD | select.KQ_EV_ONESHOT,
                                      fflags=select.KQ_NOTE_EXIT)
                try:
                    queue.control([event], 0)
                except ProcessLookupError:
                    exited = True  # Its PID is still reserved until wait().
                else:
                    while stop_signal is None and time.monotonic() < deadline:
                        if queue.control(None, 1, min(.25, max(0, deadline-time.monotonic()))):
                            exited = True
                            break
                    else:
                        timed_out = stop_signal is None
                        try:
                            os.kill(owner.pid, signal.SIGTERM)
                        except ProcessLookupError:
                            pass
                        exited = bool(queue.control(None, 1, 10))
            finally:
                # Give the multiprocessing tracker time to unlink any remaining
                # names. Reap the owner only after signalling its original group.
                time.sleep(.2)
                try:
                    os.killpg(owner.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                except PermissionError:
                    if not exited:
                        raise
                code = owner.wait(timeout=2)
            close_path = Path(root) / 'owner-close.json'
            cleanup = json.loads(close_path.read_text()) if close_path.exists() else None
        finally:
            for signum, handler in handlers.items():
                signal.signal(signum, handler)
    (output / 'launch-result.json').write_text(json.dumps(
        dict(owner_pid=owner.pid, invoker_exit_code=code,
             boundary='macOS preview process group', owner_close=cleanup,
             timed_out=timed_out, private_directory_absent=not Path(root).exists()),
        indent=2) + '\n')
    if stop_signal is not None:
        return 128 + stop_signal
    if timed_out:
        return 124
    if code:
        return code if code > 0 else 128 - code
    return int(cleanup is None or not cleanup['all_registered_children_exited'])
