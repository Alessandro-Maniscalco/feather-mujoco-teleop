"""A dead dependency must not race the parent's exact owned-child watch."""
from pathlib import Path
from queue import Empty
import os
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import operator_view as view


def test_encoder_loss_fences_readiness_keeps_view_inert_and_reports_original_death(monkeypatch):
    read_fd, write_fd = os.pipe()
    stop, ready, report_ready = threading.Event(), threading.Event(), threading.Event()
    reports, requests, errors = [], [], []
    observed = []
    original_select = view.select.select

    class Report:
        def put_nowait(self, value):
            reports.append(value)
            report_ready.set()

    class Server:
        def __init__(self, *args):
            pass
        def handle_request(self):
            requests.append(time.monotonic_ns())
            os.write(write_fd, b'dependency-death')
        def server_close(self):
            observed.append('server_closed')

    class Receiver:
        def get_nowait(self):
            raise Empty

    def notified(*args):
        result = original_select(*args)
        if result[0]:
            observed.append(time.monotonic_ns())
        return result

    monkeypatch.setattr(view.os, 'pidfd_open', lambda pid: read_fd)
    monkeypatch.setattr(view, 'ThreadingHTTPServer', Server)
    monkeypatch.setattr(view.select, 'select', notified)

    def run():
        try:
            view._view_loop(Receiver(), {}, dict(model='m', mount='c', profile='p'),
                            17890, stop, ready, Report(), encoder_pid=42)
        except BaseException as error:
            errors.append(error)

    thread = threading.Thread(target=run)
    thread.start()
    try:
        deadline = time.monotonic()+1
        while (not observed or ready.is_set()) and time.monotonic()<deadline:
            time.sleep(.001)
        assert observed and not ready.is_set()
        # Parent has not closed the view yet. No additional request handling,
        # autonomous exit or fabricated ready state may occur in this interval.
        time.sleep(.03)
        assert thread.is_alive() and not report_ready.is_set() and not errors
        assert len(requests) == 1
    finally:
        stop.set()
        thread.join(timeout=1)
        os.close(write_fd)
    assert not thread.is_alive() and not errors and len(reports) == 1
    result = reports[0]
    assert result['failure'] == 'RuntimeError:owned_rgb_encoder_exited'
    assert result['reader_closed'] and result['received'] == result['served'] == 0
    assert result['dependency_exit']['role'] == 'operator-rgb-encoder'
    assert result['dependency_exit']['pid'] == 42
    assert observed[0] <= result['dependency_exit']['observed_ns'] <= requests[0]+1_000_000_000
    assert observed[-1] == 'server_closed'
