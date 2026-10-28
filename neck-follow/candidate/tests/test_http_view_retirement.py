"""Exact HTTP retirement orderings, stale-frame fencing and live dependency loss."""
from contextlib import contextmanager
import concurrent.futures
import base64
import json
import http.client
import os
from pathlib import Path
from queue import Queue
import sys
import threading
import urllib.error
import urllib.request

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import operator_view as view
from test_frame_long_poll import Frame
from test_operator_view import EXPECTED, Journal, Report


@contextmanager
def endpoint(monkeypatch, order='normal', encoder=False, control=None):
    events = {name: threading.Event() for name in
              ('reply', 'interrupted', 'resume', 'loop_held', 'fenced')}
    frames, waits, bound = Queue(), Queue(), Queue()
    class Stop(threading.Event):
        def set(self):
            super().set()
            events['fenced'].set()
    class Ready(threading.Event):
        def clear(self):
            super().clear()
            events['fenced'].set()
    stop, ready, report = Stop(), Ready(), Report()
    journals = {key: Journal() for key in ('encoding', 'deliveries')}
    attempts, errors = [], []
    gate = {'enabled': False, 'hold_frame': False}
    original_server, original_condition = view.ThreadingHTTPServer, threading.Condition
    read_fd, write_fd = os.pipe() if encoder else (None, None)
    if encoder:
        monkeypatch.setattr(view.os, 'pidfd_open', lambda pid: read_fd)

    class Condition(original_condition):
        def wait_for(self, predicate, timeout=None):
            if timeout == .04:
                waits.put(predicate())
            if timeout == .35:
                # Production already interrupted every active socket.
                events['interrupted'].set()
            result = super().wait_for(predicate, timeout)
            if timeout == .04 and gate['hold_frame']:
                # Deliberately schedule the resumed handler after the fence,
                # even if the original40ms wait expired first. This is an
                # ordering fixture, never a request-duration measurement.
                self.release()
                try:
                    assert events['fenced'].wait(1), 'retirement fence not reached'
                finally:
                    self.acquire()
            return result

    class Server(original_server):
        def __init__(self, address, handler):
            class Handler(handler):
                def reply(self, status, data=b'', content_type='application/octet-stream', etag=None):
                    if status == 503:
                        attempts.append((status, data, etag, stop.is_set()))
                        if order == 'close_first':
                            assert events['interrupted'].wait(1), 'socket interruption not reached'
                    result = super().reply(status, data, content_type, etag)
                    if status == 503:
                        events['reply'].set()
                    return result
            super().__init__(('127.0.0.1', 0), Handler)
            bound.put(self.server_address)
        def server_close(self):
            if order == 'reply_first':
                assert events['reply'].wait(1), '503 reply not reached'
            return super().server_close()
        def handle_request(self):
            result = super().handle_request()
            if gate['enabled']:
                events['loop_held'].set()
                assert events['resume'].wait(1), 'owner loop not released'
            return result
        def handle_error(self, request, address):
            errors.append(type(sys.exc_info()[1]).__name__)

    monkeypatch.setattr(view, 'ThreadingHTTPServer', Server)
    monkeypatch.setattr(view.threading, 'Condition', Condition)
    assets = {}
    headers = {}
    if control is not None:
        assets['/'] = (b'owned HTTP component', 'text/plain')
        identity, module = view.client_identity(assets, verify=False)
        assets['/client-build.mjs'] = (module, 'text/javascript')
        headers = {'X-Teleop-Client-Bundle': identity['client_bundle'],
                   'X-Teleop-Client-Protocol': identity['client_protocol'],
                   'X-Teleop-Session-Epoch': control['bootstrap']['stamp']['session_epoch'],
                   'X-Teleop-Document-Epoch': 'a'*32}
    thread = threading.Thread(target=view._view_loop,
        args=(frames, assets, EXPECTED, 0, stop, ready, report),
        kwargs={'journals': journals, 'encoder_pid': 42 if encoder else None,
                'control': control, 'document_events': Queue() if control else None})
    thread.start()
    address = bound.get(timeout=2)
    assert ready.wait(2)

    def fetch(headers=None):
        request = urllib.request.Request(f'http://127.0.0.1:{address[1]}/frame', headers=headers or {})
        try:
            response = urllib.request.urlopen(request, timeout=2)
        except urllib.error.HTTPError as error:
            response = error
        with response:
            return response.status, response.read(), response.headers.get('ETag')

    state = dict(frames=frames, waits=waits, fetch=fetch, stop=stop, ready=ready,
                 report=report, journals=journals, attempts=attempts, errors=errors,
                 events=events, gate=gate, thread=thread, write_fd=write_fd,
                 address=address, headers=headers)
    try:
        yield state
    finally:
        events['resume'].set()
        stop.set()
        thread.join(2)
        if write_fd is not None:
            os.close(write_fd)
        assert not thread.is_alive()
        assert report.value['handlers_closed'] and report.value['reader_closed']
        assert report.value['delivery_observer_closed']
        assert report.value['delivery_evidence_dropped'] == 0
        if control is not None:
            assert report.value['control']['reader_closed']
            assert report.value['control']['failure'] is None


def seed(state):
    state['frames'].put(Frame(1))
    status, body, tag = state['fetch']({'X-Teleop-Frame-Wait-Ms': '40'})
    assert status == 200 and body == Frame(1).packet()
    while not state['waits'].empty():
        state['waits'].get_nowait()
    return tag


@pytest.mark.parametrize('cached', [False, True])
@pytest.mark.parametrize('order', ['reply_first', 'close_first'])
def test_viewer_retirement_never_returns_a_cached_frame(monkeypatch, order, cached):
    with endpoint(monkeypatch, order) as state:
        tag = seed(state) if cached else None
        headers = {'X-Teleop-Frame-Wait-Ms': '40'}
        if cached:
            headers['If-None-Match'] = tag
        state['gate']['hold_frame'] = True
        with concurrent.futures.ThreadPoolExecutor(1) as pool:
            result = pool.submit(state['fetch'], headers)
            assert state['waits'].get(timeout=1) is False
            state['stop'].set()
            if order == 'close_first':
                with pytest.raises(http.client.RemoteDisconnected, match='without response') as error:
                    result.result(timeout=2)
                assert type(error.value) is http.client.RemoteDisconnected
            else:
                assert result.result(timeout=2) == (503, b'', None)
        state['thread'].join(2)
        assert not state['thread'].is_alive()
        assert state['attempts'] == [(503, b'', None, True)]
        assert state['events']['interrupted'].is_set()
        assert state['events']['reply'].is_set() == (order == 'reply_first')
        assert state['errors'] == ([] if order == 'reply_first' else ['BrokenPipeError'])
        assert state['report'].value['failure'] is None
        assert state['report'].value['served'] == int(cached)
        assert state['report'].value['not_modified'] == 0
        rows = state['journals']['deliveries'].rows
        assert len(rows) == int(cached)
        if cached:
            assert rows[0]['reference']['frame_id'] == 1 and rows[0]['original_ns'] == '1'
            assert rows[0]['completed']


def test_live_dependency_loss_requires503_before_parent_retirement(monkeypatch):
    with endpoint(monkeypatch, encoder=True) as state:
        tag = seed(state)
        state['gate']['enabled'] = True
        state['gate']['hold_frame'] = True
        with concurrent.futures.ThreadPoolExecutor(1) as pool:
            result = pool.submit(state['fetch'], {'If-None-Match': tag, 'X-Teleop-Frame-Wait-Ms': '40'})
            assert state['waits'].get(timeout=1) is False
            assert state['events']['loop_held'].wait(1)
            os.write(state['write_fd'], b'owned dependency death')
            state['events']['resume'].set()
            assert result.result(timeout=2) == (503, b'', None)
        assert not state['stop'].is_set() and not state['ready'].is_set()
        assert state['thread'].is_alive() and not state['events']['interrupted'].is_set()
        assert state['attempts'] == [(503, b'', None, False)]
        assert state['errors'] == []
    assert state['report'].value['dependency_exit']['pid'] == 42
    assert state['report'].value['failure'] == 'RuntimeError:owned_rgb_encoder_exited'
    assert state['report'].value['served'] == 1


@pytest.mark.parametrize('name', ['b', 'stop'])
def test_operator_stop_offer_preserves_live_viewer_and_original_frame_identity(monkeypatch, name):
    from dataclasses import replace
    from teleop_v2.actions import decode_action, encode_action
    from teleop_v2.loopback import ActionSender
    from teleop_v2.operator_link import OperatorEndpoint

    rows = json.loads((ROOT/'operator/camera/test/control-wire-fixtures.json').read_text())
    encoded = next(row['bytes_b64'] for row in rows if row['name'] == name)
    raw = base64.b64decode(encoded)
    action = decode_action(raw)
    if name == 'b':
        # The shared B vector is a later held-state sample. Construct a fresh
        # press fixture at its declared original edge, then retain those bytes.
        action = replace(action, source_time_ns=action.edge_source_ns)
        raw = encode_action(action)
        encoded = base64.b64encode(raw).decode()
    ordinary, priority, native_stop = Queue(), Queue(), threading.Event()
    peer = OperatorEndpoint(Queue(), Queue(), Queue(),
        ActionSender(ordinary, priority, native_stop, threading.Event()), lambda raw: True, Queue())
    control = {'bootstrap': {'stamp': {'session_epoch': action.stamp.session_epoch},
                            'clock_epoch': 'browser-clock'}, 'endpoint': peer}
    with endpoint(monkeypatch, control=control) as state:
        first_tag = seed(state)
        # HTTP200 means the exact original action was offered to the native
        # priority lane. It is not a robot Stop ACK or measured braking proof.
        request = urllib.request.Request(
            f"http://127.0.0.1:{state['address'][1]}/priority",
            data=json.dumps([{'kind': 'action', 'bytes': encoded}]).encode(),
            headers={**state['headers'], 'Content-Type': 'application/octet-stream'}, method='POST')
        with urllib.request.urlopen(request, timeout=2) as response:
            assert response.status == 200 and json.loads(response.read()) == [True]
        assert priority.get_nowait() == raw and ordinary.empty()
        assert action.action_type == name
        if name == 'b':
            assert action.pressed is True and action.source_time_ns == action.edge_source_ns
        assert not native_stop.is_set() and not state['stop'].is_set() and state['ready'].is_set()
        state['frames'].put(Frame(2))
        status, body, tag = state['fetch']({'If-None-Match': first_tag, 'X-Teleop-Frame-Wait-Ms': '40'})
        assert status == 200 and body == Frame(2).packet() and tag != first_tag
        assert state['attempts'] == [] and state['errors'] == []
    report = state['report'].value
    assert report['failure'] is None and report['served'] == 2
    assert report['control']['counts']['priority_actions'] == 1
    assert report['control']['counts']['priority_offer_losses'] == 0
    assert [(r['reference']['frame_id'], r['original_ns']) for r in
            state['journals']['deliveries'].rows] == [(1, '1'), (2, '2')]
