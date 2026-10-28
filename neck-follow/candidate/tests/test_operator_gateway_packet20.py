"""Current packet20 envelope, exact FIFO publication and explicit native backpressure."""
import base64
import importlib.util
import json
from pathlib import Path
from queue import Queue
import threading

import pytest
from teleop_v2.loopback import ActionSender
from teleop_v2.operator_link import OperatorEndpoint

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('gateway_packet20_under_test', ROOT / 'tools/operator_gateway.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
CAPTURED = json.loads((ROOT / 'operator/camera/test/fixtures/control-http-cw-queue-v1.json').read_text())
ACTIONS = [packet for request in ('572', '573') for packet in CAPTURED[request]['packets'] if packet['kind'] == 'action'][:20]
FIXTURES = json.loads((ROOT / 'operator/camera/test/control-wire-fixtures.json').read_text())
STOP = dict(kind='action', bytes=next(row['bytes_b64'] for row in FIXTURES if row['name'] == 'stop'))


def start_gateway():
    normal, urgent = Queue(maxsize=32), Queue(maxsize=8)
    sender = ActionSender(normal, urgent, threading.Event(), threading.Event())
    endpoint = OperatorEndpoint(Queue(), Queue(), Queue(), sender, lambda raw: True, Queue())
    gateway = module.OperatorGateway(dict(bootstrap={'clock_epoch': 'fixture'}, endpoint=endpoint))
    stop = threading.Event()
    threads = tuple(threading.Thread(target=gateway._publish, args=(stop, priority)) for priority in (False, True))
    for thread in threads:
        thread.start()
    return gateway, normal, urgent, stop, threads


def close_gateway(gateway, stop, threads):
    stop.set()
    gateway.retire()
    for thread in threads:
        thread.join(2)
        assert not thread.is_alive()


def test_packet20_keeps_exact_fifo_bytes_receipts_and_request_queue_bounds():
    gateway, normal, urgent, stop, threads = start_gateway()
    try:
        assert len(ACTIONS) == 20
        assert gateway.outgoing.maxsize == 16 and gateway.priority.maxsize == 8
        assert gateway.send(ACTIONS) == [True] * 20
        assert [normal.get_nowait() for _ in range(20)] == [base64.b64decode(packet['bytes']) for packet in ACTIONS]
        assert gateway.counts['offer_losses'] == 0 and gateway.counts['actions'] == 20
        assert gateway.outgoing.maxsize == 16 and gateway.priority.maxsize == 8
    finally:
        close_gateway(gateway, stop, threads)


def test_packet21_and_two_priority_actions_refuse_without_publication():
    gateway, normal, urgent, stop, threads = start_gateway()
    try:
        for packets, priority in ((ACTIONS + [ACTIONS[-1]], False), ([STOP] * 2, True)):
            with pytest.raises(ValueError):
                gateway.send(packets, priority=priority)
        assert normal.empty() and urgent.empty()
    finally:
        close_gateway(gateway, stop, threads)


def test_native32_backpressure_is_explicit_and_priority_stop_remains_independent():
    gateway, normal, urgent, stop, threads = start_gateway()
    try:
        for _ in range(13):
            normal.put_nowait(b'earlier-owned-input')
        assert gateway.send(ACTIONS) == [True] * 19 + [False]
        assert gateway.counts['offer_losses'] == 1 and normal.qsize() == 32
        assert [normal.get_nowait() for _ in range(13)] == [b'earlier-owned-input'] * 13
        assert [normal.get_nowait() for _ in range(19)] == [base64.b64decode(packet['bytes']) for packet in ACTIONS[:19]]
        assert gateway.send([STOP], priority=True) == [True]
        assert urgent.get_nowait() == base64.b64decode(STOP['bytes'])
        assert gateway.counts['priority_offer_losses'] == 0
    finally:
        close_gateway(gateway, stop, threads)
