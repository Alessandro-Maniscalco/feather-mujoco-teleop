"""Owned-source shutdown ordering; local receiver uses native channel bounds.

The receiver emulates only the authenticated native callback's strict parse
and bounded IPC admission. This is not a WebRTC or actuator qualification.
"""
from dataclasses import dataclass
import os
from pathlib import Path
import queue
import signal
import sys
from threading import Event, Thread, Timer
import time
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from scripted_actions import ActionBootstrap
from source_process import ProcessActions, ProcessOperator
from teleop_v2.actions import parse_action
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.domain import GenerationStamp


@dataclass(frozen=True)
class Sender:
    channel: object

    def __call__(self, raw):
        try:
            self.channel.put_nowait(raw)
            return True
        except queue.Full:
            return False


class Receiver:
    def __init__(self, incoming):
        self.incoming = incoming
        self.received = AtomicPipeQueue(32)  # Exact native ordinary action bound.
        self.stop = Event()
        self.parsed = self.rejected = 0
        self.thread = Thread(target=self.run)
        self.thread.start()

    def run(self):
        while not self.stop.is_set():
            try:
                parsed = parse_action(self.incoming.get_nowait())
            except queue.Empty:
                self.stop.wait(.001)
                continue
            assert parsed.action.participant_id == "operator"
            event = {"kind": "action", "participant_id": "operator", "data": parsed.raw,
                     "parsed_action": parsed, "received_ns": time.monotonic_ns(), "priority_stop": False}
            try:
                self.received.put_nowait(event)
            except queue.Full:
                self.rejected += 1
            self.parsed += 1

    def drain(self):
        for _ in range(32):
            try:
                self.received.get_nowait()
            except queue.Empty:
                break

    def close(self):
        self.stop.set()
        self.thread.join(1)
        self.received.cancel_join_thread()
        self.received.close()
        assert not self.thread.is_alive()


def run_shutdown(*, stop_both_first):
    """Delay the first join while the independent action source is healthy."""
    source_wire, operator_wire = AtomicPipeQueue(128), AtomicPipeQueue(128)
    receiver = Receiver(source_wire)
    stamp = GenerationStamp("session", 0, 0, "config", "model", 0, 0)
    bootstrap = ActionBootstrap("sim", "operator", "simulator", "local-monotonic", stamp, (0, 0))
    actions = ProcessActions(bootstrap, Sender(source_wire))
    operator = ProcessOperator(sender=Sender(operator_wire))
    resume = None
    try:
        deadline = time.monotonic() + 3
        while actions.snapshot.sent < 14 or receiver.parsed < 14:
            receiver.drain()
            if time.monotonic() >= deadline:
                raise AssertionError("source startup deadline")
            time.sleep(.002)
        receiver.drain()
        os.kill(operator.process.pid, signal.SIGSTOP)
        # The first source is owned, and is resumed for a graceful exit. The
        # second source must cease sampling before this deliberately slow join.
        resume = Timer(.15, os.kill, (operator.process.pid, signal.SIGCONT))
        resume.start()
        requested = time.monotonic_ns()
        if stop_both_first:
            assert operator.request_close()
            assert actions.request_close()
            # Requests are idempotent and never join or read a child channel.
            assert not operator.request_close()
            assert not actions.request_close()
            assert not actions.set_state("tracking", "left", True)
            with pytest.raises(RuntimeError, match="closing"):
                operator.configure({}, None)
        request_ns = time.monotonic_ns() - requested
        rejected_before = receiver.rejected
        operator_receipt = operator.close()
        action_receipt = actions.close()
        time.sleep(.02)  # Allow the receiver to consume finite in-flight bytes.
        return {"request_ns": request_ns,
                "action_receive_capacity": receiver.rejected - rejected_before,
                "parsed": receiver.parsed, "operator": operator_receipt,
                "actions": action_receipt}
    finally:
        if resume is not None:
            resume.join(1)
        if not operator.closed:
            os.kill(operator.process.pid, signal.SIGCONT)
            operator.close()
        if not actions.closed:
            actions.close()
        receiver.close()
        for channel in (source_wire, operator_wire):
            channel.cancel_join_thread()
            channel.close()


def test_both_sources_are_stopped_before_waiting_for_either_exit():
    result = run_shutdown(stop_both_first=True)
    assert result["request_ns"] < 100_000_000
    assert result["action_receive_capacity"] == 0
    for receipt in (result["operator"], result["actions"]):
        assert receipt["source_exit_code"] == 0
        assert not receipt["source_forced"] and not receipt["alive"]


def test_old_sequential_close_reproduces_post_window_capacity_loss():
    result = run_shutdown(stop_both_first=False)
    assert result["action_receive_capacity"] > 0
    assert result["operator"]["source_exit_code"] == result["actions"]["source_exit_code"] == 0


def test_thread_cores_and_native_bridge_expose_signal_without_join():
    from scripted_actions import ScriptedActions
    from scripted_operator import ScriptedOperator
    from action_route import NativeActions

    stamp = GenerationStamp("session", 0, 0, "config", "model", 0, 0)
    bootstrap = ActionBootstrap("sim", "operator", "simulator", "local-monotonic", stamp, (0, 0))
    client = ScriptedActions(bootstrap, lambda raw: True, autostart=False)
    # A join during request_close would fail immediately; no worker is needed
    # to establish this nonblocking API property for the thread adapter.
    def forbidden_join(*args):
        raise AssertionError("request_close joined a source")
    thread = SimpleNamespace(join=forbidden_join)
    client.thread = thread
    operator = ScriptedOperator.__new__(ScriptedOperator)
    operator.stopped, operator.thread = Event(), thread
    bridge = NativeActions.__new__(NativeActions)
    bridge.client = client
    operator.request_close()
    bridge.request_close()
    assert operator.stopped.is_set() and client.stopped.is_set()
    assert not client.set_state("focus", "global", True)
    client.thread = None
    assert not client.close()["alive"]
