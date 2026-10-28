"""The diagnostic optimization preserves the durable wire bytes and bounds."""
from collections import deque
from queue import Full
from types import SimpleNamespace
import json

import pytest

from teleop_v2.diagnostics import TraceSink, sanitized
from teleop_v2.evidence import canonical


class Publication:
    def __init__(self, full=False):
        self.value = None
        self.full = full

    def put_nowait(self, value):
        if self.full:
            raise Full
        self.value = value


def memory_sink(*, serial=0, full=False):
    sink = TraceSink.__new__(TraceSink)
    sink.normal = Publication(full)
    sink.health = SimpleNamespace(value=1)
    sink._closed = False
    sink.pre = deque(maxlen=32)
    sink.event_serial = serial
    sink.accepted_events = sink.drops = 0
    return sink


@pytest.mark.parametrize("serial", (0, 9, 99, 999, 100_000))
def test_encoded_envelope_remains_canonical_and_independent_of_mutations(serial):
    event = {"z": [1.5, -0.0, True, False, None], "nested": {"quote": 'a"b\\c\n',
             "text": "Ω 漢字", "password": "redact-this", "trace": "Bearer abcd.X_~-"}}
    expected = sanitized(event)
    sink = memory_sink(serial=serial)
    assert sink.record(event)
    event["z"].append(23)
    event["nested"]["password"] = 'synthetic-test-mutated-password'
    assert sink.normal.value == canonical({"type": "event", "event": expected, "serial": serial+1})
    assert json.loads(sink.normal.value)["event"] == expected
    assert sink.pre[0] == expected
    assert sink.accepted_events == 1 and sink.drops == 0
    assert b"redact-this" not in sink.normal.value and b"abcd.X_~-" not in sink.normal.value


def test_event_size_boundary_is_measured_before_envelope_overhead():
    empty_size = len(canonical({"value": ""}))
    sink = memory_sink()
    event = {"value": "x" * (4096-empty_size)}
    assert len(canonical(event)) == 4096
    assert sink.record(event)
    assert len(sink.normal.value) > 4096
    before = sink.normal.value
    assert not sink.record({"value": event["value"]+"x"})
    assert sink.normal.value == before
    assert sink.accepted_events == 1 and sink.event_serial == 1 and sink.drops == 1


@pytest.mark.parametrize("value", (float("nan"), float("inf"), float("-inf")))
def test_nonfinite_event_rejection_has_no_partial_publication(value):
    sink = memory_sink()
    assert not sink.record({"value": value})
    assert sink.normal.value is None and not sink.pre
    assert sink.drops == 1 and sink.event_serial == 0 and sink.accepted_events == 0


def test_full_publication_retains_exact_preguard_history_and_visible_drop():
    sink = memory_sink(serial=9, full=True)
    event = {"source_ns": 123, "secret": "hidden"}
    assert not sink.record(event)
    assert sink.normal.value is None
    assert sink.pre[0] == {"source_ns": 123, "secret": "[REDACTED]"}
    assert sink.drops == 1 and sink.event_serial == 10 and sink.accepted_events == 0
