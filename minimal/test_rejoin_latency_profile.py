"""Browser rejoin keeps the explicitly selected input profile for base/torso leases."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'neck-follow/candidate/tools'))
import fault_probes
from browser_document import BrowserRejoin
from rejoin_recovery import MinimalRejoinRecovery
from teleop_v2.body_inputs import BodyControls
from teleop_v2.domain import SourceTime


@pytest.mark.parametrize('profile', ['wan-mujoco-v2', 'local-v1'])
def test_rejoined_body_gate_retains_selected_input_lifetime(monkeypatch, profile):
    selected = fault_probes.configuration
    monkeypatch.setattr(fault_probes, 'configuration', lambda candidate: selected(candidate, latency_profile_name=profile))
    with fault_probes.enabled_probe() as p:
        r = p.rt; s = r.supervisor
        assert r.latency_profile.name == profile and r.body_inputs.latency_profile.name == profile
        now = time.monotonic_ns()
        gate = MinimalRejoinRecovery(r, BrowserRejoin(s.session_epoch, 123, now, 'a' * 32, 'b' * 32,
            now - 600_000_000, now - 100_000_000))
        r.retire_dispatcher(r.actions)
        for _ in range(50):
            p.cycle(health=False)
            if gate.advance_rest(time.monotonic_ns()): break
        else: pytest.fail('measured_rest_not_reached')
        assert gate.begin_fresh_session(time.monotonic_ns())
        assert r.body_inputs.latency_profile is r.latency_profile
        # A 300 ms-old original stick sample: inside wan-mujoco-v2 500 ms, outside local-v1 200 ms.
        now = time.monotonic_ns(); old = now - 300_000_000
        controls = BodyControls((0., 0.), (0., 0.), False, False)
        admitted = r.body_inputs.update(controls, SourceTime(s.source_clock_epoch, old, old, now + 1_000_000_000), 1, now,
            context=r._body_context(), base_ready=False, torso_ready=False)
        assert admitted is (profile == 'wan-mujoco-v2')
