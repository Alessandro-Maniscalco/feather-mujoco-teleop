"""Fault-only terminal proof boundaries; raw nominal freshness never changes."""
from copy import deepcopy
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from fault_completion import complete_fault_result
from handoff_accounting import POLICY as HANDOFF_POLICY
from runtime_oracles import delivery_counters_oracle
from terminal_counter_policy import HANDOFF_CHECKS, POLICY, terminal_counter_oracle


def fixture():
    final = {"sample_ns": 900_000_000, "parent_ack_offer_rejected": 0, "rejections": {},
             "native": {name: 0 for name in ("intent_handoff_dropped", "intent_handoff_replaced",
                                             "decoded_handoff_dropped", "decoded_handoff_replaced")}}
    snapshot = {"source_sample_ns": 1_400_000_001, "taken_ns": 1_400_000_002,
        "source": {name: 0 for name in ("send_offer_rejected", "local_command_rejected", "pending_expired")},
        "owner": {"input_offer_drops": 0, "ack_offer_drops": 0},
        "parent_source": {"command_offer_rejected": 0, "ack_offer_rejected": 0}, "transport": final}
    before = deepcopy(snapshot)
    before["source_sample_ns"] = 500_000_000
    before["transport"]["sample_ns"] = 500_000_000
    receipt = {"kind": "transport-death", "phase": "complete", "pid": 71,
        "signal_before_ns": 1_000_000_000, "signal_after_ns": 1_000_000_001,
        "death_observed_ns": 1_020_000_000, "death_poll20_return_ns": 1_020_000_000,
        "death_observed_within_20ms": True, "death_pidfd_poll_invalid": False}
    raw, delivery = delivery_counters_oracle(before, snapshot, 1_400_000_000)
    raw.update({name: True for name in HANDOFF_CHECKS})
    raw.update(healthy_throughout=False, no_nominal_guard_faults=False, native_clean_shutdown=False,
               diagnostics_complete=True, no_nominal_owner_cycle_overruns=True)
    return {"verdict": "Fail", "checks": raw, "delivery_counters": delivery,
        "latest_handoff_accounting": {"policy": HANDOFF_POLICY},
        "cleanup": {side: {"exit_code": 0, "forced": False} for side in ("left", "right")},
        "stats": {"guard_faults": 1}, "startup_stats": {"guard_faults": 0},
        "native_route": {"transport": {"native_pid": 71, "native_exit_code": -9, "native_forced": False,
            "server_exit_code": 0, "server_forced": False, "owned_ports_closed": True,
            "counters_snapshot": deepcopy(final)}, "render": {"exit_code": 0, "forced": False, "alive": False}},
        "fault_qualification": {"checks": {"nonvacuous": True}, "evidence": {
            "schedule": {"kind": "transport-death"}, "receipt": receipt, "cleanup": {"target_pid": 71},
            "health_fault": {"at_ns": 37}}}}


def test_exact_terminal_proof_and_unchanged_raw_nominal_check():
    result = fixture()
    original = deepcopy(result)
    checks, evidence = terminal_counter_oracle(result, POLICY)
    assert all(checks.values()) and result == original
    assert evidence["native_sample_age_at_signal_ns"] == 100_000_000
    assert evidence["raw_endpoint_freshness"] is False


@pytest.mark.parametrize("path,value", [
    ("fault_qualification.evidence.schedule.kind", "transport-stall"),
    ("fault_qualification.evidence.receipt.kind", "worker-death"),
    ("fault_qualification.evidence.receipt.phase", "error"),
    ("fault_qualification.evidence.receipt.pid", True),
    ("fault_qualification.evidence.receipt.pid", 72),
    ("fault_qualification.evidence.cleanup.target_pid", 72),
    ("fault_qualification.evidence.receipt.death_observed_within_20ms", False),
    ("fault_qualification.evidence.receipt.death_pidfd_poll_invalid", True),
    ("fault_qualification.evidence.receipt.signal_before_ns", True),
    ("fault_qualification.evidence.receipt.signal_after_ns", 1_020_000_001),
    ("fault_qualification.evidence.receipt.death_observed_ns", 1_020_000_001),
    ("fault_qualification.evidence.receipt.death_poll20_return_ns", 1_020_000_001),
    ("native_route.transport.native_pid", 72),
    ("native_route.transport.native_exit_code", 0),
    ("native_route.transport.native_forced", True),
    ("native_route.transport.server_exit_code", -9),
    ("native_route.transport.server_forced", True),
    ("native_route.transport.owned_ports_closed", False),
    ("native_route.render.exit_code", -9),
    ("native_route.render.forced", True),
    ("native_route.render.alive", True),
    ("cleanup.left.forced", True),
    ("cleanup.right.exit_code", -9),
    ("cleanup", {}),
    ("native_route.transport.counters_snapshot.sample_ns", 900_000_001),
    ("native_route.transport.counters_snapshot.native.intent_handoff_dropped", 1),
    ("delivery_counters.after.transport.sample_ns", True),
    ("delivery_counters.after.source_sample_ns", 1_400_000_000),
    ("delivery_counters.after.taken_ns", 1_400_000_000),
    ("delivery_counters.nominal_end_ns", 1_000_000_000),
    ("delivery_counters.after.owner.ack_offer_drops", -1),
    ("delivery_counters.before.transport.native.intent_handoff_dropped", 1),
    ("latest_handoff_accounting.policy", {}),
] + [("checks."+name, False) for name in HANDOFF_CHECKS])
def test_incomplete_contradictory_or_unrelated_terminal_proof_fails(path, value):
    result = fixture()
    target = result
    parts = path.split(".")
    for key in parts[:-1]: target = target[key]
    target[parts[-1]] = value
    assert not all(terminal_counter_oracle(result, POLICY)[0].values())


@pytest.mark.parametrize("age,valid", [(0, True), (200_000_000, True), (200_000_001, False), (-1, False)])
def test_original_sample_age_boundary_without_retimestamping(age, valid):
    result = fixture()
    for sample in (result["delivery_counters"]["after"]["transport"], result["native_route"]["transport"]["counters_snapshot"]):
        sample["sample_ns"] = 1_000_000_000-age
    assert all(terminal_counter_oracle(result, POLICY)[0].values()) is valid


@pytest.mark.parametrize("declaration", [None, {}, {**POLICY, "approval_sha256": "0"*64}])
def test_missing_or_changed_approval_fails(declaration):
    assert not terminal_counter_oracle(fixture(), declaration)[0]["terminal_counter_policy_declared"]


def test_fault_completion_only_replaces_freshness_and_keeps_other_failures(tmp_path):
    (tmp_path/"diagnostics").mkdir()
    (tmp_path/"diagnostics/events.jsonl").write_text(json.dumps({"kind": "guard", "reason": "external_health",
        "cause": "native_route:transport", "now_ns": 37})+"\n")
    result = fixture()
    raw = deepcopy(result["checks"])
    complete_fault_result(result, tmp_path, None, {"terminal_counter_policy": POLICY})
    assert result["fault_qualification"]["verdict"] == "Pass"
    assert result["checks"] == raw and result["verdict"] == "Fail"
    result["checks"]["no_nominal_owner_cycle_overruns"] = False
    complete_fault_result(result, tmp_path, None, {"terminal_counter_policy": POLICY})
    assert result["fault_qualification"]["verdict"] == "Fail"
    assert not result["fault_qualification"]["checks"]["no_nominal_owner_cycle_overruns"]
