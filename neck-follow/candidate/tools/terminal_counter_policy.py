"""Approved terminal evidence for deliberate owned native-transport death only.

No timestamps or raw nominal predicates are changed. A dead producer cannot
emit post-window telemetry; this separate proof retains its last sample.
"""
import signal

from handoff_accounting import POLICY as HANDOFF_POLICY
from runtime_oracles import delivery_counters_oracle


POLICY = {
    "id": "owned-native-death-terminal-counters-v1",
    "approval_sha256": "4c5447a086ad8dd7cbfae84dcf2cdabcdbea740baabedd31e8a619a0af6bd589",
}
HANDOFF_CHECKS = (
    "latest_handoff_endpoint_evidence_complete", "latest_handoff_nonvacuous",
    "latest_handoff_owned_sources_closed", "latest_handoff_raw_counters_match_journals",
)


def terminal_counter_oracle(result, configuration):
    fault = result.get("fault_qualification", {}).get("evidence", {})
    receipt = fault.get("receipt", {})
    transport = result.get("native_route", {}).get("transport") or {}
    render = result.get("native_route", {}).get("render") or {}
    delivery = result.get("delivery_counters", {})
    before, after = delivery.get("before", {}), delivery.get("after", {})
    final = after.get("transport", {})
    stamps = [receipt.get(key) for key in (
        "signal_before_ns", "signal_after_ns", "death_observed_ns", "death_poll20_return_ns")]
    times_valid = all(type(stamp) is int and stamp >= 0 for stamp in stamps)
    if times_valid:
        sent, returned, observed, polled = stamps
        times_valid = sent <= returned <= observed == polled and observed-sent <= 20_000_000
    sample, end = final.get("sample_ns"), delivery.get("nominal_end_ns")
    source, taken = after.get("source_sample_ns"), after.get("taken_ns")
    sample_valid = (times_valid and type(sample) is int and sample >= 0
                    and 0 <= stamps[0]-sample <= 200_000_000)
    live_valid = (times_valid and all(type(x) is int for x in (end, source, taken))
                  and stamps[2] <= end < source <= taken)
    pid = receipt.get("pid")
    coherent, _ = delivery_counters_oracle(before, after, end if type(end) is int else 0)
    raw = result.get("checks", {})
    checks = {
        "terminal_counter_policy_declared": configuration == POLICY,
        "terminal_counter_exact_transport_death": (
            fault.get("schedule", {}).get("kind") == receipt.get("kind") == "transport-death"
            and receipt.get("phase") == "complete"
            and receipt.get("death_observed_within_20ms") is True
            and receipt.get("death_pidfd_poll_invalid") is False and times_valid
            and type(pid) is int and pid > 0
            and pid == transport.get("native_pid") == fault.get("cleanup", {}).get("target_pid")
            and type(transport.get("native_exit_code")) is int
            and transport["native_exit_code"] == -signal.SIGKILL
            and transport.get("native_forced") is False),
        "terminal_counter_other_children_clean": (
            transport.get("server_exit_code") == 0 and transport.get("server_forced") is False
            and transport.get("owned_ports_closed") is True
            and render.get("exit_code") == 0 and render.get("forced") is False
            and render.get("alive") is False
            and bool(result.get("cleanup"))
            and all(row.get("exit_code") == 0 and row.get("forced") is False
                    for row in result["cleanup"].values())),
        "terminal_counter_native_sample_bounded_at_signal": bool(sample_valid),
        "terminal_counter_native_sample_unchanged_at_reap": (
            bool(final) and final == transport.get("counters_snapshot")),
        "terminal_counter_live_source_still_fresh": bool(live_valid),
        "terminal_counter_monotonic_counters": coherent["nominal_delivery_counters_coherent"] is True,
        "terminal_counter_complete_identity_time_journals": (
            result.get("latest_handoff_accounting", {}).get("policy") == HANDOFF_POLICY
            and all(raw.get(name) is True for name in HANDOFF_CHECKS)),
    }
    return checks, {
        "policy": POLICY,
        "native_sample_ns": sample,
        "native_sample_age_at_signal_ns": stamps[0]-sample if sample_valid else None,
        "source_sample_ns": source,
        "nominal_end_ns": end,
        "raw_endpoint_freshness": raw.get("delivery_counter_endpoints_fresh"),
        "scope": "Last unchanged bounded pre-death sample plus final identity journals and reaped owned PID; not post-death telemetry. All other fault checks remain mandatory.",
    }
