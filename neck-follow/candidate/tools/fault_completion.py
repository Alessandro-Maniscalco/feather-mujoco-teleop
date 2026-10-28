"""Declared fault completion accounting; ordinary raw checks stay unchanged.

A death may interrupt exactly one journalled computation. Publication races,
unrecorded submitted jobs and partial progress writes fail this separate gate.
"""
import json
from pathlib import Path
import signal

from teleop_v2.worker_archive import ArchiveReconciliation, read_archive
from fault_policy import worker_death_receipt_valid
from terminal_counter_policy import terminal_counter_oracle


TRANSPORT_OUTAGE_CHECKS = {
    "healthy_throughout", "no_nominal_guard_faults", "no_operator_offer_loss",
    "action_offers_complete", "no_nominal_offer_or_capacity_loss",
    "no_nominal_native_rejection_or_handoff_loss", "nominal_actions_client_acknowledged",
}


def account_death_archive(directory, receipt, archive, events, channel):
    checks = {}
    evidence = {"unmatched":[], "scope":"Exact local journal metadata and final bounded progress; no pickle deserialization"}
    checks["death_archive_durable_without_drop"] = bool(archive.get("enabled") is True
        and archive.get("exit_code") == 0 and not archive.get("forced")
        and archive.get("writer_health") == 1 and not archive.get("failure")
        and archive.get("offer_drops") == 0 and archive.get("retention_drops") == 0
        and archive.get("offered") == archive.get("processed") == archive.get("retained"))
    accepted_receipt=archive.get("accepted_jobs",{})
    checks["death_accepted_archive_durable_without_drop"] = bool(
        checks["death_archive_durable_without_drop"] and not archive.get("summary_failure")
        and accepted_receipt.get("offer_drops") == 0 and accepted_receipt.get("retention_drops") == 0
        and type(accepted_receipt.get("offered")) is int
        and accepted_receipt.get("offered") == accepted_receipt.get("processed") == accepted_receipt.get("retained"))
    before, death = receipt.get("signal_before_ns"), receipt.get("death_observed_ns")
    checks["death_observed_in_exact_signal_interval"] = bool(type(before) is int
        and type(death) is int and before <= receipt.get("signal_after_ns",-1) <= death)
    witness = receipt.get("progress_after_death") or receipt.get("progress_before_signal")
    checks["death_progress_atomic_and_complete"] = receipt.get("progress_complete") is True and type(witness) is dict
    evidence["progress"] = witness
    try:
        maximum=archive.get("max_jobs")
        if type(maximum) is not int or maximum<1:raise ValueError("bounded_archive_identity_count_required")
        ledger=ArchiveReconciliation(maximum)
        accepted={}
        for metadata,raw in read_archive(directory,stream="accepted"):
            if metadata.get("kind")!="accepted_job" or metadata["identity"] in accepted:
                raise ValueError("invalid_accepted_identity")
            accepted[metadata["identity"]]=metadata
            ledger.add(metadata)
        checks["death_accepted_record_count_matches_durable_receipt"] = len(accepted)==accepted_receipt.get("retained")
        pairs = {}; count = 0
        for metadata, raw in read_archive(directory):
            count += 1
            if metadata.get("kind") not in ("job","result"):raise ValueError("invalid_worker_kind")
            ledger.add(metadata)
            identity, kind, serial = metadata["identity"],metadata["kind"],metadata["serial"]
            row = pairs.setdefault(identity,{"serial":serial})
            if row["serial"] != serial or kind in row:raise ValueError("duplicate_or_changed_archive_identity")
            row[kind] = metadata
        checks["death_archive_record_count_matches_durable_receipt"] = count == archive.get("retained")
        submitted = {e["identity"] for e in events if e.get("kind") == "plan_submitted" and e.get("channel") == channel}
        checks["death_every_submitted_job_journalled"] = bool(submitted) and submitted == set(accepted)
        reconciliation=ledger.summary()
        evidence["reconciliation"]=reconciliation
        checks["death_exact_accepted_received_reconciliation"] = bool(not reconciliation["errors"]
            and reconciliation == archive.get("reconciliation")
            and reconciliation["received_without_accepted"] == 0 and reconciliation["results_without_receive"] == 0)
        checks["death_every_accepted_job_disposition_known"] = reconciliation["accepted_without_receive"] == 0
        checks["death_exact_input_overwrite_accounting"] = bool(archive.get("overwrite_accounting_matches") is True
            and type(archive.get("input_overwrites")) is int
            and archive["input_overwrites"] == reconciliation["overwrite_total"])
        checks["death_every_result_has_original_job"] = all("job" in row for row in pairs.values())
        unmatched = [(identity,row) for identity,row in pairs.items() if "job" in row and "result" not in row]
        evidence["unmatched"] = [{"identity":identity,**row} for identity,row in unmatched]
        checks["death_at_most_one_unmatched_job"] = len(unmatched) <= 1 and archive.get("pending_jobs") == len(unmatched)
        received = {e["identity"] for e in events if e.get("kind") == "plan_result_received" and e.get("channel") == channel}
        checks["death_no_observed_result_missing_archive"] = all("result" in pairs.get(identity,{}) for identity in received)
        checks["death_no_result_after_observed_exit"] = checks["death_observed_in_exact_signal_interval"] and all(
            row["result"]["publication_finished_ns"] <= death for row in pairs.values() if "result" in row)
        exact = checks["death_progress_atomic_and_complete"] and checks["death_observed_in_exact_signal_interval"] and bool(pairs)
        if exact:
            exact = type(witness.get("at_ns")) is int and witness["at_ns"] <= death
            latest = max(pairs, key=lambda key:pairs[key]["serial"])
            exact &= witness.get("identity") == latest and witness.get("serial") == pairs[latest]["serial"]
            if len(unmatched) == 1:
                identity,row = unmatched[0]
                started = witness.get("started_ns")
                exact &= (identity == latest and witness.get("stage") in ("compute_started","compute_finished")
                    and witness.get("job_archived") is True and witness.get("published") is None
                    and type(started) is int and row["job"]["decoded_ns"] <= started <= before)
            elif not unmatched:
                exact &= witness.get("stage") == "result_archive_completed" and witness.get("result_archived") is True
            else:exact = False
        checks["death_boundary_explains_exact_last_started_job"] = bool(exact)
    except (OSError,ValueError,KeyError,TypeError) as error:
        checks["death_archive_parse_and_boundary_complete"] = False
        evidence["error"] = type(error).__name__+":"+str(error)
    return checks,evidence


def complete_fault_result(result, trial_path, runtime, configuration=None):
    fault = result.get("fault_qualification")
    if fault is None:return
    evidence = fault["evidence"]; schedule = evidence["schedule"]; kind = schedule["kind"]
    receipt = evidence.get("receipt",{}); cleanup = result["cleanup"]
    raw = result["checks"]
    excluded = set()
    checks = dict(fault["checks"])
    completion = {"scope":"Declared fault response and evidence only; ordinary nominal checks and overall verdict remain visible",
        "normal_check_exclusions":[],"raw_trial_failures":[name for name,value in raw.items() if not value]}
    path = Path(trial_path)/"diagnostics/events.jsonl"
    events = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    if kind == "worker-death":
        channel = schedule["channel"]; selected = cleanup.get(channel,{})
        checks["worker_physical_cleanup_within_100ms"] = worker_death_receipt_valid(receipt)
        excluded.update(("owned_planners_clean_shutdown","worker_job_evidence_complete"))
        checks["only_selected_owned_worker_was_killed"] = bool(receipt.get("phase") == "complete"
            and receipt.get("pid") == runtime.workers[channel].process.pid == evidence["cleanup"].get("target_pid")
            and selected.get("exit_code") == -signal.SIGKILL and not selected.get("forced")
            and all(value.get("exit_code") == 0 and not value.get("forced") for side,value in cleanup.items() if side != channel))
        checks["unaffected_worker_archives_complete"] = all(value.get("archive",{}).get("complete") is True for side,value in cleanup.items() if side != channel)
        archive_checks,archive_evidence = account_death_archive(Path(trial_path)/"worker-archive"/channel,
            receipt,selected.get("archive",{}),events,channel)
        checks.update(archive_checks);completion["death_archive"] = archive_evidence
    if kind.startswith("transport-"):
        excluded.update(TRANSPORT_OUTAGE_CHECKS)
        external = [e for e in events if e.get("kind") == "guard" and e.get("reason") == "external_health"]
        health = evidence.get("health_fault") or {}
        checks["only_declared_transport_health_guard_added"] = bool(
            result["stats"]["guard_faults"] == result["startup_stats"]["guard_faults"]+1
            and len(external) == 1 and external[0].get("cause") == "native_route:transport"
            and external[0].get("now_ns") == health.get("at_ns"))
        if kind == "transport-death":
            excluded.add("native_clean_shutdown")
            native = result.get("native_route",{}); transport = native.get("transport") or {}; render = native.get("render") or {}
            checks["only_declared_native_child_was_killed"] = bool(receipt.get("phase") == "complete"
                and transport.get("native_pid") == receipt.get("pid") == evidence["cleanup"].get("target_pid")
                and transport.get("native_exit_code") == -signal.SIGKILL and not transport.get("native_forced")
                and transport.get("server_exit_code") == 0 and transport.get("server_forced") is False
                and transport.get("owned_ports_closed") is True
                and render.get("exit_code") == 0 and not render.get("forced") and not render.get("alive"))
            terminal_checks, terminal_evidence = terminal_counter_oracle(result,
                (configuration or {}).get("terminal_counter_policy"))
            checks.update(terminal_checks)
            completion["terminal_counters"] = terminal_evidence
            # Only the fault completion substitutes the approved proof. Raw
            # nominal evidence and overall trial failure remain untouched.
            excluded.add("delivery_counter_endpoints_fresh")
    checks.update({name:value for name,value in raw.items() if name not in excluded})
    completion["normal_check_exclusions"] = sorted(excluded)
    fault.update(checks=checks,completion=completion,verdict="Pass" if all(checks.values()) else "Fail")
