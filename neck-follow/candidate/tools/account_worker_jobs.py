"""Offline accounting of trusted, sealed candidate worker journals.

The explicit trust flag is required because local worker archives use pickle.
Never use this on external data. Verify the complete trial manifest first.
"""
from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import pickle
import statistics

from teleop_v2.worker_archive import read_archive


def account(trial):
    integrity = json.loads((trial / "integrity.json").read_text())
    for name, expected in integrity["files"].items():
        path = trial / name
        if not path.resolve().is_relative_to(trial.resolve()):
            raise ValueError("invalid integrity path")
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError("trial integrity mismatch: " + name)
    events = [json.loads(line) for line in (trial / "diagnostics/events.jsonl").read_text().splitlines()]
    indexed = {}
    for kind in ("plan_submitted", "plan_result_received", "plan_reject"):
        rows = [e for e in events if e["kind"] == kind]
        indexed[kind] = {e["identity"]: e for e in rows}
        if len(indexed[kind]) != len(rows):
            raise ValueError("duplicate event identity")
    commits = {(e["channel"], e["sequence"], e["input_source_ns"]): e for e in events if e["kind"] == "commit"}
    rows = []
    for channel in ("left", "right"):
        pairs = {}
        for metadata, raw in read_archive(trial / "worker-archive" / channel):
            pair = pairs.setdefault(metadata["identity"], {})
            if metadata["kind"] in pair:
                raise ValueError("duplicate archive identity")
            pair[metadata["kind"]] = (metadata, pickle.loads(raw))
        for identity, pair in pairs.items():
            jm, job = pair["job"]
            rm, result = pair["result"]
            submitted = indexed["plan_submitted"][identity]
            received = indexed["plan_result_received"].get(identity)
            rejected = indexed["plan_reject"].get(identity)
            committed = (channel, submitted["sequence"], submitted["input_source_ns"]) in commits
            if committed == (rejected is not None):
                raise ValueError("job must have exactly one owner disposition")
            if result.identity != identity or job.identity != identity:
                raise ValueError("archive identity mismatch")
            timing = submitted["submission_timing"]
            row = {"identity": identity, "channel": channel, "sequence": submitted["sequence"],
                "source_ns": submitted["input_source_ns"], "deadline_ns": job.deadline_ns,
                "outcome": "commit" if committed else rejected.get("domain_reason", rejected["reason"]),
                "error": result.error, "owner_result_observed": received is not None,
                "result_disposition": None if received is None else received["disposition"],
                "compute_finished_before_deadline": result.finished_ns < job.deadline_ns,
                "publication_finished_before_deadline": rm["publication_finished_ns"] < job.deadline_ns,
                "compute_cpu_ns": rm["compute_thread_cpu_ns"],
                "compute_wall_ns": result.finished_ns - result.started_ns,
                "owner_submission_preparation_cpu_ns": timing["preparation_thread_cpu_ns"],
                "owner_publication_cpu_ns": timing["publication_thread_cpu_ns"],
                "publish_return_to_received_ns": rm["received_ns"] - timing["publication_returned_ns"],
                "received_to_started_ns": result.started_ns - rm["received_ns"],
                "snapshot_cpu_ns": rm["snapshot_thread_cpu_ns"],
                "publication_cpu_ns": rm["publication_thread_cpu_ns"],
                "deadline_minus_publication_ns": job.deadline_ns - rm["publication_finished_ns"],
                "publication_to_owner_poll_ns": None if received is None else received["polled_ns"] - rm["publication_finished_ns"],
                "stages": rm["stages"]}
            if rejected:
                row["reject"] = rejected
            rows.append(row)
    if {r["identity"] for r in rows} != set(indexed["plan_submitted"]):
        raise ValueError("archive/submission coverage mismatch")
    rows.sort(key=lambda r: int(r["identity"].split(":")[1]))

    def distribution(values):
        values = sorted(v for v in values if v is not None)
        return {"n": len(values), "p50_ns": statistics.median(values),
                "p99_ns": values[int(.99 * (len(values)-1))], "max_ns": max(values)} if values else {"n": 0}

    missed = [r for r in rows if r["outcome"] == "missed_activation"]
    summary = {"jobs": len(rows), "outcomes": dict(Counter(r["outcome"] for r in rows)),
        "owner_unobserved_results": [r["identity"] for r in rows if not r["owner_result_observed"]],
        "missed_activation_compute_late": sum(not r["compute_finished_before_deadline"] for r in missed),
        "missed_activation_compute_ontime_publication_late": sum(r["compute_finished_before_deadline"] and not r["publication_finished_before_deadline"] for r in missed),
        "missed_activation_publication_ontime": sum(r["publication_finished_before_deadline"] for r in missed),
        "all_compute_late": sum(not r["compute_finished_before_deadline"] for r in rows),
        "all_publication_late": sum(not r["publication_finished_before_deadline"] for r in rows),
        "timings": {key: distribution(r[key] for r in rows) for key in (
            "compute_cpu_ns", "compute_wall_ns", "owner_submission_preparation_cpu_ns", "publish_return_to_received_ns",
            "received_to_started_ns", "snapshot_cpu_ns", "publication_cpu_ns", "publication_to_owner_poll_ns")},
        "stage_cpu": {name: distribution(r["stages"][name]["thread_cpu_ns"] for r in rows if name in r["stages"])
                      for name in sorted({n for r in rows for n in r["stages"]})},
        "limitations": ["Unobserved result identities are exact; absence alone does not identify an output-slot overwrite cause.",
            "Publication-return-to-received includes worker scheduling, polling and outer decoding, not pure IPC.",
            "Historical timing and owner disposition are preserved; no deadline is changed for this accounting."]}
    return {"summary": summary, "jobs": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trusted-local-trial", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.trusted_local_trial.resolve()):
        raise ValueError("output must not change the sealed trial")
    result = account(args.trusted_local_trial)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
    print(json.dumps(result["summary"], indent=2))


if __name__ == "__main__":
    main()
