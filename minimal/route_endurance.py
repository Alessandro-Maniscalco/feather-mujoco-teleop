"""Prepare G3/G4 commands and audit source-bound cold receipts. Never launches services."""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import shutil

RESERVE_BYTES = 8 * 1024**3
SESSION_ALLOWANCE_BYTES = 176 * 1024**2
COLD_CHECKS = (
    "starts_disabled", "arms_camera_down", "fresh_passive_nominal_only",
    "continuous_measured_rest", "zero_force_authority_command_derivatives",
    "original_freshness", "rgb_ready", "source_unchanged", "owned_cleanup",
    "complete_originals", "no_unexplained_faults",
)


def need(value, reason):
    if not value:
        raise ValueError(reason)


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def reference(path):
    p = Path(path).absolute()
    need(p.is_file() and not any(x.is_symlink() for x in (p, *p.parents)), "regular pinned file")
    return {"path": str(p), "sha256": digest(p)}


def verify(ref):
    need(set(ref) == {"path", "sha256"}, "exact reference fields")
    need(reference(ref["path"]) == ref, "changed pinned file")
    return Path(ref["path"])


def load(ref):
    return json.loads(verify(ref).read_text())


def verify_inputs(binding):
    """Root supplies its complete current source/build/dependency/config inventory."""
    need(binding.get("schema") == "minimal-route-inputs-v1", "input inventory schema")
    need(binding.get("complete_source_build_dependencies") is True, "incomplete source/build/dependency inventory")
    need(bool(binding.get("files")), "empty inventory")
    for path, sha in binding["files"].items():
        verify({"path": path, "sha256": sha})
    need(all(isinstance(binding["identity"].get(k), str) and binding["identity"][k] for k in ("source", "build", "dependencies", "configuration", "model", "calibration", "tool")), "complete artifact identity")
    for executable in binding.get("executables", []):
        verify(executable["real_file"])
        need(str(Path(executable["invoke_path"]).resolve()) == executable["real_file"]["path"], "changed interpreter invocation")


def prepare(binding_ref, *, python, minimal, candidate, trials, proxy_ref, proxy_auditor_ref,
            seconds=1800, repetitions=3):
    binding = load(binding_ref)
    verify_inputs(binding)
    need(type(seconds) is int and 10 <= seconds <= 1800, "finite endurance 10..1800 seconds")
    need(type(repetitions) is int and 1 <= repetitions <= 30, "declared bounded repetitions")
    minimal, candidate, trials = map(lambda p: Path(p).absolute(), (minimal, candidate, trials))
    need(not trials.exists(), "fresh campaign output required")
    tools = [Path(python).absolute(), minimal / "preview.py", minimal / "run.py", minimal / "configuration.json"]
    for p in tools[1:]:
        need(binding["files"].get(str(p)) == digest(p), "launch file missing from source inventory")
    need(any(e["invoke_path"] == str(tools[0]) and e["real_file"] == reference(tools[0].resolve()) for e in binding.get("executables", [])), "exact interpreter invocation and real executable pin")
    verify(proxy_ref); verify(proxy_auditor_ref)
    # Reuse the reviewed byte-preserving bounded proxy. Its old sequence runner is
    # coupled to archived G1 and must not launch the current minimal owner.
    spec = importlib.util.spec_from_file_location("declared_route_proxy", proxy_ref["path"])
    proxy = importlib.util.module_from_spec(spec); spec.loader.exec_module(proxy)
    cases = []
    for rtt in (0, 40, 80, 120):
        config = proxy.validate(proxy.profile(rtt))
        cases.append(dict(case_id=f"g3-local-stream-{rtt:03d}ms", configuration=config,
                          route_kind="local-modeled-application-stream", original_bytes=True,
                          status="Incomplete", adapter_required=True,
                          required=["prove browser HTTP/control/WebSocket/media streams traverse this proxy",
                                    "measure bidirectional original chunk clocks, uncertain source/capture clocks and exact input witnesses",
                                    "run current affected motion/freshness/Stop/numerical/media readers",
                                    "retain complete wire/events/unknown-delivery and owned cleanup"]))
    cold = []
    for i in range(1, 31):
        out = trials / f"cold-{i:02d}"
        cold.append(dict(case_id=f"g4-cold-{i:02d}", output=str(out),
                         argv=[str(tools[0]), "-B", str(tools[1]), "--candidate", str(candidate),
                               "--attended", "--seconds", "10", "--output", str(out / "runtime")],
                         readiness_max_ns=20_000_000_000, required_checks=list(COLD_CHECKS)))
    repeat = [dict(case_id=f"g4-motion-repeat-{i:02d}",
                   argv=[str(tools[0]), "-B", str(tools[2]), "--candidate", str(candidate),
                         "--seconds", "16", "--include-turn", "--output", str(trials / f"repeat-{i:02d}")],
                   scope="Synthetic simultaneous MuJoCo repetition; no RGB/Quest/G1 substitution",
                   required="Current exact motion/Stop/freshness/numerical readers and complete owned cleanup")
              for i in range(1, repetitions + 1)]
    endurance = dict(case_id="g4-endurance", seconds=seconds,
                     argv=[str(tools[0]), "-B", str(tools[1]), "--candidate", str(candidate),
                           "--attended", "--seconds", str(seconds), "--output", str(trials / "endurance/runtime")],
                     starts_disabled=True, stimulus=None, status="Incomplete",
                     required="Declare source/workload, bounded input/presentation driver, expected windows, reader set and storage estimate before running; idle data qualifies only declared idle endurance")
    return dict(schema="minimal-route-endurance-plan-v1", inputs=binding_ref, identity=binding["identity"],
                helper=reference(__file__), proxy=proxy_ref, proxy_auditor=proxy_auditor_ref,
                route_cases=cases, cold_starts=cold, repetitions=repeat, endurance=endurance,
                serialize=True, stop_on_failure=True, source_check_before_after_each_case=True,
                disk_reserve_bytes=RESERVE_BYTES, planned_per_attended_session_bytes=SESSION_ALLOWANCE_BYTES,
                storage="176 MiB is a planned cap, not measured adequacy or a filesystem quota; budget retained originals for ALL cases and recheck free space before each launch",
                prerequisites=["root-coordinated exclusive computation for formal actuals", "current exact source/build/dependency inventory", "current G1 prerequisites reviewed separately", "unique finite parent/session/clock epoch and fresh output for every cold start", "startup/disable/down/rest/nominal witnesses from original records; preview exit alone is insufficient"],
                authority="Plan only; no launch or motion authority; original 200/250/500 ms freshness, numerical limits and Stop remain unchanged",
                admission=False, g3="Incomplete", g4="Incomplete",
                limits="Local SOCKS stream delay is not packet loss/jitter/bandwidth/WAN/TCP emulation, San Francisco RTT, optical delay or actual remote cloud qualification")


def existing_storage_path(path):
    """Resolve a future output path to its nearest existing directory without creating it."""
    current = Path(path).resolve()
    while not current.exists():
        current = current.parent
    need(current.is_dir(), "storage preflight path resolves to a directory")
    return current


def storage_preflight(path, retained_additional_bytes):
    need(type(retained_additional_bytes) is int and retained_additional_bytes >= 0, "declared storage estimate")
    free = shutil.disk_usage(existing_storage_path(path)).free
    need(free >= RESERVE_BYTES + retained_additional_bytes + 16 * 1024**2, "8 GiB reserve plus declared retained evidence and safety")
    return dict(free_bytes=free, reserve_bytes=RESERVE_BYTES, retained_additional_bytes=retained_additional_bytes)


def audit_cold(plan_ref, receipt_refs):
    plan = load(plan_ref); need(plan["schema"] == "minimal-route-endurance-plan-v1", "plan schema")
    inputs = load(plan["inputs"])
    verify_inputs(inputs); verify(plan["helper"])
    need(len(receipt_refs) == 30 and len(plan["cold_starts"]) == 30, "30 fresh cold starts required")
    sessions, clocks, processes, outputs = set(), set(), set(), set()
    previous_end = None
    runner_boot = None
    evidence = []
    for expected, receipt_ref in zip(plan["cold_starts"], receipt_refs):
        row = load(receipt_ref)
        need(row["case_id"] == expected["case_id"] and row["output"] == expected["output"], "ordered exact case/output")
        need(row["identity_before"] == row["identity_after"] == plan["identity"], "source/build/config/dependency identity drift")
        need(type(row["started_ns"]) is int and type(row["finished_ns"]) is int and row["started_ns"] < row["finished_ns"], "original runner time bracket")
        if previous_end is not None:
            need(row["started_ns"] >= previous_end, "serialized runs after prior owned cleanup")
        previous_end = row["finished_ns"]
        need(row["clock_domain"] == "host-monotonic" and bool(row["host_boot_id"]), "local runner clock domain only")
        need(type(row["readiness_ns"]) is int and 0 <= row["readiness_ns"] <= expected["readiness_max_ns"], "20 second original readiness bound")
        if runner_boot is None:
            runner_boot = row["host_boot_id"]
        need(row["host_boot_id"] == runner_boot, "incomparable runner boot clocks")
        process = row["process"]
        need(type(process["pid"]) is int and process["pid"] > 1 and type(process["start_ticks"]) is int and process["start_ticks"] > 0, "original process identity")
        fresh = (row["session_id"], row["source_clock_epoch"], (row["host_boot_id"], process["pid"], process["start_ticks"]), row["output"])
        for value, seen in zip(fresh, (sessions, clocks, processes, outputs)):
            need(bool(value) and value not in seen, "reused cold process/session/epoch/output")
            seen.add(value)
        need(row["returncode"] == 0 and row["evidence_incomplete"] is False, "execution or incomplete originals")
        reports = row["checks"]
        need(set(reports) == set(COLD_CHECKS), "all cold independent assertions required")
        for key in COLD_CHECKS:
            report_ref = reports[key]
            report = load(report_ref)
            reader = report["reader"]; verify(reader)
            need(inputs["files"].get(reader["path"]) == reader["sha256"], "reader absent from exact source inventory")
            need(report["check"] == key and report["case_id"] == row["case_id"] and report["identity"] == plan["identity"] and report["passed"] is True, "failed/mismatched cold original reader")
            need(bool(report["originals"]), "reader lacks original evidence")
            for original in report["originals"]:
                verify(original)
            evidence.append(report_ref)
    return dict(schema="minimal-cold-audit-v1", plan=plan_ref, count=30, complete=True,
                evidence=evidence, eligible_for_root_cold_review=True, admission=False,
                g4="Incomplete: separately declared repetition/endurance still require actual originals",
                scope="Verifies pinned root-selected reader receipts; does not replace independent original assertions or authorize teleop")


def write_new(path, value):
    with Path(path).open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False); stream.write("\n")



def moving_retention():
    """Exact prospective180s diagnostic budget; never a two-hour G4 substitute."""
    return dict(schema='minimal-moving-retention-v1',moving_seconds=180,session_seconds=240,
        originals_quota_bytes=256*1024**2,journals_quota_bytes=128*1024**2,
        browser_uncompressed_limit_bytes=256*1024**2,browser_retained_allowance_bytes=257*1024**2,
        metadata_allowance_bytes=16*1024**2,reserve_bytes=8*1024**3,safety_bytes=16*1024**2,
        final_g4_admission=False)


def load_moving_retention(path,sha256,*,session_seconds):
    ref=dict(path=str(Path(path).absolute()),sha256=sha256);value=load(ref)
    need(type(session_seconds)is int and session_seconds==240,'exact finite240s moving declaration')
    expected=moving_retention();need(value==expected and all(type(value[k])is type(v)for k,v in expected.items()),'exact prospective moving retention declaration')
    return value


def moving_storage_bytes(value):
    need(value==moving_retention(),'exact moving storage budget')
    return sum(value[k]for k in ('originals_quota_bytes','journals_quota_bytes','browser_retained_allowance_bytes','metadata_allowance_bytes'))


def attended_diagnostic_retention(seconds=240):
    """Finite attended-only diagnostic caps; no qualification admission."""
    need(type(seconds) is int and seconds in (240,900), "declared attended diagnostic duration")
    scale=1 if seconds==240 else 4
    return dict(schema="minimal-attended-diagnostic-retention-v1",session_seconds=seconds,
        originals_quota_bytes=scale*256*1024**2,journals_quota_bytes=scale*128*1024**2,
        browser_retained_allowance_bytes=scale*32*1024**2,metadata_allowance_bytes=16*1024**2,
        reserve_bytes=RESERVE_BYTES,safety_bytes=16*1024**2,
        final_g1_admission=False,final_g2_admission=False)


def load_attended_diagnostic_retention(path,sha256,*,attended,seconds,record_qualification):
    need(type(attended)is bool and attended is True and type(seconds)is int and seconds in (240,900)
         and type(record_qualification)is bool and record_qualification is False,
         "exact attended-only declared diagnostic use")
    value=load(dict(path=str(Path(path).absolute()),sha256=sha256))
    expected=attended_diagnostic_retention(seconds)
    need(value==expected and all(type(value[k]) is type(v) for k,v in expected.items()),
         "exact attended diagnostic retention declaration")
    return value


def attended_diagnostic_storage_bytes(value):
    need(value==attended_diagnostic_retention(value.get("session_seconds")),"exact attended diagnostic storage budget")
    return sum(value[k] for k in ("originals_quota_bytes","journals_quota_bytes",
        "browser_retained_allowance_bytes","metadata_allowance_bytes"))

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    p = sub.add_parser("prepare")
    for name in ("inputs", "python", "minimal", "candidate", "trials", "proxy", "proxy-auditor", "output"):
        p.add_argument("--" + name, required=True)
    p.add_argument("--seconds", type=int, default=1800); p.add_argument("--repetitions", type=int, default=3)
    a = sub.add_parser("audit-cold"); a.add_argument("--plan", required=True); a.add_argument("--receipts", required=True); a.add_argument("--output", required=True)
    args = parser.parse_args()
    if args.mode == "prepare":
        result = prepare(reference(args.inputs), python=args.python, minimal=args.minimal, candidate=args.candidate,
                         trials=args.trials, proxy_ref=reference(args.proxy), proxy_auditor_ref=reference(args.proxy_auditor),
                         seconds=args.seconds, repetitions=args.repetitions)
    else:
        result = audit_cold(reference(args.plan), json.loads(Path(args.receipts).read_text()))
    write_new(args.output, result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


G4_MOTION_SECONDS=7200
G4_SESSION_SECONDS=7350

def g4_retention():
    """Prospective full-original G4 caps; the8GiB reserve is additional."""
    return dict(schema='minimal-g4-retention-v2',motion_seconds=G4_MOTION_SECONDS,
        session_seconds=G4_SESSION_SECONDS,originals_quota_bytes=6*1024**3,
        journals_quota_bytes=5*1024**3//4,browser_uncompressed_limit_bytes=12*1024**3,
        browser_retained_allowance_bytes=5*1024**3//4,metadata_allowance_bytes=16*1024**2,
        reserve_bytes=RESERVE_BYTES,safety_bytes=16*1024**2,
        originals_compression='xz',journals_compression='xz',browser_gzip_level=6,format='original-TV2R-XZ-zlib0-TV2J-XZ-zlib0-gzip6-browser-v4',complete_originals_required=True,
        final_g4_admission=False)


def load_g4_retention(path,sha256,*,session_seconds):
    ref=dict(path=str(Path(path).absolute()),sha256=sha256);value=load(ref)
    need(type(session_seconds)is int and session_seconds==G4_SESSION_SECONDS,
         'exact_prospective_7350s_g4_owner_session_required')
    expected=(g4_diagnostic_retention() if value.get("diagnostic_seconds")==90 else (g4_rolling_retention() if value.get("retention_mode")=="rolling60" else g4_retention()))
    need(value==expected and all(type(value[k])is type(v)for k,v in expected.items()),
         'exact_prospective_g4_retention_declaration')
    return value


def g4_storage_bytes(value):
    need(value in (g4_retention(),g4_rolling_retention(),g4_diagnostic_retention()),'exact_g4_storage_budget')
    return sum(value[k]for k in ('originals_quota_bytes','journals_quota_bytes',
        'browser_retained_allowance_bytes','metadata_allowance_bytes'))




def g4_rolling_retention():
    value=g4_retention()
    value.update(schema='minimal-g4-rolling-retention-v1',retention_mode='rolling60',
        originals_quota_bytes=384*1024**2,journals_quota_bytes=64*1024**2,
        browser_retained_allowance_bytes=64*1024**2,metadata_allowance_bytes=64*1024**2,
        complete_originals_required=False,raw_retention_seconds=60,raw_ring_bytes=512*1024**2,
        closed_chunk_seconds=2,segment_bytes=8*1024**2,owner_ring_capacity=1536,journal_ring_capacity=512,originals_compression='raw',
        format='independently-validated-rolling-TV2R-TV2J-gzip-v1')
    return value


def g4_diagnostic_retention():
    value=g4_retention()
    value.update(schema='minimal-g4-diagnostic-retention-v1',diagnostic_seconds=90,
        originals_quota_bytes=384*1024**2,journals_quota_bytes=64*1024**2,
        browser_retained_allowance_bytes=64*1024**2,metadata_allowance_bytes=64*1024**2)
    return value
