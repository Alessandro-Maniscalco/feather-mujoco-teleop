#!/usr/bin/env python3
"""Finite N0–N4 application schedules and production parser/domain regressions.

Uses a fake monotonic clock. Does not claim a native/physical WAN or actuator
trial; native integration can use the exact same ApplicationImpairment object.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))


def main(output):
    from teleop_v2.impairment import ApplicationImpairment, Envelope
    from teleop_v2.transport import WireIntent, decode_intent, encode_intent
    output.mkdir(parents=True, exist_ok=False)
    sources = [Path(__file__), *(ROOT/"src/teleop_v2").glob("*.py"),
               *(ROOT/"tests").glob("test_impairment*.py"), ROOT/"tests/test_domain.py", ROOT/"tests/test_transport.py"]
    manifest = {"scope": "fake-clock application injection, not native WAN/actuator qualification", "sources": {}}
    for source in sources:
        relative = source.relative_to(ROOT)
        saved = output/"source"/relative
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, saved)
        manifest["sources"][str(relative)] = hashlib.sha256(saved.read_bytes()).hexdigest()
    (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    results = {}
    start, period = 1_000_000_000, round(1e9/60)
    for profile in ("N0", "N1", "N2", "N3", "N4"):
        schedule = ApplicationImpairment(profile, seed=516, start_ns=start)
        originals, delivered, prior, reorder = {}, [], {}, 0
        def drain(now):
            nonlocal reorder
            for row in schedule.drain(now):
                value = decode_intent(row.envelope.payload)
                key = (value.channel, value.sequence)
                assert row.envelope.payload == originals[key]
                assert value.source_time_ns == row.envelope.mapped_source_ns
                if value.sequence < prior.get(value.channel, -1):
                    reorder += 1
                prior[value.channel] = value.sequence
                delivered.append({"channel": value.channel, "sequence": value.sequence,
                    "original_source_ns": value.source_time_ns, "offered_ns": row.offered_ns,
                    "scheduled_due_ns": row.due_ns, "application_delivery_ns": now,
                    "duplicate": row.duplicate, "payload_sha256": hashlib.sha256(row.envelope.payload).hexdigest()})
        for sequence in range(3000):
            now = start+sequence*period
            for side in ("left", "right"):
                value = WireIntent("mujoco", "schedule-session", "operator", side, 1, 0, sequence,
                    now, "fake-shared-clock", "schedule-config", "schedule-model", 1, 1,
                    (0.,0.,0.), (0.,0.,0.,1.), "schedule-camera", sequence, "synthetic-profile", now, now+100_000_000)
                packet = encode_intent(value)
                originals[(side, sequence)] = packet
                schedule.offer(Envelope(packet,"intent",side,sequence,now), now)
            drain(now)
        drain(start+60_000_000_000)
        receipt = schedule.receipt()
        receipt.update(delivered_count=len(delivered), reorder_events=reorder,
                       immutable_original_payloads=True, source_sample_frequency_hz=1e9/period,
                       fake_clock_duration_s=50, native_transport_exercised=False,
                       domain_boundary_evidence="pytest.xml; N3 input/feedback/video and N4 old-session/held-grip")
        (output/(profile+"-timeline.json")).write_text(json.dumps(delivered, indent=2)+"\n")
        results[profile] = receipt
    process = subprocess.run([sys.executable, "-m", "pytest", "-q", "tests/test_impairment.py", "tests/test_impairment_domain.py",
                              "--junitxml="+str(output/"pytest.xml")], cwd=ROOT, capture_output=True, text=True)
    (output/"pytest.stdout").write_text(process.stdout)
    (output/"pytest.stderr").write_text(process.stderr)
    verdict = {"pass": process.returncode == 0 and all(row["pending"] == 0 for row in results.values()),
               "profiles": results, "scope": manifest["scope"], "pytest_exit_code": process.returncode}
    (output/"results.json").write_text(json.dumps(verdict, indent=2)+"\n")
    print(json.dumps({"pass": verdict["pass"], "evidence": str(output),
                      "profiles": {key: value["counts"] for key,value in results.items()}}))
    return 0 if verdict["pass"] else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    raise SystemExit(main(parser.parse_args().output.resolve()))
