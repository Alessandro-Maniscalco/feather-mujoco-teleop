"""Offline positive/corruption controls. No process, socket, plant or GPU starts."""
from pathlib import Path
import copy
import json
import tempfile
import unittest
import route_endurance as r


class RouteEnduranceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.identity = dict.fromkeys(("source", "build", "dependencies", "configuration", "model", "calibration", "tool"), "fixture")
        self.original = self.root / "original.jsonl"
        self.original.write_text("original source timestamp retained\n")
        self.inputs = self.save("inputs.json", dict(schema="minimal-route-inputs-v1", complete_source_build_dependencies=True,
                           identity=self.identity, files={str(self.original): r.digest(self.original), str(Path(r.__file__).absolute()): r.digest(r.__file__)}))
        self.plan = dict(schema="minimal-route-endurance-plan-v1", inputs=self.inputs, helper=r.reference(r.__file__), identity=self.identity,
                         cold_starts=[dict(case_id=f"cold-{i}", output=str(self.root/f"cold-{i}"), readiness_max_ns=20_000_000_000) for i in range(30)])
        self.plan_ref = self.save("plan.json", self.plan)
        self.rows = []
        self.refs = []
        for i, expected in enumerate(self.plan["cold_starts"]):
            reports = {}
            for check in r.COLD_CHECKS:
                reports[check] = self.save(f"reader-{i}-{check}.json", dict(check=check, case_id=expected["case_id"], identity=self.identity,
                                            passed=True, reader=r.reference(r.__file__), originals=[r.reference(self.original)]))
            row = dict(**{k: expected[k] for k in ("case_id", "output")}, identity_before=self.identity, identity_after=self.identity,
                       started_ns=i*100+1, finished_ns=i*100+90, clock_domain="host-monotonic", host_boot_id="fixture-boot",
                       readiness_ns=19_000_000_000, process=dict(pid=1000+i, start_ticks=100+i), session_id=f"s-{i}",
                       source_clock_epoch=f"clock-{i}", returncode=0, evidence_incomplete=False, checks=reports)
            self.rows.append(row); self.refs.append(self.save(f"run-{i}.json", row))

    def save(self, name, value):
        p = self.root / name; p.write_text(json.dumps(value)); return r.reference(p)

    def replace(self, index, **fields):
        self.rows[index].update(fields); self.refs[index] = self.save(f"run-{index}.json", self.rows[index])

    def test_complete_thirty_cold_receipts_leave_endurance_incomplete(self):
        result = r.audit_cold(self.plan_ref, self.refs)
        self.assertTrue(result["complete"])
        self.assertFalse(result["admission"])
        self.assertTrue(result["g4"].startswith("Incomplete"))

    def test_missing_run_is_not_thirty(self):
        with self.assertRaisesRegex(ValueError, "30 fresh"):
            r.audit_cold(self.plan_ref, self.refs[:-1])

    def test_process_session_epoch_reuse_rejected(self):
        for field in ("process", "session_id", "source_clock_epoch"):
            with self.subTest(field=field):
                original = copy.deepcopy(self.rows[1][field]); self.replace(1, **{field:self.rows[0][field]})
                with self.assertRaisesRegex(ValueError, "reused cold"):
                    r.audit_cold(self.plan_ref, self.refs)
                self.replace(1, **{field:original})

    def test_source_drift_rejected(self):
        changed = dict(self.identity, source="changed"); self.replace(1, identity_after=changed)
        with self.assertRaisesRegex(ValueError, "identity drift"):
            r.audit_cold(self.plan_ref, self.refs)

    def test_clock_and_readiness_and_serialization_rejected(self):
        for fields in (dict(clock_domain="remote-unsynchronized"), dict(host_boot_id="different-boot"), dict(readiness_ns=20_000_000_001), dict(started_ns=2)):
            with self.subTest(fields=fields):
                before = copy.deepcopy(self.rows[1]); self.replace(1, **fields)
                with self.assertRaises(ValueError):r.audit_cold(self.plan_ref, self.refs)
                self.rows[1]=before; self.refs[1]=self.save("run-1.json",before)

    def test_incomplete_or_failed_reader_rejected(self):
        self.replace(1, evidence_incomplete=True)
        with self.assertRaisesRegex(ValueError, "incomplete originals"):
            r.audit_cold(self.plan_ref, self.refs)
        self.replace(1, evidence_incomplete=False)
        ref=self.rows[1]["checks"][r.COLD_CHECKS[0]]; report=json.loads(Path(ref["path"]).read_text()); report["passed"]=False
        self.rows[1]["checks"][r.COLD_CHECKS[0]]=self.save(Path(ref["path"]).name,report);self.replace(1)
        with self.assertRaisesRegex(ValueError, "failed/mismatched"):
            r.audit_cold(self.plan_ref,self.refs)

    def test_original_corruption_rejected(self):
        self.original.write_text("modified original")
        with self.assertRaisesRegex(ValueError, "changed pinned"):
            r.audit_cold(self.plan_ref,self.refs)

    def test_archive_symlink_reference_rejected(self):
        p=self.root/"alias";p.symlink_to(self.original)
        with self.assertRaisesRegex(ValueError,"regular pinned"):
            r.reference(p)

class PreparationTests(unittest.TestCase):
    def test_reviewed_proxy_profiles_and_fresh_finite_commands(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); minimal=root/"minimal";minimal.mkdir()
            for name in ("preview.py","run.py","configuration.json"):(minimal/name).write_text("offline fixture\n")
            executable=root/"python-invoke";executable.write_text("fixture never executed\n")
            binding=dict(schema="minimal-route-inputs-v1",complete_source_build_dependencies=True,
                         identity=dict.fromkeys(("source","build","dependencies","configuration","model","calibration","tool"),"fixture"),
                         files={str(p):r.digest(p)for p in minimal.iterdir()},
                         executables=[dict(invoke_path=str(executable),real_file=r.reference(executable))])
            inputs=root/"inputs.json";inputs.write_text(json.dumps(binding))
            reviewed=Path("/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/orchestration/20261021-wave2/cloud-flow-root-review-v1")
            result=r.prepare(r.reference(inputs),python=executable,minimal=minimal,candidate=root/"candidate",trials=root/"fresh",
                             proxy_ref=r.reference(reviewed/"bounded_link_proxy_v1.py"),proxy_auditor_ref=r.reference(reviewed/"latency_runner_v1.py"))
            self.assertEqual([c["configuration"]["added_rtt_ms"]for c in result["route_cases"]],[0,40,80,120])
            self.assertEqual(len({c["output"]for c in result["cold_starts"]}),30)
            self.assertEqual(result["endurance"]["seconds"],1800)
            self.assertIsNone(result["endurance"]["stimulus"])
            self.assertFalse(result["admission"])
            (minimal/"preview.py").write_text("changed source")
            with self.assertRaisesRegex(ValueError,"changed pinned"):
                r.prepare(r.reference(inputs),python=executable,minimal=minimal,candidate=root/"candidate",trials=root/"fresh",
                          proxy_ref=r.reference(reviewed/"bounded_link_proxy_v1.py"),proxy_auditor_ref=r.reference(reviewed/"latency_runner_v1.py"))


if __name__ == "__main__":
    unittest.main()
