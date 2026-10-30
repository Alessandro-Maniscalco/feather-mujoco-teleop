"""Focused integrity and boundary tests for the bounded G4 reader."""
from __future__ import annotations

from collections import OrderedDict, defaultdict, deque
from dataclasses import asdict, replace
from types import SimpleNamespace
from unittest.mock import patch
import base64
import copy
import numpy as np
import os
import gzip
import hashlib
import importlib.util
import json
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

TASK = Path(__file__).resolve().parents[1]
CANDIDATE = Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE", TASK / "candidate")).resolve()
sys.path[:0] = [str(TASK / "minimal"), str(CANDIDATE / "src"), str(CANDIDATE / "tools")]
spec = importlib.util.spec_from_file_location("read_g4_campaign", TASK / "minimal" / "read_g4_campaign.py")
reader = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = reader
spec.loader.exec_module(reader)


def historical_fixture(name):
    path = TASK / "minimal" / name
    try:
        raw = path.read_text()
    except FileNotFoundError:
        raise unittest.SkipTest(f"private historical fixture not supplied: {name}")
    return json.loads(raw)


class StreamOriginalTests(unittest.TestCase):
    def make_record(self, sequence, stream_id, raw, crc=None):
        from teleop_v2.stream_recording import RECORD
        compressed = zlib.compress(raw, 1)
        return RECORD.pack(b"TV2R", sequence, stream_id, len(raw), len(compressed),
            zlib.crc32(raw) if crc is None else crc) + compressed

    def test_original_segment_streams_and_hashes_valid_record(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "000000.tv2r"
            data = self.make_record(1, 1, b"original")
            path.write_bytes(data)
            hashes = {}
            rows = list(reader._read_records_hashed(directory, hashes))
            self.assertEqual(rows, [(1, 1, b"original")])
            self.assertEqual(hashes[str(path)], hashlib.sha256(data).hexdigest())

    def test_original_segment_rejects_crc_corruption(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "000000.tv2r"
            path.write_bytes(self.make_record(1, 1, b"original", crc=0))
            with self.assertRaisesRegex(ValueError, "record_integrity"):
                list(reader._read_records_hashed(directory, {}))

    def test_gzip_jsonl_rejects_trailing_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "rows.jsonl.gz"
            with path.open("wb") as raw:
                with gzip.GzipFile(fileobj=raw, mode="wb") as compressed:
                    compressed.write(b'{"row":1}\n')
                raw.write(b"trailing")
            with self.assertRaises(OSError):
                list(reader._read_gzip_jsonl_hashed(path, {}))


class HalfOpenWindowTests(unittest.TestCase):
    def test_source_window_edges_are_half_open(self):
        origin = 5_000
        self.assertEqual(reader._source_window(origin, origin), 0)
        self.assertEqual(reader._source_window(origin + reader.WINDOW_NS - 1, origin), 0)
        self.assertEqual(reader._source_window(origin + reader.WINDOW_NS, origin), 1)
        self.assertEqual(reader._source_window(origin + reader.DURATION_NS - 1, origin), 239)
        self.assertIsNone(reader._source_window(origin + reader.DURATION_NS, origin))

    def test_uncertain_boundary_point_is_not_credited_locally(self):
        origin = 7_000
        window = reader.WindowState(0, origin, None)
        row = {"original_ns": origin + 10,
            "wrists_relative": {"left": [1.0, 2.0, 3.0], "right": [4.0, 5.0, 6.0]}}
        window.add_point("left", origin + 10, origin + 10, row)
        window.add_point("left", origin + 20, origin + reader.WINDOW_NS, row)
        self.assertEqual(len(window.points["left"]), 1)


class CliFailClosedTests(unittest.TestCase):
    def test_missing_course_writes_nonpass_report(self):
        candidate = TASK / "candidate"
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "result.json"
            code = reader.main([directory, "--candidate", str(candidate),
                "--course", str(Path(directory) / "missing-course.json"),
                "--browser", directory, "--resources", directory + "/resources.jsonl.gz",
                "--output", str(output)])
            report = json.loads(output.read_text())
            self.assertEqual(code, 1)
            self.assertIs(report["admission"], False)
            self.assertIs(report["scoped_pass"], False)
            self.assertTrue(report["failed"])



def motion_reader():
    r = object.__new__(reader.CampaignReader)
    r.timing_limits = dict(work_ns=65_000_000, p99_ns=50_000_000, start_gap_ns=65_000_000)
    r.timing_scope = reader.LEGACY_WINDOW_P99
    r.origin_ns = 1_000_000_000_000
    r.demand_spans = [{s: 1.0 for s in ("left", "right")}] * 240
    r.windows = {}
    r.fit_history = deque(maxlen=32)
    r.owner_checks = {"owner_motion_clock_mapping_complete": True}
    r.global_eligible_ns = defaultdict(int); r.global_low_ns = defaultdict(int)
    r.global_low_run = defaultdict(int); r.global_low_run_max = defaultdict(int)
    r.motion_exclusions = {s: [] for s in ("left", "right")}
    r.motion_open_loss = {}; r.motion_grab_generation = {}
    r.motion_onsets = {s: [] for s in ("left", "right")}
    r.grab_onset_transition = {s: reader.transition_stats() for s in ("left", "right")}
    r.motion_pending = deque(); r.motion_interval_count = 0
    r.owner_state_history = defaultdict(lambda: deque(maxlen=512))
    r.demand = None
    return r


def measured(stamp, position=0.0):
    return dict(original_ns=stamp, base_world=np.r_[np.zeros(3), np.eye(3).ravel()],
        wrists_world=np.array([[position, 0, 0], [position, 0, 0]]),
        body_measured=np.zeros((4, 20)), qvel=np.zeros(29))


class ClutchPhaseTests(unittest.TestCase):
    def browser(self):
        parent = motion_reader()
        parent.course = {'periodic_source': {'arm_phase_policy': 'original_clutch_pause_resume_at_squeeze_v1'}}
        state = reader.BrowserState(parent, None); state.start_ns = parent.origin_ns
        return state

    def sample(self, state, seconds, phase, grip=True, tracked=True):
        source = state.start_ns + round(seconds * 1e9)
        sample = dict(arm_phase_ns=str(round(phase * 1e9)), controllers={side: dict(grip=grip, tracked=tracked)
            for side in ('left', 'right')})
        state.observe_arm_phase(sample, source)

    def test_phase_is_independently_derived_from_original_clutch_samples(self):
        b = self.browser()
        for args in ((0, 0), (1, 1), (2, 2, False), (3, 2, False), (4, 2), (5, 3),
                (6, 4, True, False), (8, 4, True, False), (9, 4), (10, 5)):
            self.sample(b, *args)
        self.assertEqual(b.arm_paused_ns, 5_000_000_000)
        self.assertEqual(b.arm_phase_history[-1], (b.start_ns + 10_000_000_000, 5_000_000_000))

    def test_forged_or_missing_phase_fails_instead_of_changing_demand(self):
        for declared in (None, '999999999', '1000000001'):
            b = self.browser()
            with self.assertRaisesRegex(ValueError, 'original_arm_phase'):
                b.observe_arm_phase(dict(arm_phase_ns=declared, controllers={s: dict(grip=True, tracked=True)
                    for s in ('left', 'right')}), b.start_ns + 1_000_000_000)

    def test_demand_follows_physical_phase_and_pause_cannot_hide_active_low_speed(self):
        b = self.browser(); curve = {s: (np.arange(10801) / 60, np.full(10801, .5),
            np.ones(10801, dtype=bool)) for s in ('left', 'right')}
        for args in ((0, 0), (1, 1), (2, 2, False), (3, 2, False), (4, 2), (5, 3)):
            self.sample(b, *args)
        demand, segments = b.motion_demand(curve, 'left', 4.1, 4.9)
        self.assertAlmostEqual(demand, .5)
        self.assertTrue(all(ready and speed >= .1 for _, _, speed, ready in segments))
        self.assertEqual(b.motion_demand(curve, 'left', 2.1, 2.9)[0], None)
        r = b.parent; r.browser = b; r.demand = curve
        r._credit_motion_interval(4.1, 4.9, 800_000_000, np.zeros(2),
            (b.start_ns + 4_100_000_000,) * 2, (b.start_ns + 4_900_000_000,) * 2, 0)
        self.assertEqual(r.global_low_ns['left'], 800_000_000)
        self.assertEqual(r.global_low_run_max['left'], 800_000_000)
        with self.assertRaisesRegex(ValueError, 'original_arm_phase_join_carry'):
            b.motion_demand(curve, 'left', 5.1, 5.2)
        self.assertEqual(b.motion_demand(curve, 'left', 7200, 7201), (None, []))


class OriginalDrawTests(unittest.TestCase):
    def browser(self):
        r = motion_reader(); b = reader.BrowserState(r, None)
        b.start_ns = b.ready_ns = r.origin_ns
        return b

    def test_exact_expired_original_non_display_has_no_identity_or_credit(self):
        fixture = historical_fixture('g4_non_display_fixture.json')
        self.assertEqual(fixture['first_non_display_began_after_expiry_ns'], 5_402_077)
        draw = fixture['draw']; self.assertIs(draw['displayed'], False); self.assertIsNone(draw['reference'])
        b = self.browser(); b._draw(draw)
        self.assertEqual(b.last_draw_ns, int(draw['finished_ns']))
        self.assertEqual(b.full_draw_count, 0); self.assertEqual(len(b.draw_ring), 0)
        self.assertEqual(len(b.parent.windows), 0)

    def test_explicit_non_display_may_omit_reference(self):
        b = self.browser(); b._draw(dict(finished_ns=1, displayed=False))
        self.assertEqual(b.last_draw_ns, 1); self.assertFalse(b.draw_ring)

    def test_missing_or_nonboolean_display_flag_is_not_a_non_display(self):
        for flag in (None, 0, 1, 'false', [], {}):
            with self.subTest(flag=flag):
                with self.assertRaisesRegex(ValueError, 'original_draw_displayed_boolean_required'):
                    self.browser()._draw(dict(finished_ns=1, displayed=flag))
        with self.assertRaisesRegex(ValueError, 'original_draw_displayed_boolean_required'):
            self.browser()._draw(dict(finished_ns=1))

    def test_actual_display_still_requires_exact_reference(self):
        for reference in (None, [], ['epoch', 1], {}, 'null', 'invalid-json'):
            with self.subTest(reference=reference):
                with self.assertRaises((ValueError, KeyError, TypeError)):
                    self.browser()._draw(dict(finished_ns=1, displayed=True, reference=reference))
        with self.assertRaises(KeyError):
            self.browser()._draw(dict(finished_ns=1, displayed=True))

    def test_non_display_preserves_original_gap_and_boundary_accounting(self):
        b = self.browser(); origin = b.start_ns; key = ('frame', 1, 'profile')
        b.capture_ring[key] = {}; b._draw(dict(finished_ns=origin + 10_000_000,
            displayed=True, reference=list(key)))
        b._draw(dict(finished_ns=origin + 200_000_000, displayed=False, reference=None))
        self.assertEqual(b.full_draw_count, 1); self.assertEqual(b.full_previous_draw_ns, origin + 10_000_000)
        other = ('frame', 2, 'profile'); b.capture_ring[other] = {}
        b._draw(dict(finished_ns=origin + 400_000_000, displayed=True, reference=list(other)))
        self.assertEqual(b.full_draw_count, 2); self.assertEqual(b.full_gap_max, 390_000_000)
        self.assertGreater(b.full_gap_max, 250_000_000)
        self.assertEqual(len(b.parent.window(0).draw_times), 2)

    def test_non_display_keeps_strict_time_validation(self):
        b = self.browser(); b._draw(dict(finished_ns=10, displayed=False))
        with self.assertRaisesRegex(ValueError, 'browser_draw_source_order'):
            b._draw(dict(finished_ns=9, displayed=False))
        for stamp in (None, True, 1.0, 'invalid', -1):
            with self.subTest(stamp=stamp):
                with self.assertRaises(ValueError):
                    self.browser()._draw(dict(finished_ns=stamp, displayed=False))

    def test_display_without_capture_still_fails_online_join(self):
        from rolling_g4 import OnlineCampaign
        b = self.browser(); b._draw(dict(finished_ns=b.start_ns + 1,
            displayed=True, reference=['frame', 1, 'profile']))
        self.assertIs(b.checks['browser_draw_capture_join'], False)
        online = object.__new__(OnlineCampaign); online.reader = SimpleNamespace(browser=b, owner_checks={})
        online.observer_counters = {}; online.monotone_owner = set(); online.monotone_browser = {'browser_draw_capture_join'}
        with self.assertRaisesRegex(ValueError, 'online_original_check_failed:browser_draw_capture_join'):
            online.check_negative()


class MotionJoinTests(unittest.TestCase):
    def test_diagnostic_terminal_hold_does_not_become_a_motion_dip(self):
        r = motion_reader(); r.diagnostic_seconds = 90
        a = r.origin_ns + 89_900_000_000
        self.interval(r, a, a + 40_000_000, speed=0)
        self.interval(r, r.origin_ns + 90_010_000_000, r.origin_ns + 90_050_000_000, speed=0)
        self.assertEqual(r.global_eligible_ns["left"], 40_000_000)
        self.assertEqual(r.global_low_run_max["left"], 40_000_000)
        formal = motion_reader()
        self.interval(formal, formal.origin_ns + 90_010_000_000, formal.origin_ns + 90_050_000_000, speed=0)
        self.assertEqual(formal.global_eligible_ns["left"], 40_000_000)
        self.assertEqual(formal.global_low_run_max["left"], 40_000_000)

    def test_diagnostic_postmotion_release_is_not_another_recovery(self):
        r = motion_reader(); r.diagnostic_seconds = 90
        action = lambda kind, source, aid, pressed=None: SimpleNamespace(action_type=kind,
            source_time_ns=source, channel="left", action_id=aid, pressed=pressed)
        r._observe_motion_action(action("begin_grab", r.origin_ns + 1, "initial"), {"grab_generations": [1, 0]})
        r._observe_motion_action(action("release", r.origin_ns + 90_010_000_000, "terminal", False), {})
        self.assertEqual(r.motion_exclusions["left"], [])

    def test_capture_flat_original_rotation_joins_and_corruption_fails(self):
        r = motion_reader(); row = measured(123)
        row["wrists_world"] = np.array([np.r_[np.zeros(3), np.eye(3).ravel()]] * 2)
        capture = dict(reference=["epoch", 1, "profile"], source=dict(original_ns=123),
            base_world=np.eye(4).ravel().tolist(),
            wrists_world=[[s, [0., 0., 0.], np.eye(3).ravel().tolist()] for s in ("left", "right")])
        self.assertTrue(r._verify_geometry(capture, row))
        capture["wrists_world"][0][2][0] = .9
        with self.assertRaisesRegex(ValueError, "capture_original_measured_geometry_mismatch"):
            r._verify_geometry(capture, row)

    def test_disabled_unavailable_collision_event_cannot_supply_clear_coverage(self):
        r = motion_reader(); r.collision_history = OrderedDict(); r.owner_counts = defaultdict(int)
        r._event_row(dict(kind="minimal_collision_sample", revision=None, sample_ns=None,
            result=dict(accepted=False, reason="collision_snapshot_invalid_or_stale")))
        self.assertEqual(len(r.collision_history), 0)
        for revision, sample, accepted in ((None, None, True), (None, 1, False)):
            with self.assertRaisesRegex(ValueError, "unbound_collision_sample_cannot_claim_clear"):
                r._event_row(dict(kind="minimal_collision_sample", revision=revision, sample_ns=sample,
                    result=dict(accepted=accepted)))

    def interval(self, r, start_ns, end_ns, *, speed=.2, uncertainty_ns=0):
        previous = measured(start_ns)
        current = measured(end_ns, speed * (end_ns - start_ns) / 1e9)
        with patch.object(reader, "_source_demand", return_value=(.2, [(0, 1, .2, True)])):
            r._motion_row(current, (end_ns - uncertainty_ns, end_ns + uncertainty_ns),
                previous, (start_ns - uncertainty_ns, start_ns + uncertainty_ns))
            r._flush_motion_intervals(2**63 - 1, final=True)

    def test_overlapping_source_bounds_keep_exact_owner_wall_interval_and_both_sides(self):
        r = motion_reader(); a = r.origin_ns + 1_000_000_000
        self.interval(r, a, a + 2_000_000, uncertainty_ns=5_000_000)
        self.assertTrue(r.owner_checks["owner_motion_clock_mapping_complete"])
        self.assertEqual(r.motion_interval_count, 1)
        for side in ("left", "right"):
            self.assertEqual(r.global_eligible_ns[side], 2_000_000)
            self.assertEqual(r.window(0).eligible_ns[side], 2_000_000)
            self.assertAlmostEqual(r.window(0).motion_intervals[side][0][1], .2)

    def test_uncertain_source_span_must_all_prove_demand(self):
        r = motion_reader(); a = r.origin_ns + 1_000_000_000
        with patch.object(reader, "_source_demand", return_value=(.2, [(0, 1, .2, True), (1, 2, 0, False)])):
            r._motion_row(measured(a + 40_000_000), (a + 35_000_000, a + 45_000_000),
                measured(a), (a - 5_000_000, a + 5_000_000))
            r._flush_motion_intervals(2**63 - 1, final=True)
        self.assertEqual(r.global_eligible_ns["left"], 0)
        self.assertTrue(r.owner_checks["owner_motion_clock_mapping_complete"])

    def test_low_speed_run_continues_across_window_edge_and_overlaps(self):
        r = motion_reader(); a = r.origin_ns + reader.WINDOW_NS - 70_000_000
        for i in range(3):
            self.interval(r, a + i * 40_000_000, a + (i + 1) * 40_000_000,
                speed=0, uncertainty_ns=25_000_000)
        for side in ("left", "right"):
            self.assertEqual(r.global_low_run_max[side], 120_000_000)
            self.assertEqual(r.global_eligible_ns[side], 120_000_000)
            self.assertGreater(r.window(0).ambiguous_intervals[side] + r.window(1).ambiguous_intervals[side], 0)

    def test_loss_excludes_only_original_affected_arm_until_fresh_grab(self):
        r = motion_reader(); a = r.origin_ns + 1_000_000_000
        action = lambda kind, source, aid, pressed=None: SimpleNamespace(action_type=kind,
            source_time_ns=source, channel="left", action_id=aid, pressed=pressed)
        r._observe_motion_action(action("tracking", a, "pre-initial-loss", False), {})
        self.assertEqual(r.motion_exclusions["left"], [])
        r._observe_motion_action(action("begin_grab", a, "initial"), {"grab_generations": [1, 0]})
        r._observe_motion_action(action("tracking", a + 10_000_000, "loss", False), {})
        r._observe_motion_action(action("release", a + 11_000_000, "release", False), {})
        self.interval(r, a + 20_000_000, a + 60_000_000, speed=0)
        self.assertEqual(r.global_eligible_ns["left"], 0)
        self.assertEqual(r.global_low_ns["right"], 40_000_000)
        r._observe_motion_action(action("begin_grab", a + 70_000_000, "fresh"), {"grab_generations": [3, 0]})
        self.interval(r, a + 80_000_000, a + 120_000_000, speed=0)
        self.assertEqual(r.global_low_ns["left"], 0)
        self.assertEqual(r.grab_onset_transition["left"]["low_speed_ns"], 40_000_000)
        self.assertEqual(r.motion_exclusions["left"], [dict(begin_ns=a + 10_000_000,
            end_ns=a + 70_000_000, loss_action_id="loss", grab_action_id="fresh")])
        with self.assertRaisesRegex(ValueError, "fresh_motion_grab_generation"):
            r._observe_motion_action(action("begin_grab", a + 130_000_000, "replay"), {"grab_generations": [3, 0]})

    def test_delayed_original_loss_is_joined_before_pending_motion_is_credited(self):
        r = motion_reader(); a = r.origin_ns + 1_000_000_000
        with patch.object(reader, "_source_demand", return_value=(.2, [(0, 1, .2, True)])):
            r._motion_row(measured(a + 40_000_000), (a + 40_000_000, a + 40_000_000),
                measured(a), (a, a))
            self.assertEqual(r.motion_interval_count, 0)
            r.motion_exclusions["left"].append(dict(begin_ns=a + 10_000_000,
                end_ns=a + 50_000_000, loss_action_id="raw-loss", grab_action_id="raw-grab"))
            r._flush_motion_intervals(a + 40_000_000 + reader.MOTION_JOIN_DELAY_NS)
        self.assertEqual(r.global_eligible_ns["left"], 0)
        self.assertEqual(r.global_eligible_ns["right"], 40_000_000)


class GrabOnsetTests(unittest.TestCase):
    interval = MotionJoinTests.interval
    def grab(self, r, side, source, generation, aid=None):
        action = SimpleNamespace(action_type="begin_grab", channel=side,
            source_time_ns=source, action_id=aid or side + str(generation))
        generations = [generation if side == "left" else 0,
            generation if side == "right" else 0]
        r._observe_motion_action(action, dict(grab_generations=generations))
        return action

    def test_exact_original_source_and_full_uncertain_boundary(self):
        r = motion_reader(); source = r.origin_ns + 1_000_000_000
        self.grab(r, "left", source, 7, "original-grab")
        end = source + reader.GRAB_ONSET_NS
        self.interval(r, end, end + 2_000_000, speed=0, uncertainty_ns=1)
        self.assertEqual(r.global_eligible_ns["left"], 0)
        self.assertEqual(r.global_eligible_ns["right"], 2_000_000)
        self.interval(r, end + 2_000_000, end + 4_000_000, speed=0)
        self.assertEqual(r.global_eligible_ns["left"], 2_000_000)
        self.assertEqual(r.motion_onsets["left"], [dict(action_id="original-grab",
            grab_generation=7, source_ns=source, onset_end_ns=end)])
        stats = r.grab_onset_transition["left"]
        self.assertEqual(stats["excluded_owner_wall_ns"], 2_000_000)
        self.assertEqual(stats["low_speed_ns"], 2_000_000)
        self.assertEqual(r.window(0).grab_onset_transition["left"]["excluded_owner_wall_ns"], 2_000_000)

    def test_exact_onset_end_is_steady_and_later_actions_never_restart_it(self):
        r = motion_reader(); source = r.origin_ns + 1_000_000_000
        self.grab(r, "left", source, 1)
        for kind in ("tracking", "grip", "pose", "heartbeat", "ack", "firstmotion"):
            r._observe_motion_action(SimpleNamespace(action_type=kind, channel="left",
                source_time_ns=source+340_000_000, action_id=kind, pressed=True),
                dict(grab_generations=[99, 0], received_ns=source+340_000_000))
        end = source + reader.GRAB_ONSET_NS
        self.interval(r, end, end + 40_000_000, speed=0)
        self.assertEqual(r.global_low_ns["left"], 40_000_000)
        self.assertEqual(len(r.motion_onsets["left"]), 1)
        self.assertEqual(r.grab_onset_transition["left"]["excluded_owner_wall_ns"], 0)

    def test_each_original_fresh_grab_restarts_only_its_arm(self):
        r = motion_reader(); source = r.origin_ns + 1_000_000_000
        self.grab(r, "left", source, 1)
        self.grab(r, "left", source+1_000_000_000, 3)
        self.interval(r, source+1_100_000_000, source+1_140_000_000, speed=0)
        self.assertEqual(r.global_low_ns["left"], 0)
        self.assertEqual(r.global_low_ns["right"], 40_000_000)
        self.assertEqual(r.grab_onset_transition["left"]["low_speed_ns"], 40_000_000)

    def test_selected_steady_dip250ms_after_transition_and_fraction_unchanged(self):
        r = motion_reader(); source = r.origin_ns + 1_000_000_000
        self.grab(r, "left", source, 1)
        start = source + reader.GRAB_ONSET_NS
        for i in range(7):
            self.interval(r, start+i*40_000_000, start+(i+1)*40_000_000, speed=0)
        self.assertEqual(r.global_low_run_max["left"], 280_000_000)
        report = r.window(0).finalize(r.global_low_run_max)
        self.assertFalse(report["checks"]["left_S10_maximum_dip250ms"])
        self.assertFalse(report["checks"]["left_S10_low_speed_fraction_at_most3pct"])

    def test_selected250ms_boundary_is_inclusive_without_rounding(self):
        r = motion_reader()
        report = r.window(0).finalize(dict(left=250_000_000, right=250_000_001))
        self.assertTrue(report["checks"]["left_S10_maximum_dip250ms"])
        self.assertFalse(report["checks"]["right_S10_maximum_dip250ms"])

    def test_rejected_or_stale_original_grab_cannot_start_onset(self):
        for accepted in (False, True):
            with self.subTest(accepted=accepted):
                r = motion_reader(); r.owner_counts = defaultdict(int)
                a = SimpleNamespace(action_type="begin_grab", channel="left", robot_id="robot",
                    participant_id="operator", source_time_ns=r.origin_ns+1_000_000_000,
                    action_id="rejected-or-stale", clock_epoch="clock")
                r.owner_robot_id = r.owner_participant_id = None
                r.action_evidence = SimpleNamespace(owner_action=lambda row: (a, {}))
                r.owner_action_proof = SimpleNamespace(clock_epoch="clock",
                    map=lambda source, received: SimpleNamespace(
                        earliest_ns=received-200_000_000, latest_ns=received-1))
                row = dict(kind="action", ack=dict(accepted=accepted,grab_generations=[1,0]),
                    received_ns=a.source_time_ns+200_000_000)
                if accepted:
                    with self.assertRaisesRegex(ValueError, "accepted_original_action_200ms_source_freshness"):
                        r._action_row(row)
                else:
                    r._action_row(row)
                self.assertEqual(r.motion_onsets["left"], [])

    def test_grab_history_is_bounded_and_original_ordered(self):
        r = motion_reader(); source = r.origin_ns + 1_000_000_000
        self.grab(r, "left", source, 1)
        with self.assertRaisesRegex(ValueError, "fresh_motion_grab_source_order"):
            self.grab(r, "left", source, 2)
        for i in range(2,101):
            self.grab(r, "left", source+i*1_000_000_000, i)
        with self.assertRaisesRegex(ValueError, "bounded_original_motion_onsets"):
            self.grab(r, "left", source+101_000_000_000, 101)
        self.assertEqual(len(r.motion_onsets["left"]), 100)


class RealWireJoinTests(unittest.TestCase):
    def test_received_superseded_heartbeat_joins_raw_ack_but_cannot_count_as_event(self):
        from teleop_v2.actions import WireAction, WireAck, encode_action, encode_ack, decode_action, decode_ack
        from teleop_v2.domain import GenerationStamp
        stamp = GenerationStamp("session", 4, 0, "config", "model", 0, 2)
        action = WireAction("tracking", "superseded", "robot", "operator", "left", stamp,
            615, 39_073_900_000, "clock", True, 0, 2_150_700_000)
        ack = WireAck("tracking", action.action_id, action.sequence, "robot", "operator", "left",
            True, "state_applied", 100_000_000_000, stamp, (4, 4))
        raw, ack_raw = encode_action(action), encode_ack(ack)
        offer = dict(kind="offer-receipt", packet=dict(kind="action", bytes=base64.b64encode(raw).decode()))
        received = dict(kind="ack-receipt", bytes=base64.b64encode(ack_raw).decode(),
            clientAdmitted=False, received_ns=39_178_600_000)
        owner = dict(raw_hex=raw.hex(), ack=asdict(ack), ack_offered=True)
        for event in (False, True):
            e = reader.ActionEvidence(decode_action, decode_ack)
            if event: e.event_action_ids = frozenset({action.action_id})
            e.consume(offer); e.consume(received)
            if event:
                with self.assertRaisesRegex(ValueError, "event_or_fresh_grab_ack_not_admitted"):
                    e.owner_action(owner)
            else:
                self.assertEqual(e.owner_action(owner)[0], action)
                self.assertEqual(len(e.accepted), 0)
        missing = reader.ActionEvidence(decode_action, decode_ack); missing.consume(offer)
        with self.assertRaisesRegex(ValueError, "missing_raw_browser_ack"):
            missing.owner_action(owner)

    def test_owner_merge_waits_for_original_ack_drain_without_changing_event_times(self):
        from teleop_v2.transport import ClockProof
        r = motion_reader(); b = reader.BrowserState(r, reader.ActionEvidence(None, None))
        now = 20_000_000_000
        proof = ClockProof("clock", -10_000_000, 10_000_000, 0, now + 1_000_000_000, 0)
        b.clock_proofs = [(proof, now)]; b.latest_proof = (proof, now)
        self.assertEqual(b.owner_cutoff_ns(now), now - 10_000_000 - reader.MOTION_JOIN_DELAY_NS)

    def test_real_state_action_and_exact_ack_join_stays_bounded_over_many_heartbeats(self):
        from teleop_v2.actions import WireAction, WireAck, encode_action, encode_ack, decode_action, decode_ack
        from teleop_v2.domain import GenerationStamp
        stamp = GenerationStamp("session", 0, 0, "config", "model", 0, 0)
        e = reader.ActionEvidence(decode_action, decode_ack)
        e.event_action_ids = frozenset({"event-3"})
        for i in range(1100):
            aid = "event-3" if i == 3 else "heartbeat-" + str(i)
            a = WireAction("tracking", aid, "robot", "operator", "left", stamp,
                i + 1, 1000 + i, "clock", True, 1, 1000)
            ack = WireAck("tracking", aid, i + 1, "robot", "operator", "left", True,
                "tracking_state", 2000 + i, stamp, (0, 0))
            raw, ack_raw = encode_action(a), encode_ack(ack)
            e.consume(dict(kind="offer-receipt", packet=dict(kind="action", bytes=base64.b64encode(raw).decode())))
            e.consume(dict(kind="ack-receipt", bytes=base64.b64encode(ack_raw).decode(),
                clientAdmitted=True, received_ns=3000 + i))
            owner = dict(raw_hex=raw.hex(), ack=asdict(ack), ack_offered=True)
            self.assertEqual(e.owner_action(owner)[0], a)
            self.assertLessEqual(len(e.accepted), 1)
        self.assertEqual(set(e.accepted), {"event-3"})
        bad = dict(owner, ack=dict(owner["ack"], sequence=99999))
        with self.assertRaisesRegex(ValueError, "missing_raw_browser_ack"):
            e.owner_action(bad)

    def test_original_clock_proofs_use_real_epoch_field(self):
        r = object.__new__(reader.CampaignReader); r.owner_counts = defaultdict(int)
        r.owner_action_proof = None
        from teleop_v2.transport import ClockProof
        for t in (100, 200):
            r._action_row(dict(kind="clock_proof", proof=asdict(ClockProof("clock", 0, 10, t, t + 1000))))
        with self.assertRaisesRegex(ValueError, "single_original_owner_clock_epoch"):
            r._action_row(dict(kind="clock_proof", proof=asdict(ClockProof("other", 0, 10, 300, 1300))))

    def test_real_flat_wire_intent_joins_input_capture_draw_state_and_mapping(self):
        from teleop_v2.transport import WireIntent, ClockProof
        source = 1_000_000_000_000; received = source + 30_000_000; shown = source - 10_000_000
        r = motion_reader(); r.owner_robot_id = "robot"; r.owner_participant_id = "operator"
        r.owner_state_actions = {k:dict(pressed=True, source_ns=source - 1,
            received_ns=source, edge_generation=1) for k in ("tracking:left", "grip:left", "focus:global")}
        for key, value in r.owner_state_actions.items(): r.owner_state_history[key].append(value)
        b = reader.BrowserState(r, reader.ActionEvidence(None, None)); b.start_ns = r.origin_ns
        b.translation_gain = 2.; b.attachment = np.zeros(3)
        pose = dict(position=[0., 0., 0.], orientation=[0., 0., 0., 1.])
        frame = ["frame", 1, "profile"]; key = tuple(frame)
        stamp = dict(session_epoch="session", stop_generation=0, config_hash="config", model_hash="model",
            scene_revision=0, calibration_revision=0)
        b.input_ring[source] = dict(source_ns=str(source), presented_frame=dict(reference=frame,
            presented_ns=str(shown), valid_until_ns=str(source + 100_000_000)), focus=True,
            controllers={"left":dict(tracked=True, grip=True, pose=pose)},
            state=dict(stamp=stamp, grabGenerations=[1, 0]))
        b.capture_ring[key] = dict(capture=dict(source=dict(clock_epoch="local-monotonic", original_ns=source - 20_000_000)),
            received_ns=shown - 1)
        b.draw_ring[key] = (shown - 1, shown - 1)
        b.grant_bindings["left"] = [dict(action_id="grab", anchor=pose, controller_anchor=pose,
            rotation_bx=np.eye(3).tolist())]
        b.actions.accepted["grab"] = dict(action=SimpleNamespace(action_type="begin_grab", source_time_ns=source - 1))
        wire = WireIntent("robot", "session", "operator", "left", 1, 0, 1, source, "clock",
            "config", "model", 0, 0, (0., 0., 0.), (0., 0., 0., 1.), "frame", 1, "profile",
            shown, source + 100_000_000, (1, 1, 1))
        proof = ClockProof("clock", 0, 0, 0, received + 100_000_000, 0)
        row = dict(received_ns=received, state_witness_adopted=True)
        self.assertEqual(b.match_intent(row, wire, proof)["source_ns"], source)
        b.torso_policy="original_capture_torso_coherent_v1"
        b.input_ring[source]["arm_goals"]={"left":copy.deepcopy(pose)}
        basis=dict(source_ns=source,controller_anchor=copy.deepcopy(pose),source_goal=copy.deepcopy(pose),rotation_bx=np.eye(3).tolist())
        b.grant_bindings["left"][0]["stimulus_basis"]=basis
        request=dict(action_id="grab",source_ns=source - 1,rotation_bx=np.eye(3).tolist())
        b.grant_bindings["left"][0]["request_basis"]=request
        self.assertEqual(b.match_intent(row,wire,proof)["source_ns"],source)
        for corrupt in ("action_id", "source_ns", "rotation_bx"):
            bad=copy.deepcopy(request)
            if corrupt=="action_id":bad[corrupt]="other"
            elif corrupt=="source_ns":bad[corrupt]+=1
            else:bad[corrupt][0][0]=0.
            b.grant_bindings["left"][0]["request_basis"]=bad
            with self.assertRaisesRegex(ValueError,"original_grab_request_basis_binding"):
                b.match_intent(row,wire,proof)
        b.grant_bindings["left"][0]["request_basis"]=request
        for damage in ("source", "goal", "missing"):
            with self.subTest(stimulus_damage=damage):
                b.stimulus_bases_checked.clear(); bad=copy.deepcopy(basis)
                if damage=="source":bad["source_ns"]+=1
                elif damage=="goal":bad["source_goal"]["position"][2]+=.01
                else:bad=None
                b.grant_bindings["left"][0]["stimulus_basis"]=bad
                with self.assertRaisesRegex(ValueError,"original_stimulus"):
                    b.match_intent(row,wire,proof)
        b.torso_policy=None
        # A later TRUE heartbeat with the same edge cannot erase the earlier
        # original TRUE witness; a false or changed edge remains irreversible.
        r.owner_state_actions["tracking:left"] = dict(r.owner_state_actions["tracking:left"], source_ns=source + 1)
        self.assertEqual(b.match_intent(row, wire, proof)["source_ns"], source)
        for change in (dict(pressed=False), dict(edge_generation=2)):
            old = r.owner_state_actions["tracking:left"]
            r.owner_state_actions["tracking:left"] = dict(old, **change)
            with self.assertRaisesRegex(ValueError, "state_binding_matches_original"):
                b.match_intent(row, wire, proof)
            r.owner_state_actions["tracking:left"] = old
        with self.assertRaisesRegex(ValueError, "exact_input_presentation_identity"):
            b.match_intent(row, replace(wire, frame_id=2), proof)
        with self.assertRaisesRegex(ValueError, "original_200ms_source_freshness"):
            b.match_intent(dict(row, received_ns=source + 200_000_000), wire,
                ClockProof("clock", 0, 0, 0, source + 400_000_000, 0))
        b._draw(dict(finished_ns=shown, displayed=False, reference=None))
        b.input_ring[source]['presented_frame'] = None
        with self.assertRaisesRegex(ValueError, 'original_presentation_required'):
            b.match_intent(row, wire, proof)



def complete_event_fixture():
    import g4_campaign
    from teleop_v2.actions import WireAction, WireAck, DirectSelectionWitness
    from teleop_v2.domain import GenerationStamp, FrameReference
    from teleop_v2.mapping import Pose
    r = motion_reader(); r.browser = SimpleNamespace(grant_bindings={s: [] for s in ("left", "right")}, markers={})
    r.action_evidence = SimpleNamespace(accepted=OrderedDict(), pending={})
    r.grab_rows = {s: [] for s in ("left", "right")}
    r.course = dict(event_schedule=g4_campaign.event_schedule())
    stamp = GenerationStamp("session", 0, 0, "config", "model", 0, 0)
    pose = Pose((0., 0., 0.), (0., 0., 0., 1.)); frame = FrameReference("frame", 1, "profile")
    generations = [0, 0]; events = []; serial = 0
    def action(kind, side, source, pressed=None):
        nonlocal serial
        serial += 1; aid = "action-" + str(serial); index = 0 if side == "left" else 1
        if kind == "begin_grab": generations[index] += 1
        selection = DirectSelectionWitness(1, source, (0., 0., 0.)) if kind == "begin_grab" else None
        a = WireAction(kind, aid, "robot", "operator", side, stamp, serial, source, "clock",
            pressed=pressed, selection=selection)
        ack = WireAck(kind, aid, serial, "robot", "operator", side, True, "accepted",
            source + 1000, stamp, tuple(generations), anchor=pose, observation_sequence=serial, reference=frame)
        entry = dict(action=a, ack=ack, owner_seen=True, received_ns=source + 2000)
        r.action_evidence.accepted[aid] = entry
        r._observe_motion_action(a, asdict(ack))
        if kind == "begin_grab":
            r.grab_rows[side].append(dict(action=a, ack=asdict(ack)))
            r.browser.grant_bindings[side].append(dict(action_id=aid, observed_ns=source + 3000,
                observation_sequence=serial, reference=asdict(frame), anchor=asdict(pose)))
        return aid
    for side in ("left", "right"): action("begin_grab", side, r.origin_ns - 1_000_000)
    for expected in r.course["event_schedule"]:
        begin = r.origin_ns + expected["at_s"] * 1_000_000_000
        loss_ids = []; restores = []; grabs = []
        for i, side in enumerate(("left", "right")):
            if expected["counts_as_recovery"]: loss_ids.append(action("tracking", side, begin + i * 1000, False))
            loss_ids.append(action("release", side, begin + i * 1000, False))
        if expected["counts_as_recovery"]:
            for i, side in enumerate(("left", "right")): restores.append(action("tracking", side, begin + 10_000_000 + i * 1000, True))
        for i, side in enumerate(("left", "right")): grabs.append(action("begin_grab", side, begin + 20_000_000 + i * 1000))
        completion = begin + 20_001_000
        eid = expected["event_id"]
        r.browser.markers[f"event_{eid}_requested"] = dict(event_kind=expected["kind"], scheduled_at_s=expected["at_s"],
            course_time_s=expected["at_s"], original_ns=begin)
        if expected["counts_as_recovery"]:
            r.browser.markers[f"event_{eid}_loss_acked"] = dict(source_ns=str(begin), action_ids=loss_ids)
        r.browser.markers[f"event_{eid}_complete"] = dict(completion_grab_source_ns=str(completion))
        events.append(dict(event_id=eid, scheduled_at_s=expected["at_s"], kind=expected["kind"], recovery=expected["counts_as_recovery"],
            loss_or_release_action_ids=loss_ids, tracking_restore_action_ids=restores, fresh_grab_action_ids=grabs,
            loss_source_ns=str(begin), completion_grab_source_ns=str(completion), fresh_grab_generations=[str(x) for x in generations]))
    result = dict(events=events, fresh_grab_acks_per_arm={s: 100 for s in ("left", "right")},
        paired_tracking_recoveries=50, paired_routine_regrabs=49,
        owner_grab_generation_order={s: list(range(1, 101)) for s in ("left", "right")})
    return r, result


class OriginalEventJoinTests(unittest.TestCase):
    def test_full_declared_event_schedule_joins_both_arms_and_exact_exclusions(self):
        r, result = complete_event_fixture()
        report = r._verify_events(result)
        self.assertEqual(len(report["events"]), 99)
        self.assertEqual(report["exact_grabs_per_arm"], {"left": 100, "right": 100})

    def test_onset_must_match_each_original_grab_source_identity_and_generation(self):
        for field in ("source_ns", "onset_end_ns", "grab_generation", "action_id"):
            with self.subTest(field=field):
                r, result = complete_event_fixture()
                value = r.motion_onsets["left"][0][field]
                r.motion_onsets["left"][0][field] = value+"wrong" if isinstance(value,str) else value+1
                with self.assertRaisesRegex(ValueError, "motion_onsets_join_exact_per_arm_original"):
                    r._verify_events(result)

    def test_either_arm_restore_after_grab_fails(self):
        for index in (0, 1):
            with self.subTest(side=index):
                r, result = complete_event_fixture()
                event = result["events"][0]; entry = r.action_evidence.accepted[event["tracking_restore_action_ids"][index]]
                grab = r.action_evidence.accepted[event["fresh_grab_action_ids"][index]]["action"]
                entry["action"] = replace(entry["action"], source_time_ns=grab.source_time_ns + 1)
                with self.assertRaisesRegex(ValueError, "fresh_tracking_restore_original_strictly_between_loss_and_grab"):
                    r._verify_events(result)

    def test_missing_owner_join_summary_change_and_unexplained_exclusion_fail(self):
        for mutation, reason in (("owner", "event_ids_match_original_owner"),
                ("summary", "event_summary_source_times"), ("exclusion", "motion_exclusions_join_exact")):
            with self.subTest(mutation=mutation):
                r, result = complete_event_fixture(); event = result["events"][0]
                if mutation == "owner": r.action_evidence.accepted[event["tracking_restore_action_ids"][0]]["owner_seen"] = False
                if mutation == "summary": event["loss_source_ns"] = str(int(event["loss_source_ns"]) - 1)
                if mutation == "exclusion": r.motion_exclusions["left"][0]["begin_ns"] -= 1
                with self.assertRaisesRegex(ValueError, reason): r._verify_events(result)


class BrowserFinalVerificationTests(unittest.TestCase):
    def fixture(self, directory, source_delta=0, trailing_gap_ns=10_000_000):
        r, result = complete_event_fixture()
        prior = r.browser; b = reader.BrowserState(r, r.action_evidence); r.browser = b
        b.markers = prior.markers; b.grant_bindings = prior.grant_bindings
        b.start_ns = b.ready_ns = r.origin_ns
        b.end_ns = b.start_ns + reader.SOURCE_TARGET_NS
        b.browser_end_ns = b.end_ns + 100_000_000
        for name, stamp in (('ready', b.ready_ns), ('disabled_observed', b.ready_ns),
                ('motion_start', b.start_ns), ('motion_end', b.end_ns), ('end', b.browser_end_ns)):
            b.markers[name] = dict(original_ns=stamp)
        r.browser_source_high_ns = None
        if source_delta is not None:
            stamp = b.end_ns + source_delta; t = min(7210., (stamp - b.start_ns) / 1e9)
            left, right = b._expected_sticks(t); yaw, pitch = .24 * np.sin(t), .15 * np.sin(.7 * t)
            b._sample(dict(source_ns=str(stamp), focus=True, x=False,
                controllers={side:dict(tracked=True, grip=True, stick=stick, stick_pressed=False)
                    for side, stick in (('left', left), ('right', right))},
                head=dict(orientation=[np.cos(yaw/2)*np.sin(pitch/2), np.sin(yaw/2)*np.cos(pitch/2),
                    -np.sin(yaw/2)*np.sin(pitch/2), np.cos(yaw/2)*np.cos(pitch/2)])))
        b.last_state = dict(stopped=True); b.row_count = 1
        from teleop_v2.transport import ClockProof
        b.clock_proofs.append((ClockProof('clock', 0, 0, b.start_ns, b.browser_end_ns + 1, 0), b.browser_end_ns))
        b.full_draw_count = 25 * 7211; b.full_gap_count = b.full_draw_count
        b.full_gap_max = 40_000_000; b.full_last_draw_ns = b.browser_end_ns - trailing_gap_ns
        r.course.update(retention_source=dict(sha256='retention'), windows_s=[[i, i + 30] for i in range(0,7200,30)])
        r.course_path = Path(directory) / 'course.json'; r.course_path.write_text(json.dumps(r.course))
        result.update(schema='minimal-g4-browser-execution-v1', verdict='Pass browser stimulus only', g4_admission=False,
            course_sha256=reader.digest(r.course_path), retention_sha256='retention', motion_start_ns=str(b.start_ns),
            motion_end_ns=str(b.end_ns), motion_duration_ns=str(reader.SOURCE_TARGET_NS),
            browser_source_target_seconds=7210, owner_session_seconds_required=7350, stop_observed=True,
            clock_drain_end=b.next_clock, session_event_drain_end=b.next_session, http_history_drain_end=b.next_http,
            raw_original_bytes=100, compressed_original_bytes=50)
        return r, result

    def test_7210s_final_verification_uses_parent_original_sample_highwater(self):
        with tempfile.TemporaryDirectory() as directory:
            r, result = self.fixture(directory)
            self.assertIsInstance(r.browser, reader.BrowserState)
            self.assertFalse(hasattr(r.browser, 'browser_source_high_ns'))
            self.assertEqual(r.browser_source_high_ns, r.browser.end_ns)
            r._verify_browser(result, 100, 50)
            self.assertTrue(r.browser.checks['browser_input_source_duration_7210s'])
            self.assertTrue(r.browser.checks['browser_source_duration_7210s'])
            self.assertTrue(r.browser.checks['browser_full_display_notice_gaps'])
            self.assertEqual(len(r.event_detail['events']), 99)

    def test_markers_cannot_substitute_missing_or_one_ns_short_original_input(self):
        for delta in (None, -1):
            with self.subTest(source_delta=delta), tempfile.TemporaryDirectory() as directory:
                r, result = self.fixture(directory, delta); r._verify_browser(result, 100, 50)
                self.assertTrue(r.browser.checks['browser_source_duration_7210s'])
                self.assertFalse(r.browser.checks['browser_input_source_duration_7210s'])

    def test_terminal_non_display_keeps_250ms_final_boundary_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            r, result = self.fixture(directory, trailing_gap_ns=300_000_000)
            count = r.browser.full_draw_count
            r.browser._draw(dict(finished_ns=r.browser.browser_end_ns, displayed=False))
            r._verify_browser(result, 100, 50)
            self.assertEqual(r.browser.full_draw_count, count)
            self.assertEqual(r.browser.full_gap_max, 300_000_000)
            self.assertFalse(r.browser.checks['browser_full_display_notice_gaps'])


class CompressedCloseTests(unittest.TestCase):
    def test_complete_xz_owner_close_counts_selected_segments_and_rejects_missing(self):
        with tempfile.TemporaryDirectory() as directory:
            r = object.__new__(reader.CampaignReader); r.runtime = Path(directory)
            originals = r.runtime / "originals"; originals.mkdir(); segment = originals / "000000.tv2r.xz"; segment.write_bytes(b"committed")
            r.cfg = SimpleNamespace(identity="cfg"); r.plant = SimpleNamespace(model=SimpleNamespace(identity="model"))
            import route_endurance
            r.retention = route_endurance.g4_retention(); r.course = dict(retention_source=dict(sha256="retention"))
            r.course_path = r.runtime / "course.json"; r.course_path.write_text("{}")
            r.owner_counts = dict(physics_steps=20); r.record_serial = 1
            counts = dict(drained=True, dropped=0, offered=1, producer_sequence=1, published=1, consumed=1, written=1)
            close = dict(attended=True, starts_disabled=True, requested_seconds=7350, termination_reason="session_deadline",
                loop_started_ns=1, loop_finished_ns=2, rest_at_close=True, cleanup_errors=[], faults=[], evidence_incomplete=False,
                minimal_records=dict(complete=True, event_loss=False, event_drops=0,
                    physics=dict(guard_rejected=0, drops=0, count=20, error=None)), recorder=counts,
                diagnostic_budget=dict(retention_sha256="retention", retention_schema=r.retention["schema"],
                    owner_stream_bytes=r.retention["originals_quota_bytes"], owner_journal_bytes=r.retention["journals_quota_bytes"],
                    browser_bytes=r.retention["browser_retained_allowance_bytes"], metadata_allowance_bytes=r.retention["metadata_allowance_bytes"],
                    disk_reserve_bytes=r.retention["reserve_bytes"]))
            manifest = dict(configuration_identity="cfg", model_identity="model", course_sha256=reader.digest(r.course_path),
                source_files_sha256={str(r.course_path):reader.digest(r.course_path)})
            writer = dict(records=1, last_sequence=1, segments=1, error=None)
            with patch("route_qualification.cleanup_originals", return_value={"complete": True}):
                self.assertEqual(r._verify_owner_close(close, manifest, counts, writer)[1], {"complete": True})
                segment.unlink()
                with self.assertRaisesRegex(ValueError, "complete_producer_writer_and_segment_accounting"):
                    r._verify_owner_close(close, manifest, counts, writer)


if __name__ == "__main__":
    unittest.main()


class CurrentCollisionGateTests(unittest.TestCase):
    def fixture(self):
        saved = historical_fixture("g4_reader_real90_fixture.json")
        r = motion_reader()
        r.current_cycle_rows = saved["rows"]
        all_rows = saved["snapshots"] + saved["rows"]
        r.recent_owner = OrderedDict((row["original_ns"], row) for row in all_rows)
        r.boundary_by_revision = {int(k): tuple(v) for k, v in saved["boundaries"].items()}
        r.current_cycle_events = [saved["gate"]]
        r.plant = SimpleNamespace(model=SimpleNamespace(identity=saved["model_identity"]))
        r.cfg = SimpleNamespace(identity=saved["configuration_identity"])
        cycle = {k: saved["gate"][k] for k in ("first_revision", "final_revision")}
        return r, cycle

    def test_actual_midcycle_refresh_joins_all_original_pursuit_intervals(self):
        r, cycle = self.fixture()
        gate = r.current_cycle_events[0]
        self.assertEqual(len(gate["midcycle_checkpoints"]), 1)
        self.assertTrue(any(a["mode"] == "pursuit" for row in r.current_cycle_rows for a in row["authority"]))
        self.assertTrue(r._cycle_collision_checks(cycle))

    def test_checkpoint_can_refresh_only_from_exact_original_measured_state(self):
        r, cycle = self.fixture(); gate = r.current_cycle_events[0]
        checkpoint = gate["midcycle_checkpoints"][0]
        original = next(row for row in r.current_cycle_rows if row["physics_revision"] == checkpoint["revision"])
        stamp = original["original_ns"]; deadline = stamp + 80_000_000
        coverage = checkpoint["coverage"]
        coverage.update(revision=original["physics_revision"], sample_ns=stamp,
            started_ns=stamp, checked_ns=stamp + 1, received_ns=stamp + 2, coverage_deadline_ns=deadline)
        checkpoint["latest_attempt"] = dict(identity=gate["monitor"]["monitor_epoch"] + ":new",
            snapshot=dict(revision=original["physics_revision"], sample_ns=stamp,
                qpos_sha256=hashlib.sha256(np.asarray(original["qpos"], dtype="<f8").tobytes()).hexdigest()),
            started_ns=stamp, finished_ns=stamp + 1, received_ns=stamp + 2,
            deadline_ns=deadline, result=coverage["result"], error=None)
        self.assertTrue(r._cycle_collision_checks(cycle))
        checkpoint["latest_attempt"]["snapshot"]["qpos_sha256"] = "wrong"
        self.assertFalse(r._cycle_collision_checks(cycle))

    def test_actual_gate_corruptions_fail(self):
        historical_fixture("g4_reader_real90_fixture.json")  # Skip the whole test before entering subtests.
        for damage in ("missing_gate", "wrong_qpos", "model", "epoch", "failure", "renewed_deadline",
                "future_receipt", "checkpoint_revision", "checkpoint_time", "coverage_result"):
            with self.subTest(damage=damage):
                r, cycle = self.fixture(); gate = r.current_cycle_events[0]
                checked = gate["monitor"]["latest_checked"]
                cp = gate["midcycle_checkpoints"][0]
                if damage == "missing_gate": r.current_cycle_events = []
                elif damage == "wrong_qpos":
                    original = next(x for x in r.recent_owner.values()
                        if x["physics_revision"] == checked["snapshot"]["revision"])
                    original["qpos"][0] += .01
                elif damage == "model": gate["monitor"]["model_identity"] = "other"
                elif damage == "epoch": gate["monitor"]["monitor_epoch"] = "other"
                elif damage == "failure": gate["monitor"]["first_failure"] = {"identity": "lost-hazard"}
                elif damage == "renewed_deadline": gate["coverage_deadline_ns"] += 1
                elif damage == "future_receipt": checked["received_ns"] = 2**63 - 1
                elif damage == "checkpoint_revision": cp["revision"] += 1
                elif damage == "checkpoint_time": cp["polled_ns"] = 2**63 - 1
                else: cp["coverage"]["result"]["reason"] = "other"
                try:
                    result = r._cycle_collision_checks(cycle)
                except ValueError:
                    result = False
                self.assertFalse(result)

    def test_exact80ms_horizon_is_rejected(self):
        r, cycle = self.fixture(); gate = r.current_cycle_events[0]
        row = next(row for row in r.current_cycle_rows if any(a["mode"] == "pursuit" for a in row["authority"]))
        prior, stamp, _ = r.boundary_by_revision[row["physics_revision"]]
        r.boundary_by_revision[row["physics_revision"]] = (prior, stamp,
            gate["coverage"]["sample_ns"] + 80_000_000 - 2_000_000)
        self.assertFalse(r._cycle_collision_checks(cycle))


class FitResponseCarryTests(unittest.TestCase):
    def test_late_admitted_goals_use_response_carry_without_local_excursion_credit(self):
        w = reader.WindowState(0, 0, {s: .3 for s in ("left", "right")})
        goals = [dict(source_original_ns=t, earliest_ns=t + 9_000_000, latest_ns=t + 10_000_000,
            position=[(t + 9_000_000) / 1e9, 0., 0.])
            for t in range(29_800_000_000, 30_000_000_000, 10_000_000)]
        self.assertTrue(all(g["source_original_ns"] < w.end_ns for g in goals))
        for t in range(29_700_000_000, 30_201_000_000, 10_000_000):
            p = [t / 1e9 - .1, 0., 0.]
            w.add_point("left", t, t, dict(original_ns=t, wrists_relative={"left": p}))
            w.add_fit_point("left", t, t, t, p)
        local = reader.WindowState.endpoint_fit([x[0] for x in w.points["left"]],
            [x[1] for x in w.points["left"]], goals)
        carried = reader.WindowState.endpoint_fit([x[0] for x in w.fit_points["left"]],
            [x[1] for x in w.fit_points["left"]], goals)
        self.assertTrue(all(value is None for value in local.values()))
        self.assertEqual(carried["earliest_ns"]["delay_ns"], 100_000_000)
        self.assertEqual(carried["latest_ns"]["delay_ns"], 99_000_000)
        self.assertTrue(all(t < w.end_ns for t, _ in w.points["left"]))
        self.assertGreater(w.fit_points["left"][-1][0], w.end_ns)
        count = len(w.fit_points["left"])
        w.add_fit_point("left", w.end_ns + reader.FIT_CARRY_NS + 1,
            w.end_ns + reader.FIT_CARRY_NS + 1, 32_000_000_000, [100., 0., 0.])
        self.assertEqual(len(w.fit_points["left"]), count)

    def test_current_normal_fit_oracle_retains_slower_than350ms_failure(self):
        from qualify_record import endpoint_fit
        times = np.arange(0, 3_001_000_000, 10_000_000, dtype=np.int64)
        points = np.c_[np.sin((times / 1e9 - .4) * 3), np.zeros(len(times)), np.zeros(len(times))]
        goals = [dict(earliest_ns=int(t), latest_ns=int(t), position=[np.sin(t / 1e9 * 3), 0., 0.])
            for t in times[60:240:3]]
        actual = reader.WindowState.endpoint_fit(times, points, goals)
        self.assertEqual(actual, endpoint_fit(times, points, goals))
        self.assertEqual(actual["earliest_ns"]["delay_ns"], 400_000_000)


class FailureEvidenceOrderingTests(unittest.TestCase):
    def test_context_writer_failure_preserves_original_error_freeze_and_failure_report(self):
        calls = []
        fake = SimpleNamespace(owner_checks={"original_numeric": np.bool_(True)},
            browser=SimpleNamespace(checks={"original_join": False}), window_reports=[],
            motion_onsets={"left": [], "right": []},
            grab_onset_transition={"left": reader.transition_stats(), "right": reader.transition_stats()},
            online=SimpleNamespace(failure_context=lambda error:
            (calls.append(("context", str(error))), (_ for _ in ()).throw(TypeError("context-writer")))[-1]))
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "readback.json"
            with patch.object(reader, "CampaignReader", return_value=fake), \
                 patch("rolling_g4.OnlineCampaign", side_effect=ValueError("original-validation")), \
                 patch("teleop_v2.rolling_evidence.freeze", side_effect=lambda *args: calls.append(("freeze", args[1]))):
                code = reader.main([directory, "--candidate", str(TASK / "candidate"), "--course", directory,
                    "--browser", directory, "--resources", directory, "--online", "--output", str(out)])
            report = json.loads(out.read_text())
        self.assertEqual(code, 1)
        self.assertEqual([x[0] for x in calls], ["freeze", "context"])
        self.assertEqual(report["failed"], ["ValueError:original-validation"])
        self.assertEqual(report["failure_evidence_errors"], ["failure_context:TypeError:context-writer"])
        self.assertEqual(report["failure_context_summary"], dict(owner_checks={"original_numeric": True}, browser_checks={"original_join": False}, windows=[],
            original_per_arm_grab_onsets=fake.motion_onsets, grab_onset_transition=fake.grab_onset_transition))
        self.assertIs(report["scoped_pass"], False)
        self.assertIs(report["admission"], False)


    def test_success_report_pins_executing_reader_adapter_and_oracles(self):
        fake = SimpleNamespace(online=None, retention={}, run=lambda: dict(scoped_pass=True, admission=False))
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "readback.json"
            with patch.object(reader, "CampaignReader", return_value=fake):
                code = reader.main([directory, "--candidate", str(TASK / "candidate"), "--course", directory,
                    "--browser", directory, "--resources", directory, "--output", str(out)])
            report = json.loads(out.read_text())
        self.assertEqual(code, 0)
        pins = report["executing_validator_sources_sha256"]
        for name in ("read_g4_campaign.py", "rolling_g4.py", "qualify_record.py", "rhoda_readback.py", "g4_torso.py"):
            path = TASK / "minimal" / name
            self.assertEqual(pins[str(path)], hashlib.sha256(path.read_bytes()).hexdigest())
        from teleop_v2 import camera_mount
        path = Path(camera_mount.__file__).resolve()
        self.assertEqual(pins[str(path)], hashlib.sha256(path.read_bytes()).hexdigest())


class SourcePatternAndClockScopeTests(unittest.TestCase):
    def browser(self):
        r = motion_reader()
        b = reader.BrowserState(r, reader.ActionEvidence(None, None)); b.start_ns = r.origin_ns
        return r, b

    def sample(self, b, *, tracked=True, neutral=False):
        import math
        t = 11.2; yaw, pitch = .24 * math.sin(t), .15 * math.sin(.7 * t)
        ya, pi = yaw / 2, pitch / 2
        left, right = b._expected_sticks(t)
        controllers = {s: dict(tracked=tracked, grip=tracked, stick_pressed=False,
            stick=([0., 0.] if neutral else value)) for s, value in (("left", left), ("right", right))}
        return dict(source_ns=str(b.start_ns + 11_200_000_000), focus=True, x=False,
            controllers=controllers, head=dict(orientation=[math.cos(ya) * math.sin(pi),
                math.sin(ya) * math.cos(pi), -math.sin(ya) * math.sin(pi), math.cos(ya) * math.cos(pi)]))

    def test_original_tracking_loss_neutral_matches_exact_driver_without_grant_or_demand_credit(self):
        r, b = self.browser(); b._sample(self.sample(b, tracked=False, neutral=True))
        self.assertTrue(b.checks["browser_current_source_pattern"])
        self.assertEqual(r.window(0).goal_count["left"], 0)
        self.assertEqual(r.window(0).eligible_ns["left"], 0)
        self.assertEqual(r.motion_exclusions["left"], [])

    def test_tracked_neutral_and_untracked_deflection_still_fail_pattern(self):
        for tracked, neutral in ((True, True), (False, False)):
            with self.subTest(tracked=tracked):
                _, b = self.browser(); b._sample(self.sample(b, tracked=tracked, neutral=neutral))
                self.assertFalse(b.checks["browser_current_source_pattern"])

    def test_reacquisition_requires_exact_neutral_without_grant_or_motion_exclusion(self):
        for phase in ("paired_tracking_loss", "paired_tracking_restored", "paired_routine_release", "acquire"):
            for neutral in (True, False):
                with self.subTest(phase=phase, neutral=neutral):
                    r, b = self.browser(); sample = self.sample(b, neutral=neutral)
                    sample["phase"] = phase; b._sample(sample)
                    self.assertIs(bool(b.checks["browser_current_source_pattern"]), neutral)
                    self.assertEqual(r.motion_exclusions["left"], [])
                    self.assertEqual(r.window(0).eligible_ns["left"], 0)
        for phase in ("course", "unknown"):
            _, b = self.browser(); sample = self.sample(b, neutral=True); sample["phase"] = phase
            b._sample(sample); self.assertFalse(b.checks["browser_current_source_pattern"])

    def test_uncertain_original_marker_interval_requires_mapping_through_both_edges(self):
        r = motion_reader(); markers = {"motion_start": {"marker": "start"}, "motion_end": {"marker": "end"}}
        r.browser = SimpleNamespace(markers=markers)
        r.normal = SimpleNamespace(inverse_marker=lambda marker: (90, 110) if marker["marker"] == "start" else (190, 210))
        for stamp, required in ((89, False), (90, True), (100, True), (200, True), (210, True), (211, False)):
            self.assertIs(r._motion_clock_required(stamp), required)
        markers.pop("motion_end")
        self.assertTrue(r._motion_clock_required(1000))
        markers.clear()
        self.assertFalse(r._motion_clock_required(1000))


class NumericFlagTypeTests(unittest.TestCase):
    def test_actual_numeric_original_produces_python_boolean_and_keeps_failure_monotone(self):
        saved = historical_fixture("g4_reader_real90_fixture.json")
        row = saved["numeric_row"]
        for key in ("body_measured", "body_reference", "wheel_measured", "wheel_reference",
                "actuator_force", "qpos", "qvel", "qacc", "wrists_world", "base_world"):
            row[key] = np.asarray(row[key], dtype=float)
        from runtime import configuration
        _, body, dynamics, _ = configuration(Path(os.environ.get("TELEOP_MINIMAL_TEST_CANDIDATE", TASK / "candidate"))).load()
        r = motion_reader(); r.body, r.dynamics = body, dynamics
        # Exact typed source ranges; raw index-binding checks are independent.
        ranges = np.array([(a.source_lower, a.source_upper) for a in body.axes])
        r.plant = SimpleNamespace(body_jids=np.arange(20), body_qids=np.arange(7, 27),
            body_dofs=np.arange(6, 26), body_actuators=np.arange(20),
            wheel_dofs=np.arange(26, 29), wheel_actuators=np.arange(20, 23),
            model=SimpleNamespace(mj=SimpleNamespace(jnt_range=ranges)))
        r.owner_checks = defaultdict(lambda: True)
        r.pending_boundary_revision = None; r.last_physics = None
        r.current_cycle_index = None; r.current_cycle_count = 0
        r.current_cycle_supported = False; r.current_cycle_passive = True
        r.pending_captures = {}; r.recent_owner = OrderedDict(); r.owner_counts = defaultdict(int)
        r.browser = SimpleNamespace(start_ns=None, markers={})
        r._source_bounds = lambda stamp: None
        r._physics_row(row)
        flag = r.owner_checks["current_joint_position_velocity_effort"]
        self.assertIs(flag, True)
        self.assertTrue(all(type(value) is bool for value in r.owner_checks.values()))
        from rolling_g4 import OnlineCampaign
        online = object.__new__(OnlineCampaign); online.reader = r; online.observer_counters = {}
        online.monotone_owner = ("current_joint_position_velocity_effort",); online.monotone_browser = ()
        online.check_negative()
        # A prior failed limit is never repaired by a later valid original.
        r.pending_boundary_revision = None; r.last_physics = None; r.current_cycle_count = 0
        r.owner_checks["current_joint_position_velocity_effort"] = False
        r._physics_row(row)
        self.assertIs(r.owner_checks["current_joint_position_velocity_effort"], False)
        with self.assertRaisesRegex(ValueError, "online_original_check_failed:current_joint_position_velocity_effort"):
            online.check_negative()


class EnableTransitionCollisionJoinTests(unittest.TestCase):
    def fixture(self):
        saved = historical_fixture("g4_reader_enable_transition_fixture.json")
        r = motion_reader()
        r.current_cycle_rows = saved["rows"]
        r.current_cycle_events = saved["gates"]
        r.recent_owner = OrderedDict()
        r.boundary_by_revision = {}
        r.plant = SimpleNamespace(model=SimpleNamespace(identity="unused_no_pursuit"))
        r.cfg = SimpleNamespace(identity="unused_no_pursuit")
        return r, saved["cycle"]

    def test_original_midrow_enable_joins_only_unsupported_prefix_without_gate(self):
        r, cycle = self.fixture()
        self.assertEqual((cycle["first_revision"], cycle["final_revision"]), (880, 900))
        self.assertEqual([x["physics_revision"] for x in r.current_cycle_rows
            if not x["flags"]["owner_support_enabled"]], list(range(881, 889)))
        self.assertTrue(r._cycle_collision_checks(cycle))

    def test_supported_hold_still_requires_complete_gate(self):
        historical_fixture("g4_reader_enable_transition_fixture.json")  # Skip the whole test before entering subtests.
        for damage in ("missing", "late", "support_prefix", "acquired_prefix", "operator_prefix", "pursuit_prefix", "disabled_suffix"):
            with self.subTest(damage=damage):
                r, cycle = self.fixture()
                if damage == "missing": r.current_cycle_events = []
                elif damage == "late": r.current_cycle_events[0]["first_revision"] += 1
                elif damage == "support_prefix":
                    r.current_cycle_rows[0]["flags"]["owner_support_enabled"] = True
                elif damage == "acquired_prefix":
                    r.current_cycle_rows[0]["flags"]["acquired_support_enabled"] = True
                elif damage == "operator_prefix":
                    r.current_cycle_rows[0]["flags"]["operator_enabled"] = True
                elif damage == "disabled_suffix":
                    r.current_cycle_rows[-1]["flags"].update(acquired_support_enabled=False,
                        owner_support_enabled=False, operator_enabled=False)
                    r.current_cycle_events[0]["final_revision"] -= 1
                else: r.current_cycle_rows[0]["authority"][0]["mode"] = "pursuit"
                try:
                    result = r._cycle_collision_checks(cycle)
                except ValueError:
                    result = False
                self.assertFalse(result)
