"""Bounded independent readback for complete original G4 campaign evidence."""
from __future__ import annotations
from collections import OrderedDict, defaultdict, deque
from dataclasses import asdict
from pathlib import Path
import argparse, base64, gzip, hashlib, io, json, math, os, pickle, resource, struct, sys, time, zlib
import numpy as np
from g4_campaign import RESOURCE_ROW_MAX, FULL_SUPPORTED_P99, LEGACY_WINDOW_P99, timing_scope

DURATION_NS = 7_200_000_000_000
SOURCE_TARGET_NS = 7_210_000_000_000
SESSION_NS = 7_350_000_000_000
WINDOW_NS = 30_000_000_000
WINDOW_COUNT = 240
RETAINED_ACTION_TYPES = frozenset(("begin_grab", "tracking", "release"))
STATE_ACTION_TYPES = frozenset(("tracking", "release", "grip", "focus"))
PENDING_ACTION_LIMIT = 64
ACCEPTED_ACTION_LIMIT = 1024
MOTION_JOIN_DELAY_NS = 2_000_000_000
MOTION_PENDING_LIMIT = 256
# Normal fit searches through500ms; one100ms owner row brackets that response.
FIT_CARRY_NS = 600_000_000

def need(value, reason):
    if not value: raise ValueError(reason)

def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        while block := stream.read(1024 * 1024): h.update(block)
    return h.hexdigest()

def regular(path, reason):
    path = Path(path)
    need(path.is_file() and not path.is_symlink(), reason)
    return path

def json_file(path):
    return json.loads(regular(path, "regular_original_json_required").read_text())

def as_int(value, name):
    if type(value) is int: return value
    if type(value) is str and value.isascii() and value.isdecimal(): return int(value)
    raise ValueError("integer_original_required:" + name)

def frame_key(reference):
    if isinstance(reference, str): reference = json.loads(reference)
    if isinstance(reference, list):
        need(len(reference) == 3, "exact_frame_reference_required")
        return tuple(reference)
    need(type(reference) is dict, "exact_frame_reference_required")
    return reference["epoch"], int(reference["frame_id"]), reference["profile_hash"]

def _source_window(source_ns, origin_ns):
    delta = int(source_ns) - int(origin_ns)
    return None if delta < 0 or delta >= DURATION_NS else delta // WINDOW_NS

def _demand_curve(course):
    from qualify_record import demand_curve
    return {side: (np.asarray(t), np.asarray(speed), np.asarray(ready, dtype=bool))
        for side in ("left", "right")
        for t, speed, ready in (demand_curve(course["motif"], side),)}

def _periodic_source_time(source_s):
    if source_s <= 2.0:
        return max(0.0, source_s)
    return 2.0 + ((source_s - 2.0) % 10.0)

def _demand_segments(curve, side, lo_s, hi_s):
    _, speed, ready = curve[side]
    lo_s, hi_s = max(0.0, float(lo_s)), min(7200.0, float(hi_s))
    if hi_s <= lo_s:
        return []
    first, last = math.floor(lo_s * 60.0), math.ceil(hi_s * 60.0)
    points = [lo_s, hi_s]
    points.extend(i / 60.0 for i in range(first + 1, last) if lo_s < i / 60.0 < hi_s)
    result = []
    for a, b in zip(sorted(set(points)), sorted(set(points))[1:]):
        family = _periodic_source_time((a + b) / 2.0)
        index = min(len(speed) - 1, max(0, math.floor(family * 60.0)))
        result.append((a, b, float(speed[index]), bool(ready[index])))
    return result

def _source_demand(curve, side, lo_s, hi_s):
    rows = _demand_segments(curve, side, lo_s, hi_s)
    demands = [row[2] for row in rows if row[3] and row[2] >= .10]
    return (min(demands) if demands else None), rows

def _window_demand_spans(course):
    source = course["motif"]["samples"]
    result = []
    for index in range(WINDOW_COUNT):
        start = 30.0 * index
        positions = {side: [] for side in ("left", "right")}
        for n in range(1801):
            t = _periodic_source_time(start + 30.0 * n / 1800.0)
            row = source[min(10800, max(0, int(round(t * 60.0))))]
            for side in ("left", "right"):
                positions[side].append(row["goals"][side]["position"])
        result.append({side: float(np.linalg.norm(np.ptp(np.asarray(positions[side]), axis=0)))
            for side in ("left", "right")})
    return result

class ActionEvidence:
    """Bounded index of exact original browser offers and accepted owner ACK bytes."""
    def __init__(self, decode_action, decode_ack):
        self.decode_action, self.decode_ack = decode_action, decode_ack
        self.pending, self.accepted = {}, OrderedDict()
        self.order = 0
        self.event_action_ids = frozenset()
        self.recent_state_limit = 0
        self.recent_state_ids = deque()
    def consume(self, row):
        self.order += 1
        if row.get("kind") == "offer-receipt" and row.get("packet", {}).get("kind") == "action":
            raw = base64.b64decode(row["packet"]["bytes"], validate=True)
            action_type = json.loads(raw).get("action_type")
            if action_type in RETAINED_ACTION_TYPES:
                action = self.decode_action(raw)
                aid = action.action_id
                need(aid not in self.pending and aid not in self.accepted, "duplicate_retained_action_offer")
                self.pending[aid] = dict(raw=raw, action=action, order=self.order)
                need(len(self.pending) <= PENDING_ACTION_LIMIT, "pending_action_map_bound")
        elif row.get("kind") == "ack-receipt":
            raw = base64.b64decode(row["bytes"], validate=True)
            action_type = json.loads(raw).get("action_type")
            if action_type not in RETAINED_ACTION_TYPES: return True
            ack = self.decode_ack(raw)
            offer = self.pending.pop(ack.action_id, None)
            need(offer is not None, "retained_original_ack_without_offer")
            action = offer["action"]
            need((ack.action_type, ack.channel, ack.sequence) ==
                (action.action_type, action.channel, action.sequence), "offer_ack_original_identity_mismatch")
            if ack.accepted:
                need(ack.action_id not in self.accepted, "duplicate_retained_action_ack")
                self.accepted[ack.action_id] = dict(action=action, action_raw=offer["raw"],
                    ack=ack, ack_raw=raw, client_admitted=row.get("clientAdmitted") is True,
                    received_ns=as_int(row["received_ns"], "http_ack_received_ns"),
                    order=self.order, offer_order=offer["order"])
                need(len(self.accepted) <= ACCEPTED_ACTION_LIMIT, "accepted_action_map_bound")
        return True
    def owner_action(self, row):
        raw = bytes.fromhex(row["raw_hex"])
        action_type = json.loads(raw).get("action_type")
        if action_type not in RETAINED_ACTION_TYPES | STATE_ACTION_TYPES:
            return None, None
        action = self.decode_action(raw)
        ack_data = row.get("ack")
        if action.action_type not in RETAINED_ACTION_TYPES or not ack_data or not ack_data.get("accepted"):
            return action, None
        found = self.accepted.get(action.action_id)
        need(found is not None, "accepted_owner_action_missing_raw_browser_ack")
        need(found["action_raw"] == raw, "owner_offer_bytes_differ_from_http_original")
        ack = found["ack"]
        need(json.dumps(ack_data, sort_keys=True, separators=(",", ":"), default=str)
            == json.dumps(asdict(ack), sort_keys=True, separators=(",", ":"), default=str),
            "owner_ack_differs_from_exact_http_original_bytes")
        need(row.get("ack_offered") is True, "accepted_owner_ack_not_offered_to_original_client")
        # A received raw heartbeat ACK can be superseded by newer client state.
        # It still proves delivery, but cannot count as an admitted event/grab.
        if action.action_type == "begin_grab" or action.action_id in self.event_action_ids:
            need(found["client_admitted"] is True,
                "event_or_fresh_grab_ack_not_admitted_by_original_client")
        found.update(owner_seen=True, owner_action=action, owner_ack=ack_data)
        if action.action_type != "begin_grab" and action.action_id not in self.event_action_ids:
            if self.recent_state_limit:
                self.recent_state_ids.append(action.action_id)
                while len(self.recent_state_ids) > self.recent_state_limit:
                    old = self.recent_state_ids.popleft()
                    if old not in self.event_action_ids:
                        self.accepted.pop(old, None)
            else:
                self.accepted.pop(action.action_id)
        return action, found

    def pin_event_ids(self, ids):
        need(type(ids) is list and all(type(x) is str for x in ids), "typed_original_event_ids")
        selected = self.event_action_ids | frozenset(ids)
        need(len(selected) <= 800, "bounded_original_event_action_ids")
        for aid in ids:
            found = self.accepted.get(aid)
            need(found is not None and found["client_admitted"] is True,
                "selected_event_original_ack_missing_or_not_client_admitted")
        self.event_action_ids = selected


GRAB_ONSET_NS = 350_000_000
MAXIMUM_DIP_NS = 250_000_000


def transition_stats():
    return dict(excluded_owner_wall_ns=0, intervals=0, observed_demand_ns=0,
        low_speed_ns=0, low_speed_intervals=0, low_speed_run_ns=0,
        maximum_low_speed_run_ns=0, minimum_measured_speed_m_s=None)


def observe_transition(stats, duration_ns, speed, demand):
    stats["excluded_owner_wall_ns"] += duration_ns
    stats["intervals"] += 1
    minimum = stats["minimum_measured_speed_m_s"]
    stats["minimum_measured_speed_m_s"] = speed if minimum is None else min(minimum, speed)
    demanded = demand is not None and demand >= .10
    poor = demanded and speed < .2 * demand
    stats["observed_demand_ns"] += duration_ns if demanded else 0
    stats["low_speed_ns"] += duration_ns if poor else 0
    stats["low_speed_intervals"] += int(poor)
    stats["low_speed_run_ns"] = stats["low_speed_run_ns"] + duration_ns if poor else 0
    stats["maximum_low_speed_run_ns"] = max(stats["maximum_low_speed_run_ns"], stats["low_speed_run_ns"])


class WindowState:
    """One source window; trajectory arrays are discarded as soon as it closes."""
    def __init__(self, index, origin_ns, demanded_span, timing_limits=None, scope=LEGACY_WINDOW_P99):
        need(scope in (LEGACY_WINDOW_P99, FULL_SUPPORTED_P99), "unknown_g4_timing_scope")
        self.scope = scope
        self.timing_limits = timing_limits if timing_limits is not None else dict(work_ns=65_000_000, p99_ns=50_000_000, start_gap_ns=65_000_000)
        self.index = int(index)
        self.begin_ns = int(origin_ns) + self.index * WINDOW_NS
        self.end_ns = self.begin_ns + WINDOW_NS
        self.demanded_span = demanded_span
        self.input_count = 0
        self.draw_times, self.draw_last = [], None
        self.goal_rows = {s: [] for s in ("left", "right")}
        self.goal_hash = {s: hashlib.sha256() for s in ("left", "right")}
        self.goal_count = defaultdict(int)
        self.witness_hash = {s: hashlib.sha256() for s in ("left", "right")}
        self.witness_count = defaultdict(int)
        self.points = {s: [] for s in ("left", "right")}
        self.fit_points = {s: [] for s in ("left", "right")}
        self.head_min, self.head_max = [math.inf, math.inf], [-math.inf, -math.inf]
        self.base_min, self.base_max = [math.inf] * 3, [-math.inf] * 3
        self.yaw_velocity_max = 0.0
        self.torso_velocity_min, self.torso_velocity_max = math.inf, -math.inf
        self.owner_cycles = self.collision_cycles = 0
        self.timing_work, self.timing_gaps = [], []
        self.supported_timing_work = []
        self.eligible_ns, self.low_speed_ns = defaultdict(int), defaultdict(int)
        self.motion_intervals = {s: [] for s in ("left", "right")}
        self.ambiguous_intervals = defaultdict(int)
        self.grab_onset_transition = {s: transition_stats() for s in ("left", "right")}
        self._report = None

    def add_input(self):
        self.input_count += 1

    def add_draw(self, source_ns, key):
        if key == self.draw_last:
            return
        self.draw_last = key
        self.draw_times.append(int(source_ns))

    def add_goal(self, side, row, witnessed):
        identity = int(row["sequence"]), int(row["source_original_ns"])
        raw = struct.pack("<qq", *identity)
        self.goal_hash[side].update(raw)
        self.goal_count[side] += 1
        self.goal_rows[side].append(row)
        if witnessed:
            self.witness_hash[side].update(raw)
            self.witness_count[side] += 1

    def add_point(self, side, source_lo, source_hi, row):
        # A sample with source-clock uncertainty crossing a window edge stays
        # in the global trajectory, but cannot inflate a local window result.
        if source_lo < self.begin_ns or source_hi >= self.end_ns:
            return
        self.points[side].append((int(row["original_ns"]),
            np.asarray(row["wrists_relative"][side], dtype=float).copy()))

    def add_axes(self, row):
        body = row["body_measured"]
        for axis in (0, 1):
            self.head_min[axis] = min(self.head_min[axis], float(body[0, 14 + axis]))
            self.head_max[axis] = max(self.head_max[axis], float(body[0, 14 + axis]))
        base = np.asarray(row["base_world"][:3], dtype=float)
        for axis in range(3):
            self.base_min[axis] = min(self.base_min[axis], float(base[axis]))
            self.base_max[axis] = max(self.base_max[axis], float(base[axis]))
        self.yaw_velocity_max = max(self.yaw_velocity_max, abs(float(row["qvel"][5])))
        self.torso_velocity_min = min(self.torso_velocity_min, float(body[1, 16]))
        self.torso_velocity_max = max(self.torso_velocity_max, float(body[1, 16]))

    def add_interval(self, side, wall_ns, speed_m_s, demand_speed, local_eligible):
        poor = demand_speed is not None and speed_m_s < .2 * demand_speed
        if local_eligible:
            self.eligible_ns[side] += int(wall_ns)
            if poor:
                self.low_speed_ns[side] += int(wall_ns)
            self.motion_intervals[side].append((int(wall_ns), float(speed_m_s)))

    def add_timing(self, work_ns, gap_ns, supported=True):
        self.timing_work.append(int(work_ns))
        if supported:self.supported_timing_work.append(int(work_ns))
        if gap_ns is not None:
            self.timing_gaps.append(int(gap_ns))

    def add_fit_point(self, side, source_lo, source_hi, stamp, position):
        # Response carry is for fit only, never local excursion or continuity.
        if source_hi < self.begin_ns - FIT_CARRY_NS or source_lo > self.end_ns + FIT_CARRY_NS:
            return
        points = self.fit_points[side]
        if not points or points[-1][0] != stamp:
            points.append((int(stamp), np.asarray(position, dtype=float).copy()))

    @staticmethod
    def endpoint_fit(times, points, goals):
        """Use the current normal-course uncertain-endpoint oracle unchanged."""
        if len(times) < 3 or len(goals) < 10:
            return {k: None for k in ("earliest_ns", "latest_ns")}
        from qualify_record import endpoint_fit
        return endpoint_fit(times, points, goals)

    def finalize(self, maximum_low_run_ns):
        if self._report is not None:
            return self._report
        checks = {}
        gaps = np.diff([self.begin_ns, *self.draw_times, self.end_ns])
        checks["input_originals_present"] = self.input_count > 0
        checks["display_22p5_submissions_per_s"] = len(self.draw_times) / 30.0 >= 22.5
        checks["display_p99_notice_gap_150ms_max250ms"] = bool(
            len(gaps) and np.quantile(gaps, .99) <= 150_000_000
            and int(np.max(gaps)) <= 250_000_000)
        checks["supported_owner_cycles_present"] = self.owner_cycles > 0
        checks["collision_cycle_join_complete"] = self.owner_cycles == self.collision_cycles
        work = np.asarray(self.timing_work, dtype=np.int64)
        starts = np.asarray(self.timing_gaps, dtype=np.int64)
        local_work = work if self.scope == LEGACY_WINDOW_P99 else np.asarray(self.supported_timing_work, dtype=np.int64)
        local_p99_pass = bool(len(local_work) and np.quantile(local_work, .99) <= self.timing_limits["p99_ns"])
        if self.scope == LEGACY_WINDOW_P99:
            checks["supported_work_p99_50ms"] = local_p99_pass
        checks["supported_work_max"+str(self.timing_limits["work_ns"]//1_000_000)+"ms"] = bool(len(work) and int(np.max(work)) <= self.timing_limits["work_ns"])
        checks["supported_start_spacing"+str(self.timing_limits["start_gap_ns"]//1_000_000)+"ms"] = bool(len(starts) and int(np.max(starts)) <= self.timing_limits["start_gap_ns"])
        arms = {}
        for side in ("left", "right"):
            goals = self.goal_rows[side]
            points = self.points[side]
            response = self.fit_points[side]
            fit = self.endpoint_fit([x[0] for x in response], [x[1] for x in response], goals)
            eligible, bad = self.eligible_ns[side], self.low_speed_ns[side]
            fraction = None if eligible == 0 else bad / eligible
            checks[side + "_source_controls_joined"] = bool(
                self.goal_count[side] >= 10
                and self.goal_count[side] == self.witness_count[side]
                and self.goal_hash[side].digest() == self.witness_hash[side].digest())
            checks[side + "_eligible_demand_at_least2s"] = eligible >= 2_000_000_000
            checks[side + "_S10_low_speed_fraction_at_most3pct"] = (
                eligible > 0 and bad <= .03 * eligible)
            checks[side + "_S10_maximum_dip250ms"] = maximum_low_run_ns[side] <= MAXIMUM_DIP_NS
            speeds = [x[1] for x in self.motion_intervals[side]]
            checks[side + "_peak_speed150mm_s"] = bool(speeds and max(speeds) >= .15)
            checks[side + "_time_above100mm_s"] = (
                sum(x[0] for x in self.motion_intervals[side] if x[1] > .10) > 1_000_000_000)
            checks[side + "_source_fit350ms_RMS50mm"] = all(
                fit[k] is not None and fit[k]["delay_ns"] < 350_000_000 and fit[k]["rms_m"] <= .05
                for k in ("earliest_ns", "latest_ns"))
            positions = np.asarray([x[1] for x in points], dtype=float)
            span = float(np.linalg.norm(np.ptp(positions, axis=0))) if len(positions) >= 2 else 0.0
            requested = float(self.demanded_span[side])
            checks[side + "_excursion250mm_80pct"] = span >= max(.25, .8 * requested)
            arms[side] = dict(requested_span_m=requested, measured_excursion_m=span,
                admitted_controls=self.goal_count[side], eligible_ns=eligible, low_speed_ns=bad,
                low_speed_fraction=fraction, maximum_low_speed_run_ns=maximum_low_run_ns[side],
                measured_samples=len(points), fit_response_samples=len(response), endpoint_fit=fit,
                ambiguous_intervals=self.ambiguous_intervals[side],
                grab_onset_transition=self.grab_onset_transition[side].copy())
        checks["both_head_axes_moved"] = all(
            math.isfinite(self.head_min[i]) and self.head_max[i] - self.head_min[i] > .1
            for i in (0, 1))
        base_span = math.sqrt(sum((self.base_max[i] - self.base_min[i]) ** 2 for i in range(3))) \
            if all(math.isfinite(x) for x in self.base_min + self.base_max) else 0.0
        checks["base_translation_and_turn_moved"] = base_span > .1 and self.yaw_velocity_max > .01
        checks["torso_up_and_down_moved"] = self.torso_velocity_max > .001 and self.torso_velocity_min < -.001
        self._report = dict(index=self.index, source_window_s=[30 * self.index, 30 * (self.index + 1)],
            checks={k: bool(v) for k, v in checks.items()}, arms=arms, input_samples=self.input_count,
            software_distinct_frames=len(self.draw_times),
            display_p99_notice_gap_ns=float(np.quantile(gaps, .99)) if len(gaps) else None,
            display_max_notice_gap_ns=int(np.max(gaps)) if len(gaps) else None,
            supported_cycles=self.owner_cycles, collision_cycles=self.collision_cycles,
            supported_work_p99_ns=float(np.quantile(local_work, .99)) if len(local_work) else None,
            supported_work_p99_within_limit=local_p99_pass, timing_scope=self.scope,
            supported_work_max_ns=int(np.max(work)) if len(work) else None,
            supported_start_max_ns=int(np.max(starts)) if len(starts) else None)
        return self._report

def _p99_at_most(count, greater_than_limit):
    if count <= 0:
        return False
    rank = .99 * (count - 1)
    low = math.floor(rank)
    required_le = low + (1 if rank == low else 2)
    return greater_than_limit <= count - required_le

class BrowserState:
    """One-pass browser original reader with a 512-sample input/frame carry."""
    def __init__(self, parent, action_evidence):
        self.parent, self.actions = parent, action_evidence
        self.input_ring = OrderedDict()
        self.capture_ring = OrderedDict()
        self.draw_ring = OrderedDict()
        self.last_input_ns = self.last_draw_ns = 0
        self.last_input = None
        self.input_rows = 0
        self.last_global_draw_key = None
        self.full_draw_count = self.full_gap_count = self.full_gap_over150 = 0
        self.full_gap_max = 0
        self.full_previous_draw_ns = None
        self.full_first_draw_ns = self.full_last_draw_ns = None
        self.x_edges = []
        self.markers = {}
        self.clock_proofs = []
        self.latest_proof = None
        self._proof_keys = set()
        self.row_count = self.raw_bytes = self.next_http = self.next_clock = self.next_session = 0
        self.next_frame_history = self.next_frame_requests = 0
        self.http_rows = self.clock_rows = self.session_rows = 0
        self.checks = dict(browser_original_rows_present=False,
            browser_drain_sequences_complete=True, browser_history_no_loss=True,
            browser_input_times_strict=True, browser_draw_times_strict=True,
            browser_draw_capture_join=True, browser_capture_geometry_join=True,
            browser_capture_dimensions=True, browser_direct_sticks_without_clicks=True,
            browser_current_source_pattern=True, browser_source_duration_7210s=False,
            browser_control_media_join=True, browser_raw_action_receipts_match_owner=True,
            exact_event_schedule_and_recoveries=False, exact_fresh_grabs_per_arm=False,
            owner_generation_sequence_fresh=False, source_window_count=False,
            browser_full_display_rate=False, browser_full_display_notice_gaps=False)
        self.failures = []
        self.start_ns = self.end_ns = self.ready_ns = self.browser_end_ns = None
        self.last_session_epoch = None
        self.action_owner_seen = set()
        self.used_frames = 0
        self.grant_bindings = {s: [] for s in ("left", "right")}
        self.translation_gain = None
        self.attachment = None
        self.arm_phase_policy = getattr(parent, "course", {}).get("periodic_source", {}).get("arm_phase_policy")
        self.arm_pause_at = None
        self.arm_paused_ns = 0
        self.arm_phase_history = deque(maxlen=512)
        self.torso_policy = getattr(parent, "course", {}).get("periodic_source", {}).get("arm_frame_policy")
        self.torso_history = deque(maxlen=512)
        self.torso_origin = self.torso_identity = self.torso_previous = None
        self.stimulus_bases_checked = set()
        self.vector_segments={side:deque(maxlen=2048)for side in ("left","right")}
        self.vector_onset={side:None for side in ("left","right")}
        self.vector_previous={side:None for side in ("left","right")}

    def observe_torso(self, sample, source_ns):
        if self.torso_policy != "original_capture_torso_coherent_v1":return
        from g4_torso import measured_torso,goal_position,goal_orientation
        witness=sample.get("torso")
        need(type(witness)is dict,"original_torso_witness_required")
        key=frame_key(witness.get("reference"));entry=self.capture_ring.get(key)
        need(entry is not None,"original_torso_capture_join")
        capture=entry["capture"];stamp=as_int(capture["source"]["original_ns"],"torso_capture_ns")
        need(as_int(witness.get("source_ns"),"torso_witness_ns")==stamp and entry["received_ns"]<=source_ns,"original_torso_capture_time_identity")
        need(self.latest_proof is not None,"original_torso_clock_proof")
        cp,observed=self.latest_proof;early,late=cp.bounds(stamp,observed)
        need(late<=source_ns and source_ns-early<500_000_000,"original_torso_capture_freshness")
        identity=(capture["model_hash"],capture["mount_hash"],key[2])
        need(self.torso_identity is None or self.torso_identity==identity,"original_torso_identity_stable")
        if self.torso_previous is not None:
            oldstamp,oldkey=self.torso_previous
            before=(self.start_ns is None or source_ns<self.start_ns) and sample.get("phase") in ("disabled","enable_released","enable_wait_ready","enable","calibrating") and all(c.get("grip") is False for c in sample.get("controllers",{}).values()) and len(sample.get("controllers",{}))==2
            after=self.end_ns is not None and source_ns>=self.end_ns and sample.get("phase") in ("end_stop","stopped") and (sample.get("b") is True or sample.get("state",{}).get("stopped") is True)
            need(stamp>=oldstamp and (key==oldkey if stamp==oldstamp else int(key[1])>int(oldkey[1])) and (key[0]==oldkey[0] or (before or after) and stamp>oldstamp),"original_torso_capture_order")
        height=measured_torso(capture)
        need(type(witness.get("height_m"))in(int,float) and math.isfinite(witness["height_m"]) and abs(witness["height_m"]-height)<=1e-10,"original_torso_height_binding")
        if self.torso_origin is None:self.torso_origin=height
        need(type(witness.get("baseline_m"))in(int,float) and math.isfinite(witness["baseline_m"]) and abs(witness["baseline_m"]-self.torso_origin)<=1e-10,"original_torso_baseline_binding")
        self.torso_identity=identity;self.torso_previous=(stamp,key)
        phase=as_int(sample.get("arm_phase_ns"),"torso_arm_phase_ns")/1e9
        goals=sample.get("arm_goals");need(type(goals)is dict,"original_torso_source_goals")
        for side in ("left","right"):
            expected=goal_position(self.parent.course["motif"]["samples"],side,phase);expected[2]+=height-self.torso_origin
            actual=np.asarray(goals[side]["position"],dtype=float)
            need(actual.shape==(3,) and np.isfinite(actual).all() and np.max(abs(actual-expected))<=1e-10,"original_torso_goal_translation")
            from teleop_v2.mapping import quaternion_matrix
            need(np.max(abs(quaternion_matrix(goals[side]["orientation"])-quaternion_matrix(goal_orientation(self.parent.course["motif"]["samples"],side,phase))))<=1e-10,"original_torso_goal_orientation")
        self.torso_history.append((source_ns,height-self.torso_origin))

    def append_vector_demand(self,a,pa,b,pb,la,lb):
        from g4_torso import goal_position
        need(b>a and pb>=pa,"original_torso_vector_order")
        edges=[pa,pb]
        if pb>pa:edges.extend(i/60 for i in range(math.floor(pa*60)+1,math.ceil(pb*60)) if pa<i/60<pb)
        edges=sorted(set(edges))
        pairs=list(zip(edges,edges[1:])) if pb>pa else [(pa,pb)]
        for x,y in pairs:
            wa=a+(x-pa)/(pb-pa)*(b-a) if pb>pa else a
            wb=a+(y-pa)/(pb-pa)*(b-a) if pb>pa else b
            if wb<=wa:continue
            for side in ("left","right"):
                v=(goal_position(self.parent.course["motif"]["samples"],side,y)-goal_position(self.parent.course["motif"]["samples"],side,x))/((wb-wa)/1e9)
                nominal=v.copy();v[2]+=(lb-la)/((b-a)/1e9);speed=float(np.linalg.norm(v));prior=self.vector_previous[side]
                # Capture delivery steps affect demand, never create new onset allowances.
                if np.linalg.norm(nominal)<1e-9:self.vector_onset[side]=None
                elif self.vector_onset[side] is None and speed>=.1 or prior is not None and np.linalg.norm(prior)>=1e-9 and float(nominal@prior)<=0:self.vector_onset[side]=wa
                ready=self.vector_onset[side] is not None and wa>=self.vector_onset[side]+350_000_000-1e-3
                cut=None if self.vector_onset[side] is None else self.vector_onset[side]+350_000_000
                if cut is not None and wa<cut<wb:
                    self.vector_segments[side].append((wa,cut,speed,False));self.vector_segments[side].append((cut,wb,speed,True))
                else:self.vector_segments[side].append((wa,wb,speed,ready))
                self.vector_previous[side]=nominal

    def observe_arm_phase(self, sample, source_ns):
        if self.arm_phase_policy != "original_clutch_pause_resume_at_squeeze_v1":
            return
        moving = all(sample["controllers"][s].get("grip") is True
            and sample["controllers"][s].get("tracked") is True for s in ("left", "right"))
        if source_ns <= self.start_ns:
            expected = 0
        else:
            if not moving and self.arm_pause_at is None:
                self.arm_pause_at = source_ns
            elif moving and self.arm_pause_at is not None:
                self.arm_paused_ns += source_ns - self.arm_pause_at
                self.arm_pause_at = None
            expected = (self.arm_pause_at if self.arm_pause_at is not None else source_ns) - self.start_ns - self.arm_paused_ns
        need(as_int(sample.get("arm_phase_ns"), "original_arm_phase_ns") == expected,
            "original_arm_phase_matches_clutch_and_acquisition_times")
        if self.torso_policy == "original_capture_torso_coherent_v1" and self.arm_phase_history:
            prior_ns,prior_phase=self.arm_phase_history[-1];lift=dict(self.torso_history)
            need(prior_ns in lift and source_ns in lift,"original_torso_vector_carry")
            self.append_vector_demand(prior_ns,prior_phase/1e9,source_ns,expected/1e9,lift[prior_ns],lift[source_ns])
        self.arm_phase_history.append((source_ns, expected))

    def motion_demand(self, curve, side, lo_s, hi_s):
        if lo_s < 0 or hi_s > (getattr(self.parent, "diagnostic_seconds", None) or 7200):
            return None, []
        lo = self.start_ns + round(lo_s * 1e9); hi = self.start_ns + round(hi_s * 1e9)
        if self.torso_policy == "original_capture_torso_coherent_v1":
            import bisect
            rows=list(self.vector_segments[side]);need(rows and rows[0][0]<=lo<=hi<=rows[-1][1],"original_torso_vector_join_carry")
            i=max(0,bisect.bisect_right([x[0]for x in rows],lo)-1);segments=[]
            for a,b,speed,ready in rows[i:]:
                if a>=hi:break
                if b>lo:segments.append(((max(a,lo)-self.start_ns)/1e9,(min(b,hi)-self.start_ns)/1e9,speed,ready))
            demands=[x[2]for x in segments if x[3]and x[2]>=.1]
            return (min(demands)if demands else None),segments
        rows = list(self.arm_phase_history)
        need(rows and rows[0][0] <= lo <= hi <= rows[-1][0], "original_arm_phase_join_carry")
        import bisect
        times = [x[0] for x in rows]
        def phase(stamp):
            i = min(len(rows) - 2, max(0, bisect.bisect_right(times, stamp) - 1))
            a, b = rows[i], rows[i + 1]
            return a[1] + (stamp - a[0]) * (b[1] - a[1]) / (b[0] - a[0])
        edges = [lo, *(stamp for stamp in times if lo < stamp < hi), hi]
        segments = []
        for a, b in zip(edges, edges[1:]):
            pa, pb = phase(a), phase(b)
            if pb <= pa:
                segments.append(((a - self.start_ns) / 1e9, (b - self.start_ns) / 1e9, 0.0, False))
            else:
                rate = (pb - pa) / (b - a)
                segments.extend(((a - self.start_ns + (x * 1e9 - pa) / rate) / 1e9,
                    (a - self.start_ns + (y * 1e9 - pa) / rate) / 1e9, speed * rate, ready)
                    for x, y, speed, ready in _demand_segments(curve, side, pa / 1e9, pb / 1e9))
        demands = [x[2] for x in segments if x[3] and x[2] >= .10]
        return (min(demands) if demands else None), segments

    def _mark(self, marker):
        name = marker.get("name")
        need(type(name) is str and name not in self.markers, "unique_original_browser_marker_required")
        stamp = as_int(marker["original_ns"], "marker_original_ns")
        self.markers[name] = marker
        epoch = marker.get("session_epoch")
        if self.last_session_epoch is None:
            self.last_session_epoch = epoch
        need(epoch == self.last_session_epoch, "one_browser_session_epoch_required")
        if name == "ready":
            self.ready_ns = stamp
        elif name == "motion_start":
            self.start_ns = stamp
            self.parent.set_motion_origin(stamp)
        elif name == "motion_end":
            self.end_ns = stamp
        elif name == "end":
            self.browser_end_ns = stamp

    @staticmethod
    def _expected_sticks(course_s):
        phase = course_s % 20.0
        left = [
            .65 if 11 <= phase < 13 else -.65 if 15 <= phase < 17 else 0.0,
            -.65 if .5 <= phase < 4 else .65 if 6 <= phase < 9.5 else 0.0]
        right = [0.0, -.7 if 1 <= phase < 5 else .7 if 8 <= phase < 12 else 0.0]
        return left, right

    def _sample(self, sample):
        self.input_rows += 1
        source_ns = as_int(sample["source_ns"], "browser_input_source_ns")
        need(source_ns > self.last_input_ns, "browser_input_source_order")
        self.last_input_ns = source_ns
        self.parent.browser_source_high_ns = source_ns
        self.observe_torso(sample, source_ns)
        if self.start_ns is not None:
            self.observe_arm_phase(sample, source_ns)
            t = min(7210.0, max(0.0, (source_ns - self.start_ns) / 1e9))
            left, right = self._expected_sticks(max(0.0, t))
            controllers = sample["controllers"]
            # The prospective driver settles released acquisition before
            # squeezing. Ordinary course controls remain exact; no motion
            # interval earns an exclusion from this phase label.
            if sample.get("phase") in ("paired_tracking_loss", "paired_tracking_restored",
                    "paired_routine_release", "acquire"):
                left, right = [0.0, 0.0], [0.0, 0.0]
            # The exact driver neutralizes that side's stick on tracking loss.
            # This does not exclude any motion interval; only joined original
            # loss/grab actions can do so in _credit_motion_interval.
            if controllers["left"].get("tracked") is False:
                left = [0.0, 0.0]
            if controllers["right"].get("tracked") is False:
                right = [0.0, 0.0]
            self.checks["browser_direct_sticks_without_clicks"] &= all(
                controllers[side].get("stick_pressed") is False for side in ("left", "right"))
            self.checks["browser_current_source_pattern"] &= (
                all(abs(float(a) - float(b)) <= 1e-12 for a, b in zip(controllers["left"]["stick"], left))
                and all(abs(float(a) - float(b)) <= 1e-12 for a, b in zip(controllers["right"]["stick"], right)))
            phase = t % 20.0
            want_x = (t >= 6 and t < 6.1 or t >= 13 and t < 13.1) if t < 20 else any(
                at <= phase < at + .1 for at in (1, 6, 13))
            self.checks["browser_current_source_pattern"] &= sample.get("x") is want_x
            yaw, pitch = .24 * math.sin(t), .15 * math.sin(.7 * t)
            ya, pi = yaw / 2, pitch / 2
            head = [math.cos(ya) * math.sin(pi), math.sin(ya) * math.cos(pi),
                -math.sin(ya) * math.sin(pi), math.cos(ya) * math.cos(pi)]
            self.checks["browser_current_source_pattern"] &= all(
                abs(float(a) - b) <= 1e-12 for a, b in zip(sample["head"]["orientation"], head))
            need(sample.get("l3", False) is False and sample.get("r3", False) is False,
                "direct_stick_course_must_not_click")
            # Browser snapshots keep these values under controllers; also reject any
            # stick-click alias the page might have attached to either controller.
            need(all(c.get("stick_pressed") is False for c in controllers.values()),
                "direct_stick_clicks_unused")
            if sample.get("x") is True and (self.last_input is None or not self.last_input.get("x", False)):
                self.x_edges.append(source_ns)
            wi = _source_window(source_ns, self.start_ns)
            if wi is not None:
                state=self.parent.window(wi);state.add_input()
                if self.torso_policy == "original_capture_torso_coherent_v1":
                    if not hasattr(state,"source_goal_min"):
                        state.source_goal_min={s:np.full(3,np.inf)for s in ("left","right")};state.source_goal_max={s:np.full(3,-np.inf)for s in ("left","right")}
                    for side in ("left","right"):
                        position=np.asarray(sample["arm_goals"][side]["position"])
                        state.source_goal_min[side]=np.minimum(state.source_goal_min[side],position);state.source_goal_max[side]=np.maximum(state.source_goal_max[side],position)
                        state.demanded_span[side]=float(np.linalg.norm(state.source_goal_max[side]-state.source_goal_min[side]))
        self.input_ring[source_ns] = sample
        while len(self.input_ring) > 512:
            self.input_ring.popitem(last=False)
        self.last_input = sample

    def _capture(self, row):
        capture = row["capture"]
        key = frame_key(capture["reference"])
        if key not in self.capture_ring:
            self.capture_ring[key] = dict(received_ns=as_int(row["received_ns"], "capture_received_ns"),
                capture=capture)
            self.parent.verify_capture(capture)
        else:
            prior=self.capture_ring[key]
            need(json.dumps(prior["capture"],sort_keys=True,separators=(",",":"),allow_nan=False)==json.dumps(capture,sort_keys=True,separators=(",",":"),allow_nan=False),"original_capture_duplicate_payload_changed")
            prior["received_ns"]=min(prior["received_ns"],as_int(row["received_ns"],"capture_received_ns"))
        while len(self.capture_ring) > 512:
            self.capture_ring.popitem(last=False)
        for side in ("left", "right"):
            self.checks["browser_capture_dimensions"] &= (
                capture[side]["width"] == 640 and capture[side]["height"] == 400)

    def _draw(self, draw):
        stamp = as_int(draw["finished_ns"], "draw_finished_ns")
        need(stamp >= self.last_draw_ns, "browser_draw_source_order")
        self.last_draw_ns = stamp
        need(type(draw.get("displayed")) is bool, "original_draw_displayed_boolean_required")
        if not draw["displayed"]:
            return
        key = frame_key(draw["reference"])
        first, _ = self.draw_ring.get(key, (stamp, stamp))
        self.draw_ring[key] = (first, stamp)
        while len(self.draw_ring) > 512:
            self.draw_ring.popitem(last=False)
        if key not in self.capture_ring:
            self.checks["browser_draw_capture_join"] = False
        if self.start_ns is not None:
            wi = _source_window(stamp, self.start_ns)
            if wi is not None:
                self.parent.window(wi).add_draw(stamp, key)
        if self.ready_ns is not None and stamp >= self.ready_ns and (
                self.browser_end_ns is None or stamp <= self.browser_end_ns):
            if key != self.last_global_draw_key:
                if self.full_previous_draw_ns is not None:
                    gap = stamp - self.full_previous_draw_ns
                    self.full_gap_count += 1
                    self.full_gap_over150 += gap > 150_000_000
                    self.full_gap_max = max(self.full_gap_max, gap)
                else:
                    self.full_first_draw_ns = stamp
                    self.full_gap_count += 1
                    gap = stamp - self.ready_ns
                    self.full_gap_over150 += gap > 150_000_000
                    self.full_gap_max = max(self.full_gap_max, gap)
                self.full_draw_count += 1
                self.full_previous_draw_ns = stamp
                self.full_last_draw_ns = stamp
                self.last_global_draw_key = key

    def process_row(self, row):
        self.row_count += 1
        original_ns = as_int(row["original_ns"], "browser_snapshot_ns")
        self.last_state = row.get("state", {})
        if self.row_count > 1:
            need(original_ns > self._last_row_ns, "browser_snapshot_times_strict")
        self._last_row_ns = original_ns
        self.checks["browser_original_rows_present"] = True
        if row.get("errors") or row.get("probe_errors"):
            self.checks["browser_history_no_loss"] = False
        for name in ("frameHistory", "frameRequests"):
            history = row.get(name, {})
            if history.get("dropped", 0) != 0:
                self.checks["browser_history_no_loss"] = False
        for name, expected, attr in (("frameHistory", self.next_frame_history, "next_frame_history"),
                                     ("frameRequests", self.next_frame_requests, "next_frame_requests")):
            history = row.get(name, {})
            start, end, rows = int(history.get("start", -1)), int(history.get("end", -1)), history.get("rows", [])
            if start != expected or end != start + len(rows) or int(history.get("dropped", 0)) != 0:
                self.checks["browser_drain_sequences_complete"] = False
            setattr(self, attr, end)
        if row.get("sessions", {}).get("eventsDropped", 0) != 0:
            self.checks["browser_history_no_loss"] = False
        clocks = row.get("clocks", {})
        sessions = row.get("session_events", {})
        http = row.get("http", {})
        for section, expected in ((clocks, self.next_clock), (sessions, self.next_session),
                                  (http, self.next_http)):
            start, end, rows = int(section.get("start", -1)), int(section.get("end", -1)), section.get("rows", [])
            if start != expected or end != start + len(rows) or int(section.get("dropped", 0)) != 0:
                self.checks["browser_drain_sequences_complete"] = False
        self.next_clock = int(clocks.get("end", self.next_clock))
        self.next_session = int(sessions.get("end", self.next_session))
        if int(http.get("remaining", 0)) != 0 or int(http.get("counts", {}).get("historyDropped", 0)) != 0:
            self.checks["browser_history_no_loss"] = False
        self.next_http = int(http.get("end", self.next_http))
        self.clock_rows += len(clocks.get("rows", []))
        self.session_rows += len(sessions.get("rows", []))
        self.http_rows += len(http.get("rows", []))
        proof_data = row.get("clock_proof")
        if proof_data:
            import qualify_record as normal
            cp = normal.js_proof(proof_data)
            need(cp.established_ns <= original_ns <= cp.expires_ns, "browser_clock_proof_live_at_original")
            self.latest_proof = (cp, original_ns)
            key = tuple(proof_data.get(k) for k in ("epoch", "lower", "upper", "established", "expires", "drift"))
            if not self.clock_proofs or key != self._proof_keys:
                self._proof_keys = key
                self.clock_proofs.append((cp, original_ns))
                # Proofs expire in owner-local time. Retain a bounded overlap
                # long enough to map records already in the owner iterator.
                cutoff = cp.established_ns - 10_000_000_000
                while len(self.clock_proofs) > 1 and self.clock_proofs[0][0].expires_ns < cutoff:
                    self.clock_proofs.pop(0)
                need(len(self.clock_proofs) <= 512, "browser_clock_proof_carry_bound")
        for marker in row.get("markers", []):
            self._mark(marker)
        if "translation_gain" in row:
            if self.translation_gain is None:
                self.translation_gain = float(row["translation_gain"])
                self.attachment = np.asarray(row["attachment"], dtype=float)
            else:
                need(self.translation_gain == float(row["translation_gain"])
                    and np.array_equal(self.attachment, np.asarray(row["attachment"], dtype=float)),
                    "browser_mapping_parameters_changed")
        for binding in row.get("grant_bindings", []):
            side = binding.get("side")
            need(side in self.grant_bindings, "grant_binding_arm_required")
            self.grant_bindings[side].append(binding)
        # Parse the bounded action receipts before advancing the owner stream.
        for event in http.get("rows", []):
            self.actions.consume(event)
        if row.get("selected_event_action_ids"):
            self.actions.pin_event_ids(row["selected_event_action_ids"])
        # Capture metadata is delivered before validating inputs that cite it;
        # original capture/input/draw timestamps and owner joins remain intact.
        for capture in row.get("captures", []):
            self._capture(capture)
        for sample in row.get("samples", []):
            self._sample(sample)
        for draw in row.get("draws", []):
            self._draw(draw)
        self.parent.advance_owner(self.owner_cutoff_ns(original_ns))
        owner_watermark = self.parent.owner_source_max
        if owner_watermark is not None:
            self.parent._finalize_windows(min(original_ns, owner_watermark))

    def owner_cutoff_ns(self, source_now_ns):
        if not self.clock_proofs:
            return None
        import qualify_record as normal
        cp = self.latest_proof[0]
        marker = dict(original_ns=int(source_now_ns), clock_proof=dict(epoch=cp.clock_epoch,
            lower=str(cp.offset_lower_ns), upper=str(cp.offset_upper_ns),
            established=str(cp.established_ns), expires=str(cp.expires_ns), drift=cp.drift_ppm))
        lo, hi = normal.inverse_marker(marker)
        # Read owner rows only while the current source proof can conservatively
        # map their original times. The input/frame rings provide ample join
        # carry; advancing into unmapped future owner time would be unsound.
        # A browser row may contain an offer whose owner ACK is still in
        # flight. Carry owner decoding behind the raw browser receipt drain;
        # missing ACKs still fail when this bounded lookahead is exhausted.
        return lo - MOTION_JOIN_DELAY_NS

    def match_intent(self, owner_row, wire, proof):
        source_ns = int(wire.source_time_ns)
        need(wire.clock_epoch == proof.clock_epoch
            and wire.robot_id == self.parent.owner_robot_id
            and wire.participant_id == self.parent.owner_participant_id,
            "admitted_intent_original_robot_participant_and_clock_identity")
        sample = self.input_ring.get(source_ns)
        need(sample is not None, "admitted_intent_missing_original_browser_input")
        need(as_int(sample["source_ns"], "input_source_ns") == source_ns,
            "admitted_intent_input_source_identity")
        received = as_int(owner_row["received_ns"], "intent_received_ns")
        mapped = proof.map(source_ns, received)
        need(mapped.latest_ns <= received and received - mapped.earliest_ns < 200_000_000,
            "admitted_intent_original_200ms_source_freshness")
        presented = sample.get("presented_frame")
        need(presented is not None,
            "admitted_intent_original_presentation_required")
        ref = frame_key(presented["reference"])
        wire_ref = (wire.frame_epoch, wire.frame_id, wire.profile_hash)
        need(ref == wire_ref and int(presented["presented_ns"]) == wire.presented_ns
            and int(presented["valid_until_ns"]) == wire.presentation_valid_until_ns,
            "admitted_intent_exact_input_presentation_identity")
        shown = proof.map(wire.presented_ns, received)
        need(wire.presented_ns <= source_ns < wire.presentation_valid_until_ns
            and shown.latest_ns <= received, "admitted_intent_original_presentation_freshness")
        need(wire.state_binding is not None and owner_row.get("state_witness_adopted") is True,
            "admitted_intent_original_state_witness")
        state_keys = ("tracking:" + wire.channel, "grip:" + wire.channel, "focus:global")
        state_rows = []
        for key in state_keys:
            eligible = [value for value in self.parent.owner_state_history[key]
                if value["source_ns"] <= source_ns and value["received_ns"] <= received]
            state_rows.append(eligible[-1] if eligible else None)
        latest_rows = [self.parent.owner_state_actions.get(key) for key in state_keys]
        need(all(value is not None and value["pressed"] is True for value in state_rows)
            and all(value is not None and value["pressed"] is True for value in latest_rows)
            and tuple(int(value["edge_generation"]) for value in state_rows)
                == tuple(int(x) for x in wire.state_binding)
            and tuple(int(value["edge_generation"]) for value in latest_rows)
                == tuple(int(x) for x in wire.state_binding),
            "admitted_intent_state_binding_matches_original_accepted_state_actions")
        input_state = sample.get("state", {})
        input_stamp = input_state.get("stamp", {})
        side_index = 0 if wire.channel == "left" else 1
        need(sample.get("focus") is True
            and sample["controllers"][wire.channel].get("tracked") is True
            and sample["controllers"][wire.channel].get("grip") is True
            and as_int(input_state["grabGenerations"][side_index], "input_grab_generation")
                == wire.grab_generation
            and input_stamp.get("session_epoch") == wire.session_epoch
            and as_int(input_stamp["stop_generation"], "input_stop_generation") == wire.stop_generation
            and input_stamp.get("config_hash") == wire.config_hash
            and input_stamp.get("model_hash") == wire.model_hash
            and as_int(input_stamp["scene_revision"], "input_scene_revision") == wire.scene_revision
            and as_int(input_stamp["calibration_revision"], "input_calibration_revision")
                == wire.calibration_revision,
            "admitted_intent_input_acquired_state_stamp_matches_original_wire")
        key = wire_ref
        capture_row = self.capture_ring.get(key)
        draw_times = self.draw_ring.get(key)
        need(capture_row is not None and draw_times is not None
            and draw_times[0] <= wire.presented_ns,
            "admitted_intent_exact_draw_capture_join")
        capture, capture_ns = capture_row["capture"], capture_row["received_ns"]
        capture_source = as_int(capture["source"]["original_ns"], "capture_source_ns")
        need(capture["source"]["clock_epoch"] == "local-monotonic" and capture_source <= received
            and received - capture_source < 500_000_000
            and capture_ns <= wire.presented_ns,
            "admitted_intent_capture_original_500ms_freshness")
        capture_mapped = proof.map(capture_ns, received)
        need(capture_mapped.latest_ns <= received,
            "admitted_intent_capture_delivery_clock_map")
        side = wire.channel
        grant_candidates = []
        for binding in self.grant_bindings[side]:
            entry = self.actions.accepted.get(binding["action_id"])
            if entry is None:
                continue
            action = entry["action"]
            if action.action_type == "begin_grab" and action.source_time_ns <= source_ns:
                grant_candidates.append((action.source_time_ns, binding, entry))
        need(grant_candidates, "admitted_intent_current_grab_binding_required")
        _, binding, _ = max(grant_candidates, key=lambda item: item[0])
        import teleop_v2.mapping as mapping
        controller = sample["controllers"][side]["pose"]
        if self.torso_policy == "original_capture_torso_coherent_v1":
            stimulus=binding.get("stimulus_basis");need(type(stimulus)is dict,"original_stimulus_basis_required")
            bid=binding["action_id"]
            if bid not in self.stimulus_bases_checked:
                initial=self.input_ring.get(as_int(stimulus.get("source_ns"),"stimulus_basis_source_ns"))
                need(initial is not None and stimulus["controller_anchor"]==initial["controllers"][side]["pose"] and stimulus["source_goal"]==initial["arm_goals"][side],"original_stimulus_basis_input_binding")
                self.stimulus_bases_checked.add(bid);need(len(self.stimulus_bases_checked)<=200,"bounded_stimulus_bases")
            request=binding.get("request_basis")
            need(type(request)is dict and request.get("action_id")==binding["action_id"] and as_int(request.get("source_ns"),"grab_request_source_ns")==self.actions.accepted[binding["action_id"]]["action"].source_time_ns and request.get("rotation_bx")==binding["rotation_bx"],"original_grab_request_basis_binding")
            source0=stimulus["source_goal"];control0=stimulus["controller_anchor"];rotation=np.asarray(stimulus["rotation_bx"])
            c=mapping.quaternion_matrix(controller["orientation"]);cstart=mapping.quaternion_matrix(control0["orientation"])
            pattern=np.asarray(source0["position"])+self.translation_gain*rotation@(np.asarray(controller["position"])+c@self.attachment-np.asarray(control0["position"])-cstart@self.attachment)
            orientation=rotation@c@cstart.T@rotation.T@mapping.quaternion_matrix(source0["orientation"])
            need(np.max(abs(pattern-np.asarray(sample["arm_goals"][side]["position"])))<=1e-8 and np.max(abs(orientation-mapping.quaternion_matrix(sample["arm_goals"][side]["orientation"])))<=1e-8,"original_stimulus_controller_goal_binding")
        anchor = binding["anchor"]
        c0 = binding["controller_anchor"]
        basis = np.asarray(binding["rotation_bx"], dtype=float)
        cmat = mapping.quaternion_matrix(controller["orientation"])
        c0mat = mapping.quaternion_matrix(c0["orientation"])
        amat = mapping.quaternion_matrix(anchor["orientation"])
        attachment = self.attachment
        expected_pos = np.asarray(anchor["position"], dtype=float) + self.translation_gain * basis @ (
            np.asarray(controller["position"], dtype=float) + cmat @ attachment
            - np.asarray(c0["position"], dtype=float) - c0mat @ attachment)
        expected_rot = basis @ cmat @ c0mat.T @ basis.T @ amat
        actual_rot = mapping.quaternion_matrix(wire.orientation)
        need(np.linalg.norm(expected_pos - np.asarray(wire.position)) <= 1e-8
            and np.max(np.abs(expected_rot - actual_rot)) <= 1e-8,
            "admitted_intent_exact_controller_mapping")
        window_index = _source_window(source_ns, self.start_ns)
        if window_index is not None:
            goal = dict(sequence=int(wire.sequence), source_original_ns=source_ns,
                source_time_ns=source_ns, presented_ns=int(wire.presented_ns),
                earliest_ns=int(mapped.earliest_ns), latest_ns=int(mapped.latest_ns),
                position=list(wire.position), orientation=list(wire.orientation),
                frame_reference=list(wire_ref))
            self.parent.window(window_index).add_goal(side, goal, witnessed=True)
        self.used_frames += 1
        return dict(source_ns=source_ns, source_window=window_index, frame_reference=list(wire_ref))

def _validate_course_inputs(course_path, candidate, minimal):
    sys.path[:0] = [str(Path(minimal).resolve()), str(Path(candidate).resolve() / "src"),
        str(Path(candidate).resolve() / "tools")]
    import g4_campaign as g4
    import moving_endurance
    import route_endurance
    g4_course = json_file(course_path)
    need(g4.validate_course(g4_course) is True, "exact_g4_course_required")
    need(g4_course.get("resource_bounds") == g4.RESOURCE_BOUNDS,
        "exact_g4_resource_bounds_required")
    expected = dict(cold_starts=30, initial_grabs_per_arm=1,
        paired_tracking_recoveries=50, paired_routine_regrabs=49,
        fresh_grab_acks_per_arm=100, motion_seconds=7200,
        owner_session_seconds=7350, windows_30s=240)
    need(g4_course.get("expected") == expected, "exact_g4_expected_counts_required")
    need(len(g4_course.get("windows_s", [])) == WINDOW_COUNT
        and g4_course["windows_s"] == [[30 * i, 30 * (i + 1)] for i in range(WINDOW_COUNT)],
        "exact_240_half_open_source_windows_required")
    retention_ref = g4_course.get("retention_source")
    motif_ref = g4_course.get("motif_source")
    need(type(retention_ref) is dict and type(motif_ref) is dict,
        "course_retention_and_motif_references_required")
    retention_path = regular(retention_ref["path"], "regular_g4_retention_required")
    retention_sha = digest(retention_path)
    need(retention_sha == retention_ref["sha256"], "g4_retention_source_hash_mismatch")
    retention = route_endurance.load_g4_retention(retention_path, retention_sha,
        session_seconds=7350)
    need(retention["motion_seconds"] == 7200 and (retention["complete_originals_required"] is True or retention.get("retention_mode") == "rolling60"),
        "exact_full_original_retention_required")
    motif_path = regular(motif_ref["path"], "regular_g4_motif_required")
    need(digest(motif_path) == motif_ref["sha256"], "g4_motif_source_hash_mismatch")
    need(json_file(motif_path) == g4_course["motif"], "course_motif_differs_from_original_source")
    from runtime import configuration
    cfg = configuration(Path(candidate).resolve())
    _, body, dynamics, _ = cfg.load()
    plant = cfg.plant()
    need(g4_course["motif"].get("configuration_identity") == cfg.identity
        and g4_course["motif"].get("model_identity") == plant.model.identity,
        "g4_course_current_configuration_and_model_identity_required")
    demand = _demand_curve(g4_course)
    spans = _window_demand_spans(g4_course)
    return g4_course, retention, retention_path, cfg, body, dynamics, plant, demand, spans

class CampaignReader:
    def __init__(self, runtime, candidate, course_path, browser_dir, resources_path):
        self.online = None
        self.runtime = Path(runtime).resolve()
        self.candidate = Path(candidate).resolve()
        self.course_path = Path(course_path).resolve()
        self.browser_dir = Path(browser_dir).resolve()
        self.resources_path = Path(resources_path).resolve()
        self.minimal = Path(__file__).resolve().parent
        (self.course, self.retention, self.retention_path, self.cfg, self.body,
            self.dynamics, self.plant, self.demand, self.demand_spans) = _validate_course_inputs(
                self.course_path, self.candidate, self.minimal)
        from teleop_v2.timing_policy import timing_limits
        self.timing_limits = timing_limits(self.cfg.load()[0].raw)
        self.timing_scope = timing_scope(self.course)
        import qualify_record as normal
        from teleop_v2.actions import decode_action, decode_ack
        self.normal = normal
        self.action_evidence = ActionEvidence(decode_action, decode_ack)
        self.browser = BrowserState(self, self.action_evidence)
        self.origin_ns = None
        self.browser_source_high_ns = None
        self.owner_source_high_ns = None
        self.windows = {}
        self.window_reports = []
        self.next_window_to_finalize = 0
        self.global_low_run = defaultdict(int)
        self.global_low_run_max = defaultdict(int)
        self.global_eligible_ns = defaultdict(int)
        self.global_low_ns = defaultdict(int)
        self.owner_checks = dict(
            original_records_serial_complete=True, producer_writer_accounting=False,
            complete_physics_and_cycles=False, physics_advances_exact2ms=False,
            boundary_records_exact=True, measured_state_finite=True,
            current_joint_position_velocity_effort=True,
            current_original_200ms_and_feedback250ms=True,
            current_collision_clear_coverage120ms=True,
            measured_raw_position_velocity_binding=True, measured_raw_effort_binding=True,
            acquired_motor_off_force_exactly_zero=True, owner_motion_clock_mapping_complete=True,
            no_owner_fault_or_collision_hold=True,
            exact_cycle_final_step_binding=True, selected_timing_accounting=False,
            exact_owner_source_and_profile=True, exact_close_cleanup=False)
        self.owner_counts = dict(records=0, physics_steps=0, cycles=0,
            action_rows=0, admitted_intents=0, collision_samples=0, boundaries=0)
        self.streams = {}
        self.physics_dtype = None
        self.current_cycle_rows = []
        self.current_cycle_events = []
        self.last_physics = None
        self.last_cycle_id = None
        self.last_cycle_sample = None
        self.recent_owner = OrderedDict()
        self.pending_captures = OrderedDict()
        self.collision_history = []
        self.session_epochs = set()
        self.sequence_last = 0
        self.file_hashes = {}
        self.timing = None
        self.close = None
        self.manifest = None
        self.runtime_inputs = []
        self.records_iter = None
        self.record_buffer = None
        self.record_buffer_data = None
        self.descriptor_ids = {}
        self.stream_names = set()
        self.boundary_stream_id = None
        self.cycle_stream_id = None
        self.action_stream_id = None
        self.event_stream_id = None
        self.pending_boundary_revision = None
        self.previous_physics = None
        self.previous_owner_bounds = None
        self.current_cycle_index = None
        self.current_cycle_count = 0
        self.current_cycle_supported = False
        self.current_cycle_passive = True
        self.current_cycle_first = None
        self.current_cycle_rows = []
        self.previous_cycle_final = None
        self.owner_action_proof = None
        self.owner_robot_id = self.owner_participant_id = None
        self.owner_motion_first_bounds = None
        self.owner_motion_last_bounds = None
        self.owner_source_min = None
        self.owner_source_max = None
        self.owner_action_evidence = OrderedDict()
        self.owner_state_actions = {}
        self.owner_state_history = defaultdict(lambda: deque(maxlen=512))
        self.motion_last = None
        self.fit_history = deque(maxlen=32)
        self.motion_pending = deque()
        self.motion_exclusions = {s: [] for s in ("left", "right")}
        self.motion_open_loss = {}
        self.motion_grab_generation = {}
        self.motion_onsets = {s: [] for s in ("left", "right")}
        self.grab_onset_transition = {s: transition_stats() for s in ("left", "right")}
        self.motion_interval_count = 0
        self.grab_rows = {s: [] for s in ("left", "right")}
        self.accepted_intents = self.rejected_intents = 0
        self.boundary_failures = []
        self.collision_history = OrderedDict()
        self.collision_seen_cycles = 0
        self.low_run_open = defaultdict(bool)
        self.resource_rows = 0
        self.resource_max = dict(processes=0, threads=0, rss_bytes=0, interval_ns=0)
        self.resource_identities = {}
        self.final_browser = None
        self.original_stats = {}
        self.file_stats = {}
        self.motor_off_seen = False
        self.record_serial = 0
        self.boundary_by_revision = OrderedDict()
        self.checked_collision_cycles = set()
        self.collision_valid_cycles = set()
        self.timing = TimingAudit(self)

    def window(self, index):
        index = int(index)
        need(0 <= index < WINDOW_COUNT, "source_window_index_out_of_range")
        if index not in self.windows:
            self.windows[index] = WindowState(index, self.origin_ns, self.demand_spans[index], self.timing_limits, self.timing_scope)
            for lo, hi, stamp, relative in self.fit_history:
                for i, side in enumerate(("left", "right")):
                    self.windows[index].add_fit_point(side, lo, hi, stamp, relative[i])
        return self.windows[index]

    def set_motion_origin(self, source_ns):
        need(self.origin_ns is None, "single_original_motion_start_required")
        self.origin_ns = int(source_ns)

    def _verify_geometry(self, capture, original):
        key = frame_key(capture["reference"])
        stamp = as_int(capture["source"]["original_ns"], "capture_source_original_ns")
        base = np.asarray(capture["base_world"], dtype=float).reshape(4, 4)
        raw_base = np.asarray(original["base_world"], dtype=float)
        wrists = {side: (np.asarray(pos, dtype=float), np.asarray(rot, dtype=float).reshape(3, 3))
            for side, pos, rot in capture["wrists_world"]}
        good = (np.max(np.abs(base[:3, 3] - raw_base[:3])) <= 1e-9
            and np.max(np.abs(base[:3, :3] - raw_base[3:].reshape(3, 3))) <= 1e-9)
        for index, side in enumerate(("left", "right")):
            good &= np.max(np.abs(wrists[side][0] - original["wrists_world"][index, :3])) <= 1e-9
            good &= np.max(np.abs(wrists[side][1] - original["wrists_world"][index, 3:].reshape(3, 3))) <= 1e-9
        need(bool(good), "capture_original_measured_geometry_mismatch:" + repr(key))
        return True

    def verify_capture(self, capture):
        stamp = as_int(capture["source"]["original_ns"], "capture_source_original_ns")
        original = self.recent_owner.get(stamp)
        if original is None:
            need(len(self.pending_captures) < 512, "bounded_pending_capture_geometry")
            self.pending_captures[stamp] = capture
        else:
            self._verify_geometry(capture, original)

    def _owner_source_bounds(self, owner_ns):
        if not self.browser.clock_proofs:
            return None
        return self.normal.map_original(int(owner_ns), self.browser.clock_proofs)

    def _check_pending_captures(self, row):
        stamp = int(row["original_ns"])
        for source_ns in list(self.pending_captures):
            if source_ns == stamp:
                capture = self.pending_captures.pop(source_ns)
                self._verify_geometry(capture, row)
            elif source_ns < stamp:
                raise ValueError("capture_original_measured_sample_missing:" + str(source_ns))

    def _record_time(self, stream, raw, descriptor, decoded=None):
        name = descriptor["name"]
        if descriptor.get("metadata", {}).get("encoding") == "complete-body-physics-fixed-layout-v1":
            from teleop_v2.body_physics_record import dtype_for
            row = np.frombuffer(raw, dtype=dtype_for(30, 29, 23), count=1)[0]
            return int(row["times"][0])
        if name == "minimal-interval-boundaries":
            return int(np.frombuffer(raw, dtype="<i8", count=5)[4])
        if name in ("browser-actions", "runtime-events", "minimal-cycle-complete"):
            row = pickle.loads(raw) if decoded is None else decoded
            if name == "browser-actions":
                return as_int(row.get("received_ns", 0), "owner_action_record_time")
            if name == "minimal-cycle-complete":
                return as_int(row.get("loop_completed_ns", 0), "owner_cycle_record_time")
            event = row.get("event", {})
            for key in ("original_ns", "checked_ns", "now_ns", "received_ns"):
                value = event.get(key, row.get(key))
                if value is not None:
                    return as_int(value, "owner_runtime_event_time")
        return None

    def advance_owner(self, cutoff_ns):
        if cutoff_ns is None or self.records_iter is None:
            return
        while True:
            if self.record_buffer is None:
                try:
                    self.record_buffer = next(self.records_iter)
                except StopIteration:
                    return
            serial, stream_id, raw = self.record_buffer
            descriptor = self.descriptor_ids.get(stream_id)
            # Registration is itself an original record and is safe to process
            # before the first browser/owner timestamp.
            if stream_id == 0 or descriptor is None:
                self._process_record(serial, stream_id, raw)
                self.record_buffer = None
                self.record_buffer_data = None
                continue
            name = descriptor["name"]
            decoded = self.record_buffer_data
            if name in ("browser-actions", "runtime-events", "minimal-cycle-complete"):
                if decoded is None:
                    decoded = pickle.loads(raw)
                    self.record_buffer_data = decoded
            stamp = self._record_time(stream_id, raw, descriptor, decoded)
            if stamp is not None and stamp > int(cutoff_ns):
                return
            self._process_record(serial, stream_id, raw, decoded)
            self.record_buffer = None
            self.record_buffer_data = None

    def _process_record(self, serial, stream_id, raw, decoded=None):
        from teleop_v2.body_physics_record import SCHEMA, decode
        self.record_serial += 1
        need(serial == self.record_serial, "original_record_serial_contiguous")
        if stream_id == 0:
            descriptor = pickle.loads(raw)
            sid = as_int(descriptor["stream"], "stream_descriptor_id")
            name = descriptor.get("name")
            need(sid not in self.descriptor_ids and type(name) is str and name not in self.stream_names,
                "unique_original_stream_descriptor")
            need(sid <= 4096, "original_stream_id_bound")
            self.descriptor_ids[sid] = descriptor
            self.stream_names.add(name)
            if name == "minimal-interval-boundaries":
                meta = descriptor.get("metadata", {})
                need(meta.get("encoding") == "minimal-interval-boundaries-v1"
                    and meta.get("record_bytes") == 40
                    and tuple(meta.get("fields", ())) == ("prior_revision", "prior_sample_ns", "fence_ns",
                        "acquired_revision", "acquired_sample_ns"),
                    "exact_boundary_stream_descriptor")
                self.boundary_stream_id = sid
            elif name in ("minimal-cycle-complete", "browser-actions", "runtime-events"):
                need(descriptor.get("metadata", {}).get("encoding") == "owned-pickle5",
                    "exact_owned_pickle_stream_descriptor:" + name)
                if name == "minimal-cycle-complete": self.cycle_stream_id = sid
                elif name == "browser-actions": self.action_stream_id = sid
                else: self.event_stream_id = sid
            elif descriptor.get("metadata", {}).get("encoding") == SCHEMA:
                meta = descriptor["metadata"]
                from teleop_v2.body_physics_record import dtype_for
                need((meta.get("nq"), meta.get("nv"), meta.get("nu")) == (30, 29, 23)
                    and meta.get("physics_period_ns") == 2_000_000
                    and meta.get("record_bytes") == dtype_for(30, 29, 23).itemsize
                    and meta.get("model") == self.plant.model.identity
                    and meta.get("configuration") == self.cfg.identity
                    and meta.get("motion_policy") in ("rhoda_joint_collision_local_hold_v1", "rhoda_joint_collision_live_swerve_v1"),
                    "exact_current_complete_physics_stream_descriptor")
                need(self.physics_dtype is None, "single_complete_physics_stream_required")
                self.physics_dtype = sid
            return
        need(stream_id in self.descriptor_ids, "original_stream_used_before_descriptor")
        descriptor = self.descriptor_ids[stream_id]
        name = descriptor["name"]
        self.owner_counts["records"] += 1
        if self.pending_boundary_revision is not None:
            need(stream_id == self.boundary_stream_id,
                "physics_original_must_be_followed_by_its_boundary_record")
        if stream_id == self.physics_dtype:
            row = decode(raw)
            self._physics_row(row)
        elif stream_id == self.boundary_stream_id:
            self._boundary_row(raw)
        elif stream_id == self.cycle_stream_id:
            self._cycle_row(decoded if decoded is not None else pickle.loads(raw))
        elif stream_id == self.action_stream_id:
            self._action_row(decoded if decoded is not None else pickle.loads(raw))
        elif stream_id == self.event_stream_id:
            self._event_row(decoded if decoded is not None else pickle.loads(raw))

    def _source_bounds(self, owner_ns):
        if self.browser.latest_proof is None:
            return None
        cp, observed = self.browser.latest_proof
        try:
            bounds = cp.bounds(int(owner_ns), int(observed))
        except ValueError:
            return None
        if bounds[1] > int(observed):
            return None
        return bounds

    def _motion_clock_required(self, owner_ns):
        # Markers carry original uncertain clock proofs. Terminal Hold/Stop
        # drain still receives every2ms local check, but no source-motion credit.
        start = self.browser.markers.get("motion_start")
        end = self.browser.markers.get("motion_end")
        return bool(start is not None and owner_ns >= self.normal.inverse_marker(start)[0]
            and (end is None or owner_ns <= self.normal.inverse_marker(end)[1]))

    def _physics_row(self, row):
        need(self.pending_boundary_revision is None, "one_original_boundary_per_physics_sample")
        simulation_s = row["simulation_time_s"]
        # Both fields are independent on-wire originals. The producer rounds
        # accumulated binary64 seconds; adjacent rounded ns can differ by1ns.
        need(math.isfinite(simulation_s) and simulation_s >= 0
            and row["simulation_time_ns"] == round(simulation_s * 1e9),
            "original_simulation_time_encoding")
        previous = self.last_physics
        if previous is not None:
            need(row["physics_revision"] == previous["physics_revision"] + 1
                and row["original_ns"] > previous["original_ns"]
                and simulation_s == previous["simulation_time_s"] + .002,
                "strict_2ms_original_physics_advances")
        else:
            need(row["physics_revision"] > 0, "positive_first_physics_revision")
        need(all(np.isfinite(np.asarray(row[key])).all() for key in (
            "body_measured", "body_reference", "wheel_measured", "wheel_reference",
            "actuator_force", "qpos", "qvel", "qacc", "wrists_world", "base_world")),
            "finite_original_measured_state")
        ranges = np.asarray(self.plant.model.mj.jnt_range)[self.plant.body_jids]
        body, reference = np.asarray(row["body_measured"]), np.asarray(row["body_reference"])
        wheel, wheel_reference = np.asarray(row["wheel_measured"]), np.asarray(row["wheel_reference"])
        force = np.asarray(row["actuator_force"])
        checks = self.owner_checks
        checks["measured_raw_position_velocity_binding"] &= (
            np.array_equal(row["qpos"][self.plant.body_qids], body[0])
            and np.array_equal(row["qvel"][self.plant.body_dofs], body[1])
            and np.array_equal(row["qacc"][self.plant.body_dofs], body[2]))
        checks["measured_raw_effort_binding"] &= (
            np.array_equal(force[self.plant.body_actuators], body[3])
            and np.array_equal(force[self.plant.wheel_actuators], wheel[3])
            and np.array_equal(row["qvel"][self.plant.wheel_dofs], wheel[1]))
        checks["current_joint_position_velocity_effort"] &= bool(
            np.all(body[0] >= ranges[:, 0]) and np.all(body[0] <= ranges[:, 1])
            and np.all(reference[0] >= self.body.lower) and np.all(reference[0] <= self.body.upper)
            and np.all(np.abs(body[1]) <= self.body.array("velocity") + 1e-8)
            and np.all(np.abs(body[3]) <= self.body.array("effort") + 1e-8)
            and np.all(np.abs(reference[1]) <= self.body.reference_velocity + 1e-9)
            and np.all(np.abs(wheel[1]) <= self.dynamics.wheels.velocity_rad_s + 1e-8)
            and np.all(np.abs(wheel_reference[1]) <= self.dynamics.wheels.reference_velocity_rad_s + 1e-9)
            and np.all(np.abs(wheel[3]) <= self.dynamics.wheels.effort_nm + 1e-8)
            and np.linalg.norm(row["qvel"][:3]) <= self.dynamics.root.linear_velocity_m_s
            and np.linalg.norm(row["qvel"][3:6]) <= self.dynamics.root.angular_velocity_rad_s)
        if not row["flags"]["acquired_support_enabled"]:
            checks["acquired_motor_off_force_exactly_zero"] &= bool(np.all(force == 0))
            self.motor_off_seen = True
        self.owner_counts["physics_steps"] += 1
        self.pending_boundary_revision = row["physics_revision"]
        wi = row["owner_cycle_index"]
        need(self.current_cycle_index is None or wi == self.current_cycle_index
            or wi == self.current_cycle_index + 1, "contiguous_original_owner_cycle_index")
        if wi != self.current_cycle_index:
            need(self.current_cycle_count in (0, 20), "exact20_physics_samples_per_owner_cycle")
            self.current_cycle_index, self.current_cycle_count = wi, 0
            self.current_cycle_supported, self.current_cycle_passive = False, True
            self.current_cycle_first = None
        if self.current_cycle_count == 0:
            self.current_cycle_first = row
            self.current_cycle_rows = []
            self.current_cycle_events = []
        self.current_cycle_rows.append(row)
        self.current_cycle_count += 1
        self.current_cycle_supported |= row["flags"]["owner_support_enabled"]
        self.current_cycle_passive &= (not row["flags"]["acquired_support_enabled"]
            and not row["flags"]["owner_support_enabled"] and not row["flags"]["operator_enabled"]
            and not row["flags"]["stop_latched"] and np.all(force == 0)
            and np.all(np.abs(row["qvel"]) <= .002) and np.all(np.abs(row["qacc"]) <= .20)
            and all(a["mode"] == "hold" for a in row["authority"]))
        self._check_pending_captures(row)
        self.recent_owner[row["original_ns"]] = row
        while len(self.recent_owner) > 512:
            self.recent_owner.popitem(last=False)
        bounds = self._source_bounds(row["original_ns"])
        if bounds is not None:
            self.owner_source_min = bounds[0] if self.owner_source_min is None else min(self.owner_source_min, bounds[0])
            self.owner_source_max = bounds[1] if self.owner_source_max is None else max(self.owner_source_max, bounds[1])
            if self.browser.start_ns is not None and bounds[1] >= self.browser.start_ns:
                if self.owner_motion_first_bounds is None:
                    self.owner_motion_first_bounds = bounds
                if self.browser.end_ns is None or bounds[0] <= self.browser.end_ns:
                    self.owner_motion_last_bounds = bounds
        elif self._motion_clock_required(row["original_ns"]):
            self.owner_checks["owner_motion_clock_mapping_complete"] = False
        self.last_physics = row
        self.previous_owner_bounds = bounds

    def _motion_row(self, row, bounds, previous, previous_bounds):
        if self.origin_ns is None:
            return
        if bounds[1] < self.origin_ns or bounds[0] >= self.origin_ns + SOURCE_TARGET_NS:
            return
        base = np.asarray(row["base_world"], dtype=float)
        rotation = base[3:].reshape(3, 3)
        relative = np.asarray([rotation.T @ (
            np.asarray(row["wrists_world"][i, :3], dtype=float) - base[:3])
            for i in range(2)])
        source_lo, source_hi = bounds
        self.fit_history.append((source_lo, source_hi, int(row["original_ns"]), relative.copy()))
        local_index = _source_window((source_lo + source_hi) // 2, self.origin_ns)
        if local_index is not None:
            state = self.window(local_index)
            if source_lo >= state.begin_ns and source_hi < state.end_ns:
                state.add_axes(row)
                for i, side in enumerate(("left", "right")):
                    state.add_point(side, source_lo, source_hi,
                        dict(original_ns=row["original_ns"], wrists_relative={side: relative[i]}))
        for state in self.windows.values():
            for i, side in enumerate(("left", "right")):
                state.add_fit_point(side, source_lo, source_hi, int(row["original_ns"]), relative[i])
        if previous is None or previous_bounds is None:
            return
        lo = int(previous_bounds[0] - self.origin_ns) / 1e9
        hi = int(bounds[1] - self.origin_ns) / 1e9
        duration_ns = int(row["original_ns"]) - int(previous["original_ns"])
        if duration_ns <= 0 or hi <= lo:
            self.owner_checks["owner_motion_clock_mapping_complete"] = False
            return
        displacement = np.linalg.norm(relative - np.asarray([
            np.asarray(previous["base_world"][3:], dtype=float).reshape(3, 3).T @ (
                np.asarray(previous["wrists_world"][i, :3], dtype=float)
                - np.asarray(previous["base_world"][:3], dtype=float))
            for i in range(2)]), axis=1)
        # The owner clock measures elapsed motion. Source-clock uncertainty is
        # retained in the complete demand span; overlapping clock bounds are
        # expected for batched2ms acquisitions, not a missing mapping.
        speeds = displacement / (duration_ns / 1e9)
        self.motion_pending.append((lo, hi, duration_ns, speeds, previous_bounds, bounds, local_index))
        need(len(self.motion_pending) <= MOTION_PENDING_LIMIT, "bounded_original_motion_join_carry")
        self._flush_motion_intervals(bounds[0])

    def _observe_motion_action(self, action, ack):
        side = action.channel
        if side not in self.motion_exclusions:
            return
        if action.action_type == "begin_grab":
            generation = int(ack["grab_generations"][0 if side == "left" else 1])
            prior = self.motion_grab_generation.get(side)
            need(prior is None or generation > prior, "fresh_motion_grab_generation_required")
            onsets = self.motion_onsets[side]
            need(not onsets or int(action.source_time_ns) > onsets[-1]["source_ns"],
                "fresh_motion_grab_source_order_required")
            need(len(onsets) < 100, "bounded_original_motion_onsets")
            onsets.append(dict(action_id=action.action_id, grab_generation=generation,
                source_ns=int(action.source_time_ns),
                onset_end_ns=int(action.source_time_ns) + GRAB_ONSET_NS))
            self.motion_grab_generation[side] = generation
            loss = self.motion_open_loss.pop(side, None)
            if loss is not None:
                need(action.source_time_ns > loss["begin_ns"], "motion_loss_must_precede_fresh_grab")
                loss.update(end_ns=int(action.source_time_ns), grab_action_id=action.action_id)
        elif (action.action_type in ("tracking", "release") and action.pressed is False
                and side in self.motion_grab_generation and side not in self.motion_open_loss
                and (self.origin_ns is None or action.source_time_ns < self.origin_ns +
                    int((getattr(self, "diagnostic_seconds", None) or 7200) * 1_000_000_000))):
            loss = dict(begin_ns=int(action.source_time_ns), end_ns=None,
                loss_action_id=action.action_id, grab_action_id=None)
            self.motion_open_loss[side] = loss
            self.motion_exclusions[side].append(loss)
            need(len(self.motion_exclusions[side]) <= 99, "bounded_original_motion_loss_spans")

    def _flush_motion_intervals(self, watermark, *, final=False):
        # Accepted loss/grab sources are <200ms old at owner receipt. A2s
        # carry joins those original actions before judging earlier intervals.
        while self.motion_pending and (final or
                self.motion_pending[0][5][1] <= watermark - MOTION_JOIN_DELAY_NS):
            self._credit_motion_interval(*self.motion_pending.popleft())

    def _credit_motion_interval(self, lo, hi, duration_ns, speeds, previous_bounds, bounds, local_index):
        self.motion_interval_count += 1
        for i, side in enumerate(("left", "right")):
            if getattr(getattr(self, "browser", None), "arm_phase_policy", None) == "original_clutch_pause_resume_at_squeeze_v1":
                demand, segments = self.browser.motion_demand(self.demand, side, lo, hi)
            else:
                demand, segments = _source_demand(self.demand, side, lo, hi)
            source_lo = int(previous_bounds[0])
            source_hi = int(bounds[1])
            intentional_loss = any(source_lo < (span["end_ns"] if span["end_ns"] is not None else 2**63)
                and source_hi > span["begin_ns"] for span in self.motion_exclusions[side])
            in_motion = lo >= 0 and hi <= (getattr(self, "diagnostic_seconds", None) or 7200)
            latest_onset = next((span for span in reversed(self.motion_onsets[side])
                if source_hi >= span["source_ns"]), None)
            onset = bool(in_motion and not intentional_loss and latest_onset is not None
                and source_lo < latest_onset["onset_end_ns"])
            # Exact owner elapsed time is observed once, even if uncertain source
            # bounds overlap. Steady credit requires the whole interval past onset.
            if onset:
                observed_demand = demand if segments and all(
                    speed >= .10 for _, _, speed, _ in segments) else None
                observe_transition(self.grab_onset_transition[side], duration_ns,
                    float(speeds[i]), observed_demand)
            else:
                self.grab_onset_transition[side]["low_speed_run_ns"] = 0
            eligible = bool(not intentional_loss and not onset and segments and lo >= 0
                and hi <= (getattr(self, "diagnostic_seconds", None) or 7200) and all(
                ready and speed >= .10 for _, _, speed, ready in segments))
            poor = bool(eligible and demand is not None and speeds[i] < .2 * demand)
            self.global_eligible_ns[side] += duration_ns if eligible else 0
            self.global_low_ns[side] += duration_ns if poor else 0
            if poor:
                self.global_low_run[side] += duration_ns
                self.global_low_run_max[side] = max(self.global_low_run_max[side], self.global_low_run[side])
            else:
                self.global_low_run[side] = 0
            # Count ambiguous and edge-crossing intervals globally even when
            # they are deliberately excluded from a half-open local window.
            if local_index is not None:
                state = self.window(local_index)
                # Transition totals use the current sample's source midpoint to
                # assign a window; boundary uncertainty and owner duration remain exact.
                if onset:
                    observe_transition(state.grab_onset_transition[side], duration_ns,
                        float(speeds[i]), observed_demand)
                else:
                    state.grab_onset_transition[side]["low_speed_run_ns"] = 0
                wholly_inside = (previous_bounds[0] >= state.begin_ns
                    and bounds[1] < state.end_ns)
                if not wholly_inside:
                    state.ambiguous_intervals[side] += 1
                if wholly_inside and eligible:
                    state.add_interval(side, duration_ns, float(speeds[i]), demand, True)
                elif wholly_inside:
                    state.add_interval(side, duration_ns, float(speeds[i]), demand, False)

    def _boundary_row(self, raw):
        need(len(raw) == 40, "exact_40_byte_original_boundary")
        prior, prior_ns, fence, revision, acquired = map(int, np.frombuffer(raw, dtype="<i8", count=5))
        row, previous = self.last_physics, self.previous_physics
        okay = (row is not None and row["physics_revision"] == revision
            and revision == prior + 1 and acquired == row["original_ns"]
            and prior_ns <= fence <= acquired
            and (previous is None or (previous["physics_revision"] == prior
                and previous["original_ns"] == prior_ns)))
        self.owner_checks["boundary_records_exact"] &= bool(okay)
        self.owner_counts["boundaries"] += 1
        self.pending_boundary_revision = None
        if not okay:
            self.boundary_failures.append(dict(prior=prior, revision=revision, acquired_ns=acquired))
            return
        self.boundary_by_revision[revision] = (prior, prior_ns, fence)
        while len(self.boundary_by_revision) > 64:
            self.boundary_by_revision.popitem(last=False)
        if row["flags"]["owner_support_enabled"]:
            self.owner_checks["current_original_200ms_and_feedback250ms"] &= (
                fence - prior_ns < 250_000_000)
        for authority in row["authority"]:
            if authority["mode"] != "pursuit" or row["operation"]["phase"] == "parking":
                continue
            source = authority["source"]
            fresh = (source is not None and source["latest_ns"] <= fence
                and fence + 2_000_000 < source["earliest_ns"] + 200_000_000
                and fence + 2_000_000 < min(source["proof_expires_ns"], authority["deadline_ns"])
                and fence - prior_ns < 250_000_000)
            self.owner_checks["current_original_200ms_and_feedback250ms"] &= bool(fresh)
        self.previous_physics = row

    def _cycle_collision_checks(self, cycle):
        """Join every pursuit interval to its original latest-state gate.

        Reuse the normal-course oracle after splitting the recorded midpoint
        checkpoint into its two native blocks. No result receipt renews coverage.
        """
        from rhoda_readback import async_collision_checks
        gates, originals = [], {}
        first, last = int(cycle["first_revision"]), int(cycle["final_revision"])
        for gate in self.current_cycle_events:
            need(first <= gate["first_revision"] < gate["final_revision"] <= last,
                "collision_gate_within_exact_owner_cycle")
            begin, end = gate["first_revision"], gate["final_revision"]
            checkpoints = gate.get("midcycle_checkpoints", [])
            need(len(checkpoints) <= 1, "bounded_original_midcycle_checkpoint")
            blocks = [(begin, gate)]
            for checkpoint in checkpoints:
                revision = checkpoint["revision"]
                original = next((r for r in self.current_cycle_rows if r["physics_revision"] == revision), None)
                need(begin < revision < end and checkpoint["step_count"] == revision - begin
                    and original is not None and original["original_ns"] == checkpoint["sample_ns"]
                    and checkpoint["sample_ns"] <= checkpoint["polled_ns"],
                    "midcycle_checkpoint_original_revision_time_binding")
                coverage = checkpoint["coverage"]
                checked = checkpoint.get("latest_attempt")
                # An unchanged coverage may still refer to the initial result.
                if checked is None or checked.get("snapshot", {}).get("revision") != coverage.get("revision"):
                    checked = gate["monitor"].get("latest_checked")
                if checked is not None:
                    checked = dict(checked, coverage_deadline_ns=checked.get(
                        "coverage_deadline_ns", checked.get("deadline_ns")))
                monitor = dict(gate["monitor"], latest_checked=checked)
                blocks.append((revision, dict(gate, original_ns=checkpoint["polled_ns"],
                    coverage=coverage, coverage_deadline_ns=coverage["coverage_deadline_ns"], monitor=monitor)))
            for i, (block_first, state) in enumerate(blocks):
                block_last = blocks[i + 1][0] if i + 1 < len(blocks) else end
                state = dict(state, first_revision=block_first, final_revision=block_last)
                # Recovery is a separately selected exception; this ordinary G4
                # stimulus never enters held-Y collision recovery.
                need(state.get("collision_recovery") is False, "g4_ordinary_collision_policy_required")
                checked = state["monitor"].get("latest_checked")
                coverage = state["coverage"]
                if checked is not None:
                    need(coverage.get("result") == checked.get("result"), "collision_coverage_result_exact_binding")
                    revision = checked["snapshot"]["revision"]
                    original = next((r for r in self.recent_owner.values() if r["physics_revision"] == revision), None)
                    if original is not None:
                        originals[revision] = dict(original, authority=[])
                gates.append(state)
        # Enable can occur inside a row. Its preceding disabled intervals have
        # no gate; every supported interval (including Hold) still requires one.
        covered = {revision for g in gates for revision in range(g["first_revision"] + 1, g["final_revision"] + 1)}
        required = set(range(first + 1, last + 1))
        for row in self.current_cycle_rows:
            if any(row.get("flags", {}).get(key) is not False
                    for key in ("acquired_support_enabled", "owner_support_enabled", "operator_enabled")) or any(
                    a["mode"] != "hold" for a in row["authority"]):
                break
            required.remove(row["physics_revision"])
        if not required <= covered:
            return False
        rows = list(originals.values()) + self.current_cycle_rows
        valid, _ = async_collision_checks(rows, self.boundary_by_revision, gates,
            self.plant.model.identity, self.cfg.identity)
        return bool(all(valid))

    def _cycle_row(self, row):
        need(self.current_cycle_count == 20, "exact20_physics_samples_before_owner_cycle_completion")
        need(row["final_revision"] == self.last_physics["physics_revision"]
            and row["final_sample_ns"] == self.last_physics["original_ns"]
            and row["final_revision"] - row["first_revision"] == 20
            and row["simulation_s"] == self.last_physics["simulation_time_s"],
            "owner_cycle_final_physics_original_binding")
        need(self.current_cycle_index == self.last_physics["owner_cycle_index"],
            "owner_cycle_index_final_physics_binding")
        supported, passive = self.current_cycle_supported, self.current_cycle_passive
        collision_ok = self._cycle_collision_checks(row)
        if supported:
            self.owner_checks["current_collision_clear_coverage120ms"] &= collision_ok
            self.checked_collision_cycles.add(self.current_cycle_index)
            if collision_ok:
                self.collision_seen_cycles += 1
                self.collision_valid_cycles.add(self.current_cycle_index)
        bounds = self._source_bounds(self.last_physics["original_ns"])
        if bounds is not None:
            previous, previous_bounds = self.motion_last if self.motion_last is not None else (None, None)
            self._motion_row(self.last_physics, bounds, previous, previous_bounds)
        self.motion_last = (self.last_physics, bounds)
        start_bounds = self._source_bounds(int(row["loop_started_ns"]))
        self.timing.push(row, start_bounds, supported, passive, collision_ok)
        self.owner_counts["cycles"] += 1
        if supported:
            self.owner_checks["no_owner_fault_or_collision_hold"] &= self.last_physics["flags"]["healthy"]
        self.previous_cycle_final = self.current_cycle_index
        self.current_cycle_count = 0
        self.current_cycle_supported = False
        self.current_cycle_passive = True
        self.current_cycle_first = None

    def _action_row(self, row):
        self.owner_counts["action_rows"] += 1
        if row.get("kind") == "clock_proof":
            from teleop_v2.transport import ClockProof
            proof = ClockProof(**row["proof"])
            need(self.owner_action_proof is None or proof.clock_epoch == self.owner_action_proof.clock_epoch,
                "single_original_owner_clock_epoch")
            self.owner_action_proof = proof
            return
        if row.get("kind") == "action":
            action, evidence = self.action_evidence.owner_action(row)
            if action is None:
                return
            if self.owner_robot_id is None:
                self.owner_robot_id, self.owner_participant_id = action.robot_id, action.participant_id
            need((action.robot_id, action.participant_id)
                == (self.owner_robot_id, self.owner_participant_id),
                "one_original_owner_robot_and_participant_identity")
            ack_data = row.get("ack")
            mapped_action = None
            if ack_data and ack_data.get("accepted"):
                need(self.owner_action_proof is not None
                    and action.clock_epoch == self.owner_action_proof.clock_epoch,
                    "accepted_original_action_clock_epoch")
                mapped_action = self.owner_action_proof.map(action.source_time_ns,
                    as_int(row["received_ns"], "owner_action_received_ns"))
                need(mapped_action.latest_ns <= int(row["received_ns"])
                    and int(row["received_ns"]) - mapped_action.earliest_ns < 200_000_000,
                    "accepted_original_action_200ms_source_freshness")
            if ack_data and ack_data.get("accepted"):
                self._observe_motion_action(action, ack_data)
            if (ack_data and ack_data.get("accepted") and action.action_type in RETAINED_ACTION_TYPES
                    and (action.action_type == "begin_grab"
                        or action.action_id in self.action_evidence.event_action_ids)):
                self.owner_action_evidence[action.action_id] = dict(action=action, ack=ack_data,
                    source=mapped_action, received_ns=int(row["received_ns"]), evidence=evidence)
                if action.action_type == "begin_grab":
                    need(action.selection.mode == "direct_proximity_v1",
                        "fresh_original_grab_must_be_direct_proximity")
                    self.grab_rows[action.channel].append(self.owner_action_evidence[action.action_id])
                    need(len(self.grab_rows[action.channel]) <= 100, "per_arm_grab_ack_limit")
                need(len(self.owner_action_evidence) <= 1024, "bounded_owner_action_join")
            if ack_data and ack_data.get("accepted") and action.action_type in STATE_ACTION_TYPES:
                key = (("grip" if action.action_type == "release" else action.action_type)
                    + ":" + action.channel)
                prior = self.owner_state_actions.get(key)
                need(prior is None or (action.source_time_ns > prior["source_ns"]
                    and (action.action_type != prior["action_type"]
                        or action.sequence > prior["sequence"])),
                    "accepted_original_state_action_order:" + key)
                # Validate that this exact source action was fresh at its
                # original owner receipt, but retain only its latest state.
                self.owner_state_actions[key] = dict(pressed=action.pressed,
                    edge_generation=action.edge_generation, edge_source_ns=action.edge_source_ns,
                    source_ns=action.source_time_ns, sequence=action.sequence,
                    action_type=action.action_type, received_ns=int(row["received_ns"]))
                self.owner_state_history[key].append(self.owner_state_actions[key])
        elif row.get("kind") == "intent":
            if row.get("admitted") is True:
                need(self.owner_action_proof is not None, "admitted_intent_requires_original_owner_clock_proof")
                from teleop_v2.transport import decode_intent
                wire = decode_intent(bytes.fromhex(row["raw_hex"]))
                self.browser.match_intent(row, wire, self.owner_action_proof)
                self.accepted_intents += 1
            else:
                self.rejected_intents += 1
                need(row.get("state_witness_adopted") is not True,
                    "unadmitted_intent_cannot_adopt_state_witness")

    def _event_row(self, row):
        kind = row.get("kind")
        if kind == "minimal_runtime_event" and row.get("event", {}).get("kind") == "collision_gate":
            self.current_cycle_events.append(row["event"])
            need(len(self.current_cycle_events) <= 20, "bounded_original_cycle_collision_gates")
        elif kind == "minimal_collision_sample":
            if row.get("revision") is None:
                # Disabled startup can truthfully report no monitor coverage.
                # It supplies no clear result and can never cover a supported cycle.
                need(row.get("sample_ns") is None and row.get("result", {}).get("accepted") is False,
                    "unbound_collision_sample_cannot_claim_clear_coverage")
                return
            revision = as_int(row["revision"], "collision_sample_revision")
            self.collision_history[revision] = row
            while len(self.collision_history) > 64:
                self.collision_history.popitem(last=False)
            self.owner_counts["collision_samples"] += 1
        elif kind == "minimal_fault" or (kind == "minimal_runtime_event"
                and row.get("event", {}).get("kind") == "collision_hold"):
            self.owner_checks["no_owner_fault_or_collision_hold"] = False
        elif kind == "minimal_owner_boundary":
            # Original owner boundary records are sparse audit beacons; exact
            # cycle/physics binding is separately derived from fixed records.
            self.last_owner_boundary_ns = as_int(row["original_ns"], "owner_boundary_ns")

    def add_cycle_timing(self, source_bounds, work_ns, gap_ns, supported, collision_valid):
        if source_bounds is None or self.origin_ns is None:
            return
        lo, hi = source_bounds
        index = _source_window((lo + hi) // 2, self.origin_ns)
        if index is None:
            return
        state = self.window(index)
        if lo >= state.begin_ns and hi < state.end_ns:
            state.owner_cycles += int(bool(supported))
            state.collision_cycles += int(bool(supported and collision_valid))
            state.add_timing(work_ns, gap_ns, supported=supported)

    def _finalize_windows(self, watermark):
        if self.origin_ns is None:
            return
        self._flush_motion_intervals(watermark)
        while self.next_window_to_finalize < WINDOW_COUNT:
            index = self.next_window_to_finalize
            boundary = self.origin_ns + (index + 1) * WINDOW_NS
            if watermark < boundary + 2_000_000_000:
                break
            state = self.windows.pop(index, None)
            if state is None:
                state = WindowState(index, self.origin_ns, self.demand_spans[index], self.timing_limits, self.timing_scope)
            self.window_reports.append(state.finalize(self.global_low_run_max))
            if self.online:
                need(all(self.window_reports[-1]["checks"].values()), "failed_online_motion_window:" + str(index))
            self.next_window_to_finalize += 1

    def _verify_events(self, browser_result, diagnostic=False):
        events = browser_result.get("events")
        schedule = self.course["event_schedule"][:1] if diagnostic else self.course["event_schedule"]
        grabs_required=2 if diagnostic else 100
        events_required=1 if diagnostic else 99
        need(type(events) is list and len(events) == len(schedule) == events_required,
            "exact_99_original_event_summaries_required")
        for side in ("left", "right"):
            bindings = self.browser.grant_bindings[side]
            need(len(bindings) == grabs_required, "exactly_100_original_grant_bindings_per_arm")
            for binding in bindings:
                entry = self.action_evidence.accepted.get(binding.get("action_id"))
                need(entry is not None and entry.get("owner_seen") is True,
                    "grant_binding_matches_original_http_and_owner_ack")
                action, ack = entry["action"], entry["ack"]
                need(action.action_type == "begin_grab" and action.channel == side
                    and ack.anchor is not None and ack.reference is not None
                    and int(binding["observed_ns"]) >= entry["received_ns"]
                    and as_int(binding["observation_sequence"], "grant_observation_sequence")
                        == ack.observation_sequence
                    and frame_key(binding["reference"]) == (
                        ack.reference.epoch, ack.reference.frame_id, ack.reference.profile_hash)
                    and np.allclose(binding["anchor"]["position"], ack.anchor.position, rtol=0, atol=1e-12)
                    and np.allclose(binding["anchor"]["orientation"], ack.anchor.orientation, rtol=0, atol=1e-12),
                    "grant_binding_anchor_reference_observation_match_raw_ack")
        referenced, summary_grabs = set(), {s: [] for s in ("left", "right")}
        accepted = self.action_evidence.accepted
        event_checks = []
        for expected, event in zip(schedule, events):
            need(event.get("event_id") == expected["event_id"]
                and event.get("scheduled_at_s") == expected["at_s"]
                and event.get("kind") == expected["kind"]
                and event.get("recovery") is expected["counts_as_recovery"],
                "browser_event_differs_from_frozen_schedule")
            request_marker = self.browser.markers.get(f"event_{expected['event_id']}_requested")
            loss_marker = self.browser.markers.get(f"event_{expected['event_id']}_loss_acked")
            complete_marker = self.browser.markers.get(f"event_{expected['event_id']}_complete")
            need(request_marker is not None and complete_marker is not None
                and request_marker.get("event_kind") == expected["kind"]
                and request_marker.get("scheduled_at_s") == expected["at_s"]
                and float(request_marker["course_time_s"]) >= expected["at_s"],
                "original_event_request_marker_matches_frozen_schedule")
            loss_ids = event.get("loss_or_release_action_ids", [])
            restore_ids = event.get("tracking_restore_action_ids", [])
            grab_ids = event.get("fresh_grab_action_ids", [])
            need(len(loss_ids) == (4 if expected["counts_as_recovery"] else 2)
                and len(restore_ids) == (2 if expected["counts_as_recovery"] else 0)
                and len(grab_ids) == 2, "exact_event_original_action_id_counts")
            ids = loss_ids + restore_ids + grab_ids
            need(len(set(ids)) == len(ids) and not (set(ids) & referenced),
                "unique_original_event_action_ids")
            referenced.update(ids)
            loss_rows = [accepted.get(x) for x in loss_ids]
            restore_rows = [accepted.get(x) for x in restore_ids]
            grab_entries = [accepted.get(x) for x in grab_ids]
            need(all(loss_rows + restore_rows + grab_entries),
                "event_summary_ids_match_raw_http_offer_ack_bytes")
            need(all(x.get("owner_seen") is True for x in loss_rows + restore_rows + grab_entries),
                "event_ids_match_original_owner_action_ack_rows")
            grab_by_side = {x["action"].channel: x for x in grab_entries}
            need(set(grab_by_side) == {"left", "right"}
                and [x["action"].channel for x in grab_entries] == ["left", "right"],
                "one_fresh_event_grab_per_arm_in_original_summary_order")
            for x in grab_entries:
                action = x["action"]
                need(action.action_type == "begin_grab"
                    and action.selection.mode == "direct_proximity_v1",
                    "fresh_grab_original_direct_selection")
                summary_grabs[action.channel].append(x)
            loss_by_side = defaultdict(list)
            for x in loss_rows:
                action = x["action"]
                allowed = ("tracking", "release") if expected["counts_as_recovery"] else ("release",)
                need(action.action_type in allowed and action.pressed is False,
                    "original_loss_release_action_semantics")
                loss_by_side[action.channel].append(x)
            expected_loss_order = ([ ("tracking", "left"), ("release", "left"),
                ("tracking", "right"), ("release", "right") ] if expected["counts_as_recovery"]
                else [("release", "left"), ("release", "right")])
            need([(x["action"].action_type, x["action"].channel) for x in loss_rows]
                == expected_loss_order, "event_loss_action_id_order_matches_original_protocol")
            if expected["counts_as_recovery"]:
                restores = {x["action"].channel: x for x in restore_rows}
                need(set(restores) == {"left", "right"}
                    and [x["action"].channel for x in restore_rows] == ["left", "right"],
                    "one_tracking_restore_per_arm_in_original_summary_order")
                for side in ("left", "right"):
                    per_side = loss_by_side[side]
                    need({x["action"].action_type for x in per_side} == {"tracking", "release"},
                        "paired_original_tracking_and_release_loss")
                    restore = restores[side]["action"]
                    grant = grab_by_side[side]["action"]
                    need(restore.action_type == "tracking" and restore.pressed is True
                        and restore.source_time_ns > max(x["action"].source_time_ns for x in loss_rows)
                        and restore.source_time_ns < grant.source_time_ns,
                        "fresh_tracking_restore_original_strictly_between_loss_and_grab")
            else:
                need(set(loss_by_side) == {"left", "right"}
                    and all(len(loss_by_side[side]) == 1 for side in ("left", "right")),
                    "paired_original_routine_release")
                for side in ("left", "right"):
                    need(loss_by_side[side][0]["action"].source_time_ns
                        < grab_by_side[side]["action"].source_time_ns,
                        "routine_release_original_precedes_fresh_grab")
            loss_source = min(x["action"].source_time_ns for x in loss_rows)
            completion = max(x["action"].source_time_ns for x in grab_entries)
            need(as_int(event["loss_source_ns"], "event_loss_source_ns") == loss_source
                and as_int(event["completion_grab_source_ns"], "event_completion_source_ns") == completion,
                "event_summary_source_times_match_original_actions")
            if expected["counts_as_recovery"]:
                need(loss_marker is not None
                    and as_int(loss_marker.get("source_ns"), "loss_marker_original_source_ns") == loss_source
                    and loss_marker.get("action_ids") == loss_ids,
                    "recovery_loss_marker_crosschecks_original_action_ids")
            else:
                need(loss_marker is None, "routine_regrab_has_no_tracking_loss_marker")
            need(as_int(complete_marker.get("completion_grab_source_ns"),
                "completion_marker_source_ns") == completion,
                "event_marker_crosschecks_original_grab_source")
            declared_generations = event.get("fresh_grab_generations", [])
            need(len(declared_generations) == 2 and declared_generations == [
                str(x["ack"].grab_generations[0 if x["action"].channel == "left" else 1])
                for x in grab_entries], "event_grab_generation_summary_matches_original_acks")
            need(loss_source >= int(request_marker["original_ns"]),
                "event_original_loss_follows_original_schedule_request")
            event_checks.append(dict(event_id=expected["event_id"], recovery=expected["counts_as_recovery"],
                loss_ids=len(loss_ids), restore_ids=len(restore_ids), grab_ids=len(grab_ids),
                loss_source_ns=loss_source, completion_source_ns=completion))
        # Loss spans retain their exact original boundaries; the separate onset
        # allowance is bound below to every original fresh direct acquisition.
        for side in ("left", "right"):
            expected_spans = []
            for event in events:
                losses = [accepted[aid]["action"] for aid in event["loss_or_release_action_ids"]
                    if accepted[aid]["action"].channel == side]
                grab = next(accepted[aid]["action"] for aid in event["fresh_grab_action_ids"]
                    if accepted[aid]["action"].channel == side)
                loss = min(losses, key=lambda a: a.source_time_ns)
                expected_spans.append(dict(begin_ns=int(loss.source_time_ns), end_ns=int(grab.source_time_ns),
                    loss_action_id=loss.action_id, grab_action_id=grab.action_id))
            need(self.motion_exclusions[side] == expected_spans,
                "motion_exclusions_join_exact_per_arm_original_event_actions")
        all_grabs = self.grab_rows
        for side in ("left", "right"):
            expected_grabs = [x for x in all_grabs[side]
                if x["action"].source_time_ns < min(int(r["loss_source_ns"]) for r in events)]
            need(len(all_grabs[side]) == grabs_required and len(summary_grabs[side]) == events_required,
                "exactly_100_fresh_direct_original_grabs_per_arm")
            initial = [x for x in all_grabs[side] if x["action"].action_id not in referenced]
            need(len(initial) == 1 and len(expected_grabs) == 1,
                "one_initial_original_grab_per_arm")
            ordered = sorted(all_grabs[side], key=lambda x: x["action"].source_time_ns)
            index = 0 if side == "left" else 1
            generations = [int(x["ack"]["grab_generations"][index]) for x in ordered]
            need(self.motion_onsets[side] == [dict(action_id=x["action"].action_id,
                grab_generation=generation, source_ns=int(x["action"].source_time_ns),
                onset_end_ns=int(x["action"].source_time_ns) + GRAB_ONSET_NS)
                for x, generation in zip(ordered, generations)],
                "motion_onsets_join_exact_per_arm_original_grab_actions")
            need(len({x["action"].action_id for x in ordered}) == grabs_required
                and all(b > a for a, b in zip(generations, generations[1:])),
                "strict_fresh_original_grab_generation_sequence")
            declared = browser_result.get("owner_grab_generation_order", {}).get(side)
            need(type(declared) is list and [as_int(x, "declared_grab_generation")
                for x in declared] == generations,
                "browser_grab_generation_summary_matches_original_ack_order")
        need(browser_result.get("fresh_grab_acks_per_arm") == {"left": grabs_required, "right": grabs_required}
            and browser_result.get("paired_tracking_recoveries") == (1 if diagnostic else 50)
            and browser_result.get("paired_routine_regrabs") == (0 if diagnostic else 49),
            "browser_event_counts_match_original_event_schedule")
        need(not self.action_evidence.pending, "all_retained_original_action_offers_resolved")
        missing_owner = [aid for aid, row in accepted.items() if row.get("owner_seen") is not True]
        need(not missing_owner, "every_accepted_retained_browser_ack_joined_owner_original")
        return dict(events=event_checks, accepted_retained_actions=len(accepted),
            exact_grabs_per_arm={s: len(self.grab_rows[s]) for s in ("left", "right")})

    def _verify_browser(self, result, raw_bytes, compressed_bytes):
        required = {"ready", "disabled_observed", "motion_start", "motion_end", "end"}
        need(required.issubset(self.browser.markers), "required_original_browser_markers_present")
        start, end = self.browser.start_ns, self.browser.end_ns
        browser_end = self.browser.browser_end_ns
        need(start is not None and end is not None and browser_end is not None,
            "browser_original_motion_and_terminal_markers")
        motion_span = int(end) - int(start)
        self.browser.checks["browser_source_duration_7210s"] = motion_span >= SOURCE_TARGET_NS
        self.browser.checks["browser_input_source_duration_7210s"] = (
            self.browser_source_high_ns is not None
            and self.browser_source_high_ns - start >= SOURCE_TARGET_NS)
        need(result.get("schema") == "minimal-g4-browser-execution-v1"
            and result.get("verdict") == "Pass browser stimulus only"
            and result.get("g4_admission") is False,
            "browser_stimulus_only_original_result_required")
        need(result.get("course_sha256") == digest(self.course_path)
            and result.get("retention_sha256") == self.course["retention_source"]["sha256"],
            "browser_original_course_and_retention_binding")
        need(as_int(result["motion_start_ns"], "browser_result_motion_start") == start
            and as_int(result["motion_end_ns"], "browser_result_motion_end") == end
            and as_int(result["motion_duration_ns"], "browser_result_motion_duration") == motion_span,
            "browser_result_markers_match_original_archive")
        need(motion_span >= SOURCE_TARGET_NS and browser_end >= end,
            "7210s_browser_source_with_terminal_stop_data")
        need(result.get("browser_source_target_seconds") == 7210
            and result.get("owner_session_seconds_required") == 7350
            and result.get("stop_observed") is True,
            "exact_g4_browser_target_and_terminal_stop")
        need(result.get("clock_drain_end") == self.browser.next_clock
            and result.get("session_event_drain_end") == self.browser.next_session
            and result.get("http_history_drain_end") == self.browser.next_http,
            "browser_result_drain_totals_match_streamed_rows")
        need(raw_bytes == result.get("raw_original_bytes")
            and compressed_bytes == result.get("compressed_original_bytes"),
            "browser_original_raw_and_compressed_byte_accounting")
        # Include the trailing notice interval through the terminal end marker.
        if self.browser.full_last_draw_ns is not None:
            gap = browser_end - self.browser.full_last_draw_ns
            self.browser.full_gap_count += 1
            self.browser.full_gap_over150 += gap > 150_000_000
            self.browser.full_gap_max = max(self.browser.full_gap_max, gap)
        ready = as_int(self.browser.markers["ready"]["original_ns"], "browser_ready_ns")
        full_elapsed = int(browser_end) - ready
        self.browser.checks["browser_full_display_rate"] = bool(
            full_elapsed > 0 and self.browser.full_draw_count / (full_elapsed / 1e9) >= 22.5)
        self.browser.checks["browser_full_display_notice_gaps"] = bool(
            self.browser.full_gap_count > 0
            and _p99_at_most(self.browser.full_gap_count, self.browser.full_gap_over150)
            and self.browser.full_gap_max <= 250_000_000)
        self.browser.full_rate = (self.browser.full_draw_count / (full_elapsed / 1e9)
            if full_elapsed > 0 else 0.0)
        self.browser.last_state = getattr(self.browser, "last_state", {})
        need(self.browser.last_state.get("stopped") is True,
            "terminal_browser_state_stop_latched")
        need(len(self.browser.clock_proofs) > 0 and self.browser.row_count > 0,
            "nonvacuous_original_browser_clock_and_rows")
        self.browser.checks["source_window_count"] = (
            self.browser.start_ns is not None and len(self.course["windows_s"]) == WINDOW_COUNT)
        self.event_detail = self._verify_events(result)
        self.browser.checks["exact_event_schedule_and_recoveries"] = True
        self.browser.checks["exact_fresh_grabs_per_arm"] = True
        self.browser.checks["owner_generation_sequence_fresh"] = True

    def _read_resources(self,minimum_rows=7200,minimum_span_ns=DURATION_NS):
        previous = None
        first = last = None
        raw_size = self.resources_path.stat().st_size
        for row, _ in _read_gzip_jsonl_hashed(self.resources_path, self.file_hashes, self.file_stats):
            stamp = as_int(row["original_ns"], "resource_original_ns")
            if previous is not None:
                need(stamp > previous, "strict_resource_original_time_order")
                self.resource_max["interval_ns"] = max(self.resource_max["interval_ns"], stamp - previous)
            previous = stamp
            first = stamp if first is None else first
            last = stamp
            rows = row.get("processes")
            need(type(rows) is list and len(rows) == row.get("count"),
                "resource_process_rows_match_original_count")
            pids = set()
            rss = threads = 0
            for process in rows:
                pid = as_int(process["pid"], "resource_pid")
                ticks = as_int(process["start_ticks"], "resource_start_ticks")
                need(pid not in pids and pid > 0 and ticks > 0, "unique_original_process_identity")
                pids.add(pid)
                identity = self.resource_identities.setdefault(pid, ticks)
                need(identity == ticks, "resource_pid_start_identity_stable")
                rss += as_int(process["rss_bytes"], "resource_rss_bytes")
                threads += as_int(process["threads"], "resource_threads")
            need((row.get("threads"), row.get("rss_bytes")) == (threads, rss),
                "resource_original_aggregate_binding")
            self.resource_rows += 1
            self.resource_max["processes"] = max(self.resource_max["processes"], len(rows))
            self.resource_max["threads"] = max(self.resource_max["threads"], threads)
            self.resource_max["rss_bytes"] = max(self.resource_max["rss_bytes"], rss)
            bounds = self.course["resource_bounds"]
            need(len(rows) <= bounds["max_processes"] and threads <= bounds["max_threads"]
                and rss <= bounds["max_rss_bytes"], "original_resource_course_bounds")
            need(self.resource_rows <= RESOURCE_ROW_MAX, "bounded_original_resource_row_count")
        need(self.resource_rows >= minimum_rows and first is not None and last - first >= minimum_span_ns
            and self.resource_max["interval_ns"] <= 2_000_000_000,
            "full_duration_original_resource_sampling")
        return dict(rows=self.resource_rows, source_span_ns=last - first,
            max=self.resource_max.copy(), limits=self.course["resource_bounds"],
            file_bytes=raw_size, file_sha256=self.file_hashes[str(self.resources_path)])

    def _verify_owner_close(self, close, manifest, producer, writer):
        records = close.get("minimal_records", close.get("qualification_records"))
        need(close.get("attended") is True and close.get("starts_disabled") is True
            and close.get("requested_seconds") == 7350
            and (close.get("termination_reason") == "session_deadline" or (getattr(self,"diagnostic_seconds",None)==90 and close.get("termination_reason") in ("signal_2","signal_15")))
            and type(close.get("loop_started_ns")) is int and type(close.get("loop_finished_ns")) is int
            and close["loop_finished_ns"] >= close["loop_started_ns"],
            "exact_attended_7350s_original_owner_session")
        need(close.get("rest_at_close") is True and close.get("cleanup_errors") == []
            and close.get("faults") == [] and close.get("evidence_incomplete") is False,
            "owner_original_close_rest_and_no_faults")
        need(type(records) is dict and records.get("complete") is True
            and records.get("event_loss") is False and records.get("event_drops") == 0
            and records.get("physics", {}).get("guard_rejected") == 0
            and records.get("physics", {}).get("drops") == 0
            and records.get("physics", {}).get("count") == self.owner_counts["physics_steps"]
            and records.get("physics", {}).get("error") is None,
            "complete_owner_original_diagnostic_receipt")
        recorder = close.get("recorder", {})
        need(recorder.get("drained") is True and recorder.get("dropped") == 0
            and recorder.get("offered") == recorder.get("producer_sequence")
            == recorder.get("published") == recorder.get("consumed")
            == recorder.get("written") == writer.get("records")
            == writer.get("last_sequence") == self.record_serial
            and writer.get("error") is None and writer.get("segments") == (self.online.owner_index if getattr(self,"online",None) else len(
                list((self.runtime / "originals").glob("*.tv2r.xz" if self.retention["originals_compression"] == "xz" else "*.tv2r")))),
            "complete_producer_writer_and_segment_accounting")
        need(producer.get("drained") is True and producer.get("dropped") == 0
            and producer.get("offered") == producer.get("producer_sequence")
            == producer.get("published") == producer.get("consumed")
            == producer.get("written") == self.record_serial,
            "producer_original_accounting_matches_streamed_records")
        need(manifest.get("configuration_identity") == self.cfg.identity
            and manifest.get("model_identity") == self.plant.model.identity
            and manifest.get("course_sha256") == digest(self.course_path),
            "owner_manifest_current_configuration_model_and_course_binding")
        budget = close.get("diagnostic_budget", {})
        need(budget.get("retention_sha256") == self.course["retention_source"]["sha256"]
            and budget.get("retention_schema") == self.retention["schema"]
            and budget.get("owner_stream_bytes") == self.retention["originals_quota_bytes"]
            and budget.get("owner_journal_bytes") == self.retention["journals_quota_bytes"]
            and budget.get("browser_bytes") == self.retention["browser_retained_allowance_bytes"]
            and budget.get("metadata_allowance_bytes") == self.retention["metadata_allowance_bytes"]
            and budget.get("disk_reserve_bytes") == self.retention["reserve_bytes"],
            "exact_original_full_g4_retention_profile")
        source_rows = manifest.get("source_files_sha256")
        need(type(source_rows) is dict and source_rows, "complete_owner_source_hash_manifest")
        for path, wanted in source_rows.items():
            source = regular(path, "regular_source_hash_manifest_entry")
            need(digest(source) == wanted, "owner_source_hash_mismatch:" + str(source))
        from route_qualification import cleanup_originals
        cleanup = cleanup_originals(self.runtime)
        return records, cleanup

    def run(self):
        started = time.monotonic()
        originals_dir = regular(self.runtime / "originals" / "producer-result.json",
            "original_producer_receipt_required").parent
        close_path = regular(self.runtime / "preview-result.json", "owner_preview_original_close_required")
        manifest_path = regular(self.runtime / "qualification-manifest.json", "owner_original_manifest_required")
        browser_path = (self.browser_dir / "browser-result.json") if self.online else regular(self.browser_dir / "browser-originals.jsonl.gz", "browser_original_archive_required")
        browser_result_path = regular(self.browser_dir / "browser-result.json", "browser_original_result_required")
        producer_path = originals_dir / "producer-result.json"
        writer_path = regular(originals_dir / "writer-result.json", "original_writer_receipt_required")
        input_paths = [close_path, manifest_path, producer_path, writer_path, browser_path,
            browser_result_path, self.course_path, self.resources_path]
        self.input_before = {str(p): (p.stat().st_size, p.stat().st_mtime_ns) for p in input_paths}
        close = json_file(close_path)
        manifest = json_file(manifest_path)
        producer = json_file(producer_path)
        writer = json_file(writer_path)
        browser_result = json_file(browser_result_path)
        self.close, self.manifest = close, manifest
        self.action_evidence.event_action_ids = frozenset(aid
            for event in browser_result.get("events", [])
            for key in ("loss_or_release_action_ids", "tracking_restore_action_ids", "fresh_grab_action_ids")
            for aid in event.get(key, []))
        if self.online:
            need(all(self.action_evidence.accepted.get(aid, {}).get("client_admitted") is True
                for aid in self.action_evidence.event_action_ids), "event_or_fresh_grab_ack_not_admitted_by_original_client")
        self.file_hashes = {}
        if self.online:
            journal_integrity = self.online.finish_journals(close)
            browser_raw_bytes = self.online.browser_raw_bytes
        else:
            journal_integrity = _verify_journal_originals(self.runtime, close, self.retention, self.file_hashes, self.file_stats)
            self.input_before.update({path: self.file_stats[path] for path in journal_integrity["original_files_sha256"]})
            self.records_iter = iter(_read_records_hashed(originals_dir, self.file_hashes, self.file_stats))
            browser_raw_bytes = 0
            for row, raw_len in _read_gzip_jsonl_hashed(browser_path, self.file_hashes, self.file_stats,
                    byte_limit=self.retention["browser_uncompressed_limit_bytes"]):
                self.browser.process_row(row)
                browser_raw_bytes += raw_len
        self.owner_checks["journal_original_integrity"] = True
        self.browser.checks["browser_input_times_strict"] &= self.browser.last_input_ns > 0
        # The one-pass merge may have left only a bounded one-record lookahead.
        # Drain the complete owner tail after the browser archive is exhausted.
        self.advance_owner(2**63 - 1)
        need(self.record_buffer is None, "complete_owner_record_iterator_drain")
        need(self.pending_boundary_revision is None and not self.pending_captures,
            "complete_physics_boundary_and_capture_geometry_drains")
        need(self.owner_counts["physics_steps"] > 0 and self.owner_counts["cycles"] > 0,
            "nonvacuous_complete_owner_physics_and_cycles")
        need(self.owner_counts["boundaries"] == self.owner_counts["physics_steps"]
            and self.owner_counts["collision_samples"] > 0,
            "complete_original_boundary_and_collision_stream_counts")
        need(self.current_cycle_count == 0, "all_original_physics_records_bound_to_complete_cycles")
        timing = self.timing.finish(close["final_pacing_tail"], close)
        self.owner_checks["complete_physics_and_cycles"] = True
        self.owner_checks["physics_advances_exact2ms"] = True
        self.owner_checks["exact_cycle_final_step_binding"] = True
        self.owner_checks["selected_timing_accounting"] = selected_timing_accounting(
            timing, self.owner_counts["cycles"], self.timing_limits)
        self.owner_checks["current_collision_clear_coverage120ms"] &= (
            self.collision_seen_cycles == timing["supported_cycles"])
        self.owner_checks["producer_writer_accounting"] = True
        self.owner_checks["exact_owner_source_and_profile"] = self.owner_source_min is not None
        self.owner_checks["owner_motion_clock_mapping_complete"] &= (
            self.owner_motion_first_bounds is not None and self.owner_motion_last_bounds is not None
            and self.owner_motion_last_bounds[0] - self.owner_motion_first_bounds[1] >= DURATION_NS)
        self.owner_checks["exact_close_cleanup"] = True
        records, cleanup = self._verify_owner_close(close, manifest, producer, writer)
        self.owner_checks["owner_session_profile_and_cleanup"] = True
        self._verify_browser(browser_result, browser_raw_bytes,
            self.online.browser_bytes if self.online else self.browser_dir.joinpath("browser-originals.jsonl.gz").stat().st_size)
        need(not self.motion_open_loss, "all_original_motion_losses_end_in_fresh_grabs")
        self._flush_motion_intervals(2**63 - 1, final=True)
        resource_detail = self._read_resources()
        # Complete the bounded 240-window report set; the last 10 seconds are
        # reported as trailing source, not credited to a motion window.
        self._finalize_windows(self.origin_ns + DURATION_NS + 2_000_000_000)
        for index in range(self.next_window_to_finalize, WINDOW_COUNT):
            state = self.windows.pop(index, None)
            if state is None:
                state = WindowState(index, self.origin_ns, self.demand_spans[index], self.timing_limits, self.timing_scope)
            self.window_reports.append(state.finalize(self.global_low_run_max))
        self.next_window_to_finalize = WINDOW_COUNT
        need(len(self.window_reports) == WINDOW_COUNT, "exact_240_source_window_reports")
        checks = {}
        checks.update({k: bool(v) for k, v in self.browser.checks.items()})
        checks.update({"owner_" + k: bool(v) for k, v in self.owner_checks.items()})
        checks["owner_global_source_demand_at_least2s_per_arm"] = all(
            self.global_eligible_ns[s] >= 2_000_000_000 for s in ("left", "right"))
        checks["owner_global_S10_fraction_at_most3pct"] = all(
            self.global_eligible_ns[s] > 0
            and self.global_low_ns[s] <= .03 * self.global_eligible_ns[s]
            for s in ("left", "right"))
        checks["owner_global_S10_maximum_dip250ms"] = all(
            self.global_low_run_max[s] <= MAXIMUM_DIP_NS for s in ("left", "right"))
        checks["all_240_half_open_motion_windows_pass"] = all(
            all(row["checks"].values()) for row in self.window_reports)
        # The raw archive is closed and single-pass. Check every captured input
        # remained byte/stat stable from the opening through the final digest.
        if not self.online:
            need(sorted(p.name for p in (self.runtime / "journal-archive").glob("*.tv2j*"))
                == journal_integrity["segment_names"], "original_journal_inventory_changed_during_campaign_read")
        input_hashes = {}
        for path, before in self.input_before.items():
            p = Path(path)
            need((p.stat().st_size, p.stat().st_mtime_ns) == before,
                "original_input_changed_during_read:" + path)
            if path == str(self.resources_path) or (not self.online and path == str(browser_path)):
                need(path in self.file_hashes and self.file_stats.get(path) == before,
                    "single_pass_original_archive_hash_and_stat_required:" + path)
                input_hashes[path] = self.file_hashes[path]
            else:
                input_hashes[path] = digest(p)
            if path in journal_integrity["original_files_sha256"]:
                input_hashes[path] = digest(p)
                need(input_hashes[path] == journal_integrity["original_files_sha256"][path],
                    "original_journal_changed_during_campaign_read:" + path)
        self.file_hashes.update(input_hashes)
        failed = [name for name, value in checks.items() if value is not True]
        report = dict(schema="minimal-g4-full-original-readback-v1", admission=False,
            scoped_pass=not failed, verdict="Pass scoped G4 full originals" if not failed else "Incomplete G4 originals",
            checks=checks, failed=failed,
            scope=("Full 7200s G4 original campaign only; synthetic browser source over actual local owner/" 
                "MuJoCo and camera pipeline. No Quest/optical/WAN/physical robot or product admission claim."),
            summary=dict(browser_motion_source_ns=int(self.browser.end_ns - self.browser.start_ns),
                required_browser_source_ns=SOURCE_TARGET_NS,
                owner_session_wall_ns=int(close["loop_finished_ns"] - close["loop_started_ns"]),
                required_owner_session_wall_ns=SESSION_NS,
                conservative_owner_motion_wall_ns=(None if self.owner_motion_first_bounds is None
                    or self.owner_motion_last_bounds is None else int(
                        self.owner_motion_last_bounds[0] - self.owner_motion_first_bounds[1])),
                owner_physics_steps=self.owner_counts["physics_steps"], owner_cycles=self.owner_counts["cycles"],
                admitted_intents=self.accepted_intents, rejected_intents=self.rejected_intents,
                browser_rows=self.browser.row_count, browser_http_rows=self.browser.http_rows,
                browser_input_rows=self.browser.input_rows,
                browser_full_display_hz=self.browser.full_rate,
                owner_motion_intervals=self.motion_interval_count,
                original_per_arm_motion_exclusions=self.motion_exclusions,
                original_per_arm_grab_onsets=self.motion_onsets,
                grab_onset_transition=self.grab_onset_transition,
                grab_onset_window_accounting="Exact owner intervals assigned by current sample source midpoint; whole uncertain onset boundaries excluded from steady credit.",
                owner_global_motion={s:dict(eligible_ns=self.global_eligible_ns[s],
                    low_speed_ns=self.global_low_ns[s], maximum_low_speed_run_ns=self.global_low_run_max[s])
                    for s in ("left", "right")}, resources=resource_detail,
                timing=timing, event_accounting=self.event_detail, cleanup=cleanup, journal_integrity=journal_integrity),
            windows=self.window_reports,
            provenance=dict(reader_sha256=digest(__file__), course_sha256=digest(self.course_path),
                manifest_sha256=digest(manifest_path), source_files_sha256=manifest["source_files_sha256"],
                original_files_sha256=self.file_hashes, retention_sha256=self.course["retention_source"]["sha256"],
                motif_sha256=self.course["motif_source"]["sha256"],
                configuration_identity=self.cfg.identity, model_identity=self.plant.model.identity),
            bounds=dict(max_browser_input_carry=512, max_browser_frame_carry=512,
                max_recent_owner_geometry_carry=512, max_pending_actions=PENDING_ACTION_LIMIT,
                max_accepted_action_ids=ACCEPTED_ACTION_LIMIT, max_pending_motion_intervals=MOTION_PENDING_LIMIT,
                motion_action_join_delay_ns=MOTION_JOIN_DELAY_NS, max_original_grab_onsets_per_arm=100,
                grab_onset_allowance_ns=GRAB_ONSET_NS, max_resource_rows=RESOURCE_ROW_MAX,
                max_original_record_payload_bytes=65536),
            gaps=["Scoped G4 original pass does not admit Quest, optical, WAN, or physical robot operation."],
            elapsed_readback_s=time.monotonic() - started)
        if self.online:
            report.update(schema="minimal-g4-rolling-readback-v1",retention_mode="rolling60",
                verdict="Pass scoped G4 rolling evidence" if not failed else "Incomplete G4 rolling evidence",
                checkpoint=self.online.seal(not failed),
                gaps=report["gaps"]+["Evicted raw bytes cannot be replayed or independently rechecked with a revised validator; a new test may be required."])
        return report

class _HashReader:
    def __init__(self, stream):
        self.stream, self.hash, self.count = stream, hashlib.sha256(), 0
    def read(self, size=-1):
        data = self.stream.read(size)
        self.hash.update(data)
        self.count += len(data)
        return data
    def readable(self): return True
    def seekable(self): return False
    def tell(self): return self.count

def _read_records_hashed(directory, hashes, stats=None):
    from teleop_v2.stream_recording import read_records
    paths=sorted(Path(directory).glob('*.tv2r'))+sorted(Path(directory).glob('*.tv2r.xz'))
    need(paths,'original_tv2r_segments_required')
    suffix='.tv2r.xz'if paths[0].name.endswith('.xz')else'.tv2r'
    need([p.name for p in paths]==[f'{i:06d}'+suffix for i in range(len(paths))],'contiguous_original_segment_names_required')
    before={str(p):(p.stat().st_size,p.stat().st_mtime_ns,digest(p))for p in paths}
    yield from read_records(directory)
    for path in paths:
        size,mtime,sha=before[str(path)]
        need((path.stat().st_size,path.stat().st_mtime_ns)==(size,mtime)and digest(path)==sha,'original_segment_changed_during_single_pass_read')
        hashes[str(path)]=sha
        if stats is not None:stats[str(path)]=(size,mtime)

def _read_gzip_jsonl_hashed(path, hashes, stats=None, *, byte_limit=None):
    path = regular(path, "regular_gzip_jsonl_required")
    before = (path.stat().st_size, path.stat().st_mtime_ns)
    raw_bytes = 0
    with path.open("rb") as raw_stream:
        reader = _HashReader(raw_stream)
        with gzip.GzipFile(fileobj=reader, mode="rb") as compressed:
            for line_number, line in enumerate(compressed, 1):
                raw_bytes += len(line)
                if byte_limit is not None:
                    need(raw_bytes <= byte_limit, "gzip_original_uncompressed_bound")
                try:
                    yield json.loads(line), len(line)
                except (UnicodeDecodeError, json.JSONDecodeError) as error:
                    raise ValueError("invalid_gzip_jsonl_line:" + str(line_number)) from error
        # Consume and hash any trailing bytes so corruption cannot hide outside gzip EOF.
        trailing = reader.read()
        need(not trailing and raw_stream.tell() == path.stat().st_size,
            "gzip_original_trailing_bytes")
        need((path.stat().st_size, path.stat().st_mtime_ns) == before,
            "gzip_original_changed_during_single_pass_read")
        hashes[str(path)] = reader.hash.hexdigest()
        if stats is not None: stats[str(path)] = before
    return

def _verify_journal_originals(runtime, close, retention, hashes, stats):
    """One authentic terminal receipt drives complete all-stream XZ integrity."""
    from handoff_accounting import journal_rows
    need(close["action_history"]["drops"] == 0,
        "complete_owner_feedback_observer_history")
    need(close["view"]["control"]["counts"].get("feedback_trace_failures", 0) == 0,
        "complete_gateway_feedback_observer_history")
    root = Path(runtime) / "journal-archive"
    need(root.is_dir() and not root.is_symlink(), "original_journal_archive_directory_required")
    manifest_path = regular(root / "manifest.json", "original_journal_manifest_required")
    manifest = json_file(manifest_path)
    need(manifest.get("configuration", {}).get("compression") == retention.get("journals_compression") == "xz"
        and manifest["configuration"].get("envelope_zlib_level") == 0
        and manifest["configuration"].get("flush_period_s") == .1
        and manifest["configuration"].get("quota_bytes") == retention["journals_quota_bytes"],
        "exact_selected_g4_journal_codec_and_durability")
    terminal = close.get("journals", {})
    manifest_hash = digest(manifest_path)
    need(terminal.get("state") == 4 and terminal.get("exit_code") == 0
        and terminal.get("forced") is False and terminal.get("error") is None
        and terminal.get("bytes") == manifest.get("bytes")
        and terminal.get("manifest_sha256") == manifest_hash,
        "complete_original_journal_process_close")
    # This path is an original terminal receipt emitted by LoopbackTransport;
    # no receipt is constructed from the archive manifest.
    receipt = close["route"]["transport"]["control_publish_journal"]
    paths = [manifest_path]
    for segment in manifest.get("segments", []):
        name = segment["name"]
        need(Path(name).name == name, "regular_original_journal_segment_name")
        paths.append(regular(root / name, "original_journal_segment_required"))
    before = {str(p): (p.stat().st_size, p.stat().st_mtime_ns, digest(p)) for p in paths}
    names = [p.name for p in paths[1:]]
    count = sum(1 for _ in journal_rows(receipt, streamed=True, archive_root=root))
    need(sorted(p.name for p in root.glob("*.tv2j*")) == names, "original_journal_inventory_changed_during_read")
    need(count == receipt["records"], "original_control_journal_complete_read")
    for path in paths:
        size, mtime, sha = before[str(path)]
        need((path.stat().st_size, path.stat().st_mtime_ns) == (size, mtime)
            and digest(path) == sha, "original_journal_changed_during_read")
        hashes[str(path)] = sha
        stats[str(path)] = (size, mtime)
    return dict(complete=True, decoder_passes=1, terminal_stream=receipt["stream"],
        terminal_records=count, streams=len(manifest["streams"]), segment_names=names,
        records=sum(v["records"] for v in manifest["streams"].values()),
        stored_bytes=manifest["bytes"], original_files_sha256={str(p): hashes[str(p)] for p in paths})

def selected_timing_accounting(timing, owner_cycles, limits):
    """Final complete-original timing gate, independent of per-window scope."""
    accepted = (timing["complete"] is True and timing["cycles"] == owner_cycles
        and timing["supported_cycles"] > 0
        and timing["supported_work_p99_ns"] <= limits["p99_ns"]
        and timing["supported_work_max_ns"] <= limits["work_ns"]
        and (timing["supported_start_max_ns"] or 0) <= limits["start_gap_ns"])
    if timing["proved_passive_cycles"]:
        accepted &= (timing["passive_work_max_ns"] <= 100_000_000
            and (timing["passive_start_max_ns"] or 0) <= 100_000_000)
    return accepted


class TimingAudit:
    """Online reproduction of the selected integer credit/no-catch-up oracle."""
    RATE = 900_000
    SCALE = 1_000_000
    CAP = 5_000_000 * SCALE
    PERIOD = 40_000_000
    def __init__(self, parent):
        self.parent = parent
        self.pending = None
        self.credit = self.CAP
        self.previous_tail = None
        self.previous_start = None
        self.origin = None
        self.used = 0
        self.count = 0
        self.error = None
        self.supported_work = []
        self.supported_gaps = []
        self.passive_work = []
        self.passive_gaps = []
    def push(self, row, source_bounds, supported, passive, collision_valid):
        if self.pending is not None:
            self._finish(self.pending[0], row["previous_wait"], self.pending[1],
                self.pending[2], self.pending[3], self.pending[4])
        self.pending = (row, source_bounds, bool(supported), bool(passive), bool(collision_valid))
    def _finish(self, row, tail, source_bounds, supported, passive, collision_valid):
        a, b = row["loop_started_ns"], row["loop_completed_ns"]
        start_cpu, end_cpu, cpu = row["thread_cpu_at_start_ns"], row["thread_cpu_at_complete_ns"], row["loop_thread_cpu_ns"]
        need(all(type(x) is int and x >= 0 for x in (a, b, start_cpu, end_cpu, cpu))
            and b >= a and end_cpu >= start_cpu, "original_integer_owner_timing_required")
        carried = 0 if self.previous_tail is None else start_cpu - self.previous_tail["thread_cpu_ns"]
        need(carried >= 0 and row["carried_tail_cpu_ns"] == carried
            and row["loop_measured_thread_cpu_ns"] == end_cpu - start_cpu
            and cpu == end_cpu - start_cpu + carried, "complete_original_cycle_cpu_required")
        if self.previous_tail is None:
            need(row["loop_start_gap_ns"] is None, "first_original_cycle_start_required")
            self.origin = a
        else:
            need(a >= self.previous_tail["next_start_ns"]
                and row["loop_start_gap_ns"] == a - self.previous_start,
                "original_cycle_no_catchup_start_binding")
            self.credit = min(self.CAP, self.credit + (a - self.previous_tail["observed_ns"]) * self.RATE)
        pacing = row["pacing"]
        self.credit = min(self.CAP, self.credit + (b - a) * self.RATE - cpu * self.SCALE)
        wait = max(0, (-self.credit + self.RATE - 1) // self.RATE)
        next_start = max(a + self.PERIOD, b + wait)
        need(pacing["pacing_policy"] == "cpu_reserve_burst_without_catchup_v2"
            and pacing["cpu_burst_ns"] == 5_000_000, "exact_current_owner_cpu_policy_required")
        need((pacing["started_ns"], pacing["completed_ns"], pacing["thread_cpu_ns"], pacing["work_ns"])
            == (a, b, cpu, b - a), "exact_cycle_pacing_binding_required")
        need(pacing["cpu_credit_after_work_units"] == self.credit
            and pacing["reserve_wait_ns"] == wait and pacing["next_start_ns"] == next_start
            and pacing["cpu_reserve_interval_ns"] == (cpu * self.SCALE + self.RATE - 1) // self.RATE,
            "original_integer_cycle_credit_mismatch")
        need(tail["observed_ns"] >= b and tail["thread_cpu_ns"] >= end_cpu
            and tail["publication_tail_cpu_ns"] == tail["thread_cpu_ns"] - end_cpu,
            "original_publication_tail_required")
        self.credit = min(self.CAP, self.credit + (tail["observed_ns"] - b) * self.RATE
            - tail["publication_tail_cpu_ns"] * self.SCALE)
        needed = max(0, (-self.credit + self.RATE - 1) // self.RATE)
        reserved = max(next_start, tail["observed_ns"] + needed)
        need(tail["cpu_credit_units"] == self.credit and tail["next_start_ns"] == reserved,
            "original_publication_credit_mismatch")
        budget = self.parent.timing_limits["start_gap_ns"]
        need(pacing["capacity_exceeded"] == (next_start - a > budget)
            and tail["capacity_exceeded"] == (reserved - a > budget),
            "original_capacity_exceeded_binding")
        self.used += cpu + tail["publication_tail_cpu_ns"]
        need(self.used * self.SCALE <= self.RATE * (reserved - self.origin) + self.CAP,
            "original_sustained_cpu_share_exceeded")
        self.previous_tail, self.previous_start = tail, a
        self.count += 1
        work = tail["observed_ns"] - a
        if self.parent.online and (supported or passive):
            limit = self.parent.timing_limits["work_ns"] if supported else 100_000_000
            gap_limit = self.parent.timing_limits["start_gap_ns"] if supported else 100_000_000
            need(work <= limit and (row["loop_start_gap_ns"] is None or row["loop_start_gap_ns"] <= gap_limit), "online_original_timing_limit")
        if supported:
            self.supported_work.append(work)
            if row["loop_start_gap_ns"] is not None:
                self.supported_gaps.append(row["loop_start_gap_ns"])
        if passive:
            self.passive_work.append(work)
            if row["loop_start_gap_ns"] is not None:
                self.passive_gaps.append(row["loop_start_gap_ns"])
        window_bounds = None
        if source_bounds is not None:
            try:
                end_bounds = self.parent._source_bounds(tail["observed_ns"])
            except (KeyError, ValueError):
                end_bounds = None
            if end_bounds is not None:
                window_bounds = (source_bounds[0], end_bounds[1])
        self.parent.add_cycle_timing(window_bounds, work, row["loop_start_gap_ns"],
            supported, collision_valid)
    def finish(self, final_tail, close):
        need(self.pending is not None, "nonvacuous_complete_cycles_required")
        row, bounds, supported, passive, collision_valid = self.pending
        self._finish(row, final_tail, bounds, supported, passive, collision_valid)
        need(self.count == close["cycles"] + len(close.get("shutdown_cycles", [])),
            "complete_owner_cycle_count_required")
        self.pending = None
        return dict(complete=True, cycles=self.count, supported_cycles=len(self.supported_work),
            supported_work_p99_ns=float(np.quantile(self.supported_work, .99)) if self.supported_work else None,
            supported_work_max_ns=max(self.supported_work) if self.supported_work else None,
            supported_start_max_ns=max(self.supported_gaps) if self.supported_gaps else None,
            passive_work_max_ns=max(self.passive_work) if self.passive_work else 0,
            passive_start_max_ns=max(self.passive_gaps) if self.passive_gaps else None,
            proved_passive_cycles=len(self.passive_work), total_thread_cpu_ns=self.used,
            selected_policy="90percent at reserved starts, finite5ms credit, no catch-up; publication/carry included.")


def _write_report(path, report):
    """Replace the requested report atomically, including on fail-closed errors."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp-" + str(os.getpid()))
    try:
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(report, stream, sort_keys=True, separators=(",", ":"), allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


def main(argv=None):
    process_started_ns = time.process_time_ns()
    wall_started_ns = time.monotonic_ns()
    def process_resources():
        return dict(scope="Reader process from main entry through report construction; imports before main excluded; peak RSS is process lifetime.", cpu_ns=time.process_time_ns()-process_started_ns, elapsed_ns=time.monotonic_ns()-wall_started_ns, peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024)
    parser = argparse.ArgumentParser(description="Bounded independent full G4 original-evidence reader")
    parser.add_argument("runtime", help="owner runtime directory containing original records and receipts")
    parser.add_argument("--candidate", required=True)
    parser.add_argument("--course", required=True)
    parser.add_argument("--browser", required=True)
    parser.add_argument("--resources", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--online", action="store_true")
    parser.add_argument("--diagnostic", action="store_true")
    args = parser.parse_args(argv)
    def validator_sources():
        # Executing validator identity is separate from the producer manifest.
        paths = tuple(Path(__file__).resolve().with_name(name) for name in (
            "read_g4_campaign.py", "rolling_g4.py", "qualify_record.py", "rhoda_readback.py"))
        import g4_torso
        from teleop_v2 import camera_mount
        paths += (Path(g4_torso.__file__).resolve(), Path(camera_mount.__file__).resolve())
        return {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}
    try:
        reader = CampaignReader(args.runtime, args.candidate, args.course, args.browser, args.resources)
        if args.online:
            from rolling_g4 import OnlineCampaign
            report = OnlineCampaign(reader,diagnostic=args.diagnostic).run()
        elif args.diagnostic:
            from rolling_g4 import read_diagnostic
            report=read_diagnostic(reader)
        else:
            need(reader.retention.get("retention_mode") != "rolling60", "rolling_requires_online_validator")
            report = reader.run()
        report["reader_process_resources"] = process_resources()
        report["executing_validator_sources_sha256"] = validator_sources()
        _write_report(args.output, report)
        return 0 if report.get("scoped_pass") is True else 1
    except Exception as error:
        failure_evidence_errors = []
        if args.online:
            from teleop_v2.rolling_evidence import freeze
            # Freeze retention before optional context serialization can fail.
            try:
                freeze(Path(args.runtime).parent / "rolling-evidence", type(error).__name__ + ":" + str(error))
            except Exception as freeze_error:
                failure_evidence_errors.append("freeze:" + type(freeze_error).__name__ + ":" + str(freeze_error)[:300])
            if "reader" in locals() and reader.online:
                try:
                    reader.online.failure_context(error)
                except Exception as context_error:
                    failure_evidence_errors.append("failure_context:" + type(context_error).__name__ + ":" + str(context_error)[:300])
        detail = None
        if "reader" in locals():
            try:
                from records import plain
                detail = plain(dict(owner_checks=reader.owner_checks,
                    browser_checks=reader.browser.checks, windows=reader.window_reports[-2:],
                    original_per_arm_grab_onsets=getattr(reader, "motion_onsets", None),
                    grab_onset_transition=getattr(reader, "grab_onset_transition", None)))
            except Exception as detail_error:
                failure_evidence_errors.append("failure_summary:" + type(detail_error).__name__ + ":" + str(detail_error)[:300])
        _write_report(args.output, dict(
            schema="minimal-g4-full-original-readback-v1", admission=False,
            scoped_pass=False, verdict="Incomplete G4 originals", reader_process_resources=process_resources(),
            failed=[type(error).__name__ + ":" + str(error)[:500]],
            failure_evidence_errors=failure_evidence_errors,
            failure_context_summary=detail,
            executing_validator_sources_sha256=validator_sources(),
            scope="Full G4 original-evidence readback; an error is never a pass."))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
