"""Offline progress checks for the declared 4 mm/s positive base-Z fixture.

This criterion is fixed before native trial 6. The 2 mm/s floor comes from the
previously declared T21 component criterion. It is not a general trajectory or
whole-gate acceptance test. All FK runs after acquisition, outside the executor.
"""
from __future__ import annotations

import numpy as np


CRITERION = {
    "version": 3,
    "requested_z_speed_m_s": .004,
    "minimum_z_speed_m_s": .002,
    "warmup_ns": 500_000_000,
    "fault_margin_ns": 50_000_000,
    "minimum_observed_span_ns": 500_000_000,
    "minimum_samples": 25,
    "maximum_sample_gap_ns": 30_000_000,
    "source_expiry_ns": 200_000_000,
    "roundoff_speed_m_s": 1e-12,
    "continuity_roundoff": 1e-9,
}

LIFECYCLE_REVISION='5c279396116ad652997c2eb21398d80b7af0a6438bed5d0791249c3e2e318a03'


def streaming_criteria(profile=None):
    if profile is None or profile.get('executor_period_s')!=.03:
        return {**CRITERION,'cadence_clock':'time_ns','endpoint_gap_ns':CRITERION['maximum_sample_gap_ns']}
    from teleop_v2.timing_policy import timing_limits
    if profile.get('owner_period_approval_sha256')!='3638389e39567a41ab8845adcef13e5ee505025e6a20942326458f22e08449c6':
        raise ValueError('explicit30ms lifecycle profile required')
    limits=timing_limits(profile)
    gap=limits['start_gap_ns'] if limits['separate_ceiling'] else 40_000_000
    return {**CRITERION,'version':4,'minimum_samples':18,'maximum_sample_gap_ns':gap,
        'cadence_clock':'owner_cycle_started_ns','endpoint_gap_ns':gap+limits['work_ns'],
        'revision_sha256':LIFECYCLE_REVISION,'substep_binding_required':True}


def make_reference_fk(model):
    """Use measured non-arm joints and both arm references in the URDF base frame.

    RobotModel maps named scalar joints (including torso) into Pinocchio and
    removes the floating root transform. This is the same base_link frame as
    Observation.wrist_in_base; no world/base or frozen-torso approximation.
    """
    indices = np.asarray(model.qpos_ids, dtype=int).copy()
    if indices.shape != (14,) or len(set(indices.tolist())) != 14:
        raise ValueError("reference FK requires 14 unique named arm coordinates")

    def reference_fk(plant_qpos, reference14):
        qpos = _vector(plant_qpos, (model.mj.nq,)).copy()
        qpos[indices] = _vector(reference14, (14,))
        return {side: pose.translation.copy() for side, pose in model.wrist_poses(qpos).items()}

    return reference_fk


def _vector(value, shape):
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError("missing, nonfinite or wrong-shaped vector")
    return result


def _distribution(values):
    if not values:
        return {"n": 0}
    a = np.asarray(values, dtype=float)
    return {"n": len(values), "min": float(a.min()), "max": float(a.max()),
            **{name: float(np.percentile(a, q))
               for name, q in (("p50", 50), ("p95", 95), ("p99", 99))}}


def _progress(times, values):
    if len(values) != len(times) or len(times) < 2:
        return {"status": "Incomplete", "speeds_m_s": {"n": 0}}
    dt = np.diff(times) / 1e9
    if np.any(dt <= 0):
        return {"status": "Fail", "reason": "nonmonotonic acquisition timestamps"}
    speeds = np.diff(values) / dt
    eps = CRITERION["roundoff_speed_m_s"]
    dips = speeds < CRITERION["minimum_z_speed_m_s"] - eps
    reverse = speeds < -eps
    stopped = np.abs(speeds) <= eps
    longest = current = 0.
    for below, duration in zip(dips, dt):
        current = current + duration if below else 0.
        longest = max(longest, current)
    return {"status": "Pass" if not np.any(dips) else "Fail",
            "speeds_m_s": _distribution(speeds.tolist()),
            "displacement_m": float(values[-1] - values[0]),
            "dip_intervals": int(dips.sum()), "reverse_intervals": int(reverse.sum()),
            "stopped_intervals": int(stopped.sum()),
            "longest_dip_s": longest,
            "below_minimum_duration_s": float(dt[dips].sum())}


def _continuity(rows, limits):
    """Necessary sampled Taylor bounds; not a proof between recorded samples."""
    incomplete = {"status": "Incomplete", "scope": "sampled necessary PVA bounds only"}
    if limits is None or len(rows) < 2:
        return incomplete
    try:
        vmax, amax, jmax = (_vector(limits[k], (14,)) for k in ("velocity", "acceleration", "jerk"))
        if min(vmax.min(), amax.min(), jmax.min()) <= 0:
            raise ValueError("nonpositive derivative bound")
        times = np.asarray([r["simulation_time_s"] for r in rows], dtype=float)
        p, v, a = (np.stack([_vector(r[k], (14,)) for r in rows])
                   for k in ("reference", "reference_velocity", "reference_acceleration"))
        dt = np.diff(times)
        if not np.all(np.isfinite(times)) or np.any(dt <= 0):
            raise ValueError("invalid simulation timestamps")
    except (KeyError, TypeError, ValueError, OverflowError):
        return incomplete
    h = dt[:, None]
    eps = CRITERION["continuity_roundoff"]
    residuals = {
        "position_first_order": np.abs(np.diff(p, axis=0) - v[:-1]*h) - .5*amax*h*h,
        "velocity_first_order": np.abs(np.diff(v, axis=0) - a[:-1]*h) - .5*jmax*h*h,
        "acceleration_step": np.abs(np.diff(a, axis=0)) - jmax*h,
        "velocity_cap": np.abs(v)-vmax,
        "acceleration_cap": np.abs(a)-amax,
    }
    maxima = {name: float(value.max()) for name, value in residuals.items()}
    return {"status": "Pass" if all(x <= eps for x in maxima.values()) else "Fail",
            "scope": "sampled necessary PVA bounds only; exact C2 requires commit/phase proof",
            "intervals": len(dt), "maximum_bound_excess": maxima,
            "simulation_interval_s": _distribution(dt.tolist())}


def streaming_oracles(records, windows, reference_fk=None, reference_limits=None,*,profile=None,substep_binding=None):
    """Return (checks, evidence) without mutating input or doing live plant work.

    windows: name, channel, ack_ns (accepted acquisition ACK), fault_ns.
    reference_fk(plant_qpos, reference14) -> {channel: base_position3}.
    reference_limits: velocity/acceleration/jerk arrays, each exactly 14 axes.
    Missing endpoints and insufficient windows remain Incomplete. A witnessed
    failure remains Fail even when another endpoint is missing.
    """
    criterion=streaming_criteria(profile)
    checks, results = {}, []
    if criterion.get('substep_binding_required'):
        checks['streaming_complete_substep_binding']=substep_binding is True
    names = set()
    for index, window in enumerate(windows):
        name = window.get("name", f"window_{index}")
        if not isinstance(name, str) or name in names:
            raise ValueError("window names must be unique strings")
        names.add(name)
        side = window.get("channel")
        if side not in ("left", "right"):
            raise ValueError("window channel must be left or right")
        ack, fault = window.get("ack_ns"), window.get("fault_ns")
        detail = {"name": name, "channel": side, "ack_ns": ack, "fault_ns": fault,
                  "status": "Incomplete", "missing": [], "failures": []}
        results.append(detail)
        checks[name+"_streaming_progress"] = False
        if type(ack) is not int or type(fault) is not int or ack < 0 or fault <= ack:
            detail["missing"].append("accepted acquisition ACK and later fault timestamps")
            continue
        start, end = ack+CRITERION["warmup_ns"], fault-CRITERION["fault_margin_ns"]
        rows = [r for r in records if type(r.get("time_ns")) is int and start <= r["time_ns"] <= end]
        times = [r["time_ns"] for r in rows]
        gaps = np.diff(times).tolist()
        span = times[-1]-times[0] if len(times) > 1 else 0
        detail.update(window_start_ns=start, window_end_ns=end,
                      requested_window_ns=end-start, observed_span_ns=span,
                      samples=len(rows), sample_gaps_ns=_distribution(gaps))
        enough = (end-start >= criterion["minimum_observed_span_ns"]
                  and span >= criterion["minimum_observed_span_ns"]
                  and len(rows) >= criterion["minimum_samples"])
        if not enough:
            detail["missing"].append(f"at least 0.5 s observed span and {criterion['minimum_samples']} distinct samples")
        if not times or times[0]-start > criterion['endpoint_gap_ns'] or end-times[-1] > criterion['endpoint_gap_ns']:
            detail["missing"].append("coverage through both declared window endpoints")
        if any(g <= 0 for g in gaps):
            detail["failures"].append("duplicate or reordered acquisition timestamp")
        cadence=[r.get(criterion['cadence_clock']) for r in rows]
        if not all(type(t) is int for t in cadence):
            detail['missing'].append('original cadence clock on every row')
        else:
            cadence_gaps=np.diff(cadence).tolist()
            detail['cadence_gaps_ns']=_distribution(cadence_gaps)
            detail['legacy_acquisition_gap_pass']=all(0<g<=CRITERION['maximum_sample_gap_ns'] for g in gaps)
            if any(g<=0 or g>criterion['maximum_sample_gap_ns'] for g in cadence_gaps):
                detail['failures'].append('declared cadence gap exceeded')
        measured, reference, ages, goals, goal_times, goal_ages = [], [], [], [], [], []
        anchor_bad = source_bad = disabled = goal_rows = duplicate_goals = 0
        previous_goal = None
        mode_counts = {}
        for row in rows:
            if row.get("movement_start_ns", {}).get(side) != ack:
                anchor_bad += 1
            mode = row.get("modes", {}).get(side, "missing")
            mode_counts[mode] = mode_counts.get(mode, 0)+1
            try:
                measured.append(float(_vector(row["measured_wrists_base"][side]["position"], (3,))[2]))
            except (KeyError, TypeError, ValueError, OverflowError):
                detail["missing"].append("finite measured base-frame wrist position")
            if reference_fk is not None:
                try:
                    qpos = np.asarray(row["plant_qpos"], dtype=float)
                    if qpos.ndim != 1 or not len(qpos) or not np.all(np.isfinite(qpos)):
                        raise ValueError("invalid complete plant configuration")
                    ref = _vector(row["reference"], (14,))
                    reference.append(float(_vector(reference_fk(qpos.copy(), ref.copy())[side], (3,))[2]))
                except (KeyError, TypeError, ValueError, OverflowError):
                    detail["missing"].append("finite reference FK from complete plant state")
            source = row.get("committed_sources", {}).get(side)
            if not isinstance(source, dict) or type(source.get("earliest_ns")) is not int:
                source_bad += 1
            else:
                ages.append(row["time_ns"]-source["earliest_ns"])
            try:
                goal = row["requested_goals"][side]
                if type(goal.get("sample_ns")) is not int:
                    raise ValueError("missing original goal sample timestamp")
                position = _vector(goal["position"], (3,))
                orientation = _vector(goal["orientation"], (4,))
                # The original sample owns the pose. enabled is current
                # lifecycle authority and can change while that pose remains
                # the latest received sample (for example on a guard stop).
                identity = (tuple(position), tuple(orientation))
                sample_ns = goal["sample_ns"]
                goal_rows += 1
                goal_ages.append(row["time_ns"]-sample_ns)
                if previous_goal is not None and sample_ns < previous_goal[0]:
                    detail["failures"].append("original requested goal timestamp decreased")
                if previous_goal is not None and sample_ns == previous_goal[0]:
                    duplicate_goals += 1
                    if identity != previous_goal[1]:
                        detail["failures"].append("requested pose changed at the same original timestamp")
                else:
                    goals.append(float(position[2]))
                    goal_times.append(sample_ns)
                previous_goal = sample_ns, identity
                disabled += goal["enabled"] is not True
            except (KeyError, TypeError, ValueError, OverflowError):
                detail["missing"].append("enabled requested goal pose and original sample timestamp")
        if anchor_bad:
            detail["missing"].append("matching accepted acquisition ACK on every row")
        if source_bad:
            detail["missing"].append("original committed source interval on every row")
        if not reference_fk:
            detail["missing"].append("offline reference FK callback")
        if disabled:
            detail["failures"].append("requested ramp disabled inside healthy window")
        if any(not 0 <= age < CRITERION["source_expiry_ns"] for age in ages):
            detail["failures"].append("committed source age outside [0, 200 ms)")
        if any(not 0 <= age < CRITERION["source_expiry_ns"] for age in goal_ages):
            detail["failures"].append("requested original goal age outside [0, 200 ms)")
        if any(mode != "pursuit" for mode in mode_counts):
            detail["failures"].append("reference not pursuing throughout healthy window")
        detail.update(measured=_progress(times, measured), reference=_progress(times, reference),
                      requested=_progress(goal_times, goals) if goal_rows == len(rows) else {"status": "Incomplete"},
                      reference_continuity=_continuity(rows, reference_limits),
                      original_source_age_ns=_distribution(ages),
                      requested_original_age_ns=_distribution(goal_ages),
                      requested_rows=goal_rows, requested_unique_samples=len(goal_times),
                      requested_duplicate_rows=duplicate_goals,
                      source_rows=len(ages), missing_source_rows=source_bad,
                      mismatched_ack_rows=anchor_bad, modes=mode_counts)
        for key in ("measured", "reference", "requested", "reference_continuity"):
            status = detail[key]["status"]
            if status == "Fail":
                detail["failures"].append(key+" criterion failed")
            elif status == "Incomplete":
                detail["missing"].append(key+" endpoint or intervals incomplete")
        # The input must actually be the declared 4 mm/s fixture. The tolerance
        # covers floating subtraction only, not a slower outcome-selected input.
        requested = detail["requested"].get("speeds_m_s", {})
        if requested.get("n") and max(abs(requested[k]-.004) for k in ("min", "max")) > 1e-9:
            detail["failures"].append("requested input is not the declared 4 mm/s ramp")
        detail["missing"] = sorted(set(detail["missing"]))
        detail["status"] = "Fail" if detail["failures"] else ("Incomplete" if detail["missing"] else "Pass")
        checks[name+"_streaming_progress"] = detail["status"] == "Pass"
    checks["all_declared_streaming_windows_pass"] = bool(results) and all(r["status"] == "Pass" for r in results) and all(checks.values())
    return checks, {"criterion": criterion, "windows": results,
                    "scope": "positive base-Z ramp only; whole-gate acceptance remains separate",
                    "limitations": ["Short windows cannot establish endurance or percentile route performance",
                        "Sampled PVA bounds are necessary, not an exact continuous-time safety proof",
                        "Measured 2 ms derivative/effort guards remain separate",
                        "No curved-path, reversal, sustained-settling or actual-headset claim"]}
