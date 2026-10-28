"""Reject stationary, stale, shortened and discontinuous native traces."""
from copy import deepcopy
import importlib.util
from pathlib import Path

import numpy as np
import pytest

_spec = importlib.util.spec_from_file_location("streaming_oracles", Path(__file__).parents[1]/"tools/streaming_oracles.py")
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
streaming_oracles = _module.streaming_oracles

LIMITS = {"velocity": [.05]*14, "acceleration": [.5]*14, "jerk": [2.]*14}
WINDOW = {"name": "first_left", "channel": "left", "ack_ns": 0, "fault_ns": 1_200_000_000}


def fixture():
    rows = []
    for tick in range(121):
        t = tick*.01
        rows.append({"time_ns": tick*10_000_000, "simulation_time_s": t,
            "measured_wrists_base": {"left": {"position": [0., 0., .004*t]}},
            "plant_qpos": [1., 2., 3.], "reference": [.004*t]+[0.]*13,
            "reference_velocity": [.004]+[0.]*13, "reference_acceleration": [0.]*14,
            "movement_start_ns": {"left": 0}, "modes": {"left": "pursuit"},
            "committed_sources": {"left": {"earliest_ns": tick*10_000_000-20_000_000}},
            "requested_goals": {"left": {"position": [0., 0., .004*t], "enabled": True,
                                          "orientation": [0., 0., 0., 1.],
                                          "sample_ns": tick*10_000_000}}})
    return rows


def fk(qpos, ref):
    assert np.array_equal(qpos, [1., 2., 3.])
    return {"left": [0., 0., ref[0]]}


def evaluate(rows=None, window=None, **kwargs):
    return streaming_oracles(fixture() if rows is None else rows, [WINDOW if window is None else window],
        kwargs.get("reference_fk", fk), kwargs.get("reference_limits", LIMITS))


def test_healthy_complete_ramp_passes_without_mutating_records():
    rows = fixture()
    original = deepcopy(rows)
    checks, result = evaluate(rows)
    assert all(checks.values())
    assert rows == original
    window = result["windows"][0]
    assert window["samples"] == 66
    assert window["measured"]["reverse_intervals"] == 0
    assert window["observed_span_ns"] == 650_000_000


@pytest.mark.parametrize("field", ["measured", "reference"])
def test_stopped_or_backward_motion_cannot_pass(field):
    rows = fixture()
    for row in rows:
        if field == "measured":
            row["measured_wrists_base"]["left"]["position"][2] = 0.
        else:
            row["reference"][0] *= -1
            row["reference_velocity"][0] *= -1
    checks, result = evaluate(rows)
    assert not any(checks.values())
    assert result["windows"][0][field]["status"] == "Fail"


def test_one_reversal_is_not_hidden_by_positive_overall_travel():
    rows = fixture()
    rows[80]["measured_wrists_base"]["left"]["position"][2] -= .00006
    _, result = evaluate(rows)
    measured = result["windows"][0]["measured"]
    assert measured["displacement_m"] > 0
    assert measured["reverse_intervals"] == 1
    assert measured["status"] == "Fail"


@pytest.mark.parametrize("age,passed", [(199_999_999, True), (200_000_000, False), (-1, False)])
def test_original_source_age_boundary(age, passed):
    rows = fixture()
    rows[80]["committed_sources"]["left"]["earliest_ns"] = rows[80]["time_ns"]-age
    checks, _ = evaluate(rows)
    assert checks["all_declared_streaming_windows_pass"] is passed


@pytest.mark.parametrize("missing", ["committed_sources", "simulation_time_s", "measured_wrists_base", "movement_start_ns"])
def test_missing_endpoint_is_incomplete_not_pass(missing):
    rows = fixture()
    del rows[80][missing]
    checks, result = evaluate(rows)
    assert not checks["all_declared_streaming_windows_pass"]
    assert result["windows"][0]["status"] == "Incomplete"


def test_short_window_and_missing_fk_are_explicitly_incomplete():
    _, result = evaluate(window={**WINDOW, "fault_ns": 1_000_000_000})
    assert result["windows"][0]["status"] == "Incomplete"
    _, result = evaluate(reference_fk=None)
    assert result["windows"][0]["status"] == "Incomplete"


@pytest.mark.parametrize("change", ["gap", "duplicate", "reorder", "jump", "nan", "wrong_ack", "wrong_ramp"])
def test_corrupted_or_wrong_fixture_cannot_pass(change):
    rows = fixture()
    if change == "gap":
        del rows[70:74]
    elif change == "duplicate":
        rows[80]["time_ns"] = rows[79]["time_ns"]
    elif change == "reorder":
        rows[79], rows[80] = rows[80], rows[79]
    elif change == "jump":
        rows[80]["reference"][1] = .01
    elif change == "nan":
        rows[80]["reference_acceleration"][0] = float("nan")
    elif change == "wrong_ack":
        rows[80]["movement_start_ns"]["left"] = 1
    elif change == "wrong_ramp":
        for row in rows:
            row["requested_goals"]["left"]["position"][2] *= .75
    checks, result = evaluate(rows)
    assert not any(checks.values())
    assert result["windows"][0]["status"] != "Pass"


def test_continuity_uses_simulation_time_not_wall_clock():
    rows = fixture()
    # Constant velocity in simulation, intentionally different wall progression.
    for row in rows:
        row["simulation_time_s"] *= .5
        row["reference_velocity"][0] *= 2
    _, result = evaluate(rows)
    assert result["windows"][0]["reference_continuity"]["status"] == "Pass"


def test_empty_windows_do_not_vacuously_pass():
    checks, _ = streaming_oracles([], [])
    assert not checks["all_declared_streaming_windows_pass"]


def profile30():
    from test_timing_policy import profile
    return {**profile(),'owner_period_approval_sha256':'3638389e39567a41ab8845adcef13e5ee505025e6a20942326458f22e08449c6'}


def fixture30():
    rows=fixture()[::3]
    for row in rows:row['owner_cycle_started_ns']=row['time_ns']-1_000_000
    return rows


def test_30ms_ramp_retains_half_second_motion_with_complete_substep_binding():
    rows=fixture30()
    checks,evidence=streaming_oracles(rows,[WINDOW],fk,LIMITS,profile=profile30(),substep_binding=True)
    assert all(checks.values())
    assert evidence['windows'][0]['observed_span_ns']>=500_000_000
    assert 18<=evidence['windows'][0]['samples']<25
    assert evidence['criterion']['minimum_z_speed_m_s']==.002
    assert evidence['criterion']['source_expiry_ns']==200_000_000
    assert evidence['criterion']['maximum_sample_gap_ns']==50_000_000


@pytest.mark.parametrize('fault',['missing_binding','false_binding','missing_row','missing_start','late_start','short_window','old_source','stop_dip'])
def test_30ms_ramp_cannot_waive_evidence_coverage_cadence_freshness_or_motion(fault):
    rows=fixture30();window=WINDOW;binding=True
    if fault=='missing_binding':binding=None
    elif fault=='false_binding':binding=False
    elif fault=='missing_row':del rows[25]
    elif fault=='missing_start':del rows[25]['owner_cycle_started_ns']
    elif fault=='late_start':rows[25]['owner_cycle_started_ns']+=20_000_001
    elif fault=='short_window':window={**WINDOW,'fault_ns':1_000_000_000}
    elif fault=='old_source':rows[25]['committed_sources']['left']['earliest_ns']-=200_000_000
    elif fault=='stop_dip':rows[25]['measured_wrists_base']['left']['position'][2]=rows[24]['measured_wrists_base']['left']['position'][2]
    checks,_=streaming_oracles(rows,[window],fk,LIMITS,profile=profile30(),substep_binding=binding)
    assert not checks['all_declared_streaming_windows_pass']


def test_30ms_ramp_preserves_actual_phase_gap_evidence():
    rows=fixture30();rows[25]['time_ns']+=12_000_000
    checks,evidence=streaming_oracles(rows,[WINDOW],fk,LIMITS,profile=profile30(),substep_binding=True)
    assert all(checks.values())
    w=evidence['windows'][0]
    assert w['sample_gaps_ns']['max']==42_000_000
    assert w['cadence_gaps_ns']['max']==30_000_000
    assert w['legacy_acquisition_gap_pass'] is False


def test_requested_ramp_uses_original_goal_time_before_variable_executor_cost():
    rows = fixture()
    for tick, row in enumerate(rows):
        delay = (tick % 4)*100_000
        row["requested_goals"]["left"]["sample_ns"] -= delay
        row["requested_goals"]["left"]["position"][2] -= .004*delay/1e9
    checks, result = evaluate(rows)
    assert checks["all_declared_streaming_windows_pass"]
    assert result["windows"][0]["requested"]["speeds_m_s"]["min"] == pytest.approx(.004)


def test_missing_goal_original_time_does_not_fall_back_to_acquisition_time():
    rows = fixture()
    del rows[80]["requested_goals"]["left"]["sample_ns"]
    checks, result = evaluate(rows)
    assert not checks["all_declared_streaming_windows_pass"]
    assert result["windows"][0]["status"] == "Incomplete"


def source_60hz_fixture():
    rows = fixture()
    for row in rows:
        source_ns = round((row["time_ns"]*60//1_000_000_000)*1_000_000_000/60)
        goal = row["requested_goals"]["left"]
        goal["sample_ns"] = source_ns
        goal["position"][2] = .004*source_ns/1e9
    return rows


def test_fresh_60hz_source_repeated_in_100hz_observations_is_deduplicated():
    rows = source_60hz_fixture()
    before = deepcopy(rows)
    checks, result = evaluate(rows)
    detail = result["windows"][0]
    assert all(checks.values()) and rows == before
    assert detail["requested_duplicate_rows"] > 0
    assert detail["requested_unique_samples"] < detail["samples"]
    assert detail["requested"]["speeds_m_s"]["min"] == pytest.approx(.004)
    assert detail["measured"]["speeds_m_s"]["n"] == detail["samples"]-1


@pytest.mark.parametrize("field", ["position", "orientation"])
def test_duplicate_original_time_requires_identical_original_pose(field):
    rows = source_60hz_fixture()
    index = next(i for i in range(60,110) if rows[i]["requested_goals"]["left"]["sample_ns"]
                 == rows[i-1]["requested_goals"]["left"]["sample_ns"])
    goal = rows[index]["requested_goals"]["left"]
    goal[field][0] += 1e-12
    _, result = evaluate(rows)
    assert result["windows"][0]["status"] == "Fail"
    assert "requested pose changed at the same original timestamp" in result["windows"][0]["failures"]


def test_current_authority_revocation_is_not_an_original_pose_mutation():
    rows = source_60hz_fixture()
    index = next(i for i in range(60,110) if rows[i]["requested_goals"]["left"]["sample_ns"]
                 == rows[i-1]["requested_goals"]["left"]["sample_ns"])
    rows[index]["requested_goals"]["left"]["enabled"] = False
    checks, result = evaluate(rows)
    detail = result["windows"][0]
    assert not any(checks.values()) and detail["status"] == "Fail"
    assert detail["failures"] == ["requested ramp disabled inside healthy window"]
    assert detail["requested"]["status"] == "Pass"
    assert detail["requested_duplicate_rows"] > 0


def test_decreasing_original_time_is_a_failure_even_with_correct_ramp_position():
    rows = source_60hz_fixture()
    goal = rows[80]["requested_goals"]["left"]
    goal["sample_ns"] = rows[79]["requested_goals"]["left"]["sample_ns"]-1
    goal["position"][2] = .004*goal["sample_ns"]/1e9
    _, result = evaluate(rows)
    assert result["windows"][0]["status"] == "Fail"
    assert "original requested goal timestamp decreased" in result["windows"][0]["failures"]


@pytest.mark.parametrize("age,passed", [(199_999_999,True),(200_000_000,False),(200_000_001,False),(-1,False)])
def test_requested_original_age_is_independent_of_fresh_committed_source(age,passed):
    rows = fixture()
    for row in rows:
        goal = row["requested_goals"]["left"]
        goal["sample_ns"] -= age
        goal["position"][2] -= .004*age/1e9
    checks, result = evaluate(rows)
    assert checks["all_declared_streaming_windows_pass"] is passed
    if not passed:assert result["windows"][0]["status"] == "Fail"


def test_missing_pose_in_duplicate_source_row_remains_incomplete():
    rows = source_60hz_fixture()
    del rows[80]["requested_goals"]["left"]["orientation"]
    _, result = evaluate(rows)
    assert result["windows"][0]["status"] == "Incomplete"


def test_reference_fk_matches_measured_base_frame_with_torso_and_floating_base():
    import mujoco
    from teleop_v2.model import RobotModel
    from teleop_v2.plant import MujocoPlant

    model = RobotModel()
    plant = MujocoPlant(model)
    callback = _module.make_reference_fk(model)
    for offset in (0., .1):
        plant.data.qpos[:3] += [offset, -offset/2, offset/3]
        plant.data.qpos[3:7] = [np.cos(offset), 0., 0., np.sin(offset)]
        plant.data.qpos[model.mj.joint("TwC").qposadr[0]] += offset
        plant.data.qpos[model.qpos_ids] += np.linspace(-offset, offset, 14)
        mujoco.mj_forward(model.mj, plant.data)
        observation = plant.observe()
        before = observation.qpos.copy()
        poses = callback(observation.qpos, observation.arm_position)
        for side in ("left", "right"):
            np.testing.assert_allclose(poses[side], observation.wrist_in_base(side)[0], atol=1e-10, rtol=0)
        np.testing.assert_array_equal(observation.qpos, before)
