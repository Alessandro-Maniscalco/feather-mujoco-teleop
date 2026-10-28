"""Predeclared component oracles reject missing motion and short settling."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location("streaming_fixture", Path(__file__).parents[1]/"qualification/run_streaming.py")
fixture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)


def samples(case, factor=1.):
    return [{"time_ns":n*2_000_000,
             "measured_positions":{"left":(fixture.target(case,n*.002)[0]*factor).tolist()}}
            for n in range(1751)]


@pytest.mark.parametrize("case", ("curve","reversal","stationary"))
def test_tangent_progress_passes_ideal_stream_and_rejects_stops(case):
    assert fixture.progress_summary(samples(case),case,"left","measured_positions")["pass"]
    result=fixture.progress_summary(samples(case,0.),case,"left","measured_positions")
    assert not result["pass"] and result["zero_or_reverse_intervals"] > 0


@pytest.mark.parametrize("corruption", ("gap","reversed","nan"))
def test_progress_cannot_hide_one_bad_interval(corruption):
    rows=samples('curve')
    if corruption == 'gap':del rows[800]
    elif corruption == 'reversed':rows[800]['measured_positions']['left'][2]-=.0001
    else:rows[800]['measured_positions']['left'][2]=float('nan')
    assert not fixture.progress_summary(rows,'curve','left','measured_positions')['pass']


def test_settling_requires_full_original_half_second_without_a_gap_or_reset():
    rows=[{'time_ns':n*2_000_000,'settled':True} for n in range(251)]
    predicate=lambda row:row['settled']
    assert fixture.sustained_interval(rows[:-1],predicate,0.,1.) is None
    assert fixture.sustained_interval(rows,predicate,0.,1.) == {'start_s':0.,'end_s':.5}
    rows[100]['settled']=False
    assert fixture.sustained_interval(rows,predicate,0.,1.) is None
    rows[100]['settled']=True
    del rows[100]
    assert fixture.sustained_interval(rows,predicate,0.,1.) is None


def test_stationary_goal_really_is_unchanged_after_moving_phase():
    for case,end in (('curve',3.5),('reversal',3.5),('stationary',3.)):
        np.testing.assert_array_equal(fixture.target(case,end)[0],fixture.target(case,8.9)[0])
