"""Wall-time replay must expose slow simulation and reject unbound originals."""
import importlib.util
from pathlib import Path
import numpy as np
import pytest

path = Path(__file__).resolve().parents[3] / 'operator-app/tcp_timebase.py'
spec = importlib.util.spec_from_file_location('tcp_timebase', path)
metrics = importlib.util.module_from_spec(spec)
spec.loader.exec_module(metrics)


def course():
    # Fifteen 2ms model steps are acquired as a burst, once per100ms wall.
    wall = np.array([1_000_000_000 + cycle * 100_000_000 + step * 100_000
                     for cycle in range(3) for step in range(15)])
    sim = np.arange(1, 46) * 2_000_000
    rows = [dict(started_ns=int(wall[i] - 2_000_000), original_ns=int(wall[i]),
                 sim_time=float(sim[i] / 1e9)) for i in (14, 29, 44)]
    return wall, sim, rows


def test_slow_wall_course_cannot_inherit_fast_model_clock_speed():
    wall, sim, rows = course()
    indices, dt = metrics.bound_owner_samples(wall, sim, rows)
    points = np.c_[np.arange(45) * .0003, np.zeros((45, 2))]
    rotations = np.broadcast_to(np.eye(3), (45, 3, 3))
    result = metrics.wall_motion(points, rotations, indices, dt)
    assert result['speed_peak_m_s'] == pytest.approx(.045)
    assert result['time_at_or_above_010_m_s'] == 0
    assert result['angular_speed_peak_rad_s'] == 0
    assert result['acquisition_gap_max_ns'] == 100_000_000
    # The same original course's model-time speed is .15m/s.
    assert np.linalg.norm(points[1] - points[0]) / .002 == pytest.approx(.15)


@pytest.mark.parametrize('defect', ['missing_step', 'reordered', 'wrong_dt', 'retimed_row', 'wrong_state', 'late_start'])
def test_missing_or_retimed_evidence_rejects_wall_speed(defect):
    wall, sim, rows = course()
    if defect == 'missing_step':wall,sim=wall[:-1],sim[:-1]
    if defect == 'reordered':wall[[2,3]]=wall[[3,2]]
    if defect == 'wrong_dt':sim[3]+=1
    if defect == 'retimed_row':rows[1]['original_ns']+=1
    if defect == 'wrong_state':rows[1]['sim_time']+=.002
    if defect == 'late_start':rows[1]['started_ns']=rows[1]['original_ns']+1
    with pytest.raises(ValueError):metrics.bound_owner_samples(wall, sim, rows)


def test_long_original_mujoco_float_clock_retains_exact_step_and_wall_bindings():
    count=15*12172
    clock=0.;values=[]
    for _ in range(count):
        clock+=.002;values.append(round(clock*1e9))
    sim=np.array(values,dtype=np.int64)
    assert 2_000_001 in np.diff(sim)
    wall=1_000_000_000+np.arange(count,dtype=np.int64)*100_000
    rows=[dict(started_ns=int(wall[i]-2_000_000),original_ns=int(wall[i]),sim_time=values[i]/1e9)for i in range(14,count,15)]
    indices,elapsed=metrics.bound_owner_samples(wall,sim,rows)
    assert len(indices)==12172
    assert np.all(elapsed==.0015)
    # A steadily wrong step can fit a loose adjacent1ns tolerance, but cannot
    # fit the cumulative floating arithmetic bound.
    with pytest.raises(ValueError):metrics.bound_owner_samples(wall,sim+np.arange(count),rows)
