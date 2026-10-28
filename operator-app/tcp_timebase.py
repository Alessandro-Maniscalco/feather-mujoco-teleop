"""Independent wall-time motion readback; never use batched physics arrival rate."""
import numpy as np
import math


def bound_owner_samples(original_times, simulation_times, owners, *, steps_per_cycle=15):
    """Bind each complete owner row to its final original 2 ms state.

    Substeps are computed in a burst, so their acquisition spacing is not a
    physical servo clock. Actual wall-time course speed uses successive final
    states, while model-time velocity remains a separate physics constraint.
    """
    wall = np.asarray(original_times, dtype=np.int64)
    sim = np.asarray(simulation_times, dtype=np.int64)
    if (wall.ndim != 1 or sim.shape != wall.shape or len(owners) < 2
            or len(wall) != len(owners) * steps_per_cycle
            or np.any(np.diff(wall) <= 0)):
        raise ValueError('complete ordered original 2ms physics course required')
    # MuJoCo accumulates its model clock in binary64. At257s an actual
    # sequence of exact0.002s steps first rounds to a2000001ns difference.
    # Bound floating addition and final ns rounding from its zero origin;
    # do not relax the model timestep or replace any original recorded time.
    first_step = round(int(sim[0]) / 2_000_000)
    steps = first_step + np.arange(len(sim), dtype=np.int64)
    expected = steps * 2_000_000
    max_ulp_ns = math.ulp(abs(int(sim[-1])) / 1e9 + .002) * 1e9
    roundoff_ns = .5 + .5 * steps * (max_ulp_ns + math.ulp(.002) * 1e9)
    if (first_step < 1 or np.any(abs(np.diff(sim) - 2_000_000) > 1)
            or np.any(abs(sim - expected) > roundoff_ns)):
        raise ValueError('original model clock exceeds binary64 rounding bound')
    indices = np.arange(steps_per_cycle - 1, len(wall), steps_per_cycle)
    previous_start = -1
    for i, row in zip(indices, owners):
        if (type(row['original_ns']) is not int or row['original_ns'] != int(wall[i])
                or round(row['sim_time'] * 1e9) != int(sim[i])
                or not previous_start < row['started_ns'] <= row['original_ns']):
            raise ValueError('owner row must bind its exact final physics acquisition')
        previous_start = row['started_ns']
    return indices, np.diff(wall[indices]) / 1e9


def wall_motion(points, rotations, indices, elapsed):
    p = np.asarray(points)[indices]
    r = np.asarray(rotations)[indices]
    speed = np.linalg.norm(np.diff(p, axis=0), axis=1) / elapsed
    relative = r[1:] @ np.transpose(r[:-1], (0, 2, 1))
    sine = np.linalg.norm(np.c_[relative[:, 2, 1] - relative[:, 1, 2],
        relative[:, 0, 2] - relative[:, 2, 0], relative[:, 1, 0] - relative[:, 0, 1]], axis=1) / 2
    cosine = np.clip((np.trace(relative, axis1=1, axis2=2) - 1) / 2, -1, 1)
    angular = np.arctan2(sine, cosine) / elapsed
    return dict(speed_peak_m_s=float(speed.max()), speed_p95_m_s=float(np.quantile(speed, .95)),
        time_at_or_above_010_m_s=float(elapsed[speed >= .1].sum()),
        angular_speed_peak_rad_s=float(angular.max()), angular_speed_p95_rad_s=float(np.quantile(angular, .95)),
        acquisition_gap_max_ns=round(float(elapsed.max()) * 1e9), samples=len(p),
        method='Base-frame measured TCP displacement between exact final physics acquisitions of successive complete owner cycles, divided by original wall acquisition spacing. Not optical or hardware latency.')
