"""Explicit simulation candidate: bounded resolved Cartesian rate to finite rest.

The newest original goal stays unchanged. This numerical policy grants no motion
authority; callers must enforce all identity, source, activation and shared
ordinary/independent-braking geometric checks.
"""
import math

import numpy as np
import pinocchio as pin
from ruckig import ControlInterface, InputParameter, Result, RuckigError, Trajectory

from .model import finite_vector
from .motion import BrakeTrajectory, NativeTrajectory, PolynomialPhase, PolynomialTrajectory


NAME = "resolved_rate_regression_v1"
POLICY = {
    "schema": NAME, "pose_error_gain_per_s": 4.,
    "linear_task_cap_m_s": .020, "angular_task_cap_rad_s": .1,
    "angular_weight": .3, "minimum_damping": .006,
    "maximum_damping": .03, "singular_value_scale": .025,
    "frame": "TCP-point LOCAL_WORLD_ALIGNED in current URDF base_link",
    "joint_limits": "Unchanged selected profile reference limits",
    "ordinary_horizon": "Newest original conservative input/proof expiry minus planned activation",
    "terminal": "Existing independent analytic brake appended to exact ordinary endpoint",
}

def policy_for_profile(profile):
    raw=profile.raw.get('operator_task_rates')
    if raw is None:return dict(POLICY)
    if type(raw)is not dict or set(raw)!={'schema','linear_m_s','angular_rad_s'} or raw['schema']!='declared-simulation-task-rates-v1':
        raise ValueError('explicit_task_rate_profile_required')
    linear,angular=raw['linear_m_s'],raw['angular_rad_s']
    if any(type(x)not in(int,float)or not math.isfinite(x)or x<=0 for x in (linear,angular))or linear>2 or angular>10:
        raise ValueError('finite_bounded_simulation_task_rates_required')
    return {**POLICY,'linear_task_cap_m_s':linear,'angular_task_cap_rad_s':angular,
            'scope':'Declared simulation task rate, not manufacturer-approved physical limits'}


def cartesian_rate(model, qpos, side, goal, input_velocity, input_angular_velocity):
    policy=policy_for_profile(model.profile)
    if side not in ("left", "right"):
        raise ValueError("Unknown arm")
    velocity = finite_vector(input_velocity, 3, "linear feedforward")
    angular_velocity = finite_vector(input_angular_velocity, 3, "angular feedforward")
    if (np.linalg.norm(velocity) > policy["linear_task_cap_m_s"] + 1e-12
            or np.linalg.norm(angular_velocity) > policy["angular_task_cap_rad_s"] + 1e-12):
        raise ValueError("Unbounded feedforward")
    data = model.pin.createData()
    q = model.configuration(qpos)
    pin.computeJointJacobians(model.pin, data, q)
    pin.updateFramePlacements(model.pin, data)
    current = data.oMf[model.frames[side]]
    linear = velocity + POLICY["pose_error_gain_per_s"] * (goal.translation - current.translation)
    angular = angular_velocity + POLICY["pose_error_gain_per_s"] * current.rotation @ pin.log3(current.rotation.T @ goal.rotation)
    for value, cap in ((linear, policy["linear_task_cap_m_s"]), (angular, policy["angular_task_cap_rad_s"])):
        value *= min(1., cap / max(float(np.linalg.norm(value)), 1e-30))
    indices = slice(0, 7) if side == "left" else slice(7, 14)
    jacobian = pin.getFrameJacobian(model.pin, data, model.frames[side], pin.LOCAL_WORLD_ALIGNED)[:, model.pin_vids[indices]].copy()
    jacobian[3:] *= POLICY["angular_weight"]
    singular = float(np.linalg.svd(jacobian, compute_uv=False)[-1])
    damping = max(POLICY["minimum_damping"], POLICY["maximum_damping"] * (1 - min(1., singular / POLICY["singular_value_scale"])))
    target = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping ** 2 * np.eye(6),
                                        np.r_[linear, POLICY["angular_weight"] * angular])
    return np.clip(target, -model.profile.reference_velocity[indices], model.profile.reference_velocity[indices])


def rate_components(generator, state, target_velocity, horizon):
    """Original ordinary coefficients AND their complete scheduled brake.

    Preserve lineage before concatenation. Re-slicing the scheduled trajectory
    at a rounded ordinary duration can include a fragment of its brake or drop
    an original zero-duration phase. It is not the original coefficient prefix.
    """
    if not isinstance(horizon, (int, float)) or isinstance(horizon, bool) or not math.isfinite(horizon) or not 0 < horizon <= generator.profile.raw["max_candidate_s"]:
        return None
    target_velocity = finite_vector(target_velocity, len(state.position), "joint target velocity")
    if np.any(abs(target_velocity) > generator.profile.reference_velocity):
        return None
    request = InputParameter(len(state.position))
    request.control_interface = ControlInterface.Velocity
    request.current_position = state.position.tolist()
    request.current_velocity = state.velocity.tolist()
    request.current_acceleration = state.acceleration.tolist()
    request.target_velocity = target_velocity.tolist()
    request.target_acceleration = [0.] * len(state.position)
    request.max_velocity = generator.profile.reference_velocity.tolist()
    request.max_acceleration = generator.profile.reference_acceleration.tolist()
    request.max_jerk = generator.profile.reference_jerk.tolist()
    native = Trajectory(len(state.position))
    try:
        result = generator.otg.calculate(request, native)
    except RuckigError:
        return None
    if result not in (Result.Working, Result.Finished):
        return None
    path = NativeTrajectory(native).export()
    if path.duration > horizon:
        path = path.slice(0., horizon)
    elif path.duration < horizon:
        endpoint, duration = path.sample(path.duration), horizon - path.duration
        coast = PolynomialTrajectory(duration, tuple((PolynomialPhase(duration, float(p), float(v), float(a), 0.),)
            for p, v, a in zip(endpoint.position, endpoint.velocity, endpoint.acceleration)))
        path = path.then(coast)
    return path,path.then(BrakeTrajectory(path.sample(path.duration), generator.profile).export())


def rate_path(generator, state, target_velocity, horizon):
    """Legacy scheduled-path API, with exactly the same generated coefficients."""
    result=rate_components(generator,state,target_velocity,horizon)
    return None if result is None else result[1]
