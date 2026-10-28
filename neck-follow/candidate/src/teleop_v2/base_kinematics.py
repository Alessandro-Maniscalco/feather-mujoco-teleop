"""SI body-twist to swerve commands, without a robot/SDK owner.

Body frame: +X forward, +Y left, positive yaw counterclockwise. Actuator
signs, wheel geometry and steering operating limits are explicit inputs.
This math supplies no deadman, freshness, trajectory or collision authority.
"""
from dataclasses import dataclass
import math


def _finite(*values):
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
        raise ValueError('finite_si_kinematics_required')


@dataclass(frozen=True)
class SwerveModule:
    x_m: float
    y_m: float
    radius_m: float
    steering_sign: int
    drive_sign: int
    steering_lower_rad: float
    steering_upper_rad: float

    def __post_init__(self):
        _finite(self.x_m, self.y_m, self.radius_m,
                self.steering_lower_rad, self.steering_upper_rad)
        if (self.radius_m <= 0 or
                type(self.steering_sign) is not int or self.steering_sign not in (-1, 1) or
                type(self.drive_sign) is not int or self.drive_sign not in (-1, 1) or
                not -math.pi < self.steering_lower_rad < self.steering_upper_rad < math.pi):
            raise ValueError('explicit_wheel_geometry_signs_and_limits_required')


@dataclass(frozen=True)
class WheelCommand:
    steering_rad: float
    drive_rad_s: float


def wheel_command(vx_m_s, vy_m_s, yaw_rad_s, module, measured_steering_rad,
                  *, previous_steering_rad=None, hysteresis_rad=0.):
    _finite(vx_m_s, vy_m_s, yaw_rad_s, measured_steering_rad, hysteresis_rad)
    if type(module) is not SwerveModule or hysteresis_rad < 0:
        raise ValueError('typed_module_and_nonnegative_hysteresis_required')
    lo, hi = module.steering_lower_rad, module.steering_upper_rad
    if not lo <= measured_steering_rad <= hi:
        raise ValueError('measured_steering_outside_operating_range')
    wx = vx_m_s - yaw_rad_s * module.y_m
    wy = vy_m_s + yaw_rad_s * module.x_m
    speed = math.hypot(wx, wy)
    if speed < 1e-9:
        return WheelCommand(measured_steering_rad, 0.)
    direction = math.atan2(wy, wx)
    candidates = []
    for offset, sign in ((0., 1.), (math.pi, -1.)):
        angle = math.remainder(direction + offset, math.tau) / module.steering_sign
        if lo <= angle <= hi:
            candidates.append(WheelCommand(angle,
                sign * speed / module.radius_m / module.drive_sign))
    if not candidates:
        raise ValueError('no_equivalent_steering_branch_in_operating_range')
    best = min(candidates, key=lambda c: abs(c.steering_rad - measured_steering_rad))
    if previous_steering_rad is not None:
        _finite(previous_steering_rad)
        if not lo <= previous_steering_rad <= hi:
            raise ValueError('previous_steering_outside_operating_range')
        previous = min(candidates, key=lambda c: abs(c.steering_rad - previous_steering_rad))
        if (abs(previous.steering_rad - measured_steering_rad) <=
                abs(best.steering_rad - measured_steering_rad) + hysteresis_rad):
            best = previous
    return best


def normalize_drive_speeds(commands, limits_rad_s):
    if not commands or len(commands) != len(limits_rad_s):
        raise ValueError('matching_nonempty_module_limits_required')
    for command, limit in zip(commands, limits_rad_s):
        if type(command) is not WheelCommand:
            raise ValueError('typed_wheel_commands_required')
        _finite(command.steering_rad, command.drive_rad_s, limit)
        if limit <= 0:
            raise ValueError('positive_wheel_speed_limits_required')
    scale = min([1.] + [limit / abs(command.drive_rad_s)
        for command, limit in zip(commands, limits_rad_s) if command.drive_rad_s])
    return tuple(WheelCommand(c.steering_rad, c.drive_rad_s * scale) for c in commands)
