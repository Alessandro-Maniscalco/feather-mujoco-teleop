"""Independent vector reconstruction across signs, branches and wheel speeds."""
import math
import pytest
from teleop_v2.base_kinematics import SwerveModule, WheelCommand, wheel_command, normalize_drive_speeds


@pytest.mark.parametrize('steering_sign', [-1, 1])
@pytest.mark.parametrize('drive_sign', [-1, 1])
@pytest.mark.parametrize('twist', [(.2, 0, 0), (-.2, 0, 0), (0, 0, .4),
    (0, 0, -.4), (.2, 0, .4), (.2, 0, -.4), (-.2, 0, .4),
    (0, .2, 0), (0, -.2, 0)])
def test_each_module_reconstructs_the_original_body_velocity(twist, steering_sign, drive_sign):
    for x, y in ((.1745, -.20835), (.1745, .20835), (-.127743, -.03385)):
        module = SwerveModule(x, y, .06, steering_sign, drive_sign,
                              -math.pi / 2, math.pi / 2)
        command = wheel_command(*twist, module, .3)
        heading = command.steering_rad * steering_sign
        linear = command.drive_rad_s * drive_sign * .06
        # Derive the point velocity independently as translation + omega cross r.
        expected = (twist[0] - twist[2] * y, twist[1] + twist[2] * x)
        assert linear * math.cos(heading) == pytest.approx(expected[0], abs=1e-12)
        assert linear * math.sin(heading) == pytest.approx(expected[1], abs=1e-12)
        assert module.steering_lower_rad <= command.steering_rad <= module.steering_upper_rad


def test_zero_twist_holds_measured_steering_without_homing():
    m = SwerveModule(.2, .2, .06, 1, 1, -1.6, 1.6)
    assert wheel_command(0, 0, 0, m, .731) == WheelCommand(.731, 0.)


def test_uniform_saturation_preserves_wheel_ratios_and_signs():
    commands = (WheelCommand(.1, 12), WheelCommand(-.2, -6), WheelCommand(.3, 3))
    result = normalize_drive_speeds(commands, (8, 2, 8))
    assert [c.drive_rad_s for c in result] == pytest.approx([4, -2, 1])
    assert [c.steering_rad for c in result] == [.1, -.2, .3]


def test_hysteresis_keeps_the_previous_equivalent_only_within_its_margin():
    m = SwerveModule(.2, 0, .06, 1, 1, -1.7, 1.7)
    command = wheel_command(0, .2, 0, m, -.01,
        previous_steering_rad=math.pi / 2, hysteresis_rad=.1)
    assert command.steering_rad == math.pi / 2
    assert command.drive_rad_s > 0
    command = wheel_command(0, .2, 0, m, -.2,
        previous_steering_rad=math.pi / 2, hysteresis_rad=.1)
    assert command.steering_rad == pytest.approx(-math.pi / 2, abs=1e-15)
    assert command.drive_rad_s < 0


@pytest.mark.parametrize('radius,sign,lo,hi', [(0, 1, -1, 1), (.06, 0, -1, 1),
    (.06, True, -1, 1), (.06, 1, 1, -1), (.06, 1, -math.pi, math.pi)])
def test_bad_geometry_never_yields_a_wheel_command(radius, sign, lo, hi):
    with pytest.raises(ValueError):
        SwerveModule(.2, 0, radius, sign, 1, lo, hi)


def test_nonfinite_command_and_outside_steering_are_rejected():
    m = SwerveModule(.2, 0, .06, 1, 1, -1.6, 1.6)
    for twist, measured in [((math.nan, 0, 0), 0), ((0, 0, math.inf), 0),
                            ((0, 0, 0), 2)]:
        with pytest.raises(ValueError):
            wheel_command(*twist, m, measured)


@pytest.mark.parametrize('lateral,measured,expected', [(.2, -.3, -math.pi/2), (-.2, .3, math.pi/2)])
def test_exact_quarter_turn_keeps_the_nearest_valid_equivalent(lateral, measured, expected):
    m = SwerveModule(.2, 0, .06, 1, 1, -math.pi/2, math.pi/2)
    command = wheel_command(0, lateral, 0, m, measured)
    assert command.steering_rad == expected
    assert command.drive_rad_s < 0
